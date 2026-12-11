// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fingerprint stage 2 loader for the OnePlus Nord 4 (docs/plans/fingerprint-stage2.md).
 *
 * One write to debugfs "qcomtee/probe" asks QTEE one question: does the compat app loader (UID 122) accept
 * the uff_spi sensor-probe TA through loadFromBuffer, and does the TA then report the sensor name? The stages:
 *
 *   1. Power the sensor the way the shipped node describes it: L14B at 3.008 V and reset on TLMM 55, held
 *      physically low for 10 ms and released with a 10 ms settle (the JV0307 timing of linux-perpetua's
 *      drivers/misc/tee-fp.c, taken from Motorola's anc_fps_mmi). The applet owns the sensor's SPI inside
 *      TZ; this driver touches power and reset only and adds no SPI node.
 *   2. Read the TA image from /var/lib/fingerprint/images/uff_spi.img (not built into the kernel), log its
 *      path, size and sha256, and load it through UID 122 with loadFromBuffer (op 1): IB image, IB name,
 *      OB dist name, OO controller. The image is 127,064 B, inside the 4 MiB inbound-message cap.
 *   3. Send module 0, cmd -1, 0x198 bytes through sendRequest (op 0) with the request/reply payload in a
 *      SHM-bridged memory object, and log ret, result, the header status, the sensor-name string at +0xd8
 *      and the TA index at +0xc0 (the Weirdfish uff_spi query layout).
 *
 * One load per boot: QSEE refuses a second load of a resident app and repeated loads wedge TZ, so the
 * driver records the boot's single attempt and refuses another write. The controller object is kept for the
 * boot. Nothing here relaxes a credential, writes a partition, or touches persist, userdata or NV/EFS.
 */

#include <crypto/hash.h>
#include <linux/byteorder/generic.h>
#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/tee_core.h>
#include <linux/unaligned.h>

#include "qcomtee.h"
#include "qcomtee_object.h"

/* QTEE compat app loader (IQSEEComCompatAppLoader). */
#define FP_LOADER_UID		122
/* loadFromBuffer on the app loader; sendRequest on the controller it returns. */
#define FP_LOAD_FROM_BUFFER_OP	1
#define FP_SEND_REQUEST_OP	0

#define FP_TA_NAME		"uff_spi"
#define FP_TA_PATH		"/var/lib/fingerprint/images/uff_spi.img"
/* MAX_INBOUND_BUFFER_SIZE in shm.c: the image must ride an input buffer. */
#define FP_TA_MAX_SIZE		SZ_4M

/* uff_spi query: module 0, cmd -1, 0x198 bytes, name at +0xd8, TA index at +0xc0. */
#define FP_QUERY_LEN		0x198
#define FP_QUERY_STATUS		0x10	/* reply header: status */
#define FP_QUERY_RESULT		0x08	/* payload: TA result */
#define FP_QUERY_SENSOR_FLAG	0xbc	/* payload: sensor-present count */
#define FP_QUERY_TA_INDEX	0xc0	/* payload: TA index */
#define FP_QUERY_NAME		0xd8	/* payload: sensor name, 32 bytes */

/* Shipped node: ldo-config = <3008000 3008000 150000>, reset GPIO 55. */
#define FP_L14B_UV		3008000
#define FP_RESET_LOW_US		10000
#define FP_SETTLE_US		10000

struct fp_sensor {
	struct regulator *vdd;
	struct gpio_desc *reset;
};

static struct fp_sensor fp_sensor;
static bool fp_sensor_driver_registered;

static struct dentry *fp_probe_dir;
static DEFINE_MUTEX(fp_probe_lock);
/* The boot's single load attempt and the controller it returned. */
static bool fp_attempted;
static struct qcomtee_object *fp_app;

static u32 fp_rd32(const void *p)
{
	return le32_to_cpu(get_unaligned((const __le32 *)p));
}

static void fp_wr32(void *p, u32 v)
{
	put_unaligned(cpu_to_le32(v), (__le32 *)p);
}

static int fp_sha256(const void *data, size_t len, u8 *out)
{
	struct crypto_shash *tfm;
	SHASH_DESC_ON_STACK(desc, tfm);
	int ret;

	tfm = crypto_alloc_shash("sha256", 0, 0);
	if (IS_ERR(tfm))
		return PTR_ERR(tfm);

	desc->tfm = tfm;
	ret = crypto_shash_digest(desc, data, len, out);
	crypto_free_shash(tfm);

	return ret;
}

/* Read the whole TA image and hash the bytes the loader will actually see. */
static int fp_read_ta(void **buf, size_t *len, u8 sha[32])
{
	struct file *f;
	loff_t size, pos = 0;
	ssize_t n;
	int ret;

	f = filp_open(FP_TA_PATH, O_RDONLY, 0);
	if (IS_ERR(f)) {
		pr_err("fp-stage2: open %s failed: %ld\n", FP_TA_PATH,
		       PTR_ERR(f));
		return PTR_ERR(f);
	}

	size = i_size_read(file_inode(f));
	if (size <= 0 || size > FP_TA_MAX_SIZE) {
		pr_err("fp-stage2: %s is %lld B, outside 1..%lu\n", FP_TA_PATH,
		       size, (unsigned long)FP_TA_MAX_SIZE);
		ret = -EFBIG;
		goto out;
	}

	*buf = kvmalloc(size, GFP_KERNEL);
	if (!*buf) {
		ret = -ENOMEM;
		goto out;
	}

	n = kernel_read(f, *buf, size, &pos);
	if (n != size) {
		pr_err("fp-stage2: read %s: %zd of %lld B\n", FP_TA_PATH, n,
		       size);
		kvfree(*buf);
		*buf = NULL;
		ret = n < 0 ? n : -EIO;
		goto out;
	}

	*len = size;
	ret = fp_sha256(*buf, *len, sha);
	if (ret) {
		kvfree(*buf);
		*buf = NULL;
	}

out:
	fput(f);
	return ret;
}

static int fp_sensor_power_on(void)
{
	int ret;

	if (!fp_sensor.vdd || !fp_sensor.reset)
		return -ENODEV;

	ret = regulator_set_voltage(fp_sensor.vdd, FP_L14B_UV, FP_L14B_UV);
	if (ret) {
		pr_err("fp-stage2: L14B %d uV refused: %d\n", FP_L14B_UV, ret);
		return ret;
	}

	ret = regulator_enable(fp_sensor.vdd);
	if (ret) {
		pr_err("fp-stage2: L14B enable failed: %d\n", ret);
		return ret;
	}

	/* Active low: logical 1 is physical low, the line's shipped state. */
	gpiod_set_value_cansleep(fp_sensor.reset, 1);
	usleep_range(FP_RESET_LOW_US, FP_RESET_LOW_US + 100);
	gpiod_set_value_cansleep(fp_sensor.reset, 0);
	usleep_range(FP_SETTLE_US, FP_SETTLE_US + 1000);

	pr_info("fp-stage2: sensor powered: L14B %d uV, reset low %d ms, settle %d ms\n",
		FP_L14B_UV, FP_RESET_LOW_US / 1000, FP_SETTLE_US / 1000);

	return 0;
}

static int fp_load(struct qcomtee *qc, const void *img, size_t len,
		   struct qcomtee_object **ctl)
{
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_object *client_env, *loader;
	struct qcomtee_arg u[5] = { 0 };
	char dist[64] = { 0 };
	int ret, result = 0;

	oic = qcomtee_object_invoke_ctx_alloc(qc->ctx);
	if (!oic)
		return -ENOMEM;

	client_env = qcomtee_object_get_client_env(oic);
	if (client_env == NULL_QCOMTEE_OBJECT) {
		pr_err("fp-stage2: no client env object\n");
		kfree(oic);
		return -EIO;
	}
	pr_info("fp-stage2: client env object=%#lx\n", client_env->info.qtee_id);

	loader = qcomtee_object_get_service(oic, client_env, FP_LOADER_UID);
	if (loader == NULL_QCOMTEE_OBJECT) {
		pr_err("fp-stage2: open(%u) returned no object\n", FP_LOADER_UID);
		qcomtee_object_put(client_env);
		kfree(oic);
		return -ENOENT;
	}
	pr_info("fp-stage2: open(%u) object=%#lx\n", FP_LOADER_UID,
		loader->info.qtee_id);

	/* loadFromBuffer: IB image, IB name, OB dist name, OO controller. */
	u[0].b.addr = (void *)img;
	u[0].b.size = len;
	u[0].type = QCOMTEE_ARG_TYPE_IB;
	u[1].b.addr = (void *)FP_TA_NAME;
	u[1].b.size = strlen(FP_TA_NAME);
	u[1].type = QCOMTEE_ARG_TYPE_IB;
	u[2].b.addr = dist;
	u[2].b.size = sizeof(dist);
	u[2].type = QCOMTEE_ARG_TYPE_OB;
	u[3].type = QCOMTEE_ARG_TYPE_OO;

	ret = qcomtee_object_do_invoke(oic, loader, FP_LOAD_FROM_BUFFER_OP, u,
				       &result);
	pr_info("fp-stage2: loadFromBuffer \"%s\" (%zu B) ret=%d result=%d dist=\"%s\"\n",
		FP_TA_NAME, len, ret, result, dist);

	if (!ret && !result && u[3].o != NULL_QCOMTEE_OBJECT) {
		*ctl = u[3].o;
		pr_info("fp-stage2: loaded \"%s\" controller=%#lx\n", FP_TA_NAME,
			(*ctl)->info.qtee_id);
	} else {
		if (u[3].o != NULL_QCOMTEE_OBJECT)
			qcomtee_object_put(u[3].o);
		if (!ret)
			ret = -EIO;
	}

	qcomtee_object_put(loader);
	qcomtee_object_put(client_env);
	kfree(oic);

	return ret;
}

static void fp_log_query_reply(const void *buf)
{
	char name[33];
	int i;

	memcpy(name, buf + FP_QUERY_NAME, sizeof(name) - 1);
	name[sizeof(name) - 1] = '\0';
	for (i = 0; i < (int)sizeof(name) - 1 && name[i]; i++)
		if (!isprint(name[i]))
			name[i] = '.';

	pr_info("fp-stage2: sensor \"%s\" ta_index=%u sensor_flag=%u\n", name,
		fp_rd32(buf + FP_QUERY_TA_INDEX),
		fp_rd32(buf + FP_QUERY_SENSOR_FLAG));
	print_hex_dump(KERN_INFO, "fp-stage2: reply ", DUMP_PREFIX_OFFSET, 16, 1,
		       buf, 0xe0, false);
}

static int fp_query(struct qcomtee *qc, struct qcomtee_object *app)
{
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_object *mem = NULL_QCOMTEE_OBJECT;
	struct tee_shm *shm;
	struct timespec64 ts;
	u8 req[64] = { 0 }, rsp[64] = { 0 };
	u8 req_out[64] = { 0 }, rsp_out[64] = { 0 };
	u32 offsets[4] = { 4, 0, 0, 0 };
	struct qcomtee_arg u[11] = { 0 };
	u32 is64 = 1;
	u8 *buf;
	int ret, result = 0, i;

	shm = tee_shm_alloc_kernel_buf(qc->ctx, SZ_4K);
	if (IS_ERR(shm)) {
		pr_err("fp-stage2: tee_shm_alloc_kernel_buf: %ld\n",
		       PTR_ERR(shm));
		return PTR_ERR(shm);
	}

	buf = tee_shm_get_va(shm, 0);
	if (IS_ERR(buf)) {
		tee_shm_free(shm);
		return PTR_ERR(buf);
	}
	memset(buf, 0, SZ_4K);
	fp_wr32(buf + 0x0, 0);			/* module 0 */
	fp_wr32(buf + 0x4, (u32)-1);		/* cmd -1 */
	ktime_get_real_ts64(&ts);
	put_unaligned(cpu_to_le64((u64)ts.tv_sec * 1000000 +
				  ts.tv_nsec / 1000),
		      (__le64 *)(buf + 0x10));
	fp_wr32(buf + 0x18, FP_QUERY_LEN);	/* command length */
	fp_wr32(buf + 0x1c, 0);			/* no extra TA log area */
	fp_wr32(req, FP_QUERY_LEN);		/* request header: total */

	ret = qcomtee_memobj_kernel_buf(&mem, shm);
	if (ret) {
		tee_shm_free(shm);
		return ret;
	}
	/* Our reference keeps the reply mapped after the invoke hands one to QTEE. */
	qcomtee_object_get(mem);

	oic = qcomtee_object_invoke_ctx_alloc(qc->ctx);
	if (!oic) {
		qcomtee_object_put(mem);
		qcomtee_object_put(mem);
		return -ENOMEM;
	}

	if (typeof_qcomtee_object(app) != QCOMTEE_OBJECT_TYPE_TEE) {
		pr_err("fp-stage2: the controller is not a QTEE object\n");
		qcomtee_object_put(mem);
		qcomtee_object_put(mem);
		kfree(oic);
		return -EINVAL;
	}

	/*
	 * sendRequest: four input buffers (request header, reply header, embedded
	 * offsets, is64), two output buffers (the same headers), four input objects
	 * (the memory object carrying the payload, then three NULL).
	 */
	u[0].type = QCOMTEE_ARG_TYPE_IB;
	u[0].b.addr = req;
	u[0].b.size = sizeof(req);
	u[1].type = QCOMTEE_ARG_TYPE_IB;
	u[1].b.addr = rsp;
	u[1].b.size = sizeof(rsp);
	u[2].type = QCOMTEE_ARG_TYPE_IB;
	u[2].b.addr = offsets;
	u[2].b.size = sizeof(offsets);
	u[3].type = QCOMTEE_ARG_TYPE_IB;
	u[3].b.addr = &is64;
	u[3].b.size = sizeof(is64);
	u[4].type = QCOMTEE_ARG_TYPE_OB;
	u[4].b.addr = req_out;
	u[4].b.size = sizeof(req_out);
	u[5].type = QCOMTEE_ARG_TYPE_OB;
	u[5].b.addr = rsp_out;
	u[5].b.size = sizeof(rsp_out);
	for (i = 6; i < 10; i++) {
		u[i].type = QCOMTEE_ARG_TYPE_IO;
		u[i].o = NULL_QCOMTEE_OBJECT;
	}
	u[6].o = mem;

	ret = qcomtee_object_do_invoke(oic, app, FP_SEND_REQUEST_OP, u,
				       &result);
	pr_info("fp-stage2: query(module 0, cmd -1) ret=%d result=%d status=%d\n",
		ret, result, fp_rd32(req_out + FP_QUERY_STATUS));
	pr_info("fp-stage2: query reply header %*phN\n", (int)sizeof(rsp_out),
		rsp_out);

	if (!ret && !result)
		fp_log_query_reply(buf);
	else
		pr_err("fp-stage2: query failed, reply not parsed\n");

	/* Drop our reference; the one handed to the invoke belongs to QTEE. */
	qcomtee_object_put(mem);
	kfree(oic);

	return ret ? ret : (result ? -EIO : 0);
}

static ssize_t fp_probe_write(struct file *file, const char __user *ubuf,
			      size_t count, loff_t *ppos)
{
	struct qcomtee *qc = file->private_data;
	struct qcomtee_object *ctl = NULL_QCOMTEE_OBJECT;
	void *img = NULL;
	size_t len = 0;
	u8 sha[32];
	int ret;

	if (!count)
		return -EINVAL;

	mutex_lock(&fp_probe_lock);

	if (fp_attempted) {
		pr_info("fp-stage2: refused: the boot's one load was already attempted\n");
		mutex_unlock(&fp_probe_lock);
		return -EBUSY;
	}
	fp_attempted = true;

	ret = fp_sensor_power_on();
	if (ret) {
		pr_err("fp-stage2: sensor not powered; no TZ call made\n");
		goto out;
	}

	ret = fp_read_ta(&img, &len, sha);
	if (ret) {
		pr_err("fp-stage2: no TA image; no TZ call made\n");
		goto out;
	}
	pr_info("fp-stage2: image %s %zu B sha256=%*phN\n", FP_TA_PATH, len,
		(int)sizeof(sha), sha);

	ret = fp_load(qc, img, len, &ctl);
	if (ret || ctl == NULL_QCOMTEE_OBJECT) {
		pr_err("fp-stage2: \"%s\" not loaded (%d); the query is skipped\n",
		       FP_TA_NAME, ret);
		goto out;
	}

	/* Kept for the boot: the TA is resident and QSEE refuses a second load. */
	fp_app = ctl;

	if (fp_query(qc, fp_app))
		pr_err("fp-stage2: query did not complete\n");

out:
	kvfree(img);
	mutex_unlock(&fp_probe_lock);

	return ret ? ret : count;
}

static const struct file_operations fp_probe_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = fp_probe_write,
	.llseek = noop_llseek,
};

static int fp_sensor_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret;

	if (fp_sensor.vdd)
		return -EBUSY;

	fp_sensor.vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(fp_sensor.vdd)) {
		ret = PTR_ERR(fp_sensor.vdd);
		fp_sensor.vdd = NULL;
		return ret;
	}

	/*
	 * GPIO_ACTIVE_LOW: GPIOD_OUT_HIGH holds the line physically low, the
	 * state the shipped pinctrl leaves it in, so the sensor stays in reset
	 * until the write pulses it.
	 */
	fp_sensor.reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fp_sensor.reset)) {
		ret = PTR_ERR(fp_sensor.reset);
		fp_sensor.reset = NULL;
		fp_sensor.vdd = NULL;
		return ret;
	}

	dev_info(dev, "stage-2 power/reset ready (L14B %d uV, reset gpio)\n",
		 FP_L14B_UV);

	return 0;
}

static void fp_sensor_remove(struct platform_device *pdev)
{
	fp_sensor.vdd = NULL;
	fp_sensor.reset = NULL;
}

static const struct of_device_id fp_sensor_of_match[] = {
	{ .compatible = "oplus,fp_spi" },
	{ }
};
MODULE_DEVICE_TABLE(of, fp_sensor_of_match);

static struct platform_driver fp_sensor_driver = {
	.probe = fp_sensor_probe,
	.remove = fp_sensor_remove,
	.driver = {
		.name = "oplus-fp-spi",
		.of_match_table = fp_sensor_of_match,
	},
};

void qcomtee_fp_probe_init(struct qcomtee *qc)
{
	struct dentry *probe;
	int ret;

	if (!fp_sensor_driver_registered) {
		ret = platform_driver_register(&fp_sensor_driver);
		if (ret)
			pr_err("fp-stage2: sensor driver registration failed: %d\n",
			       ret);
		else
			fp_sensor_driver_registered = true;
	}

	fp_probe_dir = debugfs_create_dir("qcomtee", NULL);
	if (IS_ERR(fp_probe_dir)) {
		pr_err("fp-stage2: debugfs dir create failed: %ld\n",
		       PTR_ERR(fp_probe_dir));
		fp_probe_dir = NULL;
		return;
	}
	if (!fp_probe_dir) {
		pr_err("fp-stage2: debugfs is unavailable\n");
		return;
	}

	probe = debugfs_create_file("probe", 0200, fp_probe_dir, qc,
				    &fp_probe_fops);
	if (IS_ERR(probe)) {
		pr_err("fp-stage2: debugfs file create failed: %ld\n",
		       PTR_ERR(probe));
		debugfs_remove_recursive(fp_probe_dir);
		fp_probe_dir = NULL;
	}
}

void qcomtee_fp_probe_exit(void)
{
	qcomtee_object_put(fp_app);
	fp_app = NULL_QCOMTEE_OBJECT;
	debugfs_remove_recursive(fp_probe_dir);
	fp_probe_dir = NULL;
	if (fp_sensor_driver_registered) {
		platform_driver_unregister(&fp_sensor_driver);
		fp_sensor_driver_registered = false;
	}
}
