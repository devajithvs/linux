// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fingerprint stage 3n loader for the OnePlus Nord 4 (F0723 section 4, check 2).
 *
 * One write to debugfs "qcomtee/probe" powers the sensor, loads uff_jv and sends the stock command stream to the
 * object its start returns. Stage 3n is stage 3k with the whole uff_spi path removed: no loadFromBuffer, no
 * startApp, no 408-byte packet, no shutdown. That is F0723 section 4 check 2's boot, one variable: whether the
 * prior applet's use and teardown of the TZ SPI perturbs the second open.
 *
 *   1. Power and reset the sensor as its shipped driver does: L14B 3.008 V on, 30 ms, reset low 5 ms, high, 10 ms
 *      (FP_IOC_ENABLE_POWER + FP_IOC_RESET), then FP_IOC_POWER_RESET (0x4f11): reset low, L14B off 30+50 ms, on
 *      30+10 ms, reset high, 3 ms. The calls and timings are stage 3k's; nothing is sent between them.
 *   2. Read the 8,749,144 B uff_jv image, copy it into a 16 MiB qcom_tzmem pool area, align the physical base
 *      up to 4 MiB, expose a 12 MiB region after checking it lies below 4 GiB, and load it with
 *      loadFromRegion (op 0) using the IB app name "uff_jv" as the loader key, the IO image and an OO region
 *      object (the vendor library's own not-preloaded form, libQSEEComAPI 0x97d8). Then start it with op 2
 *      ("uff_jv", then "uff_jv0301" if that fails), the vendor library's name form (0x8d00; decode in
 *      results/fingerprint/2026-12-11-stage3j/).
 *   3. Send INIT_TA_CONFIG (module 2, cmd 2100) to the started uff_jv app, then replay the stock HAL's 62
 *      GET_TA_CONFIG (2101) requests in capture order, each with its own expected value size, then INIT (2000)
 *      once. If no start succeeds, the load object is used (stage 3i's path) and the log says so. The 2100 sensor
 *      field carries the name stage 3k parsed from the 408-byte uff_spi reply; that reply is gone here, so the
 *      constant below keeps the field byte-identical (the shipped sensor's own name, F0721). Logging covers every
 *      request, ret, result, header status, INIT's cali_state at +0xdc and, in full, every listener request.
 *
 * Listener requests. The TA's persist access is served by qseecomd's FS (0xa) and GPFS (0x7000) listeners on
 * stock; this in-kernel client has no way to register one. Every inbound listener request is therefore logged
 * by qcomtee_fp_listener_request() (called from core.c when QTEE invokes an object the kernel does not host),
 * with its service id, op and the first bytes of each input buffer, and answered QCOMTEE_MSG_ERROR_UNAVAIL.
 * Nothing is opened, read or written: the refusal is total, so a write cannot reach any file.
 *
 * One load per boot: QSEE refuses a second load of a resident app and repeated loads wedge TZ, so the driver
 * records the boot's single attempt and refuses another write. Both controllers are kept for the boot. Nothing
 * here relaxes a credential, writes a partition, or touches persist, userdata or NV/EFS.
 */

#include <crypto/hash.h>
#include <linux/byteorder/generic.h>
#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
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
/* loadFromRegion on the app loader; sendRequest on the controller. */
#define FP_LOAD_FROM_REGION_OP	0
#define FP_SEND_REQUEST_OP	0
/*
 * Start an already-loaded app by name: op 2 on the loader, IB name, OB u32 app id, OO app object; the vendor
 * library passes ObjectCounts_pack(1, 1, 0, 1) = 0x1011 (libQSEEComAPI 0x8e90-0x8ed4). The shared-buffer length
 * (client+8: 0x80 for both apps, HAL 0x78a68/0x78a74) is not part of the invoke; it only sizes the handle's
 * dmabuf (libQSEEComAPI 0xa0ec).
 */
#define FP_START_OP		2
#define FP_APP_SB_LEN		0x80
#define FP_JV_FALLBACK_NAME	"uff_jv0301"

/* The loader key: op 0 registers it and op 2 resolves it (stage 3j: a path key does not resolve by name). */

#define FP_JV_NAME		"uff_jv"
#define FP_JV_PATH		"/var/lib/fingerprint/images/uff_jv.img"
/* MAX_INBOUND_BUFFER_SIZE in shm.c: uff_jv rides a region. */
#define FP_JV_MAX_SIZE		SZ_16M

/* Reply header and payload offsets fp_request() logs. */
#define FP_QUERY_STATUS		0x10	/* reply header: status */
#define FP_QUERY_RESULT		0x08	/* payload: TA result */

/* Stage 3 commands, module 2 (FPCORE), and INIT's calibration state. */
#define FP_MODULE_FPCORE	2
#define FP_CMD_INIT		2000
#define FP_CMD_INIT_LEN		0x1c0
#define FP_CMD_CALI_STATE	0xdc	/* payload: calibration state */
#define FP_CMD_INIT_TA_CONFIG	2100
#define FP_CMD_INIT_TA_CONFIG_LEN 0xb0
#define FP_CMD_GET_TA_CONFIG	2101
#define FP_CMD_GET_TA_CONFIG_LEN 0x240
/* GET_TA_CONFIG fields: +0x30 key, +0x238 expected value size. */
#define FP_CMD_GET_TA_CONFIG_KEY	0x30
#define FP_CMD_GET_TA_CONFIG_SIZE	0x238

/*
 * The name the stock HAL copies to +0x1ec and sends at 2100 +0x70. Stage 3k took it from the 408-byte uff_spi
 * reply; stage 3n sends no uff_spi packet, so it holds the value that reply produced (F0721) and 2100's field
 * stays byte-identical to stage 3k's.
 */
static char fp_sensor_name[32] = "G_OPTICAL_JV0307";

/*
 * Stage 3g: the stock HAL's 62 GET_TA_CONFIG requests in capture order, each with its own expected value size
 * (module 2, cmd 0x835, length 0x240; key at +0x30, size at +0x238). HAL 0x4b1c8-0x4d344 for the first 57,
 * 0x4ab24-0x4ad78 for 0x3f9/0x64/0x65, 0x4d3d8-0x4d4a8 for the last two; the Ace 5 capture's 62 sends match
 * this order exactly. Evidence: results/fingerprint/2026-12-11-stage3g/01-stock-sequence.txt.
 */
struct fp_ta_config_key {
	u16 key;
	u16 size;
};

static const struct fp_ta_config_key fp_ta_config_keys[] = {
	{ 0x0031, 4 }, { 0x0010, 32 }, { 0x000a, 32 }, { 0x0012, 32 },
	{ 0x0013, 1 }, { 0x0014, 4 }, { 0x0066, 4 }, { 0x0015, 4 },
	{ 0x0016, 4 }, { 0x0017, 4 }, { 0x0018, 1 }, { 0x0019, 4 },
	{ 0x001a, 4 }, { 0x001e, 4 }, { 0x0041, 4 }, { 0x001c, 4 },
	{ 0x0032, 4 }, { 0x0034, 4 }, { 0x0056, 4 }, { 0x0040, 4 },
	{ 0x0021, 4 }, { 0x0078, 4 }, { 0x003d, 4 }, { 0x003e, 4 },
	{ 0x0050, 4 }, { 0x0043, 4 }, { 0x0044, 64 }, { 0x0051, 4 },
	{ 0x0052, 4 }, { 0x0053, 4 }, { 0x0054, 4 }, { 0x0042, 4 },
	{ 0x0045, 4 }, { 0x0055, 4 }, { 0x001f, 32 }, { 0x0030, 128 },
	{ 0x0020, 32 }, { 0x0011, 32 }, { 0x0067, 4 }, { 0x002d, 128 },
	{ 0x002e, 128 }, { 0x002f, 128 }, { 0x0048, 4 }, { 0x0003, 4 },
	{ 0x0004, 4 }, { 0x002c, 256 }, { 0x0028, 4 }, { 0x0029, 4 },
	{ 0x002a, 4 }, { 0x000a, 32 }, { 0x000b, 32 }, { 0x000c, 32 },
	{ 0x000d, 32 }, { 0x000e, 32 }, { 0x000f, 32 }, { 0x0010, 32 },
	{ 0x0011, 32 }, { 0x03f9, 32 }, { 0x0064, 4 }, { 0x0065, 4 },
	{ 0x0046, 4 }, { 0x0047, 4 },
};
static_assert(ARRAY_SIZE(fp_ta_config_keys) == 62);

/* Region exposed to loadFromRegion: 4 MiB alignment, the image rounded up to 4 MiB, below 4 GiB. */
#define FP_TZMEM_SIZE		SZ_16M
#define FP_REGION_ALIGN		SZ_4M

/*
 * Shipped node: ldo-config = <3008000 3008000 150000>, reset GPIO 55, delay-time 0. The timings are the stock
 * driver's: fp_power_on's msleep(30) after the rail (0x4284), fp_hw_reset's 5 ms low + 10 ms settle (0x4678,
 * 0x4694), and fp_power_reset's reset low, rail off 30+50 ms, rail on 30+10 ms, reset high, 3 ms
 * (results/fingerprint/2026-12-11-stage3i/01-power-sequence.txt).
 */
#define FP_L14B_UV		3008000
#define FP_RESET_LOW_US		5000
#define FP_RESET_SETTLE_US	10000
#define FP_RAIL_SETTLE_MS	30
#define FP_RAIL_OFF_MS		50
#define FP_POST_POWER_ON_MS	10
#define FP_RESET_RELEASE_MS	3

struct fp_sensor {
	struct regulator *vdd;
	struct gpio_desc *reset;
};

static struct fp_sensor fp_sensor;
static bool fp_sensor_driver_registered;

static struct dentry *fp_probe_dir;
static DEFINE_MUTEX(fp_probe_lock);
/* The boot's single load attempt and the controllers it returned. */
static bool fp_attempted;
static struct qcomtee_object *fp_jv_region;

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

/* Read a TA image and hash the bytes the loader will actually see. */
static int fp_read_ta(const char *path, size_t max_size, void **buf, size_t *len,
		      u8 sha[32])
{
	struct file *f;
	loff_t size, pos = 0;
	ssize_t n;
	int ret;

	f = filp_open(path, O_RDONLY, 0);
	if (IS_ERR(f)) {
		pr_err("fp-stage3g: open %s failed: %ld\n", path, PTR_ERR(f));
		return PTR_ERR(f);
	}

	size = i_size_read(file_inode(f));
	if (size <= 0 || size > max_size) {
		pr_err("fp-stage3g: %s is %lld B, outside 1..%zu\n", path, size,
		       max_size);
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
		pr_err("fp-stage3g: read %s: %zd of %lld B\n", path, n, size);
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

/* vreg_setup(..., 1) with the shipped ldo-config: set the voltage, then enable. */
static int fp_sensor_rail_on(void)
{
	int ret;

	ret = regulator_set_voltage(fp_sensor.vdd, FP_L14B_UV, FP_L14B_UV);
	if (ret) {
		pr_err("fp-stage3g: L14B %d uV refused: %d\n", FP_L14B_UV, ret);
		return ret;
	}

	ret = regulator_enable(fp_sensor.vdd);
	if (ret) {
		pr_err("fp-stage3g: L14B enable failed: %d\n", ret);
		return ret;
	}

	return 0;
}

/* FP_IOC_ENABLE_POWER (0x4f07) then FP_IOC_RESET (0x4f02), the stock HAL's startup order. */
static int fp_sensor_power_on(void)
{
	int ret;

	if (!fp_sensor.vdd || !fp_sensor.reset)
		return -ENODEV;

	ret = fp_sensor_rail_on();
	if (ret)
		return ret;
	msleep(FP_RAIL_SETTLE_MS);

	/* Active low: logical 1 is physical low, the line's shipped state. */
	gpiod_set_value_cansleep(fp_sensor.reset, 1);
	usleep_range(FP_RESET_LOW_US, FP_RESET_LOW_US + 100);
	gpiod_set_value_cansleep(fp_sensor.reset, 0);
	usleep_range(FP_RESET_SETTLE_US, FP_RESET_SETTLE_US + 1000);

	pr_info("fp-stage3g: sensor powered: L14B %d uV on %d ms, reset low %d ms, settle %d ms\n",
		FP_L14B_UV, FP_RAIL_SETTLE_MS, FP_RESET_LOW_US / 1000,
		FP_RESET_SETTLE_US / 1000);

	return 0;
}

/*
 * FP_IOC_POWER_RESET (0x4f11), which the stock HAL issues immediately before the 408-byte block send: assert
 * reset, rail off for fp_power_off's 30 ms + 50 ms, rail on + 30 ms, 10 ms, release reset, 3 ms.
 */
static int fp_sensor_power_reset(void)
{
	int ret;

	if (!fp_sensor.vdd || !fp_sensor.reset)
		return -ENODEV;

	gpiod_set_value_cansleep(fp_sensor.reset, 1);
	ret = regulator_disable(fp_sensor.vdd);
	if (ret) {
		pr_err("fp-stage3g: L14B disable failed: %d\n", ret);
		return ret;
	}
	msleep(FP_RAIL_SETTLE_MS);
	msleep(FP_RAIL_OFF_MS);

	ret = fp_sensor_rail_on();
	if (ret)
		return ret;
	msleep(FP_RAIL_SETTLE_MS);
	msleep(FP_POST_POWER_ON_MS);

	gpiod_set_value_cansleep(fp_sensor.reset, 0);
	msleep(FP_RESET_RELEASE_MS);

	pr_info("fp-stage3g: power reset: reset low, L14B off %d+%d ms, on %d+%d ms, reset high, %d ms\n",
		FP_RAIL_SETTLE_MS, FP_RAIL_OFF_MS, FP_RAIL_SETTLE_MS,
		FP_POST_POWER_ON_MS, FP_RESET_RELEASE_MS);

	return 0;
}

/* Open UID 122: root op 5 (client env), then client env op 0. */
static struct qcomtee_object *
fp_open_loader(struct qcomtee_object_invoke_ctx *oic)
{
	struct qcomtee_object *client_env, *loader;

	client_env = qcomtee_object_get_client_env(oic);
	if (client_env == NULL_QCOMTEE_OBJECT) {
		pr_err("fp-stage3g: no client env object\n");
		return NULL_QCOMTEE_OBJECT;
	}
	pr_info("fp-stage3g: client env object=%#lx\n", client_env->info.qtee_id);

	loader = qcomtee_object_get_service(oic, client_env, FP_LOADER_UID);
	if (loader == NULL_QCOMTEE_OBJECT)
		pr_err("fp-stage3g: open(%u) returned no object\n", FP_LOADER_UID);
	else
		pr_info("fp-stage3g: open(%u) object=%#lx\n", FP_LOADER_UID,
			loader->info.qtee_id);

	qcomtee_object_put(client_env);

	return loader;
}

/*
 * QSEECom_start_app's op 2 (libQSEEComAPI 0x8d00-0x8ed4): the vendor library opens UID 122, allocates its
 * 72-byte client (sb length at +8), and invokes op 2 with one input buffer (the app name, strlen bytes), one
 * 4-byte output buffer (app id: the library maps 1 or 2 to the send's is-64 flag) and one output object. The
 * returned object is the handle every later send and the shutdown use (client+0x18; send op 0 with
 * ObjectCounts_pack(4, 2, 4, 0) = 0x424, libQSEEComAPI 0xc118-0xc124; shutdown op 2, 0xbf74). A bare name the
 * loader does not know answers 23 (stage 3b) and a path answers 2 (stage 3c); the name is the key.
 */
static int fp_start_app(struct qcomtee *qc, const char *name,
			struct qcomtee_object **app)
{
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_object *loader;
	struct qcomtee_arg u[4] = { 0 };
	u32 app_id = 0;
	int ret, result = 0;

	*app = NULL_QCOMTEE_OBJECT;

	oic = qcomtee_object_invoke_ctx_alloc(qc->ctx);
	if (!oic)
		return -ENOMEM;

	loader = fp_open_loader(oic);
	if (loader == NULL_QCOMTEE_OBJECT) {
		kfree(oic);
		return -ENOENT;
	}

	u[0].b.addr = (void *)name;
	u[0].b.size = strlen(name);
	u[0].type = QCOMTEE_ARG_TYPE_IB;
	u[1].b.addr = &app_id;
	u[1].b.size = sizeof(app_id);
	u[1].type = QCOMTEE_ARG_TYPE_OB;
	u[2].type = QCOMTEE_ARG_TYPE_OO;

	ret = qcomtee_object_do_invoke(oic, loader, FP_START_OP, u, &result);
	pr_info("fp-stage3g: startApp \"%s\" sb=%#x ret=%d result=%d app_id=%u object=%#lx\n",
		name, FP_APP_SB_LEN, ret, result, app_id,
		u[2].o != NULL_QCOMTEE_OBJECT ? u[2].o->info.qtee_id : 0);

	if (!ret && !result && u[2].o != NULL_QCOMTEE_OBJECT) {
		*app = u[2].o;
	} else {
		if (u[2].o != NULL_QCOMTEE_OBJECT)
			qcomtee_object_put(u[2].o);
		if (!ret)
			ret = -EIO;
	}

	qcomtee_object_put(loader);
	kfree(oic);

	return ret;
}

/*
 * loadFromRegion: one 16 MiB qcom_tzmem area, physical base aligned up to 4 MiB, a 12 MiB region exposed to
 * QTEE. The memory object is the image; QTEE maps it through the pool area's existing SHM bridge.
 */
static int fp_load_region(struct qcomtee *qc, const char *path, const void *img,
			  size_t img_len, u8 sha[32],
			  struct qcomtee_object **region)
{
	struct qcom_tzmem_pool_config pool_config = {
		.policy = QCOM_TZMEM_POLICY_STATIC,
		.initial_size = FP_TZMEM_SIZE,
		.max_size = FP_TZMEM_SIZE,
	};
	struct qcom_tzmem_pool *pool;
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_object *loader, *mem = NULL_QCOMTEE_OBJECT;
	struct qcomtee_arg u[4] = { 0 };
	phys_addr_t paddr, region_paddr;
	size_t region_len, delta;
	void *base, *aligned;
	int ret, result = 0;

	region_len = ALIGN(img_len, FP_REGION_ALIGN);
	if (region_len > FP_TZMEM_SIZE) {
		pr_err("fp-stage3g: image %zu B needs a region above %d MiB\n",
		       img_len, FP_TZMEM_SIZE / SZ_1M);
		return -EFBIG;
	}

	pool = qcom_tzmem_pool_new(&pool_config);
	if (IS_ERR(pool)) {
		pr_err("fp-stage3g: qcom_tzmem_pool_new(%d MiB) failed: %ld; no TZ call\n",
		       FP_TZMEM_SIZE / SZ_1M, PTR_ERR(pool));
		return PTR_ERR(pool);
	}

	base = qcom_tzmem_alloc(pool, FP_TZMEM_SIZE, GFP_KERNEL);
	if (!base) {
		pr_err("fp-stage3g: qcom_tzmem_alloc(%d MiB) failed; no TZ call\n",
		       FP_TZMEM_SIZE / SZ_1M);
		qcom_tzmem_pool_free(pool);
		return -ENOMEM;
	}

	paddr = qcom_tzmem_to_phys(base);
	region_paddr = ALIGN(paddr, FP_REGION_ALIGN);
	delta = region_paddr - paddr;
	aligned = base + delta;

	pr_info("fp-stage3g: tzmem base=%px paddr=%#llx alloc=%d MiB delta=%zu region paddr=%#llx len=12 MiB image=%zu B\n",
		base, (u64)paddr, FP_TZMEM_SIZE / SZ_1M, delta,
		(u64)region_paddr, img_len);

	if (delta + region_len > FP_TZMEM_SIZE) {
		pr_err("fp-stage3g: aligned region does not fit the allocation (%zu + %zu > %d)\n",
		       delta, region_len, FP_TZMEM_SIZE);
		ret = -ERANGE;
		goto out_free;
	}
	if ((u64)region_paddr + region_len > (u64)SZ_4G) {
		pr_err("fp-stage3g: region %#llx+%zu is not below 4 GiB\n",
		       (u64)region_paddr, region_len);
		ret = -ERANGE;
		goto out_free;
	}
	pr_info("fp-stage3g: region %#llx..%#llx, image %zu B sha256=%32phN\n",
		(u64)region_paddr, (u64)(region_paddr + region_len - 1),
		img_len, sha);

	memcpy(aligned, img, img_len);

	ret = qcomtee_memobj_kernel_tzmem(&mem, pool, base, aligned, region_len);
	if (ret) {
		pr_err("fp-stage3g: memory object init failed: %d\n", ret);
		goto out_free;
	}

	oic = qcomtee_object_invoke_ctx_alloc(qc->ctx);
	if (!oic) {
		ret = -ENOMEM;
		goto out_put_mem;
	}

	loader = fp_open_loader(oic);
	if (loader == NULL_QCOMTEE_OBJECT) {
		kfree(oic);
		ret = -ENOENT;
		goto out_put_mem;
	}

	/*
	 * loadFromRegion: IB region path (the key the loader stores, shared with
	 * op 2), IO image memory object, OO region object. The Ace 5's order.
	 */
	u[0].b.addr = (void *)path;
	u[0].b.size = strlen(path);
	u[0].type = QCOMTEE_ARG_TYPE_IB;
	u[1].o = mem;
	u[1].type = QCOMTEE_ARG_TYPE_IO;
	u[2].type = QCOMTEE_ARG_TYPE_OO;

	ret = qcomtee_object_do_invoke(oic, loader, FP_LOAD_FROM_REGION_OP, u,
				       &result);
	/* The invoke takes ownership of the callback object either way. */
	mem = NULL_QCOMTEE_OBJECT;

	pr_info("fp-stage3g: loadFromRegion \"%s\" (%zu B) ret=%d result=%d\n",
		path, img_len, ret, result);

	if (!ret && !result && u[2].o != NULL_QCOMTEE_OBJECT) {
		*region = u[2].o;
		pr_info("fp-stage3g: region \"%s\" object=%#lx\n", path,
			(*region)->info.qtee_id);
	} else {
		if (u[2].o != NULL_QCOMTEE_OBJECT)
			qcomtee_object_put(u[2].o);
		if (!ret)
			ret = -EIO;
	}

	qcomtee_object_put(loader);
	kfree(oic);

	return ret;

out_put_mem:
	if (mem != NULL_QCOMTEE_OBJECT)
		qcomtee_object_put(mem);
out_free:
	qcom_tzmem_free(base);
	qcom_tzmem_pool_free(pool);

	return ret;
}

/* Command packets: header at +0x0 (module, cmd, CA time, length), payload at +0x20. */
static void fp_fill_ta_config(u8 *buf, u32 len, const void *arg)
{
	if (len < FP_CMD_INIT_TA_CONFIG_LEN)
		return;

	/*
	 * project 24211 (oplusboot.prjname), panel TIANMA (HAL algo 2151.10_TM), sensor name (the module-0
	 * query's reply, HAL 0x4953c-0x49558 -> +0x1ec -> +0x70), boot state (ro.boot.vbmeta.device_state).
	 */
	strscpy(buf + 0x30, "24211", 0x20);
	strscpy(buf + 0x50, "TM", 0x20);
	strscpy(buf + 0x70, fp_sensor_name, 0x20);
	strscpy(buf + 0x90, "NULL", 0x20);
}

/*
 * Stage 3g: one stock GET_TA_CONFIG request, key at +0x30 and expected value size at +0x238, nothing else
 * (HAL 0x4b1b4-0x4b1f4 and every later block through 0x4ad78).
 */
static void fp_fill_ta_config_key(u8 *buf, u32 len, const void *arg)
{
	const struct fp_ta_config_key *key = arg;

	if (len < FP_CMD_GET_TA_CONFIG_LEN)
		return;

	fp_wr32(buf + FP_CMD_GET_TA_CONFIG_KEY, key->key);
	fp_wr32(buf + FP_CMD_GET_TA_CONFIG_SIZE, key->size);
}

/*
 * One sendRequest: four IB (request/reply headers, offsets, is64), two OB (the same headers), four IO (one
 * 4 KiB SHM-bridged memory object carrying the packet and reply, three NULL). Every ret/result/status and the
 * reply are logged; @reply may copy out the payload.
 */
static int fp_request(struct qcomtee *qc, struct qcomtee_object *app,
		      const char *tag, u32 cmd, u32 len, bool dump,
		      void (*fill)(u8 *buf, u32 len, const void *arg),
		      const void *fill_arg, u8 *reply, u32 reply_len)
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
		pr_err("fp-stage3g: %s: tee_shm_alloc_kernel_buf: %ld\n", tag,
		       PTR_ERR(shm));
		return PTR_ERR(shm);
	}

	buf = tee_shm_get_va(shm, 0);
	if (IS_ERR(buf)) {
		tee_shm_free(shm);
		return PTR_ERR(buf);
	}
	memset(buf, 0, SZ_4K);
	fp_wr32(buf + 0x0, FP_MODULE_FPCORE);
	fp_wr32(buf + 0x4, cmd);
	ktime_get_real_ts64(&ts);
	put_unaligned(cpu_to_le64((u64)ts.tv_sec * 1000000 +
				  ts.tv_nsec / 1000),
		      (__le64 *)(buf + 0x10));
	fp_wr32(buf + 0x18, len);	/* command length */
	fp_wr32(buf + 0x1c, 0);		/* no extra TA log area */
	if (fill)
		fill(buf, len, fill_arg);
	fp_wr32(req, len);		/* request header: total */

	if (dump) {
		pr_info("fp-stage3g: %s request module=%u cmd=%d len=%#x\n", tag,
			FP_MODULE_FPCORE, (int)cmd, len);
		print_hex_dump(KERN_INFO, "fp-stage3g: request ", DUMP_PREFIX_OFFSET,
			       16, 1, buf, len, false);
	}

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
		pr_err("fp-stage3g: %s: the controller is not a QTEE object\n",
		       tag);
		qcomtee_object_put(mem);
		qcomtee_object_put(mem);
		kfree(oic);
		return -EINVAL;
	}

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
	pr_info("fp-stage3g: %s ret=%d result=%d status=%u payload_result=%d\n",
		tag, ret, result, fp_rd32(req_out + FP_QUERY_STATUS),
		(int)fp_rd32(buf + FP_QUERY_RESULT));
	pr_info("fp-stage3g: %s reply header %*phN\n", tag,
		(int)sizeof(rsp_out), rsp_out);

	if (!ret && !result) {
		if (dump)
			print_hex_dump(KERN_INFO, "fp-stage3g: reply ", DUMP_PREFIX_OFFSET,
				       16, 1, buf, len, false);
		if (reply && reply_len)
			memcpy(reply, buf, min_t(u32, reply_len, len));
	} else {
		pr_err("fp-stage3g: %s did not complete; reply not parsed\n", tag);
	}

	/* Drop our reference; the one handed to the invoke belongs to QTEE. */
	qcomtee_object_put(mem);
	kfree(oic);

	return ret ? ret : (result ? -EIO : 0);
}

/*
 * Every inbound request QTEE makes to an object the kernel does not host: log what it is, where it points,
 * and let core.c answer QCOMTEE_MSG_ERROR_UNAVAIL. No file is opened and no byte is read or written.
 */
void qcomtee_fp_listener_request(struct qcomtee_object_invoke_ctx *oic,
				 struct qcomtee_msg_callback *msg)
{
	unsigned int i, j;
	u32 off, size;
	const u8 *p;
	char s[129];

	pr_info("fp-stage3g: listener request cxt=%#x op=%u counts=%#x result=%d\n",
		msg->cxt, msg->op, msg->counts, msg->result);

	qcomtee_msg_for_each_input_buffer(i, msg) {
		off = msg->args[i].b.offset;
		size = msg->args[i].b.size;
		if (off >= oic->out_msg.size) {
			pr_info("fp-stage3g: listener ib[%u] off=%#x size=%u outside the message\n",
				i, off, size);
			continue;
		}
		p = qcomtee_msg_offset_to_ptr(msg, off);
		size = min_t(u32, size, oic->out_msg.size - off);
		for (j = 0; j + 1 < sizeof(s) && j < size && p[j]; j++)
			s[j] = isprint(p[j]) ? p[j] : '.';
		s[j] = '\0';
		pr_info("fp-stage3g: listener ib[%u] off=%#x size=%u str=\"%s\"\n",
			i, off, size, s);
		print_hex_dump(KERN_INFO, "fp-stage3g: listener ib ", DUMP_PREFIX_OFFSET,
			       16, 1, p, min_t(u32, size, 128), false);
	}

	pr_info("fp-stage3g: listener request refused: no service registered, nothing read or written\n");
}

static ssize_t fp_probe_write(struct file *file, const char __user *ubuf,
			      size_t count, loff_t *ppos)
{
	struct qcomtee *qc = file->private_data;
	void *img = NULL;
	size_t len = 0;
	struct qcomtee_object *jv_started = NULL_QCOMTEE_OBJECT;
	struct qcomtee_object *jv_app;
	u8 sha[32];
	int ret, i;

	if (!count)
		return -EINVAL;

	mutex_lock(&fp_probe_lock);

	if (fp_attempted) {
		pr_info("fp-stage3g: refused: the boot's one load was already attempted\n");
		mutex_unlock(&fp_probe_lock);
		return -EBUSY;
	}
	fp_attempted = true;

	ret = fp_sensor_power_on();
	if (ret) {
		pr_err("fp-stage3g: sensor not powered; no TZ call made\n");
		goto out;
	}

	/*
	 * Stage 3n: the uff_spi path is gone: no loadFromBuffer, no startApp, no 408-byte packet, no shutdown.
	 * The sensor power/reset call is stage 3k's and stays where stage 3k made it (F0723 section 4 check 2).
	 */
	if (fp_sensor_power_reset()) {
		pr_err("fp-stage3g: power reset did not complete; no uff_jv load made\n");
		goto out;
	}
	msleep(500);

	ret = fp_read_ta(FP_JV_PATH, FP_JV_MAX_SIZE, &img, &len, sha);
	if (ret) {
		pr_err("fp-stage3g: no uff_jv image; no uff_jv load attempted\n");
		goto out;
	}
	pr_info("fp-stage3g: image %s %zu B sha256=%*phN\n", FP_JV_PATH,
		len, (int)sizeof(sha), sha);

	/*
	 * Stage 3k: the load's input buffer is the app name, not a path. The vendor library's not-preloaded path
	 * (libQSEEComAPI 0x97d8, w3=0x1101: BI name, OI image object, OO) uses the name and takes the returned OO
	 * as the handle; stage 3j loaded the same image under the path and op 2 could not resolve it (23).
	 */
	ret = fp_load_region(qc, FP_JV_NAME, img, len, sha, &fp_jv_region);
	kvfree(img);
	img = NULL;
	if (ret || fp_jv_region == NULL_QCOMTEE_OBJECT) {
		pr_err("fp-stage3g: \"%s\" region not loaded (%d); the INIT commands are skipped\n",
		       FP_JV_NAME, ret);
		goto out;
	}

	/*
	 * Stage 3j: start it in the stock form, primary app-table name then the table's fallback name
	 * (libQSEEComAPI 0x8d00; HAL table 0xa4090 entry 2 {2, "uff_jv", "uff_jv0301"}). The started object takes
	 * the commands; the load object is the logged fallback so INIT still gets a measurement.
	 */
	ret = fp_start_app(qc, FP_JV_NAME, &jv_started);
	if (ret) {
		pr_err("fp-stage3g: \"%s\" start failed (%d); trying \"%s\"\n",
		       FP_JV_NAME, ret, FP_JV_FALLBACK_NAME);
		ret = fp_start_app(qc, FP_JV_FALLBACK_NAME, &jv_started);
		if (ret)
			pr_err("fp-stage3g: \"%s\" start failed (%d); using the op-0 object\n",
			       FP_JV_FALLBACK_NAME, ret);
	}
	jv_app = jv_started != NULL_QCOMTEE_OBJECT ? jv_started : fp_jv_region;
	pr_info("fp-stage3g: uff_jv command handle=%s object=%#lx\n",
		jv_started != NULL_QCOMTEE_OBJECT ? "start" : "load",
		jv_app->info.qtee_id);

	/*
	 * Stage 3d: send 2100 to the started object (or the logged fallback); only if it answers 0 do the
	 * 62-key replay and INIT follow.
	 */
	ret = fp_request(qc, jv_app, "INIT_TA_CONFIG(2100)",
			 FP_CMD_INIT_TA_CONFIG, FP_CMD_INIT_TA_CONFIG_LEN, true,
			 fp_fill_ta_config, NULL, NULL, 0);
	if (ret) {
		pr_err("fp-stage3g: the uff_jv handle refused 2100 (%d); the 62 keys and INIT are skipped\n",
		       ret);
		goto out;
	}

	/*
	 * Stage 3g: replay the stock HAL's 62 GET_TA_CONFIG requests in capture order, each with its own expected
	 * value size, then INIT once. The stock HAL continues after a failed key, so this does too; every
	 * ret/result/status is logged by fp_request().
	 */
	for (i = 0; i < ARRAY_SIZE(fp_ta_config_keys); i++) {
		const struct fp_ta_config_key *key = &fp_ta_config_keys[i];
		char tag[48];

		snprintf(tag, sizeof(tag), "GET_TA_CONFIG(2101) key %#x size %u",
			 key->key, key->size);
		if (fp_request(qc, jv_app, tag, FP_CMD_GET_TA_CONFIG,
			       FP_CMD_GET_TA_CONFIG_LEN, false,
			       fp_fill_ta_config_key, key, NULL, 0))
			pr_err("fp-stage3g: %s did not complete; continuing\n", tag);
	}

	{
		u8 reply[FP_CMD_INIT_LEN] = { 0 };

		ret = fp_request(qc, jv_app, "INIT(2000)", FP_CMD_INIT,
				 FP_CMD_INIT_LEN, true, NULL, NULL, reply,
				 sizeof(reply));
		if (!ret)
			pr_info("fp-stage3g: INIT(2000) cali_state=%u\n",
				fp_rd32(reply + FP_CMD_CALI_STATE));
	}

out:
	if (jv_started != NULL_QCOMTEE_OBJECT)
		qcomtee_object_put(jv_started);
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

	dev_info(dev, "stage-3 power/reset ready (L14B %d uV, reset gpio)\n",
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
			pr_err("fp-stage3g: sensor driver registration failed: %d\n",
			       ret);
		else
			fp_sensor_driver_registered = true;
	}

	fp_probe_dir = debugfs_create_dir("qcomtee", NULL);
	if (IS_ERR(fp_probe_dir)) {
		pr_err("fp-stage3g: debugfs dir create failed: %ld\n",
		       PTR_ERR(fp_probe_dir));
		fp_probe_dir = NULL;
		return;
	}
	if (!fp_probe_dir) {
		pr_err("fp-stage3g: debugfs is unavailable\n");
		return;
	}

	probe = debugfs_create_file("probe", 0200, fp_probe_dir, qc,
				    &fp_probe_fops);
	if (IS_ERR(probe)) {
		pr_err("fp-stage3g: debugfs file create failed: %ld\n",
		       PTR_ERR(probe));
		debugfs_remove_recursive(fp_probe_dir);
		fp_probe_dir = NULL;
	}
}

void qcomtee_fp_probe_exit(void)
{
	qcomtee_object_put(fp_jv_region);
	fp_jv_region = NULL_QCOMTEE_OBJECT;
	debugfs_remove_recursive(fp_probe_dir);
	fp_probe_dir = NULL;
	if (fp_sensor_driver_registered) {
		platform_driver_unregister(&fp_sensor_driver);
		fp_sensor_driver_registered = false;
	}
}
