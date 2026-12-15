// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fingerprint stage 3k loader for the OnePlus Nord 4 (docs/plans/fingerprint-stage3k.md).
 *
 * One write to debugfs "qcomtee/probe" performs the stock legacy QSEECom app open/start for uff_spi and uff_jv
 * through the same UID 122 object the load ops use, and sends every TA command to the object that open returns:
 *
 *   1. Power and reset the sensor as its shipped driver does: L14B 3.008 V on, 30 ms, reset low 5 ms, high, 10 ms
 *      (FP_IOC_ENABLE_POWER + FP_IOC_RESET), read uff_spi from /var/lib/fingerprint/images/, load it with
 *      loadFromBuffer (op 1), then start it with the vendor library's op 2 (see below).
 *   1b. FP_IOC_POWER_RESET (0x4f11) immediately before the send: reset low, L14B off 30+50 ms, on 30+10 ms, reset
 *      high, 3 ms; then send fp_spi_init.bin (408 B, /var/lib/fingerprint/ro/) to the started uff_spi app as the
 *      stock HAL does: op 0 sendRequest, request word 0 = 408, the packet as the IO memory object.
 *   2. Shut uff_spi down on the started app (op 2, what QSEECom_shutdown_app() does), which keeps the sensor
 *      runtime state in TZ; Object release would tear it down.
 *   3. Read the 8,749,144 B uff_jv image, copy it into a 16 MiB qcom_tzmem pool area, align the physical base
 *      up to 4 MiB, expose a 12 MiB region after checking it lies below 4 GiB, and load it with
 *      loadFromRegion (op 0) using the IB app name "uff_jv" as the loader key, the IO image and an OO region
 *      object (the vendor library's own not-preloaded form, libQSEEComAPI 0x97d8). Then start it with op 2
 *      ("uff_jv", then "uff_jv0301" if that fails), the vendor library's name form (0x8d00; decode in
 *      results/fingerprint/2026-12-11-stage3j/).
 *   4. Send INIT_TA_CONFIG (module 2, cmd 2100) to the started uff_jv app, then replay the stock HAL's 62
 *      GET_TA_CONFIG (2101) requests in capture order, each with its own expected value size, then INIT (2000)
 *      once. If no start succeeds, the load object is used (stage 3i's path) and the log says so. The 2100 sensor
 *      field carries the name the module-0 query returned, as the stock HAL does. Logging covers every request,
 *      ret, result, header status, INIT's cali_state at +0xdc and, in full, every listener request.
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
#include <linux/delay.h>
#include <linux/kobject.h>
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
/* loadFromBuffer/loadFromRegion on the app loader; sendRequest on the controller. */
#define FP_LOAD_FROM_REGION_OP	0
#define FP_LOAD_FROM_BUFFER_OP	1
#define FP_UNLOAD_OP		2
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

#define FP_SPI_NAME		"uff_spi"
#define FP_SPI_PATH		"/var/lib/fingerprint/images/uff_spi.img"
#define FP_SPI_INIT_PATH	"/var/lib/fingerprint/ro/fp_spi_init.bin"
#define FP_SPI_INIT_LEN		0x198	/* module 0, cmd -1, the stock HAL's 408-byte uff_spi packet */
/* H16: the same packet on the uff_jv handle sits behind a 40-byte request header, 0x28 + 0x198 = INIT's 0x1c0. */
#define FP_INIT_PKT_OFF		0x28
#define FP_JV_NAME		"uff_jv"
#define FP_JV_PATH		"/var/lib/fingerprint/images/uff_jv.img"
/* MAX_INBOUND_BUFFER_SIZE in shm.c: uff_spi rides an input buffer, uff_jv a region. */
#define FP_SPI_MAX_SIZE		SZ_4M
#define FP_JV_MAX_SIZE		SZ_16M

/*
 * Keymaster (F0781): the stock HAL starts app "keymaster64" with sb_size 4096, sends one 8-byte command
 * {0x205, 2} and reads a 256-byte response, then passes that response as-is to the fingerprint TA in 2020.
 * The TA image is the phone's own read-only `keymaster` firmware partition (A/B, loaded by XBL at boot); its
 * assembled ELF layout is staged as FP_KM_PATH and is never committed. Start by name first (a preloaded app
 * needs no image), then load the staged image through UID 122 and start it by name.
 */
#define FP_KM_NAME		"keymaster64"
#define FP_KM_ALT_NAME		"keymaster"
#define FP_KM_PATH		"/var/lib/fingerprint/images/keymaster64.img"
#define FP_KM_MAX_SIZE		SZ_4M
#define FP_KM_CMD		0x205
#define FP_KM_ARG		2
#define FP_KM_CMD_LEN		8
#define FP_KM_RSP_LEN		0x100
#define FP_KM_SB_LEN		SZ_4K

/* uff_spi query: module 0, cmd -1, 0x198 bytes, name at +0xd8, TA index at +0xc0. */
#define FP_QUERY_LEN		0x198
#define FP_QUERY_STATUS		0x10	/* reply header: status */
#define FP_QUERY_RESULT		0x08	/* payload: TA result */
#define FP_QUERY_SENSOR_FLAG	0xbc	/* payload: sensor-present count */
#define FP_QUERY_TA_INDEX	0xc0	/* payload: TA index */
#define FP_QUERY_NAME		0xd8	/* payload: sensor name, 32 bytes */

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
 * The stock HAL's session sends (F0777: 17-stock-sequence.txt). Every send after the first GET_TA_CONFIG carries
 * the HAL's 61,440-byte extra (0xf000, the string at HAL 0x71ac0); the command itself is 256 B set-active-group plus
 * the setup commands below, then the enrol loop, which this replay stops before.
 */
#define FP_EXTRA_LEN		61440
#define FP_CMD_SET_ACTIVE_GROUP		2002
#define FP_CMD_SET_ACTIVE_GROUP_LEN	0x100
#define FP_CMD_GET_DCSINFO		2022
#define FP_CMD_GET_DCSINFO_LEN		0x238
#define FP_CMD_GET_AUTH_ID		2011
#define FP_CMD_GET_AUTH_ID_LEN		0x80
#define FP_CMD_ENUMERATE		2018
#define FP_CMD_ENUMERATE_LEN		0x98
#define FP_CMD_PRE_ENROLL		2005
#define FP_CMD_PRE_ENROLL_LEN		0x80
#define FP_CMD_ENROLL			2006
#define FP_CMD_ENROLL_LEN		0xc8
/*
 * The token order the stock HAL runs for 2006 (TA decode, F0781): PRE_ENROLL 2005 returns a
 * challenge at reply+0x78 that the TA also stores in its context; Keymaster gives the HAL a
 * 256-byte HMAC key, which SET_HMACKEY 2020 carries at request+0x30 (0x130-byte send); ENROLL
 * 2006 carries a 69-byte packed hw_auth_token at request+0x35 whose HMAC-SHA256 covers the first
 * 37 bytes and is checked against that key. The enrol loop is the stock 2007/2004/2003/2008/
 * 2022/2102 per touch.
 */
#define FP_CMD_SET_HMACKEY		2020
#define FP_CMD_SET_HMACKEY_LEN		0x130
#define FP_CMD_ENROLL_DOWN		2007
#define FP_CMD_ENROLL_DOWN_LEN		0x90
#define FP_CMD_CAPTURE_IMG		2004
#define FP_CMD_CAPTURE_IMG_LEN		0xb8
#define FP_CMD_GET_FEATURE		2003
#define FP_CMD_GET_FEATURE_LEN		0xa0
#define FP_CMD_ENROLL_IMAGE		2008
#define FP_CMD_ENROLL_IMAGE_LEN		0xb0
/*
 * SAVE_ENROLL_TEMPLATE (2009, F0825): 128 B zero payload + the stock 61,440 B extra. TA 0xaf1c checks
 * len == 0x80 and saves the in-memory enrol template plus global_finger.db (which 2018 enumerates).
 */
#define FP_CMD_SAVE_ENROLL_TEMPLATE	2009
#define FP_CMD_SAVE_ENROLL_TEMPLATE_LEN	0x80
/* AUTHENTICATE (mode 10, F0827 §4): stock HAL wire lengths and fields. */
#define FP_CMD_AUTHENTICATE		2012
#define FP_CMD_AUTHENTICATE_LEN		0x88
#define FP_CMD_AUTHENTICATE_DOWN	2013
#define FP_CMD_AUTHENTICATE_DOWN_LEN	0xa0
#define FP_CMD_AUTHENTICATE_COMPARE	2014
#define FP_CMD_AUTHENTICATE_COMPARE_LEN	0xf0
#define FP_CMD_AUTHENTICATE_STUDY	2015
#define FP_CMD_AUTHENTICATE_STUDY_LEN	0x80
#define FP_CMD_AUTHENTICATE_FINISH	2016
#define FP_CMD_AUTHENTICATE_FINISH_LEN	0x78
#define FP_CMD_ENROLL_FINISH		2102
#define FP_CMD_ENROLL_FINISH_LEN	0x30
#define FP_HMACKEY_OFF			0x30
#define FP_HMACKEY_LEN			0x100
#define FP_TOKEN_OFF			0x35
#define FP_TOKEN_LEN			0x45
#define FP_TOKEN_HMAC_OFF		0x25
#define FP_PRE_ENROLL_CHALLENGE		0x78
#define FP_ENROL_TOUCH_X		0x32
#define FP_ENROL_TOUCH_Y		0x34
/* The stock capture's path; its user id 0 is the only group value the log names (the packet field is not dumped). */
#define FP_ACTIVE_GROUP_PATH		"/data/vendor_de/0/fpdata"

/* The module-0 query's name; the stock HAL copies it to +0x1ec and sends it at 2100 +0x70. */
static char fp_sensor_name[32] = "jiiov";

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

static struct kobject *fp_probe_kobj;
static struct qcomtee *fp_probe_qc;
static DEFINE_MUTEX(fp_probe_lock);
/* The boot's single load attempt and the controllers it returned. */
static bool fp_attempted;
/* Mode 9's last ENROLL_IMAGE(2008) answer reported a complete template. */
static bool fp_enrol_done;
static struct qcomtee_object *fp_spi_app;
static struct qcomtee_object *fp_jv_region;
/* The live uff_jv command object, kept so a following mode 10 reuses the same TA session. */
static struct qcomtee_object *fp_live_app;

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

/* FP_IOC_DISABLE_POWER (0x4f08): assert reset, disable L14B, 30 ms settle; used after mode 10 ends. */
static int fp_sensor_power_off(void)
{
	int ret;

	if (!fp_sensor.vdd || !fp_sensor.reset)
		return -ENODEV;

	gpiod_set_value_cansleep(fp_sensor.reset, 1);
	if (!regulator_is_enabled(fp_sensor.vdd))
		return 0;
	ret = regulator_disable(fp_sensor.vdd);
	if (ret) {
		pr_err("fp-stage3g: L14B disable failed: %d\n", ret);
		return ret;
	}
	msleep(FP_RAIL_SETTLE_MS);
	pr_info("fp-stage3g: sensor powered off: reset low, L14B disabled\n");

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

/* loadFromBuffer: IB image, IB name, OB dist name, OO controller. */
static int fp_load_buffer(struct qcomtee *qc, const char *name, const void *img,
			  size_t len, struct qcomtee_object **ctl)
{
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_object *loader;
	struct qcomtee_arg u[5] = { 0 };
	char dist[64] = { 0 };
	int ret, result = 0;

	oic = qcomtee_object_invoke_ctx_alloc(qc->ctx);
	if (!oic)
		return -ENOMEM;

	loader = fp_open_loader(oic);
	if (loader == NULL_QCOMTEE_OBJECT) {
		kfree(oic);
		return -ENOENT;
	}

	u[0].b.addr = (void *)img;
	u[0].b.size = len;
	u[0].type = QCOMTEE_ARG_TYPE_IB;
	u[1].b.addr = (void *)name;
	u[1].b.size = strlen(name);
	u[1].type = QCOMTEE_ARG_TYPE_IB;
	u[2].b.addr = dist;
	u[2].b.size = sizeof(dist);
	u[2].type = QCOMTEE_ARG_TYPE_OB;
	u[3].type = QCOMTEE_ARG_TYPE_OO;

	ret = qcomtee_object_do_invoke(oic, loader, FP_LOAD_FROM_BUFFER_OP, u,
				       &result);
	pr_info("fp-stage3g: loadFromBuffer \"%s\" (%zu B) ret=%d result=%d dist=\"%s\"\n",
		name, len, ret, result, dist);

	if (!ret && !result && u[3].o != NULL_QCOMTEE_OBJECT) {
		*ctl = u[3].o;
		pr_info("fp-stage3g: loaded \"%s\" controller=%#lx\n", name,
			(*ctl)->info.qtee_id);
	} else {
		if (u[3].o != NULL_QCOMTEE_OBJECT)
			qcomtee_object_put(u[3].o);
		if (!ret)
			ret = -EIO;
	}

	qcomtee_object_put(loader);
	kfree(oic);

	return ret;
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
 * Entry 48 (mode 9): the TA's 2008 ENROLL_IMAGE reply reports progress only in its TA log text
 * ("ta_do_fp_enroll_image]remain=0" and "enroll_add_feature ... percentage=100, progress = 20/20").
 * Scan the newline-separated text for either completion marker; the numeric check ignores a longer
 * number that merely starts with the same digits.
 */
static bool fp_ta_log_enrol_done(const u8 *p, u32 len)
{
	static const struct {
		const char *key;
		const char *val;
	} marks[] = {
		{ "remain=", "0" },
		{ "percentage=", "100" },
		{ "progress = ", "20/20" },
	};
	u32 i, k, kl, vl;

	for (i = 0; i < len && p[i]; i++) {
		for (k = 0; k < ARRAY_SIZE(marks); k++) {
			kl = strlen(marks[k].key);
			vl = strlen(marks[k].val);
			if (i + kl + vl > len)
				continue;
			if (i + kl + vl < len && p[i + kl + vl] >= '0' &&
			    p[i + kl + vl] <= '9')
				continue;
			if (memcmp(p + i, marks[k].key, kl) ||
			    memcmp(p + i + kl, marks[k].val, vl))
				continue;
			return true;
		}
	}
	return false;
}

/*
 * The TA's own log lines land in the request's extra region at level != 0 (uff_jv tee_log, 0x62a4: the sink at
 * 0x6398 writes vsnprintf output at buf[used_len], followed by '\n' and a NUL; the global level is 1 at
 * 0x2fc098, the other object at 0x2fc100 is 2). The region is newline-separated and NUL-terminated, and its
 * capacity is the request's extra length. Print those lines after the invoke so a reply the TA never wrote
 * still names the last function it entered.
 */
static void fp_dump_ta_log(const char *tag, const u8 *p, u32 len)
{
	u32 off = 0, lines = 0;
	bool text = false;

	while (off < len && p[off]) {
		u32 start = off, n, j, k;
		char line[256];

		while (off < len && p[off] != '\n' && p[off])
			off++;
		n = off - start;
		if (n) {
			k = min_t(u32, n, sizeof(line) - 1);
			for (j = 0; j < k; j++)
				line[j] = (p[start + j] >= 0x20 && p[start + j] < 0x7f) ?
					  p[start + j] : '.';
			line[k] = '\0';
			pr_info("fp-stage3g: %s ta-log[%u] %s\n", tag, lines, line);
			lines++;
			text = true;
		}
		if (off < len && p[off] == '\n')
			off++;
		if (lines >= 200)
			break;
	}
	if (!text)
		print_hex_dump(KERN_INFO, "fp-stage3g: ta-log raw ", DUMP_PREFIX_OFFSET,
			       16, 1, p, min_t(u32, len, 256), false);
	else
		pr_info("fp-stage3g: %s ta-log end: %u lines, %u bytes\n", tag,
			lines, off);
}

/*
 * One sendRequest: four IB (request/reply headers, offsets, is64), two OB (the same headers), four IO (one
 * 4 KiB SHM-bridged memory object carrying the packet and reply, three NULL). Every ret/result/status and the
 * reply are logged; @reply may copy out the payload.
 */
static int fp_request(struct qcomtee *qc, struct qcomtee_object *app,
		      const char *tag, u32 cmd, u32 len, u32 extra, bool dump,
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
	u32 total = len + extra;
	size_t buf_len = max_t(u32, ALIGN(total, SZ_4K), SZ_4K);
	u8 *buf;
	int ret, result = 0, i;

	if (extra && extra != FP_EXTRA_LEN) {
		pr_err("fp-stage3g: %s: extra %u is not the stock 61,440\n", tag,
		       extra);
		return -EINVAL;
	}

	shm = tee_shm_alloc_kernel_buf(qc->ctx, buf_len);
	if (IS_ERR(shm)) {
		pr_err("fp-stage3g: %s: tee_shm_alloc_kernel_buf(%zu): %ld\n", tag,
		       buf_len, PTR_ERR(shm));
		return PTR_ERR(shm);
	}

	buf = tee_shm_get_va(shm, 0);
	if (IS_ERR(buf)) {
		tee_shm_free(shm);
		return PTR_ERR(buf);
	}
	memset(buf, 0, buf_len);
	fp_wr32(buf + 0x0, FP_MODULE_FPCORE);
	fp_wr32(buf + 0x4, cmd);
	ktime_get_real_ts64(&ts);
	put_unaligned(cpu_to_le64((u64)ts.tv_sec * 1000000 +
				  ts.tv_nsec / 1000),
		      (__le64 *)(buf + 0x10));
	fp_wr32(buf + 0x18, len);	/* command length */
	fp_wr32(buf + 0x1c, extra);	/* stock HAL: 61,440 for every session send */
	if (fill)
		fill(buf, len, fill_arg);
	fp_wr32(req, total);		/* request header: buffer_len */

	if (dump) {
		pr_info("fp-stage3g: %s request module=%u cmd=%d len=%#x extra=%#x\n",
			tag, FP_MODULE_FPCORE, (int)cmd, len, extra);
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

	if (cmd == FP_CMD_ENROLL_IMAGE)
		fp_enrol_done = false;
	ret = qcomtee_object_do_invoke(oic, app, FP_SEND_REQUEST_OP, u,
				       &result);
	pr_info("fp-stage3g: %s ret=%d result=%d status=%u payload_result=%d\n",
		tag, ret, result, fp_rd32(req_out + FP_QUERY_STATUS),
		(int)fp_rd32(buf + FP_QUERY_RESULT));
	pr_info("fp-stage3g: %s reply header %*phN\n", tag,
		(int)sizeof(rsp_out), rsp_out);
	if (cmd == FP_CMD_ENROLL_IMAGE && dump && extra)
		fp_enrol_done = fp_ta_log_enrol_done(buf + len, extra);
	if (dump && extra)
		fp_dump_ta_log(tag, buf + len, extra);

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
 * Stage 3h: the stock flow's single module-0 408-byte packet's reply is what its HAL parses for the sensor
 * name (HAL 0x4953c-0x49558 -> +0x1ec -> +0x70). Parse the fields the stage-2 query used to fill; keep the
 * stage-2 name when this reply carries none, so the removed extra call is the boot's only variable.
 */
/*
 * M2's set-active-group: group at +0x30 (unlogged in the capture, so 0, the user id in the stock path) and the
 * path at +0x34 (the capture's /data/vendor_de/0/fpdata). The TA reads/writes global_finger.db through the file
 * service; whether it is served is this boot's M2 answer.
 */
static void fp_fill_active_group(u8 *buf, u32 len, const void *arg)
{
	if (len <= 0x34)
		return;

	fp_wr32(buf + 0x30, 0);
	strscpy(buf + 0x34, FP_ACTIVE_GROUP_PATH, min_t(u32, len - 0x34, 127));
}

/*
 * M2/M3: the stock session after the 62 GET_TA_CONFIG sends, in capture order, each with the 61,440-byte extra.
 * The TA runs its own INIT inside 2002/2022; the HAL never sends 2000 (F0777), so neither does this. Payloads the
 * capture does not hold are zero and logged as such; the answer, not a guessed field, is the result. Stops before
 * 2007 (enrol-down), which needs a finger on the sensor (M4).
 */
static int fp_replay_session(struct qcomtee *qc, struct qcomtee_object *app)
{
	static const struct {
		u32 cmd, len;
		bool dump;
		const char *tag;
	} seq[] = {
		{ FP_CMD_SET_ACTIVE_GROUP, FP_CMD_SET_ACTIVE_GROUP_LEN, true,
		  "SET_ACTIVE_GROUP(2002) path " FP_ACTIVE_GROUP_PATH },
		{ FP_CMD_GET_DCSINFO, FP_CMD_GET_DCSINFO_LEN, false,
		  "GET_DCSINFO(2022) zero payload" },
		{ FP_CMD_GET_AUTH_ID, FP_CMD_GET_AUTH_ID_LEN, false,
		  "GET_AUTH_ID(2011) zero payload" },
		{ FP_CMD_ENUMERATE, FP_CMD_ENUMERATE_LEN, true,
		  "ENUMERATE(2018) zero payload" },
		{ FP_CMD_PRE_ENROLL, FP_CMD_PRE_ENROLL_LEN, false,
		  "PRE_ENROLL(2005) zero challenge" },
		{ FP_CMD_ENROLL, FP_CMD_ENROLL_LEN, true,
		  "ENROLL(2006) zero token" },
	};
	u8 reply[FP_CMD_GET_DCSINFO_LEN] = { 0 };
	int i, ret, status;
	u32 nonzero = 0;

	pr_info("fp-stage3g: replaying the stock session after the 62 config sends (extra %u)\n",
		FP_EXTRA_LEN);

	for (i = 0; i < ARRAY_SIZE(seq); i++) {
		memset(reply, 0, sizeof(reply));
		ret = fp_request(qc, app, seq[i].tag, seq[i].cmd, seq[i].len,
				 FP_EXTRA_LEN, seq[i].dump,
				 seq[i].cmd == FP_CMD_SET_ACTIVE_GROUP ?
					 fp_fill_active_group : NULL,
				 NULL, reply, sizeof(reply));
		status = ret ? -1 : (int)fp_rd32(reply + FP_QUERY_RESULT);
		if (ret || status)
			nonzero++;
		pr_info("fp-stage3g: session %s -> %s\n", seq[i].tag,
			ret ? "not completed" : (status ? "non-zero" : "zero"));
	}
	pr_info("fp-stage3g: session summary: %u of %zu sends non-zero\n", nonzero,
		ARRAY_SIZE(seq));
	if (seq[3].cmd == FP_CMD_ENUMERATE)
		pr_info("fp-stage3g: ENUMERATE reply count=%u id0=%u\n",
			fp_rd32(reply + 0x80), fp_rd32(reply + 0x84));

	return nonzero ? -EIO : 0;
}

/* HMAC-SHA256 over the token's 37-byte prefix with the 2020 key (the TA's fp_generate_hmac). */
static int fp_hmac_sha256(const u8 *key, size_t keylen, const u8 *data,
			  size_t len, u8 out[32])
{
	struct crypto_shash *tfm;
	struct shash_desc *desc;
	size_t size;
	int ret;

	tfm = crypto_alloc_shash("hmac(sha256)", 0, 0);
	if (IS_ERR(tfm)) {
		pr_err("fp-stage3g: hmac(sha256) unavailable: %ld\n", PTR_ERR(tfm));
		return PTR_ERR(tfm);
	}
	size = sizeof(*desc) + crypto_shash_descsize(tfm);
	desc = kzalloc(size, GFP_KERNEL);
	if (!desc) {
		crypto_free_shash(tfm);
		return -ENOMEM;
	}
	desc->tfm = tfm;
	ret = crypto_shash_setkey(tfm, key, keylen);
	if (!ret)
		ret = crypto_shash_digest(desc, data, len, out);
	kfree(desc);
	crypto_free_shash(tfm);
	return ret;
}

/*
 * One legacy send_cmd to the started keymaster app: the 8-byte command at buffer+0, the command length in the
 * 64-byte request header, and the response read back from the same memory object (the argument shape the fp
 * sends already use). The caller supplies @buffer_len because the stock HAL starts this app with sb_size 4096
 * while the command itself is 8 bytes; both shapes are legitimate and the boot tries them in that order.
 */
static int fp_km_send(struct qcomtee *qc, struct qcomtee_object *app,
		      u32 buffer_len, u8 rsp[FP_KM_RSP_LEN])
{
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_object *mem;
	struct tee_shm *shm;
	u8 req[64] = { 0 }, rsp_hdr[64] = { 0 };
	u8 req_out[64] = { 0 }, rsp_out[64] = { 0 };
	u8 sha[32];
	u32 offsets[4] = { 4, 0, 0, 0 };
	struct qcomtee_arg u[11] = { 0 };
	u32 is64 = 1;
	u8 *buf;
	int ret, result = 0, i;

	shm = tee_shm_alloc_kernel_buf(qc->ctx, FP_KM_SB_LEN);
	if (IS_ERR(shm)) {
		pr_err("fp-stage3g: keymaster shm alloc: %ld\n", PTR_ERR(shm));
		return PTR_ERR(shm);
	}
	buf = tee_shm_get_va(shm, 0);
	if (IS_ERR(buf)) {
		ret = PTR_ERR(buf);
		tee_shm_free(shm);
		return ret;
	}
	memset(buf, 0, FP_KM_SB_LEN);
	fp_wr32(buf + 0x0, FP_KM_CMD);
	fp_wr32(buf + 0x4, FP_KM_ARG);
	fp_wr32(req, buffer_len);

	ret = qcomtee_memobj_kernel_buf(&mem, shm);
	if (ret) {
		tee_shm_free(shm);
		return ret;
	}
	qcomtee_object_get(mem);

	oic = qcomtee_object_invoke_ctx_alloc(qc->ctx);
	if (!oic) {
		qcomtee_object_put(mem);
		qcomtee_object_put(mem);
		return -ENOMEM;
	}

	u[0].type = QCOMTEE_ARG_TYPE_IB;
	u[0].b.addr = req;
	u[0].b.size = sizeof(req);
	u[1].type = QCOMTEE_ARG_TYPE_IB;
	u[1].b.addr = rsp_hdr;
	u[1].b.size = sizeof(rsp_hdr);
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

	ret = qcomtee_object_do_invoke(oic, app, FP_SEND_REQUEST_OP, u, &result);
	pr_info("fp-stage3g: keymaster cmd %#x arg %u buffer_len %u ret=%d result=%d rsp_hdr %*phN\n",
		FP_KM_CMD, FP_KM_ARG, buffer_len, ret, result,
		(int)sizeof(rsp_out), rsp_out);

	/* The response is the 2020 key field; only its length, ends and hash reach a log (never the key).
	 * A zero first word in the 64-byte response header is the wrapper's success; -40 was the TA's answer
	 * when the command length was wrong, and the shared buffer still held our command in that case. */
	if (!ret && !result && !fp_rd32(rsp_out)) {
		memcpy(rsp, buf, FP_KM_RSP_LEN);
		ret = fp_sha256(rsp, FP_KM_RSP_LEN, sha);
		pr_info("fp-stage3g: keymaster response %d B first4 %*phN last4 %*phN sha256=%*phN\n",
			FP_KM_RSP_LEN, 4, rsp, 4, rsp + FP_KM_RSP_LEN - 4,
			(int)sizeof(sha), sha);
	} else {
		pr_err("fp-stage3g: keymaster cmd did not complete (rsp word %d); no response\n",
		       (int)fp_rd32(rsp_out));
	}

	qcomtee_object_put(mem);
	kfree(oic);

	return ret ? ret : ((result || fp_rd32(rsp_out)) ? -EIO : 0);
}

/*
 * H1: get the 256-byte Keymaster HMAC key. The TA is preloaded by XBL from the read-only keymaster partition on
 * this phone, so the stock HAL's own start by name is the first attempt; if the loader does not know the name,
 * the partition's assembled image (staged by the step, not committed) is loaded through UID 122 and started.
 */
static int fp_keymaster_key(struct qcomtee *qc, u8 key[FP_HMACKEY_LEN])
{
	struct qcomtee_object *app = NULL_QCOMTEE_OBJECT;
	struct qcomtee_object *ctl = NULL_QCOMTEE_OBJECT;
	void *img = NULL;
	size_t len = 0;
	u8 sha[32];
	bool zero = true;
	int ret, i;

	ret = fp_start_app(qc, FP_KM_NAME, &app);
	if (ret) {
		pr_info("fp-stage3g: keymaster start \"%s\" failed (%d); trying \"%s\"\n",
			FP_KM_NAME, ret, FP_KM_ALT_NAME);
		ret = fp_start_app(qc, FP_KM_ALT_NAME, &app);
	}
	if (ret) {
		ret = fp_read_ta(FP_KM_PATH, FP_KM_MAX_SIZE, &img, &len, sha);
		if (ret) {
			pr_err("fp-stage3g: no keymaster image at %s; H1 has no app\n",
			       FP_KM_PATH);
			return ret;
		}
		pr_info("fp-stage3g: keymaster image %s %zu B sha256=%*phN\n",
			FP_KM_PATH, len, (int)sizeof(sha), sha);
		ret = fp_load_buffer(qc, FP_KM_NAME, img, len, &ctl);
		kvfree(img);
		if (ret) {
			pr_err("fp-stage3g: keymaster load failed (%d)\n", ret);
			return ret;
		}
		ret = fp_start_app(qc, FP_KM_NAME, &app);
		if (ret) {
			pr_err("fp-stage3g: keymaster start after load failed (%d)\n",
			       ret);
			qcomtee_object_put(ctl);
			return ret;
		}
		qcomtee_object_put(ctl);
	}

	memset(key, 0, FP_HMACKEY_LEN);
	/* The stock HAL starts this app with sb_size 4096; the command itself is 8 bytes. Try the shared
	 * buffer length first, then the bare command length, and keep the first response the TA wrote. */
	ret = fp_km_send(qc, app, FP_KM_SB_LEN, key);
	if (ret) {
		pr_info("fp-stage3g: keymaster buffer_len %d failed (%d); retrying with %d\n",
			FP_KM_SB_LEN, ret, FP_KM_CMD_LEN);
		ret = fp_km_send(qc, app, FP_KM_CMD_LEN, key);
	}
	for (i = 0; !ret && i < FP_HMACKEY_LEN; i++) {
		if (key[i]) {
			zero = false;
			break;
		}
	}
	if (!ret && zero) {
		pr_info("fp-stage3g: keymaster response is empty\n");
		ret = -EIO;
	}

	qcomtee_object_put(app);

	if (ret)
		pr_err("fp-stage3g: keymaster key unavailable (%d); H2 falls back to the invented key\n",
		       ret);
	return ret;
}

/*
 * Keymaster session ABI (mode 5, F0785). The stock KeyMint client does not use the legacy QSEECom loader: the
 * KeymasterUtils constructor in libkeymasterdeviceutils opens the QTEE IAppClient service, asks that service
 * for the app object by name, and sends every command to the returned app object. The app object is the
 * session; no 0xfffe/0xffff is ever sent from userspace.
 *
 *   KeymasterUtils::KeymasterUtils 0x7154 (lib64/libkeymasterdeviceutils.so):
 *     0x7274  TZCom_getClientEnvObject(&env)
 *     0x72ac  TimedRetryForwarder_new(5000, 30, env, &fwd)
 *     0x7304  invoke(fwd, op 0, IB {u32 0x97}, OO)               "IClientEnv_open failed with err: %d"
 *     0x747c  invoke(client, op 0, IB {"keymaster64", 11}, OO)   "IAppClient_getAppObject failed"
 *     0x74f0  invoke(name_obj, op 0, IB {u32 0x96}, OO)          "IOpener_open failed with error %d"
 *     0x7508  the {fn, ctx} from IOpener_open becomes KeymasterUtils+0x20, every send's object
 *     0x75a0  invoke(app, op 0, IB {buf, 4} = {0x200}, OB {buf+4, 0x9ffc})                    GET_VERSION
 *   sendCmd 0x7a28 / send_cmd 0x7b6c:
 *     IB {buf, len}, OB {buf + ALIGN(len, 4), 0xa000 - ALIGN(len, 4)}, where buf[0] is the command word;
 *     the reply at the OB start is {status u32, length u32} and then the data (0x7af8-0x7b2c).
 *
 * The invoke counts are QTEE's four 4-bit fields {IB, OB, IO, OO} (qcomtee_msg.h): 0x1001 for an open
 * (1 IB + 1 OO) and 0x11 for a command (1 IB + 1 OB). The legacy UID-122 start_app object is a different
 * service and answered -40 to all five shapes in F0784; this mode reproduces the stock client instead.
 */
#define FP_IAPPCLIENT_UID	0x97
#define FP_KM5_OPENER_UID	0x96
#define FP_KM5_MAX_KEYS		3
#define FP_KM5_BUF_LEN		0xa000
#define FP_KM5_GET_VERSION	0x200
#define FP_KM5_SET_VERSION	0x3121
#define FP_KM5_CONFIGURE	0x2116
#define FP_KM5_HMAC_PARAMS	0x220e	/* GET_HMAC_SHARING_PARAMS: the 4-byte command only */
#define FP_KM5_HMAC_COMPUTE	0x220f	/* COMPUTE_SHARED_HMAC: map {43: bstr(seed||nonce)} */
/* The HMAC-sharing map keys (F0786): 41 seed, 42 nonce, 43 params vector, 44 shared HMAC. */
#define FP_KM5_CBOR_SEED	41
#define FP_KM5_CBOR_NONCE	42
#define FP_KM5_CBOR_PARAMS	43
#define FP_KM5_CBOR_SHARED	44

/* CBOR the stock HAL sends: SET_VERSION {11: 300}. */
static const u8 fp_km_cbor_set_version[] = { 0xa1, 0x0b, 0x19, 0x01, 0x2c };

/*
 * CONFIGURE map the stock service builds from ro.build.version.release (14 -> 140000),
 * ro.build.version.security_patch (202406) and the boot patch level (3): {22: 4, 0x300002c1: os_version,
 * 0x300002c2: os_patchlevel, 0x300002cd: vendor_patchlevel, 0x30003a99: boot_patchlevel}.
 */
static const u8 fp_km_cbor_configure[] = {
	0xa5, 0x16, 0x04,
	0x1a, 0x30, 0x00, 0x02, 0xc1, 0x1a, 0x00, 0x02, 0x22, 0xe0,
	0x1a, 0x30, 0x00, 0x02, 0xc2, 0x1a, 0x00, 0x03, 0x16, 0xa6,
	0x1a, 0x30, 0x00, 0x02, 0xcd, 0x1a, 0x00, 0x03, 0x16, 0xa6,
	0x1a, 0x30, 0x00, 0x3a, 0x99, 0x03,
};

/*
 * One IClientEnv_open-form call: op 0, one input buffer, one output object, counts 0x1001. Logs the
 * invoke's ret/result and the returned object; returns it or NULL_QCOMTEE_OBJECT.
 */
static struct qcomtee_object *fp_km5_open(struct qcomtee_object_invoke_ctx *oic,
					  struct qcomtee_object *obj,
					  const char *tag, const void *ib,
					  size_t ib_len, int *err)
{
	struct qcomtee_arg u[3] = { 0 };
	int ret, result = 0;

	u[0].type = QCOMTEE_ARG_TYPE_IB;
	u[0].b.addr = (void *)ib;
	u[0].b.size = ib_len;
	u[1].type = QCOMTEE_ARG_TYPE_OO;

	ret = qcomtee_object_do_invoke(oic, obj, QCOMTEE_CLIENT_ENV_OPEN, u,
				       &result);
	pr_info("fp-stage3g: km5 %s ret=%d result=%d object=%#lx\n", tag, ret,
		result, u[1].o != NULL_QCOMTEE_OBJECT ? u[1].o->info.qtee_id : 0);

	if (ret || result || u[1].o == NULL_QCOMTEE_OBJECT) {
		*err = ret ? ret : -EIO;
		if (u[1].o != NULL_QCOMTEE_OBJECT)
			qcomtee_object_put(u[1].o);
		return NULL_QCOMTEE_OBJECT;
	}
	*err = 0;
	return u[1].o;
}

/*
 * One command on the app object, in the stock sendCmd layout: @payload starts with the command word and is
 * @len bytes; the reply area starts at ALIGN(len, 4) and the app container writes {status u32, length u32}
 * then the data there. A non-zero status is the TA's answer. Only a reply's length, first/last 4 bytes and
 * sha256 are logged; @out takes at most @out_len of the data.
 */
static int fp_km5_send(struct qcomtee_object_invoke_ctx *oic,
		       struct qcomtee_object *app, const char *tag,
		       const u8 *payload, u32 len, u8 *out, u32 out_len,
		       u8 *raw, u32 raw_len, u32 *rsp_len)
{
	struct qcomtee_arg u[3] = { 0 };
	u32 rsp_off = ALIGN(len, 4), status, rlen, data_len, cmd;
	u8 sha[32] = { 0 };
	u8 *buf;
	int ret, result = 0;

	buf = kzalloc(FP_KM5_BUF_LEN, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	memcpy(buf, payload, len);
	cmd = fp_rd32(payload);

	u[0].type = QCOMTEE_ARG_TYPE_IB;
	u[0].b.addr = buf;
	u[0].b.size = len;
	u[1].type = QCOMTEE_ARG_TYPE_OB;
	u[1].b.addr = buf + rsp_off;
	u[1].b.size = FP_KM5_BUF_LEN - rsp_off;

	ret = qcomtee_object_do_invoke(oic, app, 0, u, &result);
	status = fp_rd32(buf + rsp_off);
	rlen = fp_rd32(buf + rsp_off + 4);
	data_len = min(rlen, FP_KM5_BUF_LEN - rsp_off - 8);

	if (!ret && !result && !status) {
		u8 *data = buf + rsp_off + 8;

		if (rsp_len)
			*rsp_len = data_len;
		if (out && out_len)
			memcpy(out, data, min(out_len, data_len));
		if (raw && raw_len)
			memcpy(raw, buf + rsp_off,
			       min(raw_len, FP_KM5_BUF_LEN - rsp_off));
		if (data_len)
			fp_sha256(data, data_len, sha);
		pr_info("fp-stage3g: km5 %s cmd %#x len %u ret=0 result=0 status=0 data %u B first4 %*phN last4 %*phN sha256=%*phN\n",
			tag, cmd, len, data_len, 4, data,
			4, data + (data_len >= 4 ? data_len - 4 : 0),
			(int)sizeof(sha), sha);
		pr_info("fp-stage3g: km5 %s ob %*phN\n", tag, 24,
			buf + rsp_off);
	} else {
		pr_info("fp-stage3g: km5 %s cmd %#x len %u ret=%d result=%d status=%d data %u B ob %*phN\n",
			tag, cmd, len, ret, result, (int)status, data_len,
			24, buf + rsp_off);
	}

	kfree(buf);
	return ret ? ret : (result ? -EIO : (status ? -EIO : 0));
}

/*
 * The KeyMint HMAC-sharing exchange (F0785's open item, decoded from the phone's own libraries). The stock
 * HAL's KeymasterHalDevice::get_hmac_sharing_parameters 0x35cd8 sends 0x220e with no payload and
 * deserializeClientGetHmacParams 0x3d270 parses a CBOR map whose integer keys 0x29/0x2a hold the 32-byte
 * seed and nonce (it copies them into params[0..32) and params[32..64)); compute_shared_hmac 0x35eb0 sends
 * 0x220f built by serializeClientComputeHmacParams 0x3d598 as a map {43: bstr} of 64-byte seed||nonce
 * records, and parses a map {44: bstr(32)}. The TA's own handlers agree: keymaster64.img's op table maps
 * 0x220e -> 0x70f4 and 0x220f -> 0x7268; the compute handler at 0x7300 requires the byte string to be a
 * multiple of 64 bytes with seed at +0 and nonce at +0x20, and its success path (0x38f4c) writes label 0x2c.
 * Only lengths and hashes of replies are logged; the seed, the nonce and the shared HMAC are never printed.
 */
struct fp_km5_cbor {
	const u8 *p;
	const u8 *end;
};

/* One definite-length CBOR head: @major is the major type, @val the argument (count, length or integer). */
static int fp_km5_cbor_head(struct fp_km5_cbor *c, u8 *major, u64 *val)
{
	u8 b, ai;
	u64 v = 0;
	int i, n;

	if (c->p >= c->end)
		return -EINVAL;
	b = *c->p++;
	*major = b >> 5;
	ai = b & 0x1f;
	if (ai < 24) {
		*val = ai;
		return 0;
	}
	n = ai == 24 ? 1 : ai == 25 ? 2 : ai == 26 ? 4 : ai == 27 ? 8 : 0;
	if (!n || (size_t)(c->end - c->p) < n)
		return -EINVAL;
	for (i = 0; i < n; i++)
		v = (v << 8) | *c->p++;
	*val = v;
	return 0;
}

/* Parse the 0x220e reply map {41: bstr(seed 32), 42: bstr(nonce 32)} into a 64-byte seed||nonce record. */
static int fp_km5_hmac_params(const u8 *data, u32 len, u8 params[64])
{
	struct fp_km5_cbor c = { .p = data, .end = data + len };
	const u8 *p;
	u64 n, i, key, blen;
	u8 major;
	bool seed = false, nonce = false;

	if (fp_km5_cbor_head(&c, &major, &n) || major != 5)
		return -EINVAL;
	for (i = 0; i < n; i++) {
		if (fp_km5_cbor_head(&c, &major, &key) || major != 0)
			return -EINVAL;
		if (fp_km5_cbor_head(&c, &major, &blen) || major != 2)
			return -EINVAL;
		if (blen > (u64)(c.end - c.p))
			return -EINVAL;
		p = c.p;
		c.p += blen;
		pr_info("fp-stage3g: km5 0x220e reply entry key %llu, byte string %llu B\n",
			key, blen);
		if (key == FP_KM5_CBOR_SEED) {
			memcpy(params, p, blen < 32 ? (size_t)blen : 32);
			seed = blen >= 32;
		} else if (key == FP_KM5_CBOR_NONCE) {
			memcpy(params + 32, p, blen < 32 ? (size_t)blen : 32);
			nonce = blen >= 32;
		}
	}
	return seed && nonce ? 0 : -EINVAL;
}

/* 0x220e -> 0x220f. A non-zero return means the TA still considers negotiation unfinished. */
/* One 0x220f: the command word followed by the map {43: bstr(@rec_len)}. */
static int fp_km5_hmac_compute(struct qcomtee_object_invoke_ctx *oic,
			       struct qcomtee_object *app, const char *tag,
			       const u8 *rec, u32 rec_len, u8 shared[32])
{
	u8 req[4 + 5 + 128] = { 0 };
	u8 rsp[160];
	struct fp_km5_cbor c;
	u64 n, key, blen;
	u32 rlen = 0;
	u8 major;
	int ret;

	fp_wr32(req, FP_KM5_HMAC_COMPUTE);
	req[4] = 0xa1;			/* map of one pair */
	req[5] = 0x18;			/* uint with a one-byte argument follows */
	req[6] = FP_KM5_CBOR_PARAMS;	/* 43 */
	req[7] = 0x58;			/* byte string with a one-byte length */
	req[8] = rec_len;
	memcpy(req + 9, rec, rec_len);
	memset(rsp, 0, sizeof(rsp));
	ret = fp_km5_send(oic, app, tag, req, 9 + rec_len, rsp, sizeof(rsp),
			  NULL, 0, &rlen);
	if (ret)
		return ret;

	/* The reply is map {44: bstr(32)}: the shared HMAC key, which is also the 32 bytes keymaster64
	 * encapsulates in 0x205 (TA 0x82e8 selector 4 reads its ready flag at 0x5f4f0 and the key at
	 * 0x5f490), so this is the key the fingerprint TA stores after decapsulating 2020. */
	c.p = rsp;
	c.end = rsp + rlen;
	if (fp_km5_cbor_head(&c, &major, &n) || major != 5 || n != 1 ||
	    fp_km5_cbor_head(&c, &major, &key) || major != 0 ||
	    key != FP_KM5_CBOR_SHARED ||
	    fp_km5_cbor_head(&c, &major, &blen) || major != 2 || blen != 32) {
		pr_err("fp-stage3g: km5 %s reply is not map{44: bstr(32)}\n", tag);
		return -EINVAL;
	}
	memcpy(shared, c.p, 32);
	return 0;
}

static int fp_km5_hmac_share(struct qcomtee_object_invoke_ctx *oic,
			     struct qcomtee_object *app, u8 shared[32])
{
	u8 params[64] = { 0 }, alt[128];
	u8 rsp[160], req[8];
	u32 rlen = 0;
	int ret;

	/* 1. 0x220e GET_HMAC_SHARING_PARAMS: the request is the command word alone. */
	memset(rsp, 0, sizeof(rsp));
	fp_wr32(req, FP_KM5_HMAC_PARAMS);
	ret = fp_km5_send(oic, app, "GET_HMAC_SHARING_PARAMS", req, 4, rsp,
			  sizeof(rsp), NULL, 0, &rlen);
	if (ret) {
		pr_err("fp-stage3g: km5 0x220e answered %d\n", ret);
		return ret;
	}
	ret = fp_km5_hmac_params(rsp, rlen, params);
	if (ret) {
		pr_err("fp-stage3g: km5 0x220e reply is not map{41: bstr, 42: bstr}\n");
		return ret;
	}
	pr_info("fp-stage3g: km5 0x220e seed and nonce decoded into a 64-byte record\n");

	/*
	 * First the bare command: a request the parser cannot turn into a map. How the TA reports it
	 * distinguishes a parse refusal from a record mismatch in the attempts below.
	 */
	fp_wr32(req, FP_KM5_HMAC_COMPUTE);
	memset(rsp, 0, sizeof(rsp));
	ret = fp_km5_send(oic, app, "COMPUTE_SHARED_HMAC empty", req, 4, rsp,
			  sizeof(rsp), NULL, 0, &rlen);
	pr_info("fp-stage3g: km5 0x220f with no payload returned %d\n", ret);

	/* The stock record: seed||nonce, 64 bytes. */
	ret = fp_km5_hmac_compute(oic, app, "COMPUTE_SHARED_HMAC seed||nonce",
				  params, 64, shared);
	if (!ret)
		goto done;

	/* The same pair in the other order, then two records, then the seed-length (72-byte) variant. */
	memcpy(alt, params + 32, 32);
	memcpy(alt + 32, params, 32);
	ret = fp_km5_hmac_compute(oic, app, "COMPUTE_SHARED_HMAC nonce||seed",
				  alt, 64, shared);
	if (!ret)
		goto done;

	memcpy(alt, params, 64);
	memcpy(alt + 64, params, 64);
	ret = fp_km5_hmac_compute(oic, app, "COMPUTE_SHARED_HMAC two records",
				  alt, 128, shared);
	if (!ret)
		goto done;

	memcpy(alt, params, 64);
	memset(alt + 64, 0, 8);
	alt[64] = 32;			/* seed length the 72-byte record carries at +0x40 */
	ret = fp_km5_hmac_compute(oic, app, "COMPUTE_SHARED_HMAC seed length",
				  alt, 72, shared);
done:
	if (ret) {
		pr_err("fp-stage3g: km5 0x220f answered %d on every record shape\n", ret);
		return ret;
	}
	pr_info("fp-stage3g: km5 0x220f answered 0 with key 44 present; HMAC sharing is done\n");
	return 0;
}

static int fp_km5_run(struct qcomtee *qc, u8 key[FP_HMACKEY_LEN],
		      u8 shared[32], bool *have_shared)
{
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_object *env, *client, *name_obj, *app;
	const char *name = FP_KM_NAME;
	u8 payload[64], raw[512] = { 0 };
	u32 uid = FP_IAPPCLIENT_UID, opener = FP_KM5_OPENER_UID, rlen = 0;
	int ret, err = 0;

	*have_shared = false;
	oic = qcomtee_object_invoke_ctx_alloc(qc->ctx);
	if (!oic)
		return -ENOMEM;

	env = qcomtee_object_get_client_env(oic);
	if (env == NULL_QCOMTEE_OBJECT) {
		pr_err("fp-stage3g: km5 no client env object; no TZ call made\n");
		ret = -ENOENT;
		goto out;
	}
	pr_info("fp-stage3g: km5 client env object=%#lx\n", env->info.qtee_id);

	client = fp_km5_open(oic, env, "IClientEnv_open(0x97)", &uid, sizeof(uid),
			     &err);
	qcomtee_object_put(env);
	if (client == NULL_QCOMTEE_OBJECT) {
		pr_err("fp-stage3g: km5 IClientEnv_open(0x97) failed (%d)\n", err);
		ret = err;
		goto out;
	}

	name_obj = fp_km5_open(oic, client,
			      "IAppClient_getAppObject(keymaster64)", name,
			      strlen(name), &err);
	qcomtee_object_put(client);
	if (name_obj == NULL_QCOMTEE_OBJECT) {
		pr_err("fp-stage3g: km5 getAppObject failed (%d)\n", err);
		ret = err;
		goto out;
	}

	/*
	 * The stock ctor's third invoke: IOpener_open(0x96) on the name's object. The object it returns
	 * is the one every send uses; the name's object itself answers op 0 with QCOMTEE_MSG_ERROR_INVALID.
	 */
	app = fp_km5_open(oic, name_obj, "IOpener_open(0x96)", &opener,
			  sizeof(opener), &err);
	qcomtee_object_put(name_obj);
	if (app == NULL_QCOMTEE_OBJECT) {
		pr_err("fp-stage3g: km5 IOpener_open(0x96) failed (%d)\n", err);
		ret = err;
		goto out;
	}

	/* 1. GET_VERSION 0x200. A non-zero status stops the sequence: -40 means this ABI did not reach the TA. */
	fp_wr32(payload, FP_KM5_GET_VERSION);
	ret = fp_km5_send(oic, app, "GET_VERSION", payload, 4, NULL, 0,
			  NULL, 0, &rlen);
	if (ret) {
		pr_err("fp-stage3g: km5 GET_VERSION 0x200 was refused; no key is asked for\n");
		goto out_app;
	}

	/* 2. The stock KeyMint constructor: SET_VERSION 0x3121 {11: 300}, then CONFIGURE 0x2116. */
	fp_wr32(payload, FP_KM5_SET_VERSION);
	memcpy(payload + 4, fp_km_cbor_set_version,
	       sizeof(fp_km_cbor_set_version));
	ret = fp_km5_send(oic, app, "SET_VERSION", payload,
			  4 + sizeof(fp_km_cbor_set_version), NULL, 0, NULL, 0,
			  &rlen);
	if (ret)
		pr_err("fp-stage3g: km5 SET_VERSION 0x3121 answered %d; 0x205 is still asked for\n",
		       ret);

	fp_wr32(payload, FP_KM5_CONFIGURE);
	memcpy(payload + 4, fp_km_cbor_configure, sizeof(fp_km_cbor_configure));
	ret = fp_km5_send(oic, app, "CONFIGURE", payload,
			  4 + sizeof(fp_km_cbor_configure), NULL, 0, NULL, 0,
			  &rlen);
	if (ret)
		pr_err("fp-stage3g: km5 CONFIGURE 0x2116 answered %d; 0x205 is still asked for\n",
		       ret);

	/*
	 * 2b. The stock Keymaster HAL's HMAC sharing, absent until now: 0x220e then 0x220f. Both are
	 * non-fatal so the 0x205 status still names the TA's answer either way.
	 */
	ret = fp_km5_hmac_share(oic, app, shared);
	if (ret)
		pr_err("fp-stage3g: km5 HMAC sharing did not complete (%d); 0x205 is still asked for\n",
		       ret);
	else
		*have_shared = true;

	/*
	 * 3. The fingerprint HAL's 8-byte {0x205, 2}. The reply is the TA's wrapper {status, 12,
	 * blob_len, encapsulated blob}: 0x205's handler at keymaster64 0x19d78 writes 0x0c at ob+4 and
	 * the veneer's encapsulated length at ob+8, then the blob at ob+12. The 512-byte raw copy starts
	 * at the OB's first word, which is exactly the 256-byte response the stock HAL forwards to 2020.
	 */
	fp_wr32(payload, FP_KM_CMD);
	fp_wr32(payload + 4, FP_KM_ARG);
	ret = fp_km5_send(oic, app, "GET_AUTH_TOKEN_KEY", payload, 8, NULL, 0,
			  raw, sizeof(raw), &rlen);
	if (ret) {
		fp_wr32(payload + 8, 0);
		pr_info("fp-stage3g: km5 0x205 refused at len 8; retrying as 12 bytes\n");
		ret = fp_km5_send(oic, app, "GET_AUTH_TOKEN_KEY 12", payload, 12,
				  NULL, 0, raw, sizeof(raw), &rlen);
	}
	if (ret) {
		pr_err("fp-stage3g: km5 GET_AUTH_TOKEN_KEY 0x205 was refused\n");
		goto out_app;
	}

	/*
	 * The stock HAL sends the whole 256-byte response through 2020 starting at its first word;
	 * the fingerprint TA's fp_set_hmackey (uff_jv 0x1593c) reads be32(+4) as the blob offset and
	 * be32(+8) as its byte length, requires offset+length <= 256 and decapsulates raw+offset with
	 * qsee_decapsulate_inter_app_message (0x5728). So 2020 carries raw from offset 0, not the
	 * 256-byte windows at ob+4/+8/+12 (F0786's three candidates, all 108).
	 */
	memcpy(key, raw, FP_HMACKEY_LEN);
	pr_info("fp-stage3g: km5 0x205 answered 0; wrapper ob+0..11 %*phN\n", 12, raw);
	ret = 0;

out_app:
	qcomtee_object_put(app);
out:
	kfree(oic);
	return ret;
}

struct fp_token {
	u8 key[FP_HMACKEY_LEN];
	u64 challenge;
	u64 timestamp;
	u8 hmac[32];
};

static void fp_fill_hmackey(u8 *buf, u32 len, const void *arg)
{
	const struct fp_token *t = arg;

	if (len < FP_CMD_SET_HMACKEY_LEN)
		return;
	/* The TA's 2020 handler takes request+0x30, 0x100 bytes (fp_set_hmackey). */
	memcpy(buf + FP_HMACKEY_OFF, t->key, sizeof(t->key));
}

static void fp_fill_enrol(u8 *buf, u32 len, const void *arg)
{
	const struct fp_token *t = arg;
	u8 *tok;

	if (len < FP_CMD_ENROLL_LEN)
		return;
	/* The byte at +0x34 is the version the request expects, and the token carries it at +0x35. */
	buf[FP_TOKEN_OFF - 1] = 0;
	tok = buf + FP_TOKEN_OFF;
	tok[0] = 0;					/* version */
	put_unaligned_le64(t->challenge, tok + 1);
	put_unaligned_le64(0, tok + 9);			/* user id */
	put_unaligned_le64(0, tok + 17);		/* authenticator id */
	put_unaligned_le32(1, tok + 25);		/* type: fingerprint */
	put_unaligned_le64(t->timestamp, tok + 29);
	memcpy(tok + FP_TOKEN_HMAC_OFF, t->hmac, sizeof(t->hmac));
}

struct fp_auth {
	u32 gid;
	u64 operation_id;
	u8 auth_type;
	u32 retry_index;
	u32 study_finger_id;
};

/* 2012 AUTHENTICATE: +0x30 u32 gid, +0x38 u64 operation_id, +0x40 u8 auth_type. */
static void fp_fill_auth_start(u8 *buf, u32 len, const void *arg)
{
	const struct fp_auth *a = arg;

	if (len < FP_CMD_AUTHENTICATE_LEN)
		return;
	fp_wr32(buf + 0x30, a->gid);
	put_unaligned(cpu_to_le64(a->operation_id), (__le64 *)(buf + 0x38));
	buf[0x40] = a->auth_type;
}

/* 2013 AUTHENTICATE_DOWN: the HAL zeroes 160 B and sets +0x44 = 1. */
static void fp_fill_auth_down(u8 *buf, u32 len, const void *arg)
{
	if (len < FP_CMD_AUTHENTICATE_DOWN_LEN)
		return;
	fp_wr32(buf + 0x44, 1);
}

/*
 * 2004 CAPTURE_IMG and 2003 GET_FEATURE on the auth path (HAL OpticalCore 0x87874 / 0x88038):
 * +0x30 is the retry index and +0x34 the capture mode, 3 in the stock authenticate gate (the flow
 * calls both with mode 3 and retry index 0 on the first attempt).
 */
static void fp_fill_auth_capture(u8 *buf, u32 len, const void *arg)
{
	const struct fp_auth *a = arg;

	if (len < 0x38)
		return;
	fp_wr32(buf + 0x30, a->retry_index);
	fp_wr32(buf + 0x34, 3);
}

/* 2014 AUTHENTICATE_COMPARE: +0x30 u32 retry index (TA property 1009, HAL 0x882ec), not a finger id. */
static void fp_fill_auth_compare(u8 *buf, u32 len, const void *arg)
{
	const struct fp_auth *a = arg;

	if (len < FP_CMD_AUTHENTICATE_COMPARE_LEN)
		return;
	fp_wr32(buf + 0x30, a->retry_index);
}

/* 2015 AUTHENTICATE_STUDY: +0x50 u32 finger id the 2014 match returned (HAL 0x8860c). */
static void fp_fill_auth_study(u8 *buf, u32 len, const void *arg)
{
	const struct fp_auth *a = arg;

	if (len < FP_CMD_AUTHENTICATE_STUDY_LEN)
		return;
	fp_wr32(buf + 0x50, a->study_finger_id);
}

/*
 * Mode 10 (F0831): the stock HAL OpticalCore authenticate sequence. 2012 AUTHENTICATE (0x88) runs
 * at authenticate start; touch-down 0x8e770 sends 2013 AUTHENTICATE_DOWN (0xa0), then the
 * capture/feature pair 2004 CAPTURE_IMG (0xb8, mode 3, retry index 0) and 2003 GET_FEATURE (0xa0,
 * mode 3, retry index 0), then 2014 AUTHENTICATE_COMPARE (0xf0, +0x30 retry index 0). The TA picks
 * the enrolled finger from its template DB and returns +0x54 result_type, +0x58 value, +0x7c
 * study_flag and +0x80 finger_id; on a clean match with study_flag 1 the HAL sends 2015
 * AUTHENTICATE_STUDY (0x80, +0x50 finger_id), then always 2016 AUTHENTICATE_FINISH (0x78 zero).
 * Without 2004/2003 the TA logs verify_info=nullptr or verify_info->pFeat=nullptr in 2014.
 */
static int fp_auth_cycle(struct qcomtee *qc, struct qcomtee_object *app)
{
	u8 reply[FP_CMD_GET_DCSINFO_LEN] = { 0 };
	struct fp_auth a = {
		.gid = 0,
		.operation_id = (u64)ktime_get_real_seconds(),
		.auth_type = 2,
	};
	int ret, status;
	u32 count, finger_id, result_type, result_value, study_flag;

	memset(reply, 0, sizeof(reply));
	ret = fp_request(qc, app, "ENUMERATE(2018) auth", FP_CMD_ENUMERATE,
			 FP_CMD_ENUMERATE_LEN, FP_EXTRA_LEN, true, NULL, NULL,
			 reply, sizeof(reply));
	if (ret)
		return ret;
	status = (int)fp_rd32(reply + FP_QUERY_RESULT);
	count = fp_rd32(reply + 0x80);
	pr_info("fp-stage3g: AUTH ENUMERATE(2018) status %d count=%u fingerid=%u\n",
		status, count, fp_rd32(reply + 0x84));

	memset(reply, 0, sizeof(reply));
	ret = fp_request(qc, app, "AUTHENTICATE(2012)", FP_CMD_AUTHENTICATE,
			 FP_CMD_AUTHENTICATE_LEN, FP_EXTRA_LEN, true,
			 fp_fill_auth_start, &a, reply, sizeof(reply));
	if (ret)
		return ret;
	status = (int)fp_rd32(reply + FP_QUERY_RESULT);
	pr_info("fp-stage3g: AUTHENTICATE(2012) status=%d gid=%u op=%llu type=%u\n",
		status, a.gid, a.operation_id, a.auth_type);

	memset(reply, 0, sizeof(reply));
	ret = fp_request(qc, app, "AUTHENTICATE_DOWN(2013)",
			 FP_CMD_AUTHENTICATE_DOWN, FP_CMD_AUTHENTICATE_DOWN_LEN,
			 FP_EXTRA_LEN, true, fp_fill_auth_down, NULL,
			 reply, sizeof(reply));
	if (ret)
		return ret;
	status = (int)fp_rd32(reply + FP_QUERY_RESULT);
	pr_info("fp-stage3g: AUTHENTICATE_DOWN(2013) status=%d\n", status);

	a.retry_index = 0;
	memset(reply, 0, sizeof(reply));
	ret = fp_request(qc, app, "CAPTURE_IMG(2004) auth", FP_CMD_CAPTURE_IMG,
			 FP_CMD_CAPTURE_IMG_LEN, FP_EXTRA_LEN, true,
			 fp_fill_auth_capture, &a, reply, sizeof(reply));
	if (ret)
		return ret;
	status = (int)fp_rd32(reply + FP_QUERY_RESULT);
	pr_info("fp-stage3g: AUTH CAPTURE_IMG(2004) status=%d mode=3 retry=%u\n",
		status, a.retry_index);

	memset(reply, 0, sizeof(reply));
	ret = fp_request(qc, app, "GET_FEATURE(2003) auth", FP_CMD_GET_FEATURE,
			 FP_CMD_GET_FEATURE_LEN, FP_EXTRA_LEN, true,
			 fp_fill_auth_capture, &a, reply, sizeof(reply));
	if (ret)
		return ret;
	status = (int)fp_rd32(reply + FP_QUERY_RESULT);
	pr_info("fp-stage3g: AUTH GET_FEATURE(2003) status=%d mode=3 retry=%u\n",
		status, a.retry_index);

	memset(reply, 0, sizeof(reply));
	ret = fp_request(qc, app, "AUTHENTICATE_COMPARE(2014)",
			 FP_CMD_AUTHENTICATE_COMPARE,
			 FP_CMD_AUTHENTICATE_COMPARE_LEN, FP_EXTRA_LEN, true,
			 fp_fill_auth_compare, &a, reply, sizeof(reply));
	if (ret)
		return ret;
	status = (int)fp_rd32(reply + FP_QUERY_RESULT);
	result_type = fp_rd32(reply + 0x54);
	result_value = fp_rd32(reply + 0x58);
	study_flag = fp_rd32(reply + 0x7c);
	finger_id = fp_rd32(reply + 0x80);
	pr_info("fp-stage3g: AUTHENTICATE_COMPARE(2014) status=%d retry=%u result_type=%u value=%u fingerid=%u study_flag=%u\n",
		status, a.retry_index, result_type, result_value, finger_id,
		study_flag);

	if (!result_type && finger_id && study_flag == 1) {
		a.study_finger_id = finger_id;
		memset(reply, 0, sizeof(reply));
		ret = fp_request(qc, app, "AUTHENTICATE_STUDY(2015)",
				 FP_CMD_AUTHENTICATE_STUDY,
				 FP_CMD_AUTHENTICATE_STUDY_LEN, FP_EXTRA_LEN,
				 true, fp_fill_auth_study, &a, reply,
				 sizeof(reply));
		if (ret)
			return ret;
		status = (int)fp_rd32(reply + FP_QUERY_RESULT);
		pr_info("fp-stage3g: AUTHENTICATE_STUDY(2015) status=%d fingerid=%u\n",
			status, a.study_finger_id);
	}

	memset(reply, 0, sizeof(reply));
	ret = fp_request(qc, app, "AUTHENTICATE_FINISH(2016)",
			 FP_CMD_AUTHENTICATE_FINISH,
			 FP_CMD_AUTHENTICATE_FINISH_LEN, FP_EXTRA_LEN, true,
			 NULL, NULL, reply, sizeof(reply));
	status = ret ? -1 : (int)fp_rd32(reply + FP_QUERY_RESULT);
	pr_info("fp-stage3g: AUTHENTICATE_FINISH(2016) status=%d\n", status);
	return ret;
}

/*
 * H19: the stock per-touch enrolment cycle, 2007 ENROLL_DOWN, 2004 CAPTURE_IMG, 2003 GET_FEATURE,
 * 2008 ENROLL_IMAGE and then 2022 GET_DCSINFO / 2102 ENROLL_FINISH, 20 times at the stock HAL's ~2 s
 * cadence, and one final ENUMERATE for a saved template. 2004/2003/2008 dump their request, reply and
 * the TA's own log lines from the 61,440-byte extra, so a touch that answers 0 still names the TA
 * function it ran. The loop runs with or without an accepted 2006: mode 3 asks what the capture path
 * does without one, mode 8 asks what it does after the no-2020 token.
 */
static int fp_enrol_cycle(struct qcomtee *qc, struct qcomtee_object *app,
			  int touches, bool stop_done)
{
	u8 reply[FP_CMD_GET_DCSINFO_LEN] = { 0 };
	int i, ret, status;

	/* One cycle per touch; a still finger yields no progress and each line says so. */
	for (i = 0; i < touches; i++) {
		int s2007, s2004, s2003, s2008, s2009 = -1;
		bool done;

		memset(reply, 0, sizeof(reply));
		ret = fp_request(qc, app, "ENROLL_DOWN(2007)", FP_CMD_ENROLL_DOWN,
				 FP_CMD_ENROLL_DOWN_LEN, FP_EXTRA_LEN, false,
				 NULL, NULL, reply, sizeof(reply));
		s2007 = ret ? -1 : (int)fp_rd32(reply + FP_QUERY_RESULT);
		memset(reply, 0, sizeof(reply));
		ret = fp_request(qc, app, "CAPTURE_IMG(2004)", FP_CMD_CAPTURE_IMG,
				 FP_CMD_CAPTURE_IMG_LEN, FP_EXTRA_LEN, true,
				 NULL, NULL, reply, sizeof(reply));
		s2004 = ret ? -1 : (int)fp_rd32(reply + FP_QUERY_RESULT);
		memset(reply, 0, sizeof(reply));
		ret = fp_request(qc, app, "GET_FEATURE(2003)", FP_CMD_GET_FEATURE,
				 FP_CMD_GET_FEATURE_LEN, FP_EXTRA_LEN, true,
				 NULL, NULL, reply, sizeof(reply));
		s2003 = ret ? -1 : (int)fp_rd32(reply + FP_QUERY_RESULT);
		memset(reply, 0, sizeof(reply));
		ret = fp_request(qc, app, "ENROLL_IMAGE(2008)", FP_CMD_ENROLL_IMAGE,
				 FP_CMD_ENROLL_IMAGE_LEN, FP_EXTRA_LEN, true,
				 NULL, NULL, reply, sizeof(reply));
		s2008 = ret ? -1 : (int)fp_rd32(reply + FP_QUERY_RESULT);
		done = stop_done && fp_enrol_done;
		if (done) {
			/* Stock order on the final touch: 2008 remain=0 -> 2009 -> 2018. */
			memset(reply, 0, sizeof(reply));
			ret = fp_request(qc, app, "SAVE_ENROLL_TEMPLATE(2009)",
					 FP_CMD_SAVE_ENROLL_TEMPLATE,
					 FP_CMD_SAVE_ENROLL_TEMPLATE_LEN,
					 FP_EXTRA_LEN, true, NULL, NULL,
					 reply, sizeof(reply));
			s2009 = ret ? ret : (int)fp_rd32(reply + FP_QUERY_RESULT);
		} else {
			fp_request(qc, app, "GET_DCSINFO(2022)", FP_CMD_GET_DCSINFO,
				   FP_CMD_GET_DCSINFO_LEN, FP_EXTRA_LEN, false, NULL, NULL,
				   reply, sizeof(reply));
			fp_request(qc, app, "ENROLL_FINISH(2102)", FP_CMD_ENROLL_FINISH,
				   FP_CMD_ENROLL_FINISH_LEN, FP_EXTRA_LEN, false, NULL, NULL,
				   reply, sizeof(reply));
		}
		pr_info("fp-stage3g: touch %d: 2007 %d, 2004 %d, 2003 %d, 2008 %d\n",
			i + 1, s2007, s2004, s2003, s2008);
		if (done) {
			pr_info("fp-stage3g: touch %d: SAVE_ENROLL_TEMPLATE(2009) ret=%d status=%d\n",
				i + 1, ret, s2009);
			pr_info("fp-stage3g: touch %d: 2008 TA log reports remain=0/100%%, stopping early\n",
				i + 1);
			break;
		}
		msleep(2000); /* ~2 s per touch: a person can lift and re-place the finger */
	}

	/* A saved template shows as a non-empty enumeration after the loop. */
	memset(reply, 0, sizeof(reply));
	ret = fp_request(qc, app, "ENUMERATE(2018) after", FP_CMD_ENUMERATE,
			 FP_CMD_ENUMERATE_LEN, FP_EXTRA_LEN, true, NULL, NULL,
			 reply, sizeof(reply));
	status = ret ? -1 : (int)fp_rd32(reply + FP_QUERY_RESULT);
	pr_info("fp-stage3g: ENUMERATE after the loop status %d count=%u fingerid=%u\n",
		status, fp_rd32(reply + 0x80), fp_rd32(reply + 0x84));

	return 0;
}

/*
 * The stock 2006 order: 2002, 2022/2011/2018, 2005 (returns the challenge), 2020 (the HMAC key), 2006 (the
 * token). @enrol_after runs the stock 2007/2004/2003/2008/2022/2102 per-touch cycle 20 times and then one
 * ENUMERATE, which is the morning's finger test; without it the boot stops after 2006 (no finger needed).
 *
 * @km_key is the 256-byte response from keymaster64 cmd 0x205 (H2): it is sent as-is through 2020 starting at
 * its first word. @km_shared is the 32-byte key 0x220f returned (map key 44): the fingerprint TA decapsulates
 * 2020's blob to exactly that key and HMACs the token with it, so the HMAC key is @km_shared, not @km_key.
 * NULL keeps the invented-key candidates that F0781 measured at 108. A zero status on 2006 answers whether the
 * key works; 105 is the challenge check, 108 the HMAC. With a key, an accepted 2006 is followed by one 2007
 * without a finger (H3), so the morning test's first send is already recorded.
 */
static int fp_session_token(struct qcomtee *qc, struct qcomtee_object *app,
			    bool enrol_after, const u8 *km_key,
			    const u8 *km_shared)
{
	static const struct {
		u32 cmd, len;
	} setup[] = {
		{ FP_CMD_SET_ACTIVE_GROUP, FP_CMD_SET_ACTIVE_GROUP_LEN },
		{ FP_CMD_GET_DCSINFO, FP_CMD_GET_DCSINFO_LEN },
		{ FP_CMD_GET_AUTH_ID, FP_CMD_GET_AUTH_ID_LEN },
		{ FP_CMD_ENUMERATE, FP_CMD_ENUMERATE_LEN },
	};
	struct fp_token token = { 0 };
	u8 prefix[37] = { 0 };
	u8 shared_pad[FP_HMACKEY_LEN] = { 0 }, zero_key[FP_HMACKEY_LEN] = { 0 };
	u8 reply[FP_CMD_GET_DCSINFO_LEN] = { 0 };
	int i, ret, status;

	/* 2002 first, with the capture's group and path; the TA's group open runs here. */
	ret = fp_request(qc, app, "SET_ACTIVE_GROUP(2002)", FP_CMD_SET_ACTIVE_GROUP,
			 FP_CMD_SET_ACTIVE_GROUP_LEN, FP_EXTRA_LEN, false,
			 fp_fill_active_group, NULL, reply, sizeof(reply));
	if (ret)
		return ret;
	for (i = 1; i < ARRAY_SIZE(setup); i++) {
		memset(reply, 0, sizeof(reply));
		ret = fp_request(qc, app, "token setup", setup[i].cmd, setup[i].len,
				 FP_EXTRA_LEN, false, NULL, NULL, reply, sizeof(reply));
		if (ret)
			return ret;
	}

	/* 2005 PRE_ENROLL: the TA generates the challenge (reply+0x78) and stores it in its context. */
	memset(reply, 0, sizeof(reply));
	ret = fp_request(qc, app, "PRE_ENROLL(2005)", FP_CMD_PRE_ENROLL,
			 FP_CMD_PRE_ENROLL_LEN, FP_EXTRA_LEN, true, NULL, NULL,
			 reply, sizeof(reply));
	if (ret)
		return ret;
	token.challenge = le64_to_cpu(get_unaligned((const __le64 *)
						    (reply + FP_PRE_ENROLL_CHALLENGE)));
	token.timestamp = ktime_get_real_seconds();
	if (km_key)
		memcpy(token.key, km_key, FP_HMACKEY_LEN);
	else
		for (i = 0; i < FP_HMACKEY_LEN; i++)
			token.key[i] = (u8)i;

	/* The token's 37-byte prefix is what HMAC-SHA256 covers (HMAC field excluded); the challenge and
	 * timestamp are filled per attempt. */
	prefix[0] = 0;
	put_unaligned_le64(0, prefix + 9);
	put_unaligned_le64(0, prefix + 17);
	put_unaligned_le32(1, prefix + 25);

	/* The keymaster key goes in with one 2020: a third 2020 in one session was refused (-90) in
	 * boot 2, and the TA keeps the key, so every 2006 attempt below reuses it. */
	if (km_key) {
		memset(reply, 0, sizeof(reply));
		ret = fp_request(qc, app, "SET_HMACKEY(2020) once, raw 0x205 response",
				 FP_CMD_SET_HMACKEY, FP_CMD_SET_HMACKEY_LEN,
				 FP_EXTRA_LEN, false, fp_fill_hmackey, &token,
				 reply, sizeof(reply));
		status = ret ? -1 : (int)fp_rd32(reply + FP_QUERY_RESULT);
		pr_info("fp-stage3g: SET_HMACKEY(2020) once status %d\n", status);
		if (ret || status)
			return ret ? ret : -EIO;
	}

	/*
	 * One boot, all candidate HMAC keys, each followed by its own 2006. The TA's HMAC input is the
	 * token's first 37 bytes (F0781's fp_generate_hmac call at 0x15bf4 passes len 0x25); what it
	 * rejects is the key. Without a keymaster key, candidate 0 is Weirdfish's empty key with no 2020;
	 * 1 is our 256-byte key sent through 2020 and used for the HMAC; 2 is 2020's key but an empty-key
	 * HMAC (the shape if fp_set_hmackey refuses the blob). With the keymaster response, 2020 always
	 * carries the raw 256-byte wrapper and only the HMAC key varies: the 0x220f shared key (32 B, and
	 * any zero padding up to a full SHA-256 block is the same HMAC), that key zero-padded to the 256
	 * the TA stores, 256 zero bytes and 32 zero bytes (the two shapes if the decapsulation at uff_jv
	 * 0x1593c fails and the zeroed out buffer is stored), the wrapper's first 32 B and its blob.
	 */
	struct {
		const char *name;
		bool setkey;
		const u8 *key;
		size_t keylen;
	} cand[6] = {
		{ "no 2020, empty-key HMAC", false, NULL, 0 },
		{ "2020 key, HMAC with the same 256-byte key", true, token.key,
		  sizeof(token.key) },
		{ "2020 key, empty-key HMAC", true, NULL, 0 },
	};
	int c, ncand = 3;

	if (km_key) {
		memcpy(shared_pad, km_shared ? km_shared : token.key, 32);
		cand[0] = (typeof(cand[0])){ "2020 raw response, HMAC 256 zero bytes",
					     true, zero_key, FP_HMACKEY_LEN };
		cand[1] = (typeof(cand[1])){ "2020 raw response, HMAC 32 zero bytes",
					     true, zero_key, 32 };
		cand[2] = (typeof(cand[2])){ "2020 raw response, HMAC the shared key",
					     true, km_shared ? km_shared : token.key,
					     km_shared ? 32 : FP_HMACKEY_LEN };
		cand[3] = (typeof(cand[3])){ "2020 raw response, HMAC the shared key padded to 256",
					     true, shared_pad, FP_HMACKEY_LEN };
		cand[4] = (typeof(cand[4])){ "2020 raw response, HMAC its first 32 B",
					     true, token.key, 32 };
		cand[5] = (typeof(cand[5])){ "2020 raw response, HMAC the key blob",
					     true, token.key + 12, 32 };
		ncand = ARRAY_SIZE(cand);
	}

	for (c = 0; c < ncand; c++) {
		if (!km_key && cand[c].setkey) {
			memset(reply, 0, sizeof(reply));
			ret = fp_request(qc, app, "SET_HMACKEY(2020) 256-byte key",
					 FP_CMD_SET_HMACKEY, FP_CMD_SET_HMACKEY_LEN,
					 FP_EXTRA_LEN, false, fp_fill_hmackey, &token,
					 reply, sizeof(reply));
			status = ret ? -1 : (int)fp_rd32(reply + FP_QUERY_RESULT);
			pr_info("fp-stage3g: SET_HMACKEY(2020) status %d\n", status);
			if (ret || status)
				return ret ? ret : -EIO;
		}
		/* Each 2006 that follows the first gets its own 2005: the TA stores one challenge. */
		if (km_key && c) {
			memset(reply, 0, sizeof(reply));
			ret = fp_request(qc, app, "PRE_ENROLL(2005) retry",
					 FP_CMD_PRE_ENROLL, FP_CMD_PRE_ENROLL_LEN,
					 FP_EXTRA_LEN, true, NULL, NULL, reply,
					 sizeof(reply));
			if (ret)
				return ret;
			token.challenge = le64_to_cpu(get_unaligned((const __le64 *)
				(reply + FP_PRE_ENROLL_CHALLENGE)));
			token.timestamp = ktime_get_real_seconds();
		}
		put_unaligned_le64(token.challenge, prefix + 1);
		put_unaligned_le64(token.timestamp, prefix + 29);
		ret = fp_hmac_sha256(cand[c].key ? cand[c].key : (const u8 *)"",
				     cand[c].keylen, prefix, sizeof(prefix),
				     token.hmac);
		if (ret)
			return ret;
		memset(reply, 0, sizeof(reply));
		ret = fp_request(qc, app, cand[c].name, FP_CMD_ENROLL,
				 FP_CMD_ENROLL_LEN, FP_EXTRA_LEN, true, fp_fill_enrol,
				 &token, reply, sizeof(reply));
		status = ret ? -1 : (int)fp_rd32(reply + FP_QUERY_RESULT);
		pr_info("fp-stage3g: ENROLL(2006) candidate %d (%s) challenge %#llx timestamp %llu status %d\n",
			c, cand[c].name, token.challenge, token.timestamp, status);
		if (!ret && !status) {
			pr_info("fp-stage3g: token accepted by candidate %d\n", c);
			break;
		}
	}
	if (c == ncand)
		pr_err("fp-stage3g: no candidate token accepted; 108 is the HMAC check\n");
	if (km_key && c < ncand) {
		/* H3: 2006 answered 0. One 2007 without a finger records the answer the morning test's
		 * first touch will get, so that boot needs only the bright spot and the owner. */
		memset(reply, 0, sizeof(reply));
		ret = fp_request(qc, app, "ENROLL_DOWN(2007) no finger",
				 FP_CMD_ENROLL_DOWN, FP_CMD_ENROLL_DOWN_LEN,
				 FP_EXTRA_LEN, true, NULL, NULL, reply,
				 sizeof(reply));
		status = ret ? -1 : (int)fp_rd32(reply + FP_QUERY_RESULT);
		pr_info("fp-stage3g: H3 2007 without a finger status %d\n", status);
	}
	if (!enrol_after)
		return c == ncand ? -EIO : 0;
	/*
	 * Mode 3 keeps going even when no candidate token was accepted: its question is whether the TA's
	 * enroll_down/capture path runs without an accepted 2006 and what the bright spot does to the
	 * capture, which is the evidence the morning test is for.
	 */

	return fp_enrol_cycle(qc, app, 20, false);
}

/*
 * H9 (F0788): the only client-computable 2006 token. No 2020 in this TA boot, so the TA's stored HMAC key
 * length is the BSS zero. Candidate 0 sends the token's HMAC field as 32 zero bytes — the value if
 * qsee_hmac(keylen 0) fails without writing (its return is ignored and the buffer was just zeroed).
 * Only a 108 from candidate 0 earns candidate 1: a fresh 2005 and HMAC-SHA256("", token[0..37)) — the
 * value if a zero-length key is a legal HMAC key. An accepted 2006 is followed by one 2007 without a
 * finger in the same boot.
 *
 * H13 (F0792): empty_key_retry = false sends exactly one 2005 and the 32-zero-byte 2006 (mode 7, which
 * also skips the 62-key 2101 replay in the caller) so the no-2101 boot differs from mode 6 in one
 * variable. Mode 6 keeps both candidates.
 *
 * H19 (F0799): @enrol_touches runs the same accepted no-2020 session and then the stock 2007/2004/2003/2008
 * per-touch cycle instead of the single no-finger 2007, so the loop's first 2007 is the one that follows 2006
 * exactly as the HAL sends it. Mode 8 uses 20 touches without early stop; mode 9 (Entry 48) uses up to 40 and
 * @stop_done stops as soon as the 2008 TA log reports remain=0 / percentage=100.
 */
static int fp_session_no2020(struct qcomtee *qc, struct qcomtee_object *app,
			     bool empty_key_retry, int enrol_touches,
			     bool stop_done, bool auth_after)
{
	static const struct {
		u32 cmd, len;
	} setup[] = {
		{ FP_CMD_SET_ACTIVE_GROUP, FP_CMD_SET_ACTIVE_GROUP_LEN },
		{ FP_CMD_GET_DCSINFO, FP_CMD_GET_DCSINFO_LEN },
		{ FP_CMD_GET_AUTH_ID, FP_CMD_GET_AUTH_ID_LEN },
		{ FP_CMD_ENUMERATE, FP_CMD_ENUMERATE_LEN },
	};
	struct fp_token token = { 0 };
	u8 prefix[37] = { 0 };
	u8 reply[FP_CMD_GET_DCSINFO_LEN] = { 0 };
	int c, i, ret, status, accepted = -1;

	/* The stock session start; no 2020 is ever sent in this mode. */
	ret = fp_request(qc, app, "SET_ACTIVE_GROUP(2002)", FP_CMD_SET_ACTIVE_GROUP,
			 FP_CMD_SET_ACTIVE_GROUP_LEN, FP_EXTRA_LEN, false,
			 fp_fill_active_group, NULL, reply, sizeof(reply));
	if (ret)
		return ret;
	for (i = 1; i < ARRAY_SIZE(setup); i++) {
		memset(reply, 0, sizeof(reply));
		ret = fp_request(qc, app, "token setup", setup[i].cmd, setup[i].len,
				 FP_EXTRA_LEN, false, NULL, NULL, reply, sizeof(reply));
		if (ret)
			return ret;
	}

	/* 2005 PRE_ENROLL: one challenge now; an empty-key retry gets its own fresh 2005. */
	memset(reply, 0, sizeof(reply));
	ret = fp_request(qc, app, "PRE_ENROLL(2005)", FP_CMD_PRE_ENROLL,
			 FP_CMD_PRE_ENROLL_LEN, FP_EXTRA_LEN, true, NULL, NULL,
			 reply, sizeof(reply));
	if (ret)
		return ret;
	token.challenge = le64_to_cpu(get_unaligned((const __le64 *)
						    (reply + FP_PRE_ENROLL_CHALLENGE)));

	for (c = 0; c < (empty_key_retry ? 2 : 1); c++) {
		if (c) {
			memset(reply, 0, sizeof(reply));
			ret = fp_request(qc, app, "PRE_ENROLL(2005) retry",
					 FP_CMD_PRE_ENROLL, FP_CMD_PRE_ENROLL_LEN,
					 FP_EXTRA_LEN, true, NULL, NULL, reply,
					 sizeof(reply));
			if (ret)
				return ret;
			token.challenge = le64_to_cpu(get_unaligned((const __le64 *)
				(reply + FP_PRE_ENROLL_CHALLENGE)));
		}
		token.timestamp = ktime_get_real_seconds();
		prefix[0] = 0;
		put_unaligned_le64(token.challenge, prefix + 1);
		put_unaligned_le64(0, prefix + 9);	/* user id */
		put_unaligned_le64(0, prefix + 17);	/* authenticator id */
		put_unaligned_le32(1, prefix + 25);	/* type: fingerprint */
		put_unaligned_le64(token.timestamp, prefix + 29);
		memset(token.hmac, 0, sizeof(token.hmac));
		if (c) {
			ret = fp_hmac_sha256((const u8 *)"", 0, prefix,
					     sizeof(prefix), token.hmac);
			if (ret)
				return ret;
		}
		memset(reply, 0, sizeof(reply));
		ret = fp_request(qc, app,
				 c ? "ENROLL(2006) empty-key HMAC" : "ENROLL(2006) zero HMAC",
				 FP_CMD_ENROLL, FP_CMD_ENROLL_LEN, FP_EXTRA_LEN,
				 true, fp_fill_enrol, &token, reply, sizeof(reply));
		if (ret) {
			/* A negative TA result is not a token status; the next candidate still runs so
			 * this boot answers both shapes even when the TA's reply is not 108. */
			pr_err("fp-stage3g: H9 2006 candidate %d did not complete; its invoke result is in the line above\n",
			       c);
			continue;
		}
		status = (int)fp_rd32(reply + FP_QUERY_RESULT);
		pr_info("fp-stage3g: H9 2006 candidate %d (%s) challenge %#llx status %d\n",
			c, c ? "HMAC-SHA256(\"\", token[0..37))" : "32 zero bytes",
			token.challenge, status);
		if (!status) {
			accepted = c;
			break;
		}
	}
	if (accepted < 0) {
		pr_err("fp-stage3g: H9 no 2020 token accepted; 108 is the HMAC check\n");
		return -EIO;
	}

	/* Mode 10 (F0827): authenticate a saved template after the accepted session token. */
	if (auth_after)
		return fp_auth_cycle(qc, app);

	/* H19/mode 9: go straight into the stock cycle; its first 2007 is the one after 2006. */
	if (enrol_touches)
		return fp_enrol_cycle(qc, app, enrol_touches, stop_done);

	/* H9: 2006 answered 0, so run one 2007 without a finger in the same boot. */
	memset(reply, 0, sizeof(reply));
	ret = fp_request(qc, app, "ENROLL_DOWN(2007) no finger",
			 FP_CMD_ENROLL_DOWN, FP_CMD_ENROLL_DOWN_LEN, FP_EXTRA_LEN,
			 true, NULL, NULL, reply, sizeof(reply));
	if (ret)
		return ret;
	status = (int)fp_rd32(reply + FP_QUERY_RESULT);
	pr_info("fp-stage3g: H9 2007 without a finger status %d\n", status);

	return 0;
}

static void fp_log_spi_init_reply(const u8 *buf)
{
	char name[33];
	int i;

	memcpy(name, buf + FP_QUERY_NAME, sizeof(name) - 1);
	name[sizeof(name) - 1] = '\0';
	for (i = 0; i < (int)sizeof(name) - 1 && name[i]; i++)
		if (!isprint(name[i]))
			name[i] = '.';

	if (name[0])
		strscpy(fp_sensor_name, name, sizeof(fp_sensor_name));
	pr_info("fp-stage3g: 408-B reply sensor \"%s\" ta_index=%u sensor_flag=%u%s\n",
		name, fp_rd32(buf + FP_QUERY_TA_INDEX),
		fp_rd32(buf + FP_QUERY_SENSOR_FLAG),
		name[0] ? "" : " (empty; keeping the stage-2 name)");
}

/*
 * H16: read the stock module-0 408-byte packet once for the uff_jv handle. The SPI path reads its own copy into
 * the shm it sends, so this leaves that path unchanged.
 */
static int fp_read_init_pkt(u8 **pkt)
{
	struct file *f;
	loff_t pos = 0;
	ssize_t n;
	u8 *buf;

	*pkt = NULL;
	f = filp_open(FP_SPI_INIT_PATH, O_RDONLY, 0);
	if (IS_ERR(f)) {
		pr_err("fp-stage3g: open %s failed: %ld\n", FP_SPI_INIT_PATH,
		       PTR_ERR(f));
		return PTR_ERR(f);
	}
	if (i_size_read(file_inode(f)) != FP_SPI_INIT_LEN) {
		pr_err("fp-stage3g: %s is not %d B\n", FP_SPI_INIT_PATH,
		       FP_SPI_INIT_LEN);
		fput(f);
		return -EFBIG;
	}
	buf = kmalloc(FP_SPI_INIT_LEN, GFP_KERNEL);
	if (!buf) {
		fput(f);
		return -ENOMEM;
	}
	n = kernel_read(f, buf, FP_SPI_INIT_LEN, &pos);
	fput(f);
	if (n != FP_SPI_INIT_LEN) {
		pr_err("fp-stage3g: read %s: %zd of %d B\n", FP_SPI_INIT_PATH, n,
		       FP_SPI_INIT_LEN);
		kfree(buf);
		return n < 0 ? n : -EIO;
	}
	*pkt = buf;

	return 0;
}

/*
 * H16 (F0795): send the stock module-0 408-byte packet to the started uff_jv handle before 2100. The TA's
 * ta_do_fp_init handler (0xbc7c) is the only caller of fp_init (0xbcd4) and runs only when the command length is
 * 0x1c0 (0xbca4: cmp w21,#0x1c0): the 40-byte request header plus the 408-byte packet is exactly 0x1c0. The
 * 61,440-byte extra carries the ta_do_fp_init/fp_init log lines; stock sends none.
 */
struct fp_init_pkt {
	const u8 *data;
	u32 len;
};

static void fp_fill_jv_init(u8 *buf, u32 len, const void *arg)
{
	const struct fp_init_pkt *p = arg;
	u32 n;

	if (len <= FP_INIT_PKT_OFF)
		return;
	n = min_t(u32, p->len, len - FP_INIT_PKT_OFF);
	memcpy(buf + FP_INIT_PKT_OFF, p->data, n);
}

static int fp_send_jv_init(struct qcomtee *qc, struct qcomtee_object *app,
			   const u8 *pkt)
{
	struct fp_init_pkt p = { .data = pkt, .len = FP_SPI_INIT_LEN };
	u8 reply[FP_CMD_INIT_LEN] = { 0 };
	int ret, status;

	ret = fp_request(qc, app, "INIT(2000) module-0 packet", FP_CMD_INIT,
			 FP_CMD_INIT_LEN, FP_EXTRA_LEN, true, fp_fill_jv_init,
			 &p, reply, sizeof(reply));
	status = ret ? -1 : (int)fp_rd32(reply + FP_QUERY_RESULT);
	pr_info("fp-stage3g: INIT(2000) to the uff_jv handle -> %s (ret=%d status=%d)\n",
		ret ? "not completed" : (status ? "non-zero" : "zero"), ret,
		status);

	return ret;
}

/*
 * Stage 3e: the stock flow's 408-byte uff_spi init packet, sent to the SPI controller before its unload.
 * Ace 5 fp_loader.c @ edd6ae7 l.562-608: request word 0 = the blob length, the blob itself as the IO memory object,
 * op 0 sendRequest, the same argument shape fp_request() uses. The packet and its provenance are in
 * results/fingerprint/2026-12-11-stage3e/01-offline-recovery.txt.
 */
static int fp_send_spi_init(struct qcomtee *qc, struct qcomtee_object *app)
{
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_object *mem = NULL_QCOMTEE_OBJECT;
	struct tee_shm *shm;
	struct file *f;
	u8 req[64] = { 0 }, rsp[64] = { 0 };
	u8 req_out[64] = { 0 }, rsp_out[64] = { 0 };
	u32 offsets[4] = { 4, 0, 0, 0 };
	struct qcomtee_arg u[11] = { 0 };
	u32 is64 = 1;
	u8 *buf, sha[32];
	loff_t pos = 0;
	ssize_t n;
	int ret, result = 0, i;

	f = filp_open(FP_SPI_INIT_PATH, O_RDONLY, 0);
	if (IS_ERR(f)) {
		pr_err("fp-stage3g: open %s failed: %ld\n", FP_SPI_INIT_PATH,
		       PTR_ERR(f));
		return PTR_ERR(f);
	}
	if (i_size_read(file_inode(f)) != FP_SPI_INIT_LEN) {
		pr_err("fp-stage3g: %s is not %d B\n", FP_SPI_INIT_PATH,
		       FP_SPI_INIT_LEN);
		fput(f);
		return -EFBIG;
	}

	shm = tee_shm_alloc_kernel_buf(qc->ctx, SZ_4K);
	if (IS_ERR(shm)) {
		pr_err("fp-stage3g: spi init shm: %ld\n", PTR_ERR(shm));
		fput(f);
		return PTR_ERR(shm);
	}
	buf = tee_shm_get_va(shm, 0);
	if (IS_ERR(buf)) {
		ret = PTR_ERR(buf);
		fput(f);
		tee_shm_free(shm);
		return ret;
	}
	memset(buf, 0, SZ_4K);
	n = kernel_read(f, buf, FP_SPI_INIT_LEN, &pos);
	fput(f);
	if (n != FP_SPI_INIT_LEN) {
		pr_err("fp-stage3g: read %s: %zd of %d B\n", FP_SPI_INIT_PATH, n,
		       FP_SPI_INIT_LEN);
		tee_shm_free(shm);
		return n < 0 ? n : -EIO;
	}

	ret = fp_sha256(buf, FP_SPI_INIT_LEN, sha);
	if (ret) {
		tee_shm_free(shm);
		return ret;
	}
	pr_info("fp-stage3g: spi init %d B sha256=%*phN\n", FP_SPI_INIT_LEN,
		(int)sizeof(sha), sha);
	print_hex_dump(KERN_INFO, "fp-stage3g: spi init packet ", DUMP_PREFIX_OFFSET,
		       16, 1, buf, FP_SPI_INIT_LEN, false);

	fp_wr32(req, FP_SPI_INIT_LEN);	/* sendRequest request word 0 (l.587) */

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
		pr_err("fp-stage3g: spi init: the controller is not a QTEE object\n");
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
	pr_info("fp-stage3g: spi init ret=%d result=%d status=%u payload_result=%d\n",
		ret, result, fp_rd32(req_out + FP_QUERY_STATUS),
		(int)fp_rd32(buf + FP_QUERY_RESULT));
	pr_info("fp-stage3g: spi init reply header %*phN\n",
		(int)sizeof(rsp_out), rsp_out);
	if (!ret && !result) {
		print_hex_dump(KERN_INFO, "fp-stage3g: spi init reply ",
			       DUMP_PREFIX_OFFSET, 16, 1, buf, 0x80, false);
		fp_log_spi_init_reply(buf);
	} else {
		pr_err("fp-stage3g: spi init did not complete; reply not parsed\n");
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

/*
 * Unload an app controller: op 2 on the controller with no arguments
 * (IQSEEComCompat_unload, what QSEECom_shutdown_app() does). It keeps the TA
 * runtime state in TZ; Object release (0xffff) would tear the sensor instance
 * down (Ace 5 FINDINGS.md @ edd6ae7 l.529 and fp_loader.c l.617-638).
 */
static int fp_unload(struct qcomtee *qc, struct qcomtee_object *ctl)
{
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_arg u[1] = { { .type = QCOMTEE_ARG_TYPE_INV } };
	int ret, result = 0;

	if (!ctl)
		return -ENODEV;

	oic = qcomtee_object_invoke_ctx_alloc(qc->ctx);
	if (!oic)
		return -ENOMEM;

	ret = qcomtee_object_do_invoke(oic, ctl, FP_UNLOAD_OP, u, &result);
	pr_info("fp-stage3g: unload controller=%#lx ret=%d result=%d\n",
		ctl->info.qtee_id, ret, result);
	kfree(oic);

	return ret ? ret : (result ? -EIO : 0);
}

static int fp_do_sequence(struct qcomtee *qc, int mode)
{
	void *img = NULL;
	u8 *init_pkt = NULL;
	size_t len = 0;
	struct qcomtee_object *spi_started = NULL_QCOMTEE_OBJECT;
	struct qcomtee_object *spi_app;
	struct qcomtee_object *jv_started = NULL_QCOMTEE_OBJECT;
	struct qcomtee_object *jv_app;
	u8 km_keys[FP_KM5_MAX_KEYS][FP_HMACKEY_LEN] = { 0 };
	u8 km_shared[32] = { 0 };
	bool have_km = false, have_shared = false;
	u8 sha[32];
	int ret, i;

	mutex_lock(&fp_probe_lock);

	/* Mode 10 after mode 9: reuse the live TA session and its saved template. */
	if (mode == 10 && fp_live_app != NULL_QCOMTEE_OBJECT) {
		pr_info("fp-stage3g: mode 10 reuses the live session\n");
		ret = fp_auth_cycle(qc, fp_live_app);
		fp_sensor_power_off();
		mutex_unlock(&fp_probe_lock);
		return ret;
	}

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

	/* uff_spi through loadFromBuffer; its only send is the stock 408-byte packet below (stage 3h). */
	ret = fp_read_ta(FP_SPI_PATH, FP_SPI_MAX_SIZE, &img, &len, sha);
	if (ret) {
		pr_err("fp-stage3g: no uff_spi image; no TZ call made\n");
		goto out;
	}
	pr_info("fp-stage3g: image %s %zu B sha256=%*phN\n", FP_SPI_PATH, len,
		(int)sizeof(sha), sha);

	ret = fp_load_buffer(qc, FP_SPI_NAME, img, len, &fp_spi_app);
	kvfree(img);
	img = NULL;
	if (ret || fp_spi_app == NULL_QCOMTEE_OBJECT) {
		pr_err("fp-stage3g: \"%s\" not loaded (%d); uff_jv is skipped\n",
		       FP_SPI_NAME, ret);
		goto out;
	}

	/*
	 * Stage 3j: the stock HAL starts the app by name before using it (QSEECom_start_app -> UID 122 op 2,
	 * libQSEEComAPI 0x8d00); the load op's object is a different handle. Use the started object when the
	 * loader returns one, and say which object carries the send.
	 */
	ret = fp_start_app(qc, FP_SPI_NAME, &spi_started);
	if (ret)
		pr_err("fp-stage3g: \"%s\" start failed (%d); sending to the op-1 object\n",
		       FP_SPI_NAME, ret);
	spi_app = spi_started != NULL_QCOMTEE_OBJECT ? spi_started : fp_spi_app;
	pr_info("fp-stage3g: uff_spi send handle=%s object=%#lx\n",
		spi_started != NULL_QCOMTEE_OBJECT ? "start" : "load",
		spi_app->info.qtee_id);
	/*
	 * The stock HAL's last action before this 408-byte block send is FP_IOC_POWER_RESET (0x4f11):
	 * reset asserted, L14B off, on, reset released (HAL 0x491b4; results/fingerprint/2026-12-11-stage3i/
	 * 01-power-sequence.txt §2.3, §3). Keep it in that place; no TA command changes.
	 */
	if (fp_sensor_power_reset()) {
		pr_err("fp-stage3g: power reset did not complete; no uff_spi send made\n");
		goto out;
	}

	/*
	 * Stage 3e's one variable: the stock flow sends its 408-byte init packet to uff_spi before the unload
	 * (Ace 5 FINDINGS.md l.496-502). Log the result and continue either way; the 3d sequence is unchanged.
	 */
	if (fp_send_spi_init(qc, spi_app))
		pr_err("fp-stage3g: uff_spi init packet did not complete; unloading anyway\n");

	/*
	 * The vendor order (Ace 5 fp_loader.c l.641-700): shut the SPI app down on its started object (op 2, not
	 * Object release), then load uff_jv keyed by its app name and start it from the same loader.
	 */
	if (fp_unload(qc, spi_app))
		pr_err("fp-stage3g: uff_spi unload did not complete; continuing\n");
	if (spi_started != NULL_QCOMTEE_OBJECT) {
		qcomtee_object_put(spi_started);
		spi_started = NULL_QCOMTEE_OBJECT;
	}
	qcomtee_object_put(fp_spi_app);
	fp_spi_app = NULL_QCOMTEE_OBJECT;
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
	fp_live_app = jv_app;
	pr_info("fp-stage3g: uff_jv command handle=%s object=%#lx\n",
		jv_started != NULL_QCOMTEE_OBJECT ? "start" : "load",
		jv_app->info.qtee_id);

	/*
	 * H16: the stock HAL's 408-byte module-0 packet, sent to the uff_jv handle as well as uff_spi and before
	 * 2100, carrying the 61,440-byte extra so the 2000 handler's ta_do_fp_init/fp_init lines are captured.
	 * Continue either way: what the TA answers is the measurement, not this send's return.
	 */
	if (!fp_read_init_pkt(&init_pkt)) {
		if (fp_send_jv_init(qc, jv_app, init_pkt))
			pr_err("fp-stage3g: the uff_jv handle did not take INIT(2000); 2100 follows without it\n");
		kfree(init_pkt);
		init_pkt = NULL;
	} else {
		pr_err("fp-stage3g: no init packet for the uff_jv handle; 2100 follows without it\n");
	}

	/*
	 * Stage 3d: send 2100 to the started object (or the logged fallback); only if it answers 0 do the
	 * 62-key replay and INIT follow. H15: 2100 carries the 61,440-byte extra so the TA log lines fp_init
	 * writes here (sensor init, calibration) are captured; stock sends none, so the payload is unchanged.
	 */
	ret = fp_request(qc, jv_app, "INIT_TA_CONFIG(2100)",
			 FP_CMD_INIT_TA_CONFIG, FP_CMD_INIT_TA_CONFIG_LEN, FP_EXTRA_LEN,
			 true, fp_fill_ta_config, NULL, NULL, 0);
	if (ret) {
		pr_err("fp-stage3g: the uff_jv handle refused 2100 (%d); the 62 keys and session are skipped\n",
		       ret);
		goto out;
	}

	/*
	 * M1: the stock HAL's 62 GET_TA_CONFIG requests in capture order, the first (0x31) with no extra and the
	 * other 61 with the 61,440-byte extra. The question is whether the 13 keys that answered 257 without the
	 * extra now answer 0. Every key's payload result is logged, and the 62-key summary at the end.
	 * H13: mode 7 skips this replay so the 2006 failure is not confounded by the replay's heap/config churn.
	 */
	if (mode != 7) {
		u8 reply[FP_CMD_GET_TA_CONFIG_LEN] = { 0 };
		unsigned int nz = 0;
		int status;

		for (i = 0; i < ARRAY_SIZE(fp_ta_config_keys); i++) {
			const struct fp_ta_config_key *key = &fp_ta_config_keys[i];
			u32 extra = i ? FP_EXTRA_LEN : 0;
			char tag[48];

			snprintf(tag, sizeof(tag),
				 "GET_TA_CONFIG(2101) key %#x size %u extra %u",
				 key->key, key->size, extra);
			memset(reply, 0, sizeof(reply));
			ret = fp_request(qc, jv_app, tag, FP_CMD_GET_TA_CONFIG,
					 FP_CMD_GET_TA_CONFIG_LEN, extra, false,
					 fp_fill_ta_config_key, key, reply,
					 sizeof(reply));
			status = ret ? -1 : (int)fp_rd32(reply + FP_QUERY_RESULT);
			if (status)
				nz++;
			if (status)
				pr_info("fp-stage3g: M1 key %#x -> %d\n", key->key,
					status);
		}
		pr_info("fp-stage3g: M1 summary: %u of 62 GET_TA_CONFIG payload results non-zero\n",
			nz);
	} else {
		pr_info("fp-stage3g: M1 62-key replay skipped in mode 7\n");
	}

	/*
	 * Mode 5 (F0785/F0786): the Keymaster session runs with the fingerprint TA already started, because
	 * 0x205's reply is encapsulated to the fpta app named by the TA config property "fpta_name"
	 * (qsee_encapsulate_inter_app_message, TA 0x330): with the sensor TAs down it failed 0xff000ffc.
	 * 0x220e/0x220f did run before; only a 0x205 key continues into the token chain.
	 */
	if (mode == 5) {
		ret = fp_km5_run(qc, km_keys[0], km_shared, &have_shared);
		have_km = !ret;
		if (!have_km) {
			pr_info("fp-stage3g: km5 no key (%d); the fingerprint chain is skipped\n",
				ret);
			if (ret >= 0)
				ret = -EIO;
			goto out;
		}
	}

	/*
	 * Trigger mode: 1 = F0778's zero-token session; 2 = the token order (2005, 2020, 2006) and stop;
	 * 3 = the token order and then the stock per-touch enrol loop (the morning's finger test);
	 * 4 = H1+H2: keymaster64 cmd 0x205, then 2020 with that response and 2006, then one 2007 (H3).
	 * 6 = H9 (F0788): the stock start and 2005, no 2020, 2006 with 32 zero bytes, then a fresh
	 *     2005 and HMAC-SHA256("", token[0..37)) whatever the first answered, then one 2007 if
	 *     either 2006 answered 0.
	 * 7 = H13 (F0792): mode 6's session with no 62-key 2101 replay and one zero-HMAC 2006 only.
	 * 8 = H19 (F0799): mode 6's exact setup and session, then the stock 2007/2004/2003/2008 cycle
	 *     20 times with 2004/2003/2008 logging their TA extra, then 2022/2102 and one ENUMERATE.
	 * 9 = Entry 48: mode 8's exact setup and session, loop up to 40 touches and stop early once the
	 *     2008 TA log reports remain=0 or percentage=100, send SAVE_ENROLL_TEMPLATE(2009), then one
	 *     ENUMERATE. Other touches still send 2022/2102.
	 * 10 = F0827/F0830/F0831: authenticate 2012 -> 2013 -> 2004/2003 -> 2014 (retry index 0,
	 *     TA reply fingerid/study_flag) -> 2015 when match+study -> 2016, then power the sensor off;
	 *     when mode 9 already ran in this boot it reuses the live TA session.
	 */
	if (mode == 4) {
		if (!fp_keymaster_key(qc, km_keys[0]))
			have_km = true;
		else
			pr_err("fp-stage3g: H1: no keymaster key; the invented key is used\n");
	}
	if (mode == 10) {
		ret = fp_session_no2020(qc, jv_app, false, 0, false, true);
		pr_info("fp-stage3g: auth session mode 10 -> %d\n", ret);
	} else if (mode >= 2 && mode <= 9) {
		if (mode == 5 && have_km) {
			ret = fp_session_token(qc, jv_app, false, km_keys[0],
					       have_shared ? km_shared : NULL);
			pr_info("fp-stage3g: token session mode 5 -> %d\n", ret);
		} else if (mode >= 6) {
			ret = fp_session_no2020(qc, jv_app,
						mode == 6 || mode >= 8,
						mode >= 8 ? (mode == 9 ? 40 : 20) : 0,
						mode == 9, false);
			pr_info("fp-stage3g: token session mode %d -> %d\n",
				mode, ret);
		} else {
			ret = fp_session_token(qc, jv_app, mode == 3,
					       have_km ? km_keys[0] : NULL, NULL);
			pr_info("fp-stage3g: token session mode %d -> %d\n",
				mode, ret);
		}
	} else {
		ret = fp_replay_session(qc, jv_app);
		if (ret)
			pr_err("fp-stage3g: the session had a non-zero answer; the log names it\n");
	}

out:
	if (mode == 10)
		fp_sensor_power_off();
	kfree(init_pkt);
	if (jv_started != NULL_QCOMTEE_OBJECT && fp_live_app != jv_started)
		qcomtee_object_put(jv_started);
	if (spi_started != NULL_QCOMTEE_OBJECT)
		qcomtee_object_put(spi_started);
	kvfree(img);
	mutex_unlock(&fp_probe_lock);

	return ret;
}

/*
 * A sysfs trigger, not debugfs: this kernel's debugfs is mounted by systemd after the driver probes, and entries
 * created before that mount stay in the driver's private pinned mount (F0777 replay boot 1: /sys/kernel/debug empty
 * while debugfs reported pre-mount entries). /sys/kernel/fp_probe/probe is visible from userspace at any time.
 */
static ssize_t fp_probe_store(struct kobject *kobj, struct kobj_attribute *attr,
			      const char *buf, size_t count)
{
	int mode = 1, ret;

	if (!count || !fp_probe_qc)
		return -EINVAL;
	if (count >= 2 && buf[0] == '1' && buf[1] == '0')
		mode = 10;
	else if (buf[0] >= '1' && buf[0] <= '9')
		mode = buf[0] - '0';
	pr_info("fp-stage3g: trigger mode %d\n", mode);

	ret = fp_do_sequence(fp_probe_qc, mode);
	return ret < 0 ? ret : count;
}

static struct kobj_attribute fp_probe_attr = __ATTR(probe, 0200, NULL, fp_probe_store);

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
	int ret;

	if (!fp_sensor_driver_registered) {
		ret = platform_driver_register(&fp_sensor_driver);
		if (ret)
			pr_err("fp-stage3g: sensor driver registration failed: %d\n",
			       ret);
		else
			fp_sensor_driver_registered = true;
	}

	fp_probe_qc = qc;
	fp_probe_kobj = kobject_create_and_add("fp_probe", kernel_kobj);
	if (!fp_probe_kobj) {
		pr_err("fp-stage3g: sysfs kobject create failed\n");
		return;
	}
	if (sysfs_create_file(fp_probe_kobj, &fp_probe_attr.attr)) {
		pr_err("fp-stage3g: sysfs file create failed\n");
		kobject_put(fp_probe_kobj);
		fp_probe_kobj = NULL;
	}
}

void qcomtee_fp_probe_exit(void)
{
	qcomtee_object_put(fp_spi_app);
	fp_spi_app = NULL_QCOMTEE_OBJECT;
	if (fp_live_app != NULL_QCOMTEE_OBJECT && fp_live_app != fp_jv_region)
		qcomtee_object_put(fp_live_app);
	fp_live_app = NULL_QCOMTEE_OBJECT;
	qcomtee_object_put(fp_jv_region);
	fp_jv_region = NULL_QCOMTEE_OBJECT;
	if (fp_probe_kobj) {
		kobject_put(fp_probe_kobj);
		fp_probe_kobj = NULL;
	}
	if (fp_sensor_driver_registered) {
		platform_driver_unregister(&fp_sensor_driver);
		fp_sensor_driver_registered = false;
	}
}
