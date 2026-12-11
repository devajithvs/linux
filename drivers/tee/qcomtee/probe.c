// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fingerprint stage 1 probe for the OnePlus Nord 4 (docs/plans/fingerprint-stage1.md).
 *
 * One write to /sys/kernel/debug/qcomtee/probe asks QTEE two questions and logs the raw answers:
 *
 *   1. Does root op 5 (register with credentials, NULL object) return a client env, and does
 *      client env op 0 (open) return an object for UID 122? This runs first: it is the kernel's
 *      own proven object path and the answer the stage depends on.
 *   2. Is the legacy QSEECOM APP_START SMC (fn 0x72000101) implemented? Issued last, because the
 *      raw SMC is the only call here that can wedge TZ and it must not cost answer 1. The call
 *      carries no image, so it can only be answered with a raw return, never with a load.
 *      a0 = ~0 is SMCCC NOT_SUPPORTED.
 *
 * The two invocations are qcomtee_object_get_client_env() and qcomtee_object_get_service() spelled
 * out with qcomtee_object_do_invoke(): those helpers keep the invoke's ret/result to themselves,
 * and this probe exists to record them. The objects, ops and arguments are the same, and the call
 * path is the kernel's own (a NULL credential object is the privileged path in call.c's
 * qcomtee_root_object_check(), which only rejects a userspace object-ref).
 *
 * Nothing here relaxes a credential, writes a partition, or touches persist, userdata or NV/EFS.
 */

#include <linux/arm-smccc.h>
#include <linux/debugfs.h>
#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/tee_core.h>

#include "qcomtee.h"
#include "qcomtee_object.h"

/* Legacy QSEECOM APP_START SMC (32-bit function id). */
#define FP_PROBE_APP_START	0x72000101UL
/* Client env open(uid): the fingerprint TA loader's UID. */
#define FP_PROBE_APP_UID	122

static struct dentry *fp_probe_dir;
/* One write, one TZ contact. */
static DEFINE_MUTEX(fp_probe_lock);

static ssize_t fp_probe_write(struct file *file, const char __user *ubuf,
			      size_t count, loff_t *ppos)
{
	struct qcomtee *qc = file->private_data;
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_object *client_env = NULL_QCOMTEE_OBJECT;
	struct qcomtee_object *service = NULL_QCOMTEE_OBJECT;
	struct qcomtee_arg u[3] = { 0 };
	struct arm_smccc_res res;
	u32 uid = FP_PROBE_APP_UID;
	int ret, result = 0;

	if (!count)
		return -EINVAL;

	mutex_lock(&fp_probe_lock);

	oic = qcomtee_object_invoke_ctx_alloc(qc->ctx);
	if (!oic) {
		pr_err("fp-probe: invoke context alloc failed; 1b skipped\n");
	} else {
		/* 1b step 1: root op 5, register with credentials, NULL credential object. */
		u[0].o = NULL_QCOMTEE_OBJECT;
		u[0].type = QCOMTEE_ARG_TYPE_IO;
		u[1].type = QCOMTEE_ARG_TYPE_OO;
		ret = qcomtee_object_do_invoke(oic, ROOT_QCOMTEE_OBJECT,
					       QCOMTEE_ROOT_OP_REG_WITH_CREDENTIALS,
					       u, &result);
		if (!ret && !result)
			client_env = u[1].o;
		pr_info("fp-probe: client_env ret=%d result=%d object=%#lx\n",
			ret, result,
			client_env == NULL_QCOMTEE_OBJECT ? 0UL :
							    client_env->info.qtee_id);

		/* 1b step 2: client env op 0, open(122). */
		if (client_env != NULL_QCOMTEE_OBJECT) {
			u[0].b.addr = &uid;
			u[0].b.size = sizeof(uid);
			u[0].type = QCOMTEE_ARG_TYPE_IB;
			u[1].type = QCOMTEE_ARG_TYPE_OO;
			result = 0;
			ret = qcomtee_object_do_invoke(oic, client_env,
						       QCOMTEE_CLIENT_ENV_OPEN, u,
						       &result);
			if (!ret && !result)
				service = u[1].o;
			pr_info("fp-probe: open(%u) ret=%d result=%d object=%#lx\n",
				uid, ret, result,
				service == NULL_QCOMTEE_OBJECT ? 0UL :
								 service->info.qtee_id);
		}

		qcomtee_object_put(service);
		qcomtee_object_put(client_env);
		kfree(oic);
	}

	/*
	 * 1a: APP_START with no image, issued last. This raw SMC is the only call here that can
	 * wedge TZ; it must not cost the 1b answer above. Only the raw return is an answer.
	 */
	pr_info("fp-probe: APP_START issuing fn=%#lx\n", FP_PROBE_APP_START);
	arm_smccc_smc(FP_PROBE_APP_START, 0, 0, 0, 0, 0, 0, 0, &res);
	pr_info("fp-probe: APP_START fn=%#lx a0=%#lx a1=%#lx a2=%#lx a3=%#lx%s\n",
		FP_PROBE_APP_START, res.a0, res.a1, res.a2, res.a3,
		(res.a0 == ~0U || res.a0 == ~0UL) ? " (NOT_SUPPORTED)" : "");

	mutex_unlock(&fp_probe_lock);

	return count;
}

static const struct file_operations fp_probe_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = fp_probe_write,
	.llseek = noop_llseek,
};

void qcomtee_fp_probe_init(struct qcomtee *qc)
{
	struct dentry *probe;

	fp_probe_dir = debugfs_create_dir("qcomtee", NULL);
	if (IS_ERR(fp_probe_dir)) {
		pr_err("fp-probe: debugfs dir create failed: %ld\n",
		       PTR_ERR(fp_probe_dir));
		fp_probe_dir = NULL;
		return;
	}
	if (!fp_probe_dir) {
		pr_err("fp-probe: debugfs is unavailable\n");
		return;
	}

	probe = debugfs_create_file("probe", 0200, fp_probe_dir, qc,
				    &fp_probe_fops);
	if (IS_ERR(probe)) {
		pr_err("fp-probe: debugfs file create failed: %ld\n",
		       PTR_ERR(probe));
		debugfs_remove_recursive(fp_probe_dir);
		fp_probe_dir = NULL;
	}
}

void qcomtee_fp_probe_exit(void)
{
	debugfs_remove_recursive(fp_probe_dir);
	fp_probe_dir = NULL;
}
