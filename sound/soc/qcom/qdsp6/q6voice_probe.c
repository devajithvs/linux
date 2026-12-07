// SPDX-License-Identifier: GPL-2.0
/*
 * q6voice_probe.c - does the ADSP expose the voice service (APR service 9, MVM) to the AP?
 *
 * Load-time probe for docs/plans/call-audio.md section 3. Finds q6apm's GPR device (the
 * packet router is already up: the sound card probed), allocates a dynamic GPR port, and
 * sends VSS_IVERSION_CMD_GET (0x00011378) to GPR service 9 on the ADSP domain. Logs the
 * response opcode, status and first payload word, or the send error / timeout. No audio,
 * no call, no codec write, no partition write; the dynamic port is freed at unload.
 *
 * Pass: a response from service 9 (any opcode/version, result 0). A send error or no
 * response within 5 s is a fail; call-audio.md then retries the same question on an APR
 * ("qcom,apr") node before the packet-router route is called dead.
 */
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/soc/qcom/apr.h>
#include <linux/wait.h>

#define VSS_IVERSION_CMD_GET	0x00011378u
#define ADSP_MVM_SERVICE_ID	9
#define PROBE_TIMEOUT		HZ

struct voice_probe {
	struct device *dev;
	wait_queue_head_t wait;
	gpr_port_t *port;
	bool got;
	u32 opcode;
	u32 status;
	u32 payload0;
	int payload_size;
};

static struct voice_probe *vp;

static int voice_probe_cb(const struct gpr_resp_pkt *d, void *priv, int op)
{
	struct voice_probe *p = priv;

	p->got = true;
	p->opcode = d->hdr.opcode;
	p->payload_size = d->payload_size;
	p->payload0 = 0;
	if (d->payload_size >= 4)
		memcpy(&p->payload0, d->payload, 4);
	/* A basic response carries {opcode, status}; a version response carries the version. */
	if (d->payload_size >= 8)
		memcpy(&p->status, d->payload + 4, 4);
	else
		p->status = 0;

	dev_info(p->dev,
		 "q6voice-probe: response opcode=%#x token=%#x payload=%d first=%#x second=%#x\n",
		 d->hdr.opcode, d->hdr.token, d->payload_size, p->payload0, p->status);
	wake_up(&p->wait);
	return 0;
}

static int __init voice_probe_init(void)
{
	struct voice_probe *p;
	struct apr_device *gdev;
	static const u32 ports[] = { 1, 2, 3, 4, ADSP_MVM_SERVICE_ID, 0x7fff };
	struct gpr_pkt *pkt;
	struct device *d;
	int ret, i;

	d = bus_find_device_by_name(&aprbus, NULL, "gprsvc:service:2:1");
	if (!d) {
		pr_err("q6voice-probe: q6apm GPR device not found\n");
		return -ENODEV;
	}

	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p) {
		ret = -ENOMEM;
		goto err_put;
	}
	p->dev = d;
	init_waitqueue_head(&p->wait);
	gdev = to_apr_device(d);

	p->port = gpr_alloc_port(gdev, d, voice_probe_cb, p);
	if (IS_ERR(p->port)) {
		ret = PTR_ERR(p->port);
		dev_err(d, "q6voice-probe: port alloc failed: %d\n", ret);
		goto err_free;
	}

	pkt = kzalloc(GPR_HDR_SIZE, GFP_KERNEL);
	if (!pkt) {
		ret = -ENOMEM;
		goto err_port;
	}
	for (i = 0; i < ARRAY_SIZE(ports); i++) {
		p->got = false;
		p->payload0 = 0;
		p->status = 0;
		pkt->hdr.version = GPR_PKT_VER;
		pkt->hdr.hdr_size = GPR_PKT_HEADER_WORD_SIZE;
		pkt->hdr.pkt_size = GPR_HDR_SIZE;
		pkt->hdr.dest_domain = GPR_DOMAIN_ID_ADSP;
		pkt->hdr.src_domain = GPR_DOMAIN_ID_APPS;
		pkt->hdr.src_port = p->port->id;
		pkt->hdr.dest_port = ports[i];
		pkt->hdr.token = 0x605 + i;
		pkt->hdr.opcode = VSS_IVERSION_CMD_GET;

		dev_info(d, "q6voice-probe: VSS_IVERSION_CMD_GET -> ADSP port %#x (src %#x)\n",
			 ports[i], p->port->id);
		ret = gpr_send_port_pkt(p->port, pkt);
		if (ret < 0) {
			dev_err(d, "q6voice-probe: port %#x send failed: %d\n", ports[i], ret);
			continue;
		}
		if (!wait_event_timeout(p->wait, p->got, PROBE_TIMEOUT)) {
			dev_info(d, "q6voice-probe: port %#x NO RESPONSE in %d s\n",
				 ports[i], PROBE_TIMEOUT / HZ);
			continue;
		}
		dev_info(d, "q6voice-probe: port %#x response opcode=%#x first=%#x status=%#x\n",
			 ports[i], p->opcode, p->payload0, p->status);
	}
	kfree(pkt);
	/* Keep the port allocated while the module is loaded; unload frees it. */
	vp = p;
	return 0;

err_port:
	gpr_free_port(p->port);
err_free:
	kfree(p);
err_put:
	put_device(d);
	return ret;
}

static void __exit voice_probe_exit(void)
{
	if (vp) {
		gpr_free_port(vp->port);
		put_device(vp->dev);
		kfree(vp);
	}
	pr_info("q6voice-probe: unloaded\n");
}

module_init(voice_probe_init);
module_exit(voice_probe_exit);

MODULE_DESCRIPTION("Probe the ADSP voice service (APR 9) over GPR");
MODULE_LICENSE("GPL");
