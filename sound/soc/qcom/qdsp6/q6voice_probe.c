// SPDX-License-Identifier: GPL-2.0
/*
 * q6voice_probe.c - does the ADSP expose the voice service (APR service 9, MVM) to the AP?
 *
 * The measurable first step of docs/plans/call-audio.md section 3. Bound to the
 * "qcom,q6voice-probe" GPR child (reg = <9>) under the qcom,gpr node, this driver sends
 * VSS_IVERSION_CMD_GET (0x00011378) to service 9 and, on any answer, the downstream
 * MVM session create VSS_IMVM_CMD_CREATE_FULL_CONTROL_SESSION (0x000110FE, name
 * "default modem voice"). It logs each result as one line. A version response (opcode
 * 0x00011379, result 0) is PASS; a GPR basic-response error or a 5 s timeout is FAIL.
 * No audio, no call, no codec write, no partition write.
 *
 * The parent packet router is GPR (the same transport q6apm uses; the phone's ADSP
 * glink channel is "adsp_apps" with qcom,gpr). An APR fallback is only for a GPR
 * timeout, per the plan; a response with an error status is a measured FAIL, not a
 * reason to switch transports.
 */
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/soc/qcom/apr.h>
#include <linux/wait.h>

#define VSS_IVERSION_CMD_GET			0x00011378u
#define VSS_IMVM_CMD_CREATE_FULL_CONTROL_SESSION	0x000110FEu
#define GPR_BASIC_RSP_RESULT			0x02001005u
#define ADSP_MVM_SERVICE_ID			9
#define SESSION_NAME_LEN			20
#define PROBE_TIMEOUT				(5 * HZ)

struct voice_probe {
	struct device *dev;
	u16 svc_id;
	wait_queue_head_t wait;
	bool got;
	u32 opcode;
	u32 first;
	u32 status;
	int payload_size;
};

static int voice_probe_cb(const struct gpr_resp_pkt *d, void *priv, int op)
{
	struct voice_probe *p = priv;

	p->got = true;
	p->opcode = d->hdr.opcode;
	p->payload_size = d->payload_size;
	p->first = 0;
	p->status = 0;
	if (d->payload_size >= 4)
		memcpy(&p->first, d->payload, 4);
	if (d->payload_size >= 8)
		memcpy(&p->status, d->payload + 4, 4);

	dev_info(p->dev, "q6voice-probe: response opcode=%#x first=%#x status=%#x payload=%d\n",
		 p->opcode, p->first, p->status, p->payload_size);
	wake_up(&p->wait);
	return 0;
}

static int voice_probe_send(struct apr_device *adev, struct voice_probe *p,
			    u32 opcode, const void *payload, size_t len, u32 token)
{
	struct gpr_pkt *pkt;
	int ret;

	pkt = kzalloc(GPR_HDR_SIZE + len, GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;

	pkt->hdr.version = GPR_PKT_VER;
	pkt->hdr.hdr_size = GPR_PKT_HEADER_WORD_SIZE;
	pkt->hdr.pkt_size = GPR_HDR_SIZE + len;
	pkt->hdr.dest_domain = GPR_DOMAIN_ID_ADSP;
	pkt->hdr.src_domain = GPR_DOMAIN_ID_APPS;
	pkt->hdr.src_port = adev->svc.id;
	pkt->hdr.dest_port = adev->svc.id;
	pkt->hdr.token = token;
	pkt->hdr.opcode = opcode;
	if (len)
		memcpy((void *)pkt + GPR_HDR_SIZE, payload, len);

	p->got = false;
	dev_info(p->dev, "q6voice-probe: send opcode=%#x token=%#x size=%u\n",
		 opcode, token, pkt->hdr.pkt_size);
	ret = gpr_send_pkt(adev, pkt);
	kfree(pkt);
	if (ret < 0) {
		dev_err(p->dev, "q6voice-probe: send opcode=%#x failed: %d\n", opcode, ret);
		return ret;
	}

	if (!wait_event_timeout(p->wait, p->got, PROBE_TIMEOUT)) {
		dev_err(p->dev, "q6voice-probe: opcode=%#x NO RESPONSE in %d s\n",
			opcode, PROBE_TIMEOUT / HZ);
		return -ETIMEDOUT;
	}
	return 0;
}

static int voice_probe_probe(struct apr_device *adev)
{
	static const char session_name[SESSION_NAME_LEN] = "default modem voice";
	struct voice_probe *p;
	int ret;

	p = devm_kzalloc(&adev->dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->dev = &adev->dev;
	p->svc_id = adev->svc.id;
	init_waitqueue_head(&p->wait);
	/* apr_device_probe() installs this only after probe returns; a probe-time command
	 * needs it now or the response is dropped. */
	adev->svc.callback = voice_probe_cb;
	adev->svc.priv = p;

	dev_info(p->dev, "q6voice-probe: service %u version=%u\n", adev->svc.id, adev->version);

	ret = voice_probe_send(adev, p, VSS_IVERSION_CMD_GET, NULL, 0, 0x605);
	if (ret) {
		dev_err(p->dev, "q6voice-probe: RESULT FAIL (version: %d)\n", ret);
	} else if (p->opcode == VSS_IVERSION_CMD_GET + 1) {
		dev_info(p->dev, "q6voice-probe: RESULT PASS, version answer payload=%d\n",
			 p->payload_size);
	} else {
		dev_err(p->dev, "q6voice-probe: RESULT FAIL, opcode=%#x status=%#x\n",
			p->opcode, p->status);
	}

	/* The plan's second command: measure whether the MVM accepts a session create. */
	ret = voice_probe_send(adev, p, VSS_IMVM_CMD_CREATE_FULL_CONTROL_SESSION,
			       session_name, sizeof(session_name), 0x606);
	if (ret)
		dev_err(p->dev, "q6voice-probe: create session FAIL (%d)\n", ret);
	else if (p->opcode == GPR_BASIC_RSP_RESULT && p->status == 0)
		dev_info(p->dev, "q6voice-probe: create session ACCEPTED\n");
	else
		dev_err(p->dev, "q6voice-probe: create session FAIL opcode=%#x status=%#x\n",
			p->opcode, p->status);

	return 0;
}

static const struct of_device_id voice_probe_of_match[] = {
	{ .compatible = "qcom,q6voice-probe" },
	{ }
};
MODULE_DEVICE_TABLE(of, voice_probe_of_match);

static struct apr_driver voice_probe_driver = {
	.probe = voice_probe_probe,
	.gpr_callback = voice_probe_cb,
	.driver = {
		.name = "q6voice-probe",
		.of_match_table = voice_probe_of_match,
	},
};

static int __init voice_probe_init(void)
{
	return apr_driver_register(&voice_probe_driver);
}
module_init(voice_probe_init);

static void __exit voice_probe_exit(void)
{
	apr_driver_unregister(&voice_probe_driver);
}
module_exit(voice_probe_exit);

MODULE_DESCRIPTION("Probe the ADSP voice service (APR 9) over GPR");
MODULE_LICENSE("GPL");
