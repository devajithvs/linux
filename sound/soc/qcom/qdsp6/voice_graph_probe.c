// SPDX-License-Identifier: GPL-2.0
/*
 * voice_graph_probe.c - send the stock RX voice graph to the ADSP as an APM graph open
 *
 * The measurable step of docs/plans/call-audio.md section 3.2. The blob is the stock
 * ODM voice RX graph decoded from acdb_cal.acdb (F0632, scripts/audioreach_voice_graph.py).
 * It goes to the APM (GPR port 1) as APM_CMD_GRAPH_OPEN: out of band in shared memory,
 * the way GSL sends it, or in band as a control. The module logs the GPR response opcode
 * and status, then closes the graph and unmaps. No PCM, no call, no codec and no
 * partition write; the graph is opened and closed in the same load.
 *
 * mode=0  out of band, raw ACDB spf blob (build/voice-topology/voice-rx.spf, 46d9c65c)
 * mode=1  out of band, wire blob (the 4-byte error code ACDB inserts, 93a92fa1)
 * mode=2  out of band, wire blob, one sub-graph (sg=0..4)
 * mode=3  in band, wire blob (control for the out-of-band transport)
 * mode=4  out of band, the complete stock RX open payload (voice-rx.open.spf,
 *         885e6a8a): five sub-graphs + per-block control links + VCPM voice-config
 *         + the SCLU sub-graph connection blob, one APM_CMD_GRAPH_OPEN (F0664)
 * mode=5  transport control only: map the same buffer, APM_CMD_GET_SPF_STATE,
 *         unmap; no graph open, no close
 * mode=6  in band, the complete stock TX open payload (voice-tx.open.spf:
 *         three TX sub-graphs + VCPM config + SCLU connection records)
 * mode=7  in band, RX+TX union in one APM_CMD_GRAPH_OPEN
 *         (voice-rx-tx.open.spf: both GKVs concatenated)
 * mode=8  mode 7 open, then stock VCCD cal as in-band APM_CMD_SET_CFG, then
 *         APM_CMD_GRAPH_PREPARE and APM_CMD_GRAPH_START (all 8 sub-graphs),
 *         then STOP and CLOSE
 * mode=9  the same sequence for the RX graph only (stock's first graph)
 * mode=10 the same sequence for the TX graph only
 * mode=11 out of band, the RX+TX union open + close, with F0670's fix: the
 *         map address carries the q6apm-dais SID word (address | sid << 32)
 * mode=12 out of band, the full RX open (graph=0) or TX open (graph=1),
 *         then the stock cal as OOB SET_CFG (IID 4 VCPM entries filtered;
 *         AR_EBADPARAM 0x2), then close
 * mode=13 out of band, RX and TX as two graphs in stock order: RX opens,
 *         takes the filtered cal, PREPARE and START, then TX does the same
 *         while RX stays open; then both STOP and CLOSE.  Each graph has its
 *         own mapped buffer, as stock's two hostless PCMs do.  After each
 *         open it sets the real VSID (VOICEMMODE1) and TX's channel info,
 *         as stock does, and aborts on the first non-zero APM status.
 *         Before RX prepare it votes the secondary MI2S bit clock exactly
 *         as q6i2s_hw_params does (48k x 2ch x 32, clk_prepare_enable via
 *         q6prm), and releases it after STOP.
 *
 * Modes 0-5 and 11-13 send out of band; F0670's SID fix is what makes the
 * ADSP's first read translate.  Modes 6-10 are in band.  Calibration is the stock VCCD
 * default-CKV parameter list (scripts/audioreach_voice_cal.py); GSL's own
 * transport for it is shared memory, which is why it is converted to
 * APM_CMD_SET_CFG here.
 */
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/wait.h>
#include <linux/err.h>
#include <linux/dma-mapping.h>
#include <linux/clk.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/soc/qcom/apr.h>
#include <linux/debugfs.h>
#include <linux/mutex.h>
#include <linux/uaccess.h>
#include <linux/kstrtox.h>

#include "voice_graph_blob.h"
#include "voice_open_blob.h"
#include "voice_tx_blob.h"
#include "voice_rxtx_blob.h"
#include "voice_cal_blob.h"
#include "voice_vcpm_blob.h"

#define APM_CMD_GRAPH_OPEN			0x01001000
#define APM_CMD_GRAPH_PREPARE			0x01001001
#define APM_CMD_GRAPH_START			0x01001002
#define APM_CMD_GRAPH_STOP			0x01001003
#define APM_CMD_GRAPH_CLOSE			0x01001004
#define APM_CMD_SET_CFG				0x01001006
#define APM_CMD_REGISTER_CFG			0x01001008
#define APM_CMD_DEREGISTER_CFG			0x01001009
#define APM_CMD_SHARED_MEM_MAP_REGIONS		0x0100100C
#define APM_CMD_SHARED_MEM_UNMAP_REGIONS	0x0100100D
#define APM_CMD_GET_SPF_STATE			0x01001021
#define APM_CMD_RSP_SHARED_MEM_MAP_REGIONS	0x02001001
#define APM_CMD_RSP_GET_SPF_STATE		0x02001007
#define GPR_BASIC_RSP_RESULT			0x02001005
#define APM_PARAM_ID_SUB_GRAPH_LIST		0x08001005
#define APM_MODULE_INSTANCE_ID			0x00000001
#define APM_MEMORY_MAP_SHMEM8_4K_POOL		3
#define VCPM_MODULE_INSTANCE_ID			4
#define VCPM_PARAM_ID_VSID			0x080011bc
#define VCPM_PARAM_ID_TX_DEV_PP_CHANNEL_INFO	0x08001310
#define VOICEMMODE1				0x11c05000
#define PARAM_ID_I2S_INTF_CFG			0x08001019
#define PARAM_ID_CODEC_DMA_INTF_CFG		0x08001063
#define PARAM_ID_HW_EP_MF_CFG			0x08001017
#define PARAM_ID_HW_EP_FRAME_SIZE_FACTOR	0x08001018
#define MODULE_IID_I2S_SINK			0x4023
#define MODULE_IID_CODEC_DMA_SOURCE		0x43af
#define APM_SVC_ID				1
#define VG_TIMEOUT				(15 * HZ)
#define VG_BUF_SIZE				8192	/* ALIGN(payload, 4K), mainline convention */
/* One coherent allocation, one map handle: TX graph slot at +0, RX graph
 * slot at +8 K (the addresses every accepted open has used), and the VCPM
 * tables after them.  The APM map is per client token and a second region
 * was never read (F0671, step 83), so every OOB header addresses an offset
 * under this one handle.
 */
#define VG_VCPM_BASE				(2 * VG_BUF_SIZE)
/* TX VSID+channel SET_CFG slot: after the VCPM tables (which end below
 * +38672) and before the 64 KiB map ends.  It is written once both graphs
 * are open, so it never overlaps the TX open payload at +8K.
 */
#define VG_TX_CFG_OFF				(5 * VG_BUF_SIZE)
#define VG_MAP_SIZE				65536
/*
 * In-band per-packet ceiling.  The GLINK TX FIFO is SZ_16K and qcom_glink_tx()
 * rejects hlen + dlen >= tx_pipe->length, but packet_router_send_svc_pkt() uses
 * rpmsg_trysend(), which needs a remote intent at least as large as the packet.
 * On this phone the GPR intents are 4 KiB: a 4,200 B open (RX full, 4,160 B blob)
 * and a 4,272 B SET_CFG (cal 4,232 B) both returned -EBUSY, while 3,744 B opens
 * and a 1,280 B SET_CFG were accepted (step-82 evidence mode6/9/10).  So the
 * binding limit is GPR packet <= 4096 B, i.e. blob <= 4096 - 24 (GPR header) -
 * 16 (apm_cmd_header_t) = 4056 B.  The 16,384 B FIFO is the transport ceiling,
 * not the usable one.
 */
#define VG_INBAND_MAX_BLOB			4056

static int mode = -1;
module_param(mode, int, 0444);
MODULE_PARM_DESC(mode, "-1=daemon (debugfs start/stop, no send), 0=oob raw, 1=oob wire, 2=oob wire one sg, 3=inband wire, 4=oob full stock open, 5=map+GET_SPF_STATE+unmap, 6=inband TX full open, 7=inband RX+TX one open, 8=RX+TX open+cal+prepare+start, 9=RX sequence, 10=TX sequence, 11=OOB RX+TX union, 12=OOB full open+cal, 13=OOB stock order RX then TX open/cal/prepare/start, stop+close both");

static int sg;
module_param(sg, int, 0444);
MODULE_PARM_DESC(sg, "sub-graph index for mode=2");

static int graph;
module_param(graph, int, 0444);
MODULE_PARM_DESC(graph, "mode=12 graph: 0=RX (default), 1=TX");

struct vg_probe {
	struct device *dev;
	gpr_port_t *port;
	wait_queue_head_t wait;
	bool done;
	u32 opcode;
	u32 token;
	u32 w0;
	u32 w1;
	int len;
};

struct vg_cmd_hdr {
	u32 lsw;
	u32 msw;
	u32 handle;
	u32 size;
} __packed;

struct vg_map_cmd {
	u16 pool;
	u16 num_regions;
	u32 flags;
	u32 lsw;
	u32 msw;
	u32 size;
} __packed;

static int vg_graph_status(struct vg_probe *p, u32 opcode, const char *what);

static int vg_cb(const struct gpr_resp_pkt *d, void *priv, int op)
{
	struct vg_probe *p = priv;

	p->opcode = d->hdr.opcode;
	p->token = d->hdr.token;
	p->len = d->payload_size;
	p->w0 = 0;
	p->w1 = 0;
	if (d->payload_size >= 4)
		memcpy(&p->w0, d->payload, 4);
	if (d->payload_size >= 8)
		memcpy(&p->w1, d->payload + 4, 4);
	dev_info(p->dev, "voice-graph-probe: response opcode=%#x token=%#x payload=%d w0=%#x w1=%#x\n",
		 p->opcode, p->token, p->len, p->w0, p->w1);
	p->done = true;
	wake_up(&p->wait);
	return 0;
}

/* Build and send one GPR packet, without waiting for its response.  vg_send()
 * is build + wait; the two halves stay separate so a caller can choose when
 * to wait.
 */
static int vg_send_build(struct vg_probe *p, u32 opcode, u32 token,
			 const void *body, size_t len)
{
	struct gpr_pkt *pkt;
	int size = GPR_HDR_SIZE + len;
	int ret;

	pkt = kzalloc(size, GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;

	pkt->hdr.version = GPR_PKT_VER;
	pkt->hdr.hdr_size = GPR_PKT_HEADER_WORD_SIZE;
	pkt->hdr.pkt_size = size;
	pkt->hdr.dest_domain = GPR_DOMAIN_ID_ADSP;
	pkt->hdr.src_domain = GPR_DOMAIN_ID_APPS;
	pkt->hdr.src_port = p->port->id;
	pkt->hdr.dest_port = APM_SVC_ID;
	pkt->hdr.token = token;
	pkt->hdr.opcode = opcode;
	if (len)
		memcpy(pkt->payload, body, len);

	p->done = false;
	p->w0 = 0;
	p->w1 = 0;
	p->len = 0;
	dev_info(p->dev, "voice-graph-probe: send opcode=%#x token=%#x size=%d\n",
		 opcode, token, size);
	ret = gpr_send_port_pkt(p->port, pkt);
	kfree(pkt);
	if (ret < 0) {
		dev_err(p->dev, "voice-graph-probe: opcode=%#x send failed: %d\n", opcode, ret);
		return ret;
	}
	return 0;
}

static int vg_wait(struct vg_probe *p, u32 opcode)
{
	if (!wait_event_timeout(p->wait, p->done, VG_TIMEOUT)) {
		dev_err(p->dev, "voice-graph-probe: opcode=%#x NO RESPONSE in %d s\n",
			opcode, VG_TIMEOUT / HZ);
		return -ETIMEDOUT;
	}
	return 0;
}

static int vg_send(struct vg_probe *p, u32 opcode, u32 token, const void *body, size_t len)
{
	int ret = vg_send_build(p, opcode, token, body, len);

	return ret ? ret : vg_wait(p, opcode);
}

static int vg_map(struct vg_probe *p, dma_addr_t phys, u32 size, u32 *handle)
{
	struct vg_map_cmd cmd = {
		.pool = APM_MEMORY_MAP_SHMEM8_4K_POOL,
		.num_regions = 1,
		.flags = 0,
		.lsw = lower_32_bits(phys),
		.msw = upper_32_bits(phys),
		.size = size,
	};
	int ret;

	ret = vg_send(p, APM_CMD_SHARED_MEM_MAP_REGIONS, 0x101, &cmd, sizeof(cmd));
	if (ret)
		return ret;

	if (p->opcode != APM_CMD_RSP_SHARED_MEM_MAP_REGIONS) {
		dev_err(p->dev, "voice-graph-probe: map answered %#x, not the map response\n",
			p->opcode);
		return -EPROTO;
	}
	if (!p->w0) {
		dev_err(p->dev, "voice-graph-probe: map returned handle 0\n");
		return -EIO;
	}
	*handle = p->w0;
	dev_info(p->dev, "voice-graph-probe: mapped %pad as handle %#x\n", &phys, *handle);
	return 0;
}

static int vg_unmap(struct vg_probe *p, u32 handle)
{
	return vg_send(p, APM_CMD_SHARED_MEM_UNMAP_REGIONS, 0x105, &handle, sizeof(handle));
}

static int vg_inband_cmd(struct vg_probe *p, u32 opcode, u32 token,
			 const void *body, size_t len, const char *what)
{
	struct vg_cmd_hdr hdr = {
		.size = len,
	};
	u8 *payload;
	int ret;

	if (len > U32_MAX - sizeof(hdr))
		return -E2BIG;

	payload = kmalloc(sizeof(hdr) + len, GFP_KERNEL);
	if (!payload)
		return -ENOMEM;
	memcpy(payload, &hdr, sizeof(hdr));
	memcpy(payload + sizeof(hdr), body, len);

	dev_info(p->dev, "voice-graph-probe: send in-band %s opcode=%#x payload=%zu\n",
		 what, opcode, len);
	ret = vg_send(p, opcode, token, payload, sizeof(hdr) + len);
	kfree(payload);
	return ret;
}

static int vg_graph_open(struct vg_probe *p, bool oob, dma_addr_t phys, u32 handle,
			 const u8 *blob, u32 len)
{
	struct vg_cmd_hdr hdr = {
		.size = len,
	};

	if (oob) {
		hdr.lsw = lower_32_bits(phys);
		hdr.msw = upper_32_bits(phys);
		hdr.handle = handle;
		return vg_send(p, APM_CMD_GRAPH_OPEN, 0x102, &hdr, sizeof(hdr));
	}

	if (len > VG_INBAND_MAX_BLOB) {
		dev_err(p->dev, "voice-graph-probe: payload %u B exceeds the in-band "
			"GPR/GLINK limit %u B\n", len, VG_INBAND_MAX_BLOB);
		return -E2BIG;
	}

	return vg_inband_cmd(p, APM_CMD_GRAPH_OPEN, 0x102, blob, len, "open");
}

static int vg_sg_cmd(struct vg_probe *p, u32 opcode, u32 token,
		     const u32 *sgs, int n, const char *what)
{
	u32 plen = 4 * (1 + n);
	u32 total = 16 + plen; /* apm_module_param_data + sub-graph list */
	u32 *w;
	int ret, status;

	w = kzalloc(total, GFP_KERNEL);
	if (!w)
		return -ENOMEM;

	/* struct apm_module_param_data: miid, param_id, param_size, error_code */
	w[0] = APM_MODULE_INSTANCE_ID;
	w[1] = APM_PARAM_ID_SUB_GRAPH_LIST;
	w[2] = plen;
	w[3] = 0;
	w[4] = n;
	memcpy(&w[5], sgs, n * sizeof(u32));

	ret = vg_inband_cmd(p, opcode, token, w, total, what);
	kfree(w);
	if (ret)
		return ret;

	status = vg_graph_status(p, opcode, what);
	dev_info(p->dev, "voice-graph-probe: %s status %#x\n", what, status);
	return status;
}

/* PREPARE/START/STOP/CLOSE body in the mapped buffer, commanded OOB.  The
 * body is the same apm_module_param_data_t + sub-graph list the in-band path
 * sends; only the transport differs (F0670's SID map makes it translate).
 * buf is the graph's mapped payload and has been read by the open already.
 */
static int vg_oob_sg_cmd(struct vg_probe *p, u8 *buf, dma_addr_t map_addr,
			 u32 handle, u32 opcode, u32 token,
			 const u32 *sgs, int n, const char *what)
{
	u32 plen = 4 * (1 + n);
	u32 total = 16 + plen; /* apm_module_param_data + sub-graph list */
	struct vg_cmd_hdr hdr = {
		.lsw = lower_32_bits(map_addr),
		.msw = upper_32_bits(map_addr),
		.handle = handle,
		.size = total,
	};
	u32 *w = (u32 *)buf;
	int ret, status;

	if (total > VG_BUF_SIZE)
		return -EINVAL;

	w[0] = APM_MODULE_INSTANCE_ID;
	w[1] = APM_PARAM_ID_SUB_GRAPH_LIST;
	w[2] = plen;
	w[3] = 0;
	w[4] = n;
	memcpy(&w[5], sgs, n * sizeof(u32));

	ret = vg_send(p, opcode, token, &hdr, sizeof(hdr));
	if (ret)
		return ret;
	status = vg_graph_status(p, opcode, what);
	dev_info(p->dev, "voice-graph-probe: %s status %#x\n", what, status);
	return status;
}

static int vg_graph_close(struct vg_probe *p, bool oob, dma_addr_t phys, u32 handle,
			  u8 *buf, const u32 *sgs, int n)
{
	u32 plen = 4 * (1 + n);
	u32 total = 16 + plen; /* apm_module_param_data + sub-graph list */
	u8 body[64] = { 0 };
	u32 *w = (u32 *)body;

	if (total > sizeof(body))
		return -EINVAL;

	/* struct apm_module_param_data: miid, param_id, param_size, error_code */
	w[0] = APM_MODULE_INSTANCE_ID;
	w[1] = APM_PARAM_ID_SUB_GRAPH_LIST;
	w[2] = plen;
	w[3] = 0;
	w[4] = n;
	memcpy(&w[5], sgs, n * sizeof(u32));

	if (oob) {
		struct vg_cmd_hdr hdr = {
			.lsw = lower_32_bits(phys),
			.msw = upper_32_bits(phys),
			.handle = handle,
			.size = total,
		};

		memcpy(buf, body, total);
		return vg_send(p, APM_CMD_GRAPH_CLOSE, 0x103, &hdr, sizeof(hdr));
	}

	return vg_sg_cmd(p, APM_CMD_GRAPH_CLOSE, 0x103, sgs, n, "close");
}

static int vg_cal_chunk(struct vg_probe *p, u32 sgid, const u8 *data, u32 len)
{
	size_t off = 0;
	int idx = 0, ret, status;

	while (off < len) {
		size_t clen = 0;

		while (off + clen < len) {
			u32 rsz;
			size_t rl;

			if (off + clen + 16 > len) {
				dev_err(p->dev, "voice-graph-probe: cal sg %#x record "
					"header at %zu runs past %u\n", sgid, off + clen, len);
				return -EINVAL;
			}
			memcpy(&rsz, data + off + clen + 8, sizeof(rsz));
			rl = ALIGN(16 + rsz, 8);
			if (off + clen + rl > len) {
				dev_err(p->dev, "voice-graph-probe: cal sg %#x record at "
					"%zu size %zu runs past %u\n", sgid, off + clen, rl, len);
				return -EINVAL;
			}
			if (clen + rl > VG_INBAND_MAX_BLOB)
				break;
			clen += rl;
		}

		if (!clen) {
			dev_err(p->dev, "voice-graph-probe: cal sg %#x record at %zu "
				"exceeds in-band limit %u\n", sgid, off,
				VG_INBAND_MAX_BLOB);
			return -E2BIG;
		}

		ret = vg_inband_cmd(p, APM_CMD_SET_CFG, 0x120 + idx,
				    data + off, clen, "cal chunk");
		if (ret)
			return ret;
		status = vg_graph_status(p, APM_CMD_SET_CFG, "cal");
		dev_info(p->dev, "voice-graph-probe: CAL sg %#x chunk %d %zu B status %#x\n",
			 sgid, idx, clen, status);
		off += clen;
		idx++;
	}
	return 0;
}

static int vg_dai_sid(struct device *dev)
{
	struct of_phandle_args args;
	int ret;

	ret = of_parse_phandle_with_fixed_args(dev->of_node, "iommus", 1, 0, &args);
	if (ret)
		return -1;
	ret = args.args[0] & 0xF;	/* SID_MASK_DEFAULT, q6apm-dai.c:37 */
	of_node_put(args.np);
	return ret;
}

static int vg_cal_send_oob(struct vg_probe *p, u8 *buf, dma_addr_t map_addr,
			   u32 handle, const u32 *sgs, int n)
{
	int i, j, ret, status;

	for (i = 0; i < VG_CAL_NUM_SG; i++) {
		bool wanted = false;
		u32 src = 0, dst = 0, skipped = 0;
		const u8 *data = vg_cal_sg[i].data;
		u32 len = vg_cal_sg[i].len;

		for (j = 0; j < n; j++)
			if (vg_cal_sg[i].sg_id == sgs[j])
				wanted = true;
		if (!wanted)
			continue;

		/*
		 * The flat record list from ACDB starts with VCPM cal entries
		 * addressed to IID 4 (e.g. 0x080011ae CLK_CTRL).  Those are not
		 * module SET_CFG parameters: GSL sends them inside the VCPM
		 * calibration table (VCPM_PARAM_ID_CAL_TABLE 0x08001163) via
		 * REGISTER_SHARED_CFG.  Sending one as SET_CFG returns
		 * AR_EBADPARAM (0x2, mode 10).  Filter IID 4 out and send the
		 * module parameters; the VCPM table is a separate payload.
		 */
		while (src < len) {
			u32 miid, rsz;
			size_t rl;

			if (src + 16 > len)
				return -EINVAL;
			memcpy(&miid, data + src, sizeof(miid));
			memcpy(&rsz, data + src + 8, sizeof(rsz));
			rl = ALIGN(16 + rsz, 8);
			if (src + rl > len)
				return -EINVAL;
			if (miid == 4) {
				skipped++;
			} else {
				memcpy(buf + dst, data + src, rl);
				dst += rl;
			}
			src += rl;
		}
		if (!dst) {
			dev_info(p->dev, "voice-graph-probe: CAL sg %#x only VCPM "
				 "entries, skipped %u\n", vg_cal_sg[i].sg_id, skipped);
			continue;
		}

		struct vg_cmd_hdr hdr = {
			.lsw = lower_32_bits(map_addr),
			.msw = upper_32_bits(map_addr),
			.handle = handle,
			.size = dst,
		};

		ret = vg_send(p, APM_CMD_SET_CFG, 0x130 + i, &hdr, sizeof(hdr));
		if (ret)
			return ret;
		status = vg_graph_status(p, APM_CMD_SET_CFG, "cal");
		dev_info(p->dev, "voice-graph-probe: CAL OOB sg %#x %u B "
			 "(skipped %u VCPM) status %#x\n",
			 vg_cal_sg[i].sg_id, dst, skipped, status);
		if (status)
			return status;
	}
	return 0;
}

static int vg_cal_send(struct vg_probe *p, const u32 *sgs, int n)
{
	int i, j, ret;

	for (i = 0; i < VG_CAL_NUM_SG; i++) {
		bool wanted = false;

		for (j = 0; j < n; j++)
			if (vg_cal_sg[i].sg_id == sgs[j])
				wanted = true;
		if (!wanted)
			continue;

		ret = vg_cal_chunk(p, vg_cal_sg[i].sg_id,
				   vg_cal_sg[i].data, vg_cal_sg[i].len);
		if (ret)
			return ret;
	}
	return 0;
}

static int vg_open_only(struct vg_probe *p, const u8 *blob, u32 len,
			const u32 *sgs, int n, const char *label)
{
	int ret, status;

	dev_info(p->dev, "voice-graph-probe: %s: in-band open %u B, %d sgs\n",
		 label, len, n);
	ret = vg_graph_open(p, false, 0, 0, blob, len);
	if (ret) {
		dev_err(p->dev, "voice-graph-probe: %s open transport failed: %d\n",
			label, ret);
		return ret;
	}
	status = vg_graph_status(p, APM_CMD_GRAPH_OPEN, "open");
	if (status == 0)
		dev_info(p->dev, "voice-graph-probe: %s OPEN ACCEPTED status 0\n", label);
	else
		dev_info(p->dev, "voice-graph-probe: %s OPEN REJECTED status %#x\n",
			 label, status);

	ret = vg_graph_close(p, false, 0, 0, NULL, sgs, n);
	if (ret)
		dev_err(p->dev, "voice-graph-probe: %s close transport failed: %d\n",
			label, ret);
	return ret ? ret : status;
}

static int vg_open_only_oob(struct vg_probe *p, u8 *buf, dma_addr_t map_addr,
			    u32 handle, const u8 *blob, u32 len,
			    const u32 *sgs, int n, const char *label)
{
	int ret, status;

	dev_info(p->dev, "voice-graph-probe: %s: OOB open %u B at %#llx "
		 "handle %#x, %d sgs\n", label, len,
		 (unsigned long long)map_addr, handle, n);
	memcpy(buf, blob, len);
	ret = vg_graph_open(p, true, map_addr, handle, blob, len);
	if (ret) {
		dev_err(p->dev, "voice-graph-probe: %s open transport failed: %d\n",
			label, ret);
		return ret;
	}
	status = vg_graph_status(p, APM_CMD_GRAPH_OPEN, "open");
	if (status == 0)
		dev_info(p->dev, "voice-graph-probe: %s OPEN ACCEPTED status 0\n", label);
	else
		dev_info(p->dev, "voice-graph-probe: %s OPEN REJECTED status %#x\n",
			 label, status);

	ret = vg_graph_close(p, true, map_addr, handle, buf, sgs, n);
	if (ret)
		dev_err(p->dev, "voice-graph-probe: %s close transport failed: %d\n",
			label, ret);
	else
		dev_info(p->dev, "voice-graph-probe: %s CLOSE status %#x\n", label,
			 vg_graph_status(p, APM_CMD_GRAPH_CLOSE, "close"));
	return ret ? ret : status;
}

static int vg_oob_cal_sequence(struct vg_probe *p, u8 *buf, dma_addr_t map_addr,
			       u32 handle, const u8 *blob, u32 len,
			       const u32 *sgs, int n, const char *label)
{
	int ret, status;

	dev_info(p->dev, "voice-graph-probe: %s: OOB open %u B at %#llx "
		 "handle %#x, then OOB cal (%d sgs)\n", label, len,
		 (unsigned long long)map_addr, handle, n);
	memcpy(buf, blob, len);
	ret = vg_graph_open(p, true, map_addr, handle, blob, len);
	if (ret) {
		dev_err(p->dev, "voice-graph-probe: %s open transport failed: %d\n",
			label, ret);
		return ret;
	}
	status = vg_graph_status(p, APM_CMD_GRAPH_OPEN, "open");
	if (status != 0) {
		dev_info(p->dev, "voice-graph-probe: %s OPEN REJECTED status %#x, "
			 "no cal\n", label, status);
		goto close;
	}
	dev_info(p->dev, "voice-graph-probe: %s OPEN ACCEPTED status 0\n", label);

	ret = vg_cal_send_oob(p, buf, map_addr, handle, sgs, n);
	if (ret)
		dev_err(p->dev, "voice-graph-probe: %s cal transport failed: %d\n",
			label, ret);

close:
	ret = vg_graph_close(p, true, map_addr, handle, buf, sgs, n);
	if (ret)
		dev_err(p->dev, "voice-graph-probe: %s close transport failed: %d\n",
			label, ret);
	else
		dev_info(p->dev, "voice-graph-probe: %s CLOSE status %#x\n", label,
			 vg_graph_status(p, APM_CMD_GRAPH_CLOSE, "close"));
	return ret ? ret : 0;
}

/* Stock sets the real VSID on the graph after open, before cal and start
 * (PAL ConfigSessionAlsaVoice.cpp:945,997; TX also gets its channel info at
 * :1119).  Both records are apm_module_param_data_t addressed to VCPM IID 4,
 * 8-byte padded, in the graph's mapped buffer.
 */
static int vg_vcpm_config_oob(struct vg_probe *p, u8 *buf,
			      dma_addr_t map_addr, u32 handle,
			      u32 vsid, bool tx_channels)
{
	struct vg_cmd_hdr hdr = {
		.lsw = lower_32_bits(map_addr),
		.msw = upper_32_bits(map_addr),
		.handle = handle,
	};
	u32 *w = (u32 *)buf;
	u32 words = 0;
	int ret, status;

	w[0] = VCPM_MODULE_INSTANCE_ID;
	w[1] = VCPM_PARAM_ID_VSID;
	w[2] = 4;
	w[3] = 0;
	w[4] = vsid;
	w[5] = 0;	/* 8-byte pad */
	words = 6;
	if (tx_channels) {
		w[6] = VCPM_MODULE_INSTANCE_ID;
		w[7] = VCPM_PARAM_ID_TX_DEV_PP_CHANNEL_INFO;
		w[8] = 8;
		w[9] = 0;
		w[10] = vsid;
		w[11] = 1;
		words = 12;
	}
	hdr.size = words * 4;

	ret = vg_send(p, APM_CMD_SET_CFG, tx_channels ? 0x140 : 0x13f,
		      &hdr, sizeof(hdr));
	if (ret)
		return ret;
	status = vg_graph_status(p, APM_CMD_SET_CFG,
				 tx_channels ? "TX vcpm cfg" : "RX vcpm cfg");
	dev_info(p->dev, "voice-graph-probe: %s status %#x\n",
		 tx_channels ? "TX vcpm cfg" : "RX vcpm cfg", status);
	return status;
}

/* The endpoint's tagged cal (F0664 section 6): AGM's prepare sends the
 * hardware endpoint's interface configuration; an endpoint with no intf has
 * nothing to start.  One apm_module_param_data record in the graph's own
 * mapped slot, 8-byte padded.
 */
static int vg_ep_intf_cfg_oob(struct vg_probe *p, u8 *buf,
			      dma_addr_t map_addr, u32 handle,
			      u32 iid, u32 pid, const u32 *val, u32 nwords,
			      const char *what)
{
	u32 psize = nwords * 4;
	u32 total = ALIGN(16 + psize, 8);
	struct vg_cmd_hdr hdr = {
		.lsw = lower_32_bits(map_addr),
		.msw = upper_32_bits(map_addr),
		.handle = handle,
		.size = total,
	};
	u32 *w = (u32 *)buf;
	int ret, status;

	w[0] = iid;
	w[1] = pid;
	w[2] = psize;
	w[3] = 0;
	memcpy(&w[4], val, psize);
	memset((u8 *)buf + 16 + psize, 0, total - 16 - psize);

	ret = vg_send(p, APM_CMD_SET_CFG, 0x150 + iid, &hdr, sizeof(hdr));
	if (ret)
		return ret;
	status = vg_graph_status(p, APM_CMD_SET_CFG, what);
	dev_info(p->dev, "voice-graph-probe: %s status %#x\n", what, status);
	return status;
}

/* Stock's own order (call-path.md section 1): RX opens, takes cal, prepares
 * and starts; then TX opens, takes cal, prepares and starts while RX is still
 * open; on call end both stop and close.  Each graph uses its own mapped
 * buffer, like stock's two hostless PCMs, so the TX payload never overwrites
 * the RX one.  A transport failure aborts to cleanup without further sends.
 */
static int vg_oob_stock_sequence(struct vg_probe *p,
				 struct vg_probe *p2,
				 u8 *rx_buf, dma_addr_t rx_map, u32 rx_handle,
				 u8 *tx_buf, dma_addr_t tx_map, u32 tx_handle,
				 struct clk *sec_ibit)
{
	bool rx_open = false, tx_open = false, voted = false;
	int ret = 0, status;

	dev_info(p->dev, "voice-graph-probe: stock order: RX open/cal/prepare/"
		 "start, then TX open/cal/prepare/start, then stop and close both\n");

	memcpy(rx_buf, vg_open_spf, VG_OPEN_LEN);
	ret = vg_graph_open(p, true, rx_map, rx_handle, vg_open_spf, VG_OPEN_LEN);
	if (ret) {
		dev_err(p->dev, "voice-graph-probe: RX open transport failed: %d\n",
			ret);
		return ret;
	}
	status = vg_graph_status(p, APM_CMD_GRAPH_OPEN, "RX open");
	if (status != 0) {
		dev_info(p->dev, "voice-graph-probe: RX OPEN REJECTED status %#x\n",
			 status);
		return 0;
	}
	rx_open = true;
	dev_info(p->dev, "voice-graph-probe: RX OPEN ACCEPTED status 0\n");

	ret = vg_vcpm_config_oob(p, rx_buf, rx_map, rx_handle,
				 VOICEMMODE1, false);
	if (ret) {
		ret = -EIO;
		goto out;
	}

	{
		const u32 i2s_cfg[3] = { 0, 1, 0x00010002 };

		/* I2S_SINK 0x4023: {LPAIF, SECONDARY, SD2, ws internal}. */
		ret = vg_ep_intf_cfg_oob(p, rx_buf, rx_map, rx_handle,
					 MODULE_IID_I2S_SINK,
					 PARAM_ID_I2S_INTF_CFG,
					 i2s_cfg, 3, "RX I2S intf cfg");
		if (ret) {
			ret = -EIO;
			goto out;
		}
	}

	ret = vg_cal_send_oob(p, rx_buf, rx_map, rx_handle,
			      vg_sg_id, VG_NUM_SG);
	if (ret) {
		ret = -EIO;
		goto out;
	}

	/* Exactly q6i2s_hw_params' vote for SECONDARY_MI2S_RX: rate 48k x
	 * 2ch x 32-bit, then clk_prepare_enable, which is q6prm's
	 * REQUEST_HW_RSC for SEC_MI2S_IBIT.  Released after STOP below.
	 */
	if (sec_ibit) {
		ret = clk_set_rate(sec_ibit, 48000 * 2 * 32);
		if (ret) {
			dev_err(p->dev, "voice-graph-probe: sec-mi2s-ibit "
				"set_rate failed: %d\n", ret);
			goto out;
		}
		ret = clk_prepare_enable(sec_ibit);
		if (ret) {
			dev_err(p->dev, "voice-graph-probe: sec-mi2s-ibit "
				"enable failed: %d\n", ret);
			goto out;
		}
		voted = true;
		dev_info(p->dev, "voice-graph-probe: SEC_MI2S_IBIT 3072000 Hz voted\n");
	}

	status = vg_oob_sg_cmd(p, rx_buf, rx_map, rx_handle,
			       APM_CMD_GRAPH_PREPARE, 0x104,
			       vg_sg_id, VG_NUM_SG, "RX prepare");
	if (status != 0) {
		dev_info(p->dev, "voice-graph-probe: RX PREPARE status %#x, "
			 "aborting\n", status);
		ret = -EIO;
		goto out;
	}
	status = vg_oob_sg_cmd(p, rx_buf, rx_map, rx_handle,
			       APM_CMD_GRAPH_START, 0x108,
			       vg_sg_id, VG_NUM_SG, "RX start");
	if (status != 0) {
		dev_info(p->dev, "voice-graph-probe: RX START status %#x, "
			 "aborting\n", status);
		ret = -EIO;
		goto out;
	}
	dev_info(p->dev, "voice-graph-probe: RX GRAPH STARTED status 0\n");

	memcpy(tx_buf, vg_tx_open_spf, VG_TX_OPEN_LEN);
	ret = vg_graph_open(p2, true, tx_map, tx_handle, vg_tx_open_spf,
			    VG_TX_OPEN_LEN);
	if (ret) {
		dev_err(p->dev, "voice-graph-probe: TX open transport failed: %d\n",
			ret);
		goto out;
	}
	status = vg_graph_status(p2, APM_CMD_GRAPH_OPEN, "TX open");
	if (status != 0) {
		dev_info(p->dev, "voice-graph-probe: TX OPEN REJECTED status %#x\n",
			 status);
		goto out;
	}
	tx_open = true;
	dev_info(p->dev, "voice-graph-probe: TX OPEN ACCEPTED status 0\n");

	ret = vg_vcpm_config_oob(p2, tx_buf, tx_map, tx_handle,
				 VOICEMMODE1, true);
	if (ret) {
		ret = -EIO;
		goto out;
	}

	{
		const u32 cdma_cfg[3] = { 1, 4, 0x4 };

		/* CODEC_DMA_SOURCE 0x43af: {LPAIF_RXTX, intf 4, 1ch mask}. */
		ret = vg_ep_intf_cfg_oob(p2, tx_buf, tx_map, tx_handle,
					 MODULE_IID_CODEC_DMA_SOURCE,
					 PARAM_ID_CODEC_DMA_INTF_CFG,
					 cdma_cfg, 3, "TX codec-DMA intf cfg");
		if (ret) {
			ret = -EIO;
			goto out;
		}
	}

	ret = vg_cal_send_oob(p2, tx_buf, tx_map, tx_handle,
			      vg_tx_sg_id, VG_TX_NUM_SG);
	if (ret) {
		ret = -EIO;
		goto out;
	}

	status = vg_oob_sg_cmd(p2, tx_buf, tx_map, tx_handle,
			       APM_CMD_GRAPH_PREPARE, 0x10a,
			       vg_tx_sg_id, VG_TX_NUM_SG, "TX prepare");
	if (status != 0) {
		dev_info(p->dev, "voice-graph-probe: TX PREPARE status %#x, "
			 "aborting\n", status);
		ret = -EIO;
		goto out;
	}
	status = vg_oob_sg_cmd(p2, tx_buf, tx_map, tx_handle,
			       APM_CMD_GRAPH_START, 0x10b,
			       vg_tx_sg_id, VG_TX_NUM_SG, "TX start");
	if (status != 0) {
		dev_info(p->dev, "voice-graph-probe: TX START status %#x, "
			 "aborting\n", status);
		ret = -EIO;
		goto out;
	}
	dev_info(p->dev, "voice-graph-probe: TX GRAPH STARTED status 0\n");

out:
	if (tx_open) {
		vg_oob_sg_cmd(p2, tx_buf, tx_map, tx_handle, APM_CMD_GRAPH_STOP,
			      0x10c, vg_tx_sg_id, VG_TX_NUM_SG, "TX stop");
		vg_oob_sg_cmd(p2, tx_buf, tx_map, tx_handle, APM_CMD_GRAPH_CLOSE,
			      0x10d, vg_tx_sg_id, VG_TX_NUM_SG, "TX close");
	}
	if (rx_open) {
		vg_oob_sg_cmd(p, rx_buf, rx_map, rx_handle, APM_CMD_GRAPH_STOP,
			      0x10e, vg_sg_id, VG_NUM_SG, "RX stop");
		vg_oob_sg_cmd(p, rx_buf, rx_map, rx_handle, APM_CMD_GRAPH_CLOSE,
			      0x10f, vg_sg_id, VG_NUM_SG, "RX close");
	}
	if (voted) {
		clk_disable_unprepare(sec_ibit);
		dev_info(p->dev, "voice-graph-probe: SEC_MI2S_IBIT released\n");
	}
	return ret;
}

static int vg_sequence(struct vg_probe *p, const u8 *blob, u32 len,
		       const u32 *sgs, int n, const char *label)
{
	int ret, status;

	dev_info(p->dev, "voice-graph-probe: %s: open %u B, cal, prepare, start, "
		 "stop, close (%d sgs)\n", label, len, n);
	ret = vg_graph_open(p, false, 0, 0, blob, len);
	if (ret) {
		dev_err(p->dev, "voice-graph-probe: %s open transport failed: %d\n",
			label, ret);
		return ret;
	}
	status = vg_graph_status(p, APM_CMD_GRAPH_OPEN, "open");
	if (status != 0) {
		dev_info(p->dev, "voice-graph-probe: %s OPEN REJECTED status %#x, "
			 "no cal/prepare/start\n", label, status);
		goto close;
	}
	dev_info(p->dev, "voice-graph-probe: %s OPEN ACCEPTED status 0\n", label);

	ret = vg_cal_send(p, sgs, n);
	if (ret) {
		dev_err(p->dev, "voice-graph-probe: %s cal transport failed: %d\n",
			label, ret);
		goto close;
	}

	status = vg_sg_cmd(p, APM_CMD_GRAPH_PREPARE, 0x104, sgs, n, "prepare");
	if (status != 0) {
		dev_info(p->dev, "voice-graph-probe: %s PREPARE status %#x, no start\n",
			 label, status);
		goto close;
	}

	status = vg_sg_cmd(p, APM_CMD_GRAPH_START, 0x108, sgs, n, "start");
	if (status == 0) {
		dev_info(p->dev, "voice-graph-probe: %s GRAPH STARTED status 0\n",
			 label);
		vg_sg_cmd(p, APM_CMD_GRAPH_STOP, 0x109, sgs, n, "stop");
	} else {
		dev_info(p->dev, "voice-graph-probe: %s START status %#x\n",
			 label, status);
	}

close:
	ret = vg_graph_close(p, false, 0, 0, NULL, sgs, n);
	if (ret)
		dev_err(p->dev, "voice-graph-probe: %s close transport failed: %d\n",
			label, ret);
	return ret ? ret : 0;
}

static int vg_graph_status(struct vg_probe *p, u32 opcode, const char *what)
{
	if (p->opcode != GPR_BASIC_RSP_RESULT) {
		dev_err(p->dev, "voice-graph-probe: %s answered opcode=%#x, not a basic response\n",
			what, p->opcode);
		return -EPROTO;
	}
	if (p->w0 != opcode) {
		dev_err(p->dev, "voice-graph-probe: %s basic response for %#x, expected %#x\n",
			what, p->w0, opcode);
		return -EPROTO;
	}
	return (int)p->w1;
}

/* ---- daemon mode: root-only debugfs "start <vsid>" / "stop" ---- */
struct vg_daemon {
	struct vg_probe *p, *p2;
	struct device *gprdev;
	struct platform_device *dai, *bedai;
	u8 *buf;
	dma_addr_t phys;
	dma_addr_t map_addr;
	u32 handle;
	size_t map_size;
	int sid;
	u32 rx_vcpm_reg, tx_vcpm_reg;
	struct clk *clk;
	struct mutex lock;
	bool rx_open, tx_open, voted;
};

static struct vg_daemon vgd;
static struct dentry *vgd_dir;

static size_t vg_vcpm_slot(int i)
{
	size_t off = 0;
	int j;

	for (j = 0; j < i; j++)
		off += vg_vcpm_sg[j].len;
	return off;
}

/* GSL's per-sub-graph persistent calibration transport: the rebuilt VCPM
 * table is in mapped shared memory and APM_CMD_REGISTER_CFG (0x01001008)
 * points the APM at it, before GRAPH_PREPARE (gsl_graph.c:1107-1140).
 * REGISTER_SHARED_CFG (0x0100100A) is the separate global-persistent path,
 * not this table.
 */
static int vg_daemon_cfg_cmd(struct vg_probe *p, u32 opcode, dma_addr_t addr,
			     u32 handle, u32 len, const char *what)
{
	struct vg_cmd_hdr hdr = {
		.lsw = lower_32_bits(addr),
		.msw = upper_32_bits(addr),
		.handle = handle,
		.size = len,
	};
	int ret, status;

	ret = vg_send(p, opcode, opcode + 0x1000, &hdr, sizeof(hdr));
	if (ret)
		return ret;
	status = vg_graph_status(p, opcode, what);
	dev_info(p->dev, "voice-graph: %s %u B status %#x\n", what, len, status);
	return status;
}

static int vg_daemon_register_vcpm(bool rx)
{
	struct vg_probe *p = rx ? vgd.p : vgd.p2;
	const u32 *sgs = rx ? vg_sg_id : vg_tx_sg_id;
	int n = rx ? VG_NUM_SG : VG_TX_NUM_SG;
	u32 *reg = rx ? &vgd.rx_vcpm_reg : &vgd.tx_vcpm_reg;
	int i, j, ret;

	*reg = 0;
	for (i = 0; i < VG_VCPM_NUM_SG; i++) {
		size_t off = VG_VCPM_BASE + vg_vcpm_slot(i);
		dma_addr_t addr = vgd.map_addr + off;
		u32 len = vg_vcpm_sg[i].len;
		bool wanted = false;

		for (j = 0; j < n; j++)
			if (vg_vcpm_sg[i].sg_id == sgs[j])
				wanted = true;
		if (!wanted)
			continue;
		memcpy(vgd.buf + off, vg_vcpm_sg[i].data, len);
		dev_info(p->dev, "voice-graph: VCPM register sg %#010x off +%zu "
			 "addr %#llx len %u\n", vg_vcpm_sg[i].sg_id, off,
			 (unsigned long long)addr, len);
		ret = vg_daemon_cfg_cmd(p, APM_CMD_REGISTER_CFG, addr,
					vgd.handle, len, "VCPM register");
		if (ret)
			return ret;
		*reg |= BIT(i);
	}
	return 0;
}

static void vg_daemon_deregister_vcpm(bool rx)
{
	struct vg_probe *p = rx ? vgd.p : vgd.p2;
	u32 *reg = rx ? &vgd.rx_vcpm_reg : &vgd.tx_vcpm_reg;
	int i;

	for (i = 0; i < VG_VCPM_NUM_SG; i++) {
		if (!(*reg & BIT(i)))
			continue;
		vg_daemon_cfg_cmd(p, APM_CMD_DEREGISTER_CFG,
				  vgd.map_addr + VG_VCPM_BASE + vg_vcpm_slot(i),
				  vgd.handle, vg_vcpm_sg[i].len,
				  "VCPM deregister");
	}
	*reg = 0;
}

/* The map is per session: stock's two hostless PCMs map at start and unmap
 * at the end of the call.  A failed unmap (an outstanding graph open, F0673's
 * 0xa) keeps the handle so the next start can retry; the module exit always
 * tries again.
 */
static int vg_daemon_map_locked(void)
{
	int ret;

	if (vgd.handle)
		return 0;
	ret = vg_map(vgd.p, vgd.map_addr, vgd.map_size, &vgd.handle);
	if (ret) {
		dev_err(vgd.p->dev, "voice-graph: daemon map failed: %d\n", ret);
		return ret;
	}
	return 0;
}

static int vg_daemon_unmap_locked(void)
{
	int ret, status;

	if (!vgd.handle || !vgd.p)
		return 0;
	ret = vg_unmap(vgd.p, vgd.handle);
	if (ret) {
		dev_err(vgd.p->dev, "voice-graph: daemon unmap transport failed: %d\n",
			ret);
		return ret;
	}
	status = vg_graph_status(vgd.p, APM_CMD_SHARED_MEM_UNMAP_REGIONS,
				 "daemon unmap");
	dev_info(vgd.p->dev, "voice-graph: daemon unmap status %#x\n", status);
	if (!status)
		vgd.handle = 0;
	return status;
}

/* A TX failure stops and closes only the TX graph.  RX and the MI2S clock
 * stay up, so the owner still hears the far end (stock's call path keeps the
 * downlink when the uplink fails).
 */
static void vg_daemon_cleanup_tx_locked(void)
{
	if (!vgd.tx_open)
		return;
	vg_oob_sg_cmd(vgd.p2, vgd.buf + VG_BUF_SIZE,
		      vgd.map_addr + VG_BUF_SIZE, vgd.handle,
		      APM_CMD_GRAPH_STOP, 0x10c, vg_tx_sg_id,
		      VG_TX_NUM_SG, "daemon TX stop");
	vg_daemon_deregister_vcpm(false);
	vg_oob_sg_cmd(vgd.p2, vgd.buf + VG_BUF_SIZE,
		      vgd.map_addr + VG_BUF_SIZE, vgd.handle,
		      APM_CMD_GRAPH_CLOSE, 0x10d, vg_tx_sg_id,
		      VG_TX_NUM_SG, "daemon TX close");
	vgd.tx_open = false;
}

static void vg_daemon_cleanup_locked(void)
{
	vg_daemon_cleanup_tx_locked();
	if (vgd.rx_open) {
		vg_oob_sg_cmd(vgd.p, vgd.buf, vgd.map_addr, vgd.handle,
			      APM_CMD_GRAPH_STOP, 0x10e, vg_sg_id,
			      VG_NUM_SG, "daemon RX stop");
		vg_daemon_deregister_vcpm(true);
		vg_oob_sg_cmd(vgd.p, vgd.buf, vgd.map_addr, vgd.handle,
			      APM_CMD_GRAPH_CLOSE, 0x10f, vg_sg_id,
			      VG_NUM_SG, "daemon RX close");
		vgd.rx_open = false;
	}
	if (vgd.voted) {
		clk_disable_unprepare(vgd.clk);
		vgd.voted = false;
		dev_info(vgd.p->dev, "voice-graph: SEC_MI2S_IBIT released\n");
	}
	vg_daemon_unmap_locked();
}

static int vg_daemon_start(u32 vsid)
{
	/* TX-first discriminator (2026-12-10; F0686): the two hostless front
	 * ends still open with the payload's DONT_CARE VSID before any real
	 * VSID is set, but the order is swapped -- TX at +8K first, then RX
	 * at +0, each open waiting for its own basic response.  No SET_CFG is
	 * ever sent while an open is pending.  If TX answers and RX does not,
	 * the deferral is the second voice-call graph, not the TX payload; if
	 * TX does not answer first, the TX graph itself is refused.  After
	 * both opens the real VSID is set on each graph's own client; RX then
	 * takes its I2S endpoint records, registers its VCPM tables, votes the
	 * MI2S clock and starts, and TX runs the same sequence on the
	 * codec-DMA source.  A TX failure stops and closes TX alone, so RX
	 * stays started and the owner still hears the far end.
	 *
	 * A timeout on either open aborts without any VSID config and tears
	 * the already-opened graph down (F0686's fail-closed fallback), so a
	 * pending open never receives a config.
	 */
	u8 *rx_buf = vgd.buf;
	dma_addr_t rx_map;
	u8 *tx_buf = vgd.buf + VG_BUF_SIZE;
	dma_addr_t tx_map;
	const u32 i2s_cfg[3] = { 0, 1, 0x00010002 };
	/* The TX codec-DMA endpoint as the working WCD capture on this phone
	 * uses it: the machine driver's fixup pins TX_CODEC_DMA_TX_3 to
	 * S16_LE at 48 kHz, 2 channels (sc8280xp.c), and the ACDB codec-DMA
	 * tagged cal keys the active-channel mask on the channel count
	 * (2 ch -> 0x6; F0664 section 6).  The 0x4 mask and 32/24-bit
	 * formats were I2S/generic-mic values; the TX endpoint is not I2S.
	 */
	const u32 cdma_cfg[3] = { 1, 4, 0x6 };
	const u32 ep_mf_tx[3] = { 48000, (2 << 16) | 16, 1 };
	/* RX I2S media format, mainline's DAI prepare values:
	 * 48 kHz, 32-bit, 2 channels, FIXED_POINT, frame size factor 1.
	 */
	const u32 ep_mf[3] = { 48000, (2 << 16) | 32, 1 };
	const u32 ep_fs[1] = { 1 };
	int ret = 0, status, tx_err = 0;
	bool tx_ok = true;

	if (!vsid)
		return -EINVAL;
	mutex_lock(&vgd.lock);
	if (vgd.rx_open || vgd.tx_open) {
		ret = -EBUSY;
		goto out;
	}

	ret = vg_daemon_map_locked();
	if (ret)
		goto out;
	rx_map = vgd.map_addr;
	tx_map = vgd.map_addr + VG_BUF_SIZE;

	/* ---- TX: the first graph in this build's order, DONT_CARE ---- */
	memcpy(tx_buf, vg_tx_open_spf, VG_TX_OPEN_LEN);
	ret = vg_graph_open(vgd.p2, true, tx_map, vgd.handle, vg_tx_open_spf,
			    VG_TX_OPEN_LEN);
	if (ret == -ETIMEDOUT) {
		/* The open is still pending in the APM.  Sending any VSID
		 * SET_CFG now would reach the VCPM proxy merge with a manager
		 * whose list is still NULL -- the F0680 null write.  Send no
		 * SET_CFG at all and fail closed.
		 */
		dev_err(vgd.p2->dev,
			"voice-graph: TX open unanswered; aborting start without any VSID config\n");
		ret = -ETIMEDOUT;
		vg_daemon_cleanup_locked();
		goto out;
	}
	if (ret) {
		dev_err(vgd.p2->dev, "voice-graph: daemon TX open transport failed: %d; RX continues\n",
			ret);
		tx_err = ret;
		tx_ok = false;
	} else {
		status = vg_graph_status(vgd.p2, APM_CMD_GRAPH_OPEN, "daemon TX open");
		if (status) {
			dev_err(vgd.p2->dev, "voice-graph: daemon TX open APM status %#x; RX continues\n",
				status);
			tx_err = -EIO;
			tx_ok = false;
		} else {
			vgd.tx_open = true;
			dev_info(vgd.p->dev, "voice-graph: TX OPEN ACCEPTED status 0\n");
		}
	}

	/* ---- RX: the second graph, synchronous with DONT_CARE ---- */
	memcpy(rx_buf, vg_open_spf, VG_OPEN_LEN);
	ret = vg_graph_open(vgd.p, true, rx_map, vgd.handle, vg_open_spf,
			    VG_OPEN_LEN);
	if (ret == -ETIMEDOUT) {
		dev_err(vgd.p->dev,
			"voice-graph: RX open unanswered; aborting start without any VSID config\n");
		ret = -ETIMEDOUT;
		vg_daemon_cleanup_locked();
		goto out;
	}
	if (ret) {
		dev_err(vgd.p->dev, "voice-graph: daemon RX open transport failed: %d\n",
			ret);
		goto fail_rx;
	}
	status = vg_graph_status(vgd.p, APM_CMD_GRAPH_OPEN, "daemon RX open");
	if (status) {
		dev_err(vgd.p->dev, "voice-graph: daemon RX open APM status %#x\n",
			status);
		ret = -EIO;
		goto fail_rx;
	}
	vgd.rx_open = true;
	dev_info(vgd.p->dev, "voice-graph: RX OPEN ACCEPTED status 0 (vsid %#x)\n",
		 vsid);

	/* Both graphs exist: set the real VSID on each graph's own client. */
	ret = vg_vcpm_config_oob(vgd.p, rx_buf, rx_map, vgd.handle, vsid, false);
	if (ret) {
		dev_err(vgd.p->dev, "voice-graph: daemon RX vcpm cfg failed: %d\n",
			ret);
		ret = -EIO;
		goto fail_rx;
	}
	if (tx_ok) {
		ret = vg_vcpm_config_oob(vgd.p2, vgd.buf + VG_TX_CFG_OFF,
					 vgd.map_addr + VG_TX_CFG_OFF, vgd.handle,
					 vsid, true);
		if (ret) {
			dev_err(vgd.p2->dev, "voice-graph: daemon TX vcpm cfg failed: %d; closing TX, RX continues\n",
				ret);
			vg_daemon_cleanup_tx_locked();
			tx_err = -EIO;
			tx_ok = false;
		}
	}

	/* ---- RX: records, VCPM tables, clock, PREPARE, START ---- */
	ret = vg_ep_intf_cfg_oob(vgd.p, rx_buf, rx_map, vgd.handle,
				 MODULE_IID_I2S_SINK, PARAM_ID_I2S_INTF_CFG,
				 i2s_cfg, 3, "daemon RX I2S intf cfg");
	if (ret) {
		dev_err(vgd.p->dev, "voice-graph: daemon RX I2S intf cfg failed: %d\n",
			ret);
		ret = -EIO;
		goto fail_rx;
	}
	ret = vg_ep_intf_cfg_oob(vgd.p, rx_buf, rx_map, vgd.handle,
				 MODULE_IID_I2S_SINK, PARAM_ID_HW_EP_MF_CFG,
				 ep_mf, 3, "daemon RX I2S hw-ep mf");
	if (ret) {
		dev_err(vgd.p->dev, "voice-graph: daemon RX I2S hw-ep mf failed: %d\n",
			ret);
		ret = -EIO;
		goto fail_rx;
	}
	ret = vg_ep_intf_cfg_oob(vgd.p, rx_buf, rx_map, vgd.handle,
				 MODULE_IID_I2S_SINK,
				 PARAM_ID_HW_EP_FRAME_SIZE_FACTOR,
				 ep_fs, 1, "daemon RX I2S frame size factor");
	if (ret) {
		dev_err(vgd.p->dev, "voice-graph: daemon RX I2S frame size factor failed: %d\n",
			ret);
		ret = -EIO;
		goto fail_rx;
	}
	ret = vg_daemon_register_vcpm(true);
	if (ret) {
		dev_err(vgd.p->dev, "voice-graph: daemon RX VCPM register failed: %d\n",
			ret);
		ret = -EIO;
		goto fail_rx;
	}
	ret = clk_set_rate(vgd.clk, 48000 * 2 * 32);
	if (ret) {
		dev_err(vgd.p->dev, "voice-graph: daemon RX clk_set_rate failed: %d\n",
			ret);
		goto fail_rx;
	}
	ret = clk_prepare_enable(vgd.clk);
	if (ret) {
		dev_err(vgd.p->dev, "voice-graph: daemon RX clk_prepare_enable failed: %d\n",
			ret);
		goto fail_rx;
	}
	vgd.voted = true;
	dev_info(vgd.p->dev, "voice-graph: SEC_MI2S_IBIT 3072000 Hz voted\n");

	status = vg_oob_sg_cmd(vgd.p, rx_buf, rx_map, vgd.handle,
			       APM_CMD_GRAPH_PREPARE, 0x104, vg_sg_id,
			       VG_NUM_SG, "daemon RX prepare");
	if (status) {
		dev_err(vgd.p->dev, "voice-graph: daemon RX prepare APM status %#x\n",
			status);
		ret = -EIO;
		goto fail_rx;
	}
	status = vg_oob_sg_cmd(vgd.p, rx_buf, rx_map, vgd.handle,
			       APM_CMD_GRAPH_START, 0x108, vg_sg_id,
			       VG_NUM_SG, "daemon RX start");
	if (status) {
		dev_err(vgd.p->dev, "voice-graph: daemon RX start APM status %#x\n",
			status);
		ret = -EIO;
		goto fail_rx;
	}
	dev_info(vgd.p->dev, "voice-graph: RX GRAPH STARTED status 0\n");

	/* ---- TX half: opened and VSID-configured above ---- */
	if (!tx_ok) {
		ret = tx_err;
		goto fail_tx;
	}
	ret = vg_ep_intf_cfg_oob(vgd.p2, tx_buf, tx_map, vgd.handle,
				 MODULE_IID_CODEC_DMA_SOURCE,
				 PARAM_ID_CODEC_DMA_INTF_CFG, cdma_cfg, 3,
				 "daemon TX codec-DMA intf cfg");
	if (ret) {
		dev_err(vgd.p->dev, "voice-graph: daemon TX codec-DMA intf cfg failed: %d\n",
			ret);
		ret = -EIO;
		goto fail_tx;
	}
	ret = vg_ep_intf_cfg_oob(vgd.p2, tx_buf, tx_map, vgd.handle,
				 MODULE_IID_CODEC_DMA_SOURCE,
				 PARAM_ID_HW_EP_MF_CFG, ep_mf_tx, 3,
				 "daemon TX hw-ep mf");
	if (ret) {
		dev_err(vgd.p->dev, "voice-graph: daemon TX hw-ep mf failed: %d\n",
			ret);
		ret = -EIO;
		goto fail_tx;
	}
	ret = vg_ep_intf_cfg_oob(vgd.p2, tx_buf, tx_map, vgd.handle,
				 MODULE_IID_CODEC_DMA_SOURCE,
				 PARAM_ID_HW_EP_FRAME_SIZE_FACTOR, ep_fs, 1,
				 "daemon TX frame size factor");
	if (ret) {
		dev_err(vgd.p->dev, "voice-graph: daemon TX frame size factor failed: %d\n",
			ret);
		ret = -EIO;
		goto fail_tx;
	}
	ret = vg_daemon_register_vcpm(false);
	if (ret) {
		dev_err(vgd.p->dev, "voice-graph: daemon TX VCPM register failed: %d\n",
			ret);
		ret = -EIO;
		goto fail_tx;
	}
	status = vg_oob_sg_cmd(vgd.p2, tx_buf, tx_map, vgd.handle,
			       APM_CMD_GRAPH_PREPARE, 0x10a, vg_tx_sg_id,
			       VG_TX_NUM_SG, "daemon TX prepare");
	if (status) {
		dev_err(vgd.p->dev, "voice-graph: daemon TX prepare APM status %#x; RX left running\n",
			status);
		ret = -EIO;
		goto fail_tx;
	}
	status = vg_oob_sg_cmd(vgd.p2, tx_buf, tx_map, vgd.handle,
			       APM_CMD_GRAPH_START, 0x10b, vg_tx_sg_id,
			       VG_TX_NUM_SG, "daemon TX start");
	if (status) {
		dev_err(vgd.p->dev, "voice-graph: daemon TX start APM status %#x; RX left running\n",
			status);
		ret = -EIO;
		goto fail_tx;
	}
	dev_info(vgd.p->dev, "voice-graph: TX GRAPH STARTED status 0\n");
	ret = 0;
	goto out;

fail_tx:
	vg_daemon_cleanup_tx_locked();
	dev_err(vgd.p->dev, "voice-graph: TX failed; RX stays STARTED so the far end is still audible\n");
	goto out;

fail_rx:
	dev_err(vgd.p->dev, "voice-graph: RX failed; tearing down\n");
	vg_daemon_cleanup_locked();
out:
	mutex_unlock(&vgd.lock);
	return ret;
}

static int vg_daemon_stop(void)
{
	mutex_lock(&vgd.lock);
	if (!vgd.rx_open && !vgd.tx_open && !vgd.voted) {
		dev_info(vgd.p->dev, "voice-graph: stop: nothing active\n");
	} else {
		vg_daemon_cleanup_locked();
		dev_info(vgd.p->dev, "voice-graph: stopped\n");
	}
	mutex_unlock(&vgd.lock);
	return 0;
}

static ssize_t vg_daemon_write(struct file *f, const char __user *ubuf,
			       size_t len, loff_t *off)
{
	char kbuf[64];
	u32 vsid;
	int ret;

	if (len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, ubuf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	if (!strncmp(kbuf, "start ", 6)) {
		ret = kstrtou32(kbuf + 6, 16, &vsid);
		if (ret || !vsid)
			return -EINVAL;
		ret = vg_daemon_start(vsid);
		return ret ? ret : len;
	}
	if (!strncmp(kbuf, "stop", 4)) {
		ret = vg_daemon_stop();
		return ret ? ret : len;
	}
	return -EINVAL;
}

static const struct file_operations vg_daemon_fops = {
	.owner = THIS_MODULE,
	.write = vg_daemon_write,
};

static int vg_daemon_init(void)
{
	struct device_node *np;
	int sid, ret;

	BUILD_BUG_ON(VG_VCPM_BASE + VG_VCPM_TOTAL > VG_MAP_SIZE);

	vgd.gprdev = bus_find_device_by_name(&aprbus, NULL, "gprsvc:service:2:1");
	if (!vgd.gprdev) {
		pr_err("voice-graph: q6apm GPR device not found\n");
		return -ENODEV;
	}
	vgd.p = kzalloc(sizeof(*vgd.p), GFP_KERNEL);
	if (!vgd.p) {
		ret = -ENOMEM;
		goto err_gpr;
	}
	vgd.p->dev = vgd.gprdev;
	init_waitqueue_head(&vgd.p->wait);
	vgd.p->port = gpr_alloc_port(to_apr_device(vgd.gprdev), vgd.gprdev,
				     vg_cb, vgd.p);
	if (IS_ERR(vgd.p->port)) {
		ret = PTR_ERR(vgd.p->port);
		goto err_p;
	}
	vgd.p2 = kzalloc(sizeof(*vgd.p2), GFP_KERNEL);
	if (!vgd.p2) {
		ret = -ENOMEM;
		goto err_p;
	}
	vgd.p2->dev = vgd.gprdev;
	init_waitqueue_head(&vgd.p2->wait);
	vgd.p2->port = gpr_alloc_port(to_apr_device(vgd.gprdev), vgd.gprdev,
				      vg_cb, vgd.p2);
	if (IS_ERR(vgd.p2->port)) {
		ret = PTR_ERR(vgd.p2->port);
		goto err_p2;
	}

	np = of_find_compatible_node(NULL, NULL, "qcom,q6apm-dais");
	vgd.dai = np ? of_find_device_by_node(np) : NULL;
	of_node_put(np);
	if (!vgd.dai) {
		ret = -ENODEV;
		goto err_p2;
	}
	vgd.map_size = VG_MAP_SIZE;
	vgd.buf = dma_alloc_coherent(&vgd.dai->dev, vgd.map_size, &vgd.phys,
				     GFP_KERNEL);
	if (!vgd.buf) {
		ret = -ENOMEM;
		goto err_dai;
	}
	sid = vg_dai_sid(&vgd.dai->dev);
	vgd.sid = sid;
	vgd.map_addr = (u64)vgd.phys;
	if (sid >= 0)
		vgd.map_addr |= (u64)sid << 32;
	/* The map is made per call in vg_daemon_start() and released by
	 * vg_daemon_cleanup_locked(), like stock's per-session hostless PCMs.
	 */

	np = of_find_compatible_node(NULL, NULL, "qcom,q6apm-lpass-dais");
	vgd.bedai = np ? of_find_device_by_node(np) : NULL;
	of_node_put(np);
	if (!vgd.bedai) {
		ret = -ENODEV;
		goto err_buf;
	}
	vgd.clk = clk_get(&vgd.bedai->dev, "sec-mi2s-ibit");
	if (IS_ERR(vgd.clk)) {
		ret = PTR_ERR(vgd.clk);
		vgd.clk = NULL;
		goto err_bedai;
	}

	mutex_init(&vgd.lock);
	vgd_dir = debugfs_create_dir("voice_graph_probe", NULL);
	if (IS_ERR_OR_NULL(vgd_dir)) {
		ret = vgd_dir ? PTR_ERR(vgd_dir) : -ENOMEM;
		vgd_dir = NULL;
		goto err_clk;
	}
	debugfs_create_file("control", 0600, vgd_dir, NULL, &vg_daemon_fops);

	dev_info(vgd.p->dev, "voice-graph: daemon ready: map base %#llx size %zu "
		 "sid %d; RX slot +0 %#llx, TX slot +%d %#llx, tables +%d "
		 "(%d SGs, %lu B); map/unmap per start/stop; control "
		 "/sys/kernel/debug/voice_graph_probe/control\n",
		 (unsigned long long)vgd.map_addr, vgd.map_size, sid,
		 (unsigned long long)vgd.map_addr, VG_BUF_SIZE,
		 (unsigned long long)(vgd.map_addr + VG_BUF_SIZE), VG_VCPM_BASE,
		 VG_VCPM_NUM_SG, VG_VCPM_TOTAL);
	return 0;

err_clk:
	clk_put(vgd.clk);
	vgd.clk = NULL;
err_bedai:
	if (vgd.bedai)
		put_device(&vgd.bedai->dev);
	vgd.bedai = NULL;
err_buf:
	dma_free_coherent(&vgd.dai->dev, vgd.map_size, vgd.buf, vgd.phys);
	vgd.buf = NULL;
err_dai:
	put_device(&vgd.dai->dev);
	vgd.dai = NULL;
err_p2:
	if (!IS_ERR_OR_NULL(vgd.p2->port))
		gpr_free_port(vgd.p2->port);
	kfree(vgd.p2);
	vgd.p2 = NULL;
err_p:
	gpr_free_port(vgd.p->port);
	kfree(vgd.p);
	vgd.p = NULL;
err_gpr:
	put_device(vgd.gprdev);
	vgd.gprdev = NULL;
	return ret;
}

static void vg_daemon_exit(void)
{
	int status = 0;

	if (vgd_dir) {
		debugfs_remove_recursive(vgd_dir);
		vgd_dir = NULL;
	}
	if (vgd.p) {
		mutex_lock(&vgd.lock);
		vg_daemon_cleanup_locked();
		mutex_unlock(&vgd.lock);
	}
	if (vgd.handle && vgd.p) {
		vg_unmap(vgd.p, vgd.handle);
		status = vg_graph_status(vgd.p, APM_CMD_SHARED_MEM_UNMAP_REGIONS,
					"daemon unmap");
		dev_info(vgd.p->dev, "voice-graph: daemon unmap status %#x\n",
			 status);
	}
	if (vgd.buf)
		dma_free_coherent(&vgd.dai->dev, vgd.map_size, vgd.buf, vgd.phys);
	if (vgd.clk)
		clk_put(vgd.clk);
	if (vgd.bedai)
		put_device(&vgd.bedai->dev);
	if (vgd.dai)
		put_device(&vgd.dai->dev);
	if (vgd.p2) {
		if (!IS_ERR_OR_NULL(vgd.p2->port))
			gpr_free_port(vgd.p2->port);
		kfree(vgd.p2);
	}
	if (vgd.p) {
		if (!IS_ERR_OR_NULL(vgd.p->port))
			gpr_free_port(vgd.p->port);
		kfree(vgd.p);
	}
	if (vgd.gprdev)
		put_device(vgd.gprdev);
	memset(&vgd, 0, sizeof(vgd));
}

static int __init vg_init(void)
{
	struct vg_probe *p = NULL, *p2 = NULL;
	struct platform_device *dai = NULL, *bedai = NULL;
	struct clk *sec_ibit = NULL;
	struct device_node *np;
	struct device *gprdev;
	u8 *buf = NULL;
	size_t map_size = VG_BUF_SIZE;
	dma_addr_t phys = 0;
	dma_addr_t map_addr = 0;
	int sid = -1;
	u32 handle = 0;
	u32 sgs_buf[VG_RXTX_NUM_SG];
	const u32 *sgs = sgs_buf;
	const u8 *blob;
	u32 len;
	bool oob;
	int nsg, i, ret, status;

	if (mode < -1 || mode > 13)
		return -EINVAL;
	if (mode == 2 && (sg < 0 || sg >= VG_NUM_SG))
		return -EINVAL;
	if (mode == 12 && (graph < 0 || graph > 1))
		return -EINVAL;
	if (mode < 0)
		return vg_daemon_init();

	gprdev = bus_find_device_by_name(&aprbus, NULL, "gprsvc:service:2:1");
	if (!gprdev) {
		pr_err("voice-graph-probe: q6apm GPR device not found\n");
		return -ENODEV;
	}

	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p) {
		ret = -ENOMEM;
		goto out_put;
	}
	p->dev = gprdev;
	init_waitqueue_head(&p->wait);
	p->port = gpr_alloc_port(to_apr_device(gprdev), gprdev, vg_cb, p);
	if (IS_ERR(p->port)) {
		ret = PTR_ERR(p->port);
		goto out_free;
	}
	if (mode == 13) {
		/* Mainline gives every graph its own GPR port (q6apm.c:767);
		 * the APM ties a graph to the client port, so TX must not
		 * reuse RX's.
		 */
		p2 = kzalloc(sizeof(*p2), GFP_KERNEL);
		if (!p2) {
			ret = -ENOMEM;
			goto out_port;
		}
		p2->dev = gprdev;
		init_waitqueue_head(&p2->wait);
		p2->port = gpr_alloc_port(to_apr_device(gprdev), gprdev,
					  vg_cb, p2);
		if (IS_ERR(p2->port)) {
			ret = PTR_ERR(p2->port);
			goto out_p2;
		}
		/* The DAI's own clock: q6i2s_hw_params votes it at 48k x 2ch
		 * x 32-bit; the clock provider is q6prm (LPASS_CLK_ID_
		 * SEC_MI2S_IBIT, COUPLE_NO).
		 */
		np = of_find_compatible_node(NULL, NULL, "qcom,q6apm-lpass-dais");
		bedai = np ? of_find_device_by_node(np) : NULL;
		of_node_put(np);
		if (!bedai) {
			dev_err(p->dev, "voice-graph-probe: bedais device not found\n");
			ret = -ENODEV;
			goto out_p2;
		}
		sec_ibit = clk_get(&bedai->dev, "sec-mi2s-ibit");
		if (IS_ERR(sec_ibit)) {
			ret = PTR_ERR(sec_ibit);
			sec_ibit = NULL;
			dev_err(p->dev, "voice-graph-probe: sec-mi2s-ibit missing\n");
			goto out_bedai;
		}
	}

	switch (mode) {
	case 0:
		blob = vg_raw_spf;
		len = VG_RAW_LEN;
		nsg = VG_NUM_SG;
		for (i = 0; i < nsg; i++)
			sgs_buf[i] = vg_sg_id[i];
		break;
	case 2:
		blob = vg_wire_spf + vg_wire_off[sg];
		len = vg_wire_len[sg];
		nsg = 1;
		sgs_buf[0] = vg_sg_id[sg];
		break;
	case 3:
		blob = vg_wire_spf;
		len = VG_WIRE_LEN;
		nsg = VG_NUM_SG;
		for (i = 0; i < nsg; i++)
			sgs_buf[i] = vg_sg_id[i];
		break;
	case 4:
	case 5:
		blob = vg_open_spf;
		len = VG_OPEN_LEN;
		nsg = VG_NUM_SG;
		for (i = 0; i < nsg; i++)
			sgs_buf[i] = vg_sg_id[i];
		break;
	case 6:
	case 10:
		blob = vg_tx_open_spf;
		len = VG_TX_OPEN_LEN;
		nsg = VG_TX_NUM_SG;
		sgs = vg_tx_sg_id;
		break;
	case 7:
	case 8:
		blob = vg_rxtx_open_spf;
		len = VG_RXTX_OPEN_LEN;
		nsg = VG_RXTX_NUM_SG;
		sgs = vg_rxtx_sg_id;
		break;
	case 9:
		/*
		 * The 4,160 B full RX open exceeds the 4,056 B in-band limit
		 * (4,200 B packet -> -EBUSY), so the sequence uses the 3,696 B
		 * wire blob F0669 already got accepted.  It carries the five
		 * sub-graphs and per-block control links, not the 464 B SCLU
		 * cross-sub-graph records; those need OOB (F0670's fix) or a
		 * smaller payload.
		 */
		blob = vg_wire_spf;
		len = VG_WIRE_LEN;
		nsg = VG_NUM_SG;
		sgs = vg_sg_id;
		break;
	case 11:
		blob = vg_rxtx_open_spf;
		len = VG_RXTX_OPEN_LEN;
		nsg = VG_RXTX_NUM_SG;
		sgs = vg_rxtx_sg_id;
		break;
	case 12:
		if (graph == 1) {
			blob = vg_tx_open_spf;
			len = VG_TX_OPEN_LEN;
			nsg = VG_TX_NUM_SG;
			sgs = vg_tx_sg_id;
		} else {
			blob = vg_open_spf;
			len = VG_OPEN_LEN;
			nsg = VG_NUM_SG;
			sgs = vg_sg_id;
		}
		break;
	case 13:
		/* RX first for the map line; both graphs run in the dispatch. */
		blob = vg_open_spf;
		len = VG_OPEN_LEN;
		nsg = VG_NUM_SG;
		sgs = vg_sg_id;
		break;
	default: /* mode 1 */
		blob = vg_wire_spf;
		len = VG_WIRE_LEN;
		nsg = VG_NUM_SG;
		for (i = 0; i < nsg; i++)
			sgs_buf[i] = vg_sg_id[i];
		break;
	}

	oob = (mode <= 5 && mode != 3) || mode == 11 || mode == 12 || mode == 13;
	if (oob) {
		np = of_find_compatible_node(NULL, NULL, "qcom,q6apm-dais");
		if (!np) {
			dev_err(p->dev, "voice-graph-probe: q6apm-dais node not found\n");
			ret = -ENODEV;
			goto out_port;
		}
		dai = of_find_device_by_node(np);
		of_node_put(np);
		if (!dai) {
			dev_err(p->dev, "voice-graph-probe: q6apm-dais device not found\n");
			ret = -ENODEV;
			goto out_port;
		}
		if (mode == 13)
			map_size = 2 * VG_BUF_SIZE;
		buf = dma_alloc_coherent(&dai->dev, map_size, &phys, GFP_KERNEL);
		if (!buf) {
			dev_err(p->dev, "voice-graph-probe: dma_alloc_coherent failed\n");
			ret = -ENOMEM;
			goto out_dai;
		}
		sid = vg_dai_sid(&dai->dev);
		map_addr = (u64)phys;
		if (sid >= 0)
			map_addr |= (u64)sid << 32;
		dev_info(p->dev, "voice-graph-probe: mode=%d blob=%u B dma=%pad "
			 "map=%#llx size=%zu sid=%d\n", mode, len, &phys,
			 (unsigned long long)map_addr, map_size, sid);
		if (mode == 13)
			dev_info(p->dev, "voice-graph-probe: RX slot %#llx, "
				 "TX slot %#llx (one map)\n",
				 (unsigned long long)(map_addr + VG_BUF_SIZE),
				 (unsigned long long)map_addr);
		memcpy(buf, blob, len);
		ret = vg_map(p, map_addr, map_size, &handle);
		if (ret)
			goto out_buf;
	} else {
		dev_info(p->dev, "voice-graph-probe: mode=%d in-band blob=%u B "
			 "limit=%u B\n", mode, len, VG_INBAND_MAX_BLOB);
	}

	if (mode == 5) {
		/* Transport control: the map is answered, the APM answers a command
		 * with no graph, the unmap is answered. No APM_CMD_GRAPH_OPEN is sent.
		 */
		ret = vg_send(p, APM_CMD_GET_SPF_STATE, 0x106, NULL, 0);
		if (ret)
			goto out_map;
		if (p->opcode != APM_CMD_RSP_GET_SPF_STATE) {
			dev_err(p->dev, "voice-graph-probe: SPF state answered opcode=%#x\n",
				p->opcode);
			ret = -EPROTO;
			goto out_map;
		}
		dev_info(p->dev, "voice-graph-probe: SPF STATE %u (%s)\n", p->w0,
			 p->w0 == 1 ? "READY" : "NOT_READY");
		ret = vg_unmap(p, handle);
		if (ret)
			dev_err(p->dev, "voice-graph-probe: unmap transport failed: %d\n", ret);
		else
			dev_info(p->dev, "voice-graph-probe: UNMAP status %#x\n",
				 vg_graph_status(p, APM_CMD_SHARED_MEM_UNMAP_REGIONS, "unmap"));
		handle = 0;
		ret = 0;
		goto out_buf;
	}

	if (mode == 6)
		ret = vg_open_only(p, blob, len, sgs, nsg, "TX");
	else if (mode == 7)
		ret = vg_open_only(p, blob, len, sgs, nsg, "RX+TX");
	else if (mode == 8)
		ret = vg_sequence(p, blob, len, sgs, nsg, "RX+TX");
	else if (mode == 9)
		ret = vg_sequence(p, blob, len, sgs, nsg, "RX");
	else if (mode == 10)
		ret = vg_sequence(p, blob, len, sgs, nsg, "TX");
	else if (mode == 11)
		ret = vg_open_only_oob(p, buf, map_addr, handle, blob, len,
				       sgs, nsg, "RX+TX OOB");
	else if (mode == 12)
		ret = vg_oob_cal_sequence(p, buf, map_addr, handle, blob, len,
					  sgs, nsg, graph == 1 ? "TX OOB" : "RX OOB");
	else if (mode == 13)
		/* One 16 K map: the allocation is 16 K aligned (0xffdfc000),
		 * so the RX slot is +8 K -- the address every accepted open
		 * has used -- and TX is the map base.  One token, one handle.
		 */
		ret = vg_oob_stock_sequence(p, p2,
					    buf + VG_BUF_SIZE,
					    map_addr + VG_BUF_SIZE, handle,
					    buf, map_addr, handle, sec_ibit);
	else
		ret = 1; /* modes 0-4 take the legacy open/close path below */
	if (mode >= 6)
		goto out_map;

	ret = vg_graph_open(p, oob, map_addr, handle, blob, len);
	if (ret) {
		dev_err(p->dev, "voice-graph-probe: graph open transport failed: %d\n", ret);
		goto out_map;
	}

	status = vg_graph_status(p, APM_CMD_GRAPH_OPEN, "open");
	if (status == 0)
		dev_info(p->dev, "voice-graph-probe: OPEN ACCEPTED status 0\n");
	else
		dev_info(p->dev, "voice-graph-probe: OPEN REJECTED status %#x\n", status);

	ret = vg_graph_close(p, oob, map_addr, handle, buf, sgs, nsg);
	if (ret) {
		dev_err(p->dev, "voice-graph-probe: graph close transport failed: %d\n", ret);
		goto out_map;
	}
	status = vg_graph_status(p, APM_CMD_GRAPH_CLOSE, "close");
	dev_info(p->dev, "voice-graph-probe: CLOSE status %#x\n", status);

	if (oob) {
		ret = vg_unmap(p, handle);
		if (ret)
			dev_err(p->dev, "voice-graph-probe: unmap transport failed: %d\n", ret);
		else
			dev_info(p->dev, "voice-graph-probe: UNMAP status %#x\n",
				 vg_graph_status(p, APM_CMD_SHARED_MEM_UNMAP_REGIONS, "unmap"));
		handle = 0;
	}
	ret = 0;

out_map:
	if (oob && handle)
		vg_unmap(p, handle);
out_buf:
	if (buf)
		dma_free_coherent(&dai->dev, map_size, buf, phys);
out_bedai:
	if (sec_ibit)
		clk_put(sec_ibit);
	if (bedai)
		put_device(&bedai->dev);
out_dai:
	if (dai)
		put_device(&dai->dev);
out_p2:
	if (p2) {
		if (!IS_ERR_OR_NULL(p2->port))
			gpr_free_port(p2->port);
		kfree(p2);
	}
out_port:
	gpr_free_port(p->port);
out_free:
	kfree(p);
	dev_info(gprdev, "voice-graph-probe: done\n");
out_put:
	put_device(gprdev);
	return ret;
}

static void __exit vg_exit(void)
{
	if (mode < 0) {
		vg_daemon_exit();
		return;
	}
	pr_info("voice-graph-probe: unloaded\n");
}

module_init(vg_init);
module_exit(vg_exit);

MODULE_DESCRIPTION("Send the stock voice RX/TX graphs to the ADSP APM, apply stock cal, prepare and start");
MODULE_LICENSE("GPL");
