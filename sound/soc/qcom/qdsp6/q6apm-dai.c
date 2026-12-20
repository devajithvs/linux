// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2021, Linaro Limited

#include <linux/init.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/idr.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <linux/spinlock.h>
#include <linux/hrtimer.h>
#include <sound/pcm.h>
#include <asm/div64.h>
#include <asm/dma.h>
#include <linux/dma-mapping.h>
#include <linux/pm_runtime.h>
#include <dt-bindings/sound/qcom,q6dsp-lpass-ports.h>
#include <sound/pcm_params.h>
#include "q6apm.h"
#include "../sdw.h"
#include "voice_open_blob.h"
#include "voice_vcpm_blob.h"
#include "voice_tx_blob.h"
#include "voice_tx_vcpm_blob.h"
#include "voice_combined_blob.h"
#include "voice_combined_fallback_blob.h"
#include "voice_nonproxy_blob.h"
#include "voice_sh_min_blob.h"
#include "voice_hpcm_combined_blob.h"
#include "voice_hpcm_nonproxy_blob.h"
#include "voice_music_cal_blob.h"
#include "voice_hpcm_sh_blob.h"
#include "voice_incall_record_blob.h"
#include "voice_callrec_record_blob.h"
#include "voice_callrec_v16_blob.h"
#include "voice_callrec_stock_cal_blob.h"
#include "voice_record_cal_blob.h"
#include "voice_callmusic_base_blob.h"
#include "voice_callmusic_music_blob.h"
#include "voice_callmusic_mix_cal_blob.h"
#include "voice_callmusic_music_cal_blob.h"
#include "voice_stockpair_rx_blob.h"
#include "voice_stockpair2_tx_blob.h"
#include "voice_callmusic_chain_blob.h"
#include "voice_callmusic_chainrx_blob.h"
#include "voice_callmusic_chainrx_var_blob.h"
#include "voice_callmusic_chainrx_bisect_blob.h"
#include "voice_callmusic_chainrx_v10_11_blob.h"
#include "voice_callmusic_chainrx_v13_blob.h"
#include "voice_callmusic_chainrx_v18_19_blob.h"
#include <linux/workqueue.h>

#define DRV_NAME "q6apm-dai"
#define POS_BUFFER_BYTES	4096

#define PLAYBACK_MIN_NUM_PERIODS	2
#define PLAYBACK_MAX_NUM_PERIODS	8
#define PLAYBACK_MAX_PERIOD_SIZE	65536
#define PLAYBACK_MIN_PERIOD_SIZE	128
#define CAPTURE_MIN_NUM_PERIODS		2
#define CAPTURE_MAX_NUM_PERIODS		8
#define CAPTURE_MAX_PERIOD_SIZE		65536
#define CAPTURE_MIN_PERIOD_SIZE		6144
#define BUFFER_BYTES_MAX (PLAYBACK_MAX_NUM_PERIODS * PLAYBACK_MAX_PERIOD_SIZE)
#define BUFFER_BYTES_MIN (PLAYBACK_MIN_NUM_PERIODS * PLAYBACK_MIN_PERIOD_SIZE)
#define COMPR_PLAYBACK_MAX_FRAGMENT_SIZE (128 * 1024)
#define COMPR_PLAYBACK_MAX_NUM_FRAGMENTS (16 * 4)
#define COMPR_PLAYBACK_MIN_FRAGMENT_SIZE (8 * 1024)
#define COMPR_PLAYBACK_MIN_NUM_FRAGMENTS (4)
#define SID_MASK_DEFAULT	0xF

/*
 * Hostless voice front ends (F0780 section 3).  The two PCMs the topology
 * describes as VOICEMMODE1p/c have these DAI ids; their graph data is the
 * stock ODM open payloads, sent out of band from shared memory because the
 * tplg graph builder cannot express the stock container properties and data
 * links (F0632 section 3.1).  The tplg's SID 3 sub-graphs give each graph its
 * identity and memory-map plumbing.  Both front ends share one refcounted
 * paired RX+TX voice graph (F0875): the first stream to prepare starts it
 * (pruned 3-module b000016a SH 480 B + 15-module combined 2,208 B + 1,448 B
 * non-proxy GRAPH_OPEN, VCPM tables, RX VSID + CAL_KEYS, TX channel info,
 * endpoints, RX/TX GRAPH_PREPARE
 * and GRAPH_START); the other stream and repeated prepares only bump the
 * refcount and return 0, and teardown runs when the last stream closes.  Each
 * stream keeps its own hrtimer for its hw pointer.
 */
#define VOICE_DAI_ID_PLAYBACK	20
#define VOICE_DAI_ID_CAPTURE	21
#define VOICE_MAP_SIZE		32768
#define VOICE_GRAPH_OFF		0x5000
#define VOICE_RX_CFG_OFF	0x2000
#define VOICE_TX_SETCFG_OFF	0x2c00
#define VOICE_VCPM_MAP_OFF	8
#define VOICE_RX_VCPM1_OFF	0x2008
#define VOICE_RX_VCPM2_OFF	0x2408
#define VOICE_TX_VCPM0_OFF	0x2c08
#define VOICE_CFG_OFF		0x4000
#define VOICE_TX_CFG_OFF	0x4400
#define VOICE_CALLMUSIC_CAL_OFF	0x6500	/* voice-callmusic (F1021): MFC 0x458b / mixer 0x458c cal, after the music cal */
#define VOICE_MUSIC_OPEN_OFF	0x7000	/* voice-callmusic-port-3 (F1057): separate INCALL_MUSIC GRAPH_OPEN, after the record cal */
#define VOICE_MUSIC_CAL_OFF	0x6400	/* after the merged Silent combined open at VOICE_GRAPH_OFF (4,512 B, F0964) */
#define VOICE_CALLMUSIC_MUSIC_CAL_OFF	0x6600	/* voice-callmusic-port-4 (F1058): the stock 712 B INCALL_MUSIC cal, between the mix cal and the record cal */
#define VCPM_MODULE_INSTANCE_ID	4
#define VCPM_PARAM_ID_VSID	0x080011bc
#define VCPM_PARAM_ID_TX_DEV_PP_CHANNEL_INFO	0x08001310
#define VCPM_PARAM_ID_CAL_KEYS	0x0800116b
#define VCPM_CAL_KEY_ID_VOLUME_LEVEL	0x08001166
#define VCPM_CAL_KEY_ID_BWE	0x08001167
#define VCPM_CAL_KEY_ID_VOL_BOOST	0x080011b6
#define VOICEMMODE1		0x11c05000
#define PARAM_ID_CODEC_DMA_INTF_CFG	0x08001063
#define PARAM_ID_HW_EP_MF_CFG	0x08001017
#define PARAM_ID_HW_EP_FRAME_SIZE_FACTOR	0x08001018
#define PARAM_ID_MFC_OUT_MEDIA_FMT	0x08001024
#define PARAM_ID_I2S_INTF_CFG	0x08001019
#define MODULE_IID_CODEC_DMA_SOURCE	0x43af
#define MODULE_IID_RX_1132	0x42f8
#define MODULE_IID_TX_1132	0x42f4
#define PARAM_ID_MODULE_ENABLE_1132	0x1000109a
#define MODULE_IID_MFC_0	0x465b
#define MODULE_IID_MFC_1	0x41dd
#define MODULE_IID_I2S_SINK	0x4023
/* voice-hpcm 14 (F0929): Silent WR/RD endpoints in the INCALL graphs */
#define VOICE_INCALL_WR_IID	0x458e
#define VOICE_INCALL_RD_IID	0x455d
#define VOICE_INCALL_CNV_IID	0x455a	/* PCM_CNV in INCALL_RECORD 0xb00000d0 (F0973) */
#define VOICE_INCALL_ENC_IID	0x455b	/* PCM_ENC in INCALL_RECORD 0xb00000d0 (F0973) */
#define VOICE_INCALL_MUSIC_DEC_IID	0x4590	/* PCM_DEC in INCALL_MUSIC 0xb00000d6 (voice-hpcm 66) */
#define VOICE_INCALL_MUSIC_CNV_IID	0x4591	/* PCM_CNV in INCALL_MUSIC 0xb00000d6 (voice-hpcm 66) */
#define VOICE_CALLREC_OPEN_OFF	0x7400	/* voice-callrec (F1066): separate INCALL_RECORD GRAPH_OPEN, after the music open */
/* callrec-dl-18 step 3 (F1144): stock's record out-of-band SET_CFGs, variant 19 only (record map, after the V16 open) */
#define VOICE_CALLREC_CAL496_OFF	0x7850	/* 496 B, after the 1,096 B GRAPH_OPEN (0x7400..0x7848; callrec-dl-25 F1158) and before 0x4086 */
#define VOICE_CALLREC_CFG80_OFF	0x7a50	/* 80 B, after the 496 B cal (0x7850..0x7a40; moved from 0x7a00 by callrec-dl-25) */
/* callrec-dl-18 step 3 (F1144): stock's 656 B RX out-of-band SET_CFG, variant 19, on the RX map after the combined open */
#define VOICE_RX_CAL656_OFF	0x7000
#define VOICE_RECORD_CAL_OFF	0x6a00	/* INCALL_RECORD SET_CFG on tx, after the combined open (F0964) */
#define VOICE_SHARED_GRAPH_ID	22
#define VOICE_SH_CFG_OFF	0x1800
#define VOICE_MAP_GPR_PORT	0x2002
#define VOICE_RX_GPR_PORT	0x2010
#define VOICE_TX_GPR_PORT	0x2012
#define VOICE_SH_GPR_PORT	0x2011
#define VOICE_MAP_PROPERTY_FLAG	0	/* physical address map */
/* Combined voice GRAPH_OPEN (F0883): four proxy sub-graphs RX 0xb0000044 +
 * 0xb0000040 and TX 0xb000003f + 0xb00000b1.  The SH graph is pruned to 3
 * modules/480 B (sha256 2d1efce1...) to free ADSP heap 0x40; a 20-module
 * 2,464 B blob, a 16-module 2,272 B blob (4447+4598) and a 15-module
 * 2,208 B blob with 0x4598 only all still timed out -110, so probe the
 * 15-module 2,208 B blob restoring TX 0x4447 only (EC ref
 * 4448:3->4447:2->4449:4), sha256 1844c742... .
 */
#define VOICE_OPEN_COMBINED_LEN	VG_OPEN_COMBINED_LEN
#define VOICE_OPEN_COMBINED_FALLBACK_LEN	VG_OPEN_COMBINED_FALLBACK_LEN

/* Proxy SGs opened by the combined GRAPH_OPEN (F0883: 2,208 B, RX
 * 0xb0000044 + 0xb0000040, TX 0xb000003f + 0xb00000b1) plus the non-proxy
 * hardware-endpoint SGs opened by the separate non-proxy open (RX 0xb0000045,
 * TX 0xb0000039, F0869).
 */
static const u32 voice_rx_paired_sg[] = {
	0xb0000045, 0xb0000044, 0xb0000040,
};

static const u32 voice_tx_paired_sg[] = {
	0xb000003f, 0xb00000b1, 0xb0000039,
};

static const u32 voice_sh_sg[] = {
	0xb000016a,
};

/* voice-hpcm 20 (F0935): Silent prepares, starts, stops and closes TX and INCALL_MUSIC together. */
static const u32 voice_tx_music_sg[] = {
	0xb000003f, 0xb00000b1, 0xb0000039, 0xb00000d6,
};

/* voice-hpcm 49 (F0964): Silent's RX group adds the 0xb0000041 splitter (0x4561) to the RX list.
 * voice-hpcm 71 (F0985): INCALL_RECORD 0xb00000d0 joins it, so it is prepared, started, stopped and closed
 * with its sole upstream producer 0xb0000041 on the RX port.
 */
static const u32 voice_rx_hpcm_sg[] = {
	0xb0000045, 0xb0000044, 0xb0000040, 0xb0000041, 0xb00000d0,
};

static bool q6apm_voice_sg_in(const u32 *sgs, int nsg, u32 sg)
{
	int k;

	for (k = 0; k < nsg; k++)
		if (sgs[k] == sg)
			return true;
	return false;
}

struct q6apm_voice_mgmt {
	struct apm_module_param_data param_data;
	u32 num_sub_graphs;
	u32 sub_graph_id_list[];
} __packed;

#define VOICE_MGMT_PSIZE(p, n)	ALIGN(struct_size(p, sub_graph_id_list, n), 8)

/* Voice HPCM Mode (F0902, Entry 14 voice-hpcm): Silent = PCM in/out through the
 * shared-memory endpoints WR (0x43af, playback) and RD (0x4023, capture), no
 * speaker and no mic.  Ring in one map under token VOICE_HPCM_GRAPH_ID:
 * WR 4 slots of 3,840 B (480 frames S32 stereo, 10 ms each) and RD 8 slots of
 * 1,920 B (480 frames S16 stereo).  WR+RD = 30,720 B, so the map is the same
 * 32,768 B that 1i mapped with a clean TX start; 1j's 8 WR slots (46,080 B,
 * 49,152 B map) timed out the TX GRAPH_START (F0907).  In Silent both PCMs run
 * a fixed 10 ms period (1j); Off keeps the stock constraints.
 */
#define VOICE_HPCM_GRAPH_ID	23
#define VOICE_HPCM_PERIODS	8
#define VOICE_HPCM_WR_PERIODS	4
#define VOICE_HPCM_WR_PERIOD_BYTES	3840
/* callrec-dl-26 (F1117 item 3): RD buffer 640 B, stock's size (DONE about 20 ms at the record's 16 kHz; was 960 B, 30 ms). */
#define VOICE_HPCM_RD_PERIOD_BYTES	640
#define VOICE_HPCM_WR_RING_BYTES	(VOICE_HPCM_WR_PERIODS * VOICE_HPCM_WR_PERIOD_BYTES)
#define VOICE_HPCM_RD_RING_BYTES	(VOICE_HPCM_PERIODS * VOICE_HPCM_RD_PERIOD_BYTES)
#define VOICE_HPCM_WR_OFF	0
/* voice-hpcm 62 (F0976): the RD ring sits in hpcm_map (token 23) after the WR
 * ring, and the RD commands go to the TX port with hpcm_map's handle. */
#define VOICE_HPCM_RD_OFF	VOICE_HPCM_WR_RING_BYTES
/* The DSP maps shared memory in 4 KiB units (stock: 32,768 B); an unrounded
 * size is rejected with status 2, so the map is rounded up. */
#define VOICE_HPCM_MAP_SIZE	ALIGN(VOICE_HPCM_WR_RING_BYTES + VOICE_HPCM_RD_RING_BYTES, 4096)
/* voice-callmusic (F1021): CallMusic = the tx41 call path (mic live) with INCALL_MUSIC and WR playback;
 * it never opens RD or the record graph and is never Silent. */
/* voice-callmusic-stockpair (F1071): StockPair = CallMusic with the stock VoLTE pair opened instead of our combined and
 * non-proxy opens (RX 3,264 B, TX 3,704 B, stock's SET_CFGs; F1061). Music only: no record, no mix cal. */
/* voice-callmusic-stockpair2 (F1073): StockPair2 = StockPair with the stock TX open minus five dangling connections */
/* callmusic-join (F-next): CallMusicChain = CallMusic with the 2,320 B base plus the stock TX chain 0x458b..0x41ae */
/* callrec-dl-3 (F1091): CallMusicChainRec = CallMusicChain plus the stock RX chain 0x41b5..0x4561 with the dangling
 * edge 0x4561:3 -> 0x4085:2; music (INCALL_MUSIC) and the separate INCALL_RECORD 0xb00000d0 both run in one call. */
enum { VOICE_HPCM_OFF, VOICE_HPCM_SILENT, VOICE_HPCM_CALLMUSIC, VOICE_HPCM_STOCKPAIR, VOICE_HPCM_STOCKPAIR2,
       VOICE_HPCM_CALLMUSICCHAIN,
       VOICE_HPCM_CALLREC,
       VOICE_HPCM_CALLMUSICCHAINREC };

struct q6apm_dai_rtd;
static void q6apm_hpcm_work(struct work_struct *work);

struct q6apm_voice {
	void *buf;
	dma_addr_t phys;
	dma_addr_t addr;
	u32 handle;
	void *vcpm_buf;
	dma_addr_t vcpm_phys;
	dma_addr_t vcpm_addr;
	size_t vcpm_size;
	u32 vcpm_handle;
	u32 *map_out;
	int sid;
	int graph_id;
	bool open;
	struct q6apm *apm;
	struct device *dev;
	struct q6apm_voice *map;
	gpr_port_t *port;
	wait_queue_head_t wait;
	struct gpr_ibasic_rsp_result_t result;
	struct mutex lock;
};

/* One paired RX+TX voice graph shared by VOICEMMODE1p (playback) and
 * VOICEMMODE1c (capture): each FE holds a reference from prepare to close,
 * so concurrent opens/prepares never allocate the fixed GPR src ports twice
 * and teardown runs only when the last reference is dropped (F0875).
 */
static struct {
	struct mutex lock;
	int users;
	struct q6apm_voice rx;
	struct q6apm_voice tx;
	struct q6apm_voice sh;
	struct q6apm_voice map;
	/* Voice HPCM Mode (F0902): latched at the first paired start */
	int hpcm;
	/* callrec-dl-5 (F1098): CallMusicChainRec RX variant (mixer "Callrec Variant"); 0 = the F1094 blob */
	int chainrx_variant;
	bool hpcm_on;
	bool callmusic;
	bool callrec;
	bool record_open;
	/* voice-callmusic F1029: CallMusic holds the shared graph as one user until the mode goes Off */
	bool call_hold;
	bool incall_open;
	/* voice-hpcm 68 (F0982): one flag per stream; a CAPTURE STOP must not stop PLAYBACK WR sends */
	bool hpcm_play_running;
	bool hpcm_cap_running;
	bool hpcm_running;
	struct q6apm_voice hpcm_map;
	struct q6apm_dai_rtd *hpcm_play;
	struct q6apm_dai_rtd *hpcm_cap;
	u8 hpcm_wr_done;
	u8 hpcm_rd_done;
	/* voice-hpcm 36 (F0953): one WR slot is submitted per 10 ms playback timer tick */
	atomic_t hpcm_wr_ticks;
	u8 hpcm_wr_next;
	u32 hpcm_rd_size[VOICE_HPCM_PERIODS];
	spinlock_t hpcm_lock;
	struct work_struct hpcm_work;
	/* Linux-side BE codecs/clocks/DAPM driven with the paired graph */
	bool linux_started;
	bool amp_up;
	bool sdw_prepared;
	struct snd_soc_pcm_runtime *rx_rtd;
	struct snd_pcm_substream *rx_sub;
	struct snd_soc_pcm_runtime *tx_rtd;
	struct snd_pcm_substream *tx_sub;
} voice_shared = {
	.lock = __MUTEX_INITIALIZER(voice_shared.lock),
	.hpcm_lock = __SPIN_LOCK_UNLOCKED(voice_shared.hpcm_lock),
	.hpcm_work = __WORK_INITIALIZER(voice_shared.hpcm_work, q6apm_hpcm_work),
};

static const struct snd_compr_codec_caps q6apm_compr_caps = {
	.num_descriptors = 1,
	.descriptor[0].max_ch = 2,
	.descriptor[0].sample_rates = {	8000, 11025, 12000, 16000, 22050,
					24000, 32000, 44100, 48000, 88200,
					96000, 176400, 192000 },
	.descriptor[0].num_sample_rates = 13,
	.descriptor[0].bit_rate[0] = 320,
	.descriptor[0].bit_rate[1] = 128,
	.descriptor[0].num_bitrates = 2,
	.descriptor[0].profiles = 0,
	.descriptor[0].modes = SND_AUDIOCHANMODE_MP3_STEREO,
	.descriptor[0].formats = 0,
};

enum stream_state {
	Q6APM_STREAM_IDLE = 0,
	Q6APM_STREAM_STOPPED,
	Q6APM_STREAM_RUNNING,
};

struct q6apm_dai_rtd {
	struct snd_pcm_substream *substream;
	struct snd_compr_stream *cstream;
	struct snd_codec codec;
	struct snd_compr_params codec_param;
	struct snd_dma_buffer dma_buffer;
	struct sh_mem_pull_push_mode_position_buffer *pos_buffer;
	uint32_t last_pos_index;
	phys_addr_t phys;
	phys_addr_t pos_phys;
	unsigned int pcm_size;
	unsigned int push_pull_size;
	unsigned int pcm_count;
	unsigned int periods;
	uint64_t bytes_sent;
	uint64_t bytes_received;
	uint64_t copied_total;
	uint16_t bits_per_sample;
	snd_pcm_uframes_t queue_ptr;
	bool next_track;
	enum stream_state state;
	struct q6apm_graph *graph;
	spinlock_t lock;
	bool notify_on_drain;
	bool voice;
	bool voice_prepared;
	struct hrtimer voice_timer;
	atomic_t voice_running;
	snd_pcm_uframes_t voice_hw_ptr;
	u32 hpcm_pos;
};

struct q6apm_dai_data {
	long long sid;
};

static const struct snd_pcm_hardware q6apm_dai_hardware_capture = {
	.info =                 (SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_BLOCK_TRANSFER |
				 SNDRV_PCM_INFO_MMAP_VALID | SNDRV_PCM_INFO_INTERLEAVED |
				 SNDRV_PCM_INFO_PAUSE | SNDRV_PCM_INFO_RESUME |
				 SNDRV_PCM_INFO_NO_REWINDS | SNDRV_PCM_INFO_SYNC_APPLPTR |
				 SNDRV_PCM_INFO_BATCH),
	.formats =              (SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE),
	.rates =                SNDRV_PCM_RATE_8000_48000,
	.rate_min =             8000,
	.rate_max =             48000,
	.channels_min =         2,
	.channels_max =         4,
	.buffer_bytes_max =     CAPTURE_MAX_NUM_PERIODS * CAPTURE_MAX_PERIOD_SIZE,
	.period_bytes_min =	CAPTURE_MIN_PERIOD_SIZE,
	.period_bytes_max =     CAPTURE_MAX_PERIOD_SIZE,
	.periods_min =          CAPTURE_MIN_NUM_PERIODS,
	.periods_max =          CAPTURE_MAX_NUM_PERIODS,
	.fifo_size =            0,
};

static const struct snd_pcm_hardware q6apm_dai_hardware_playback = {
	.info =                 (SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_BLOCK_TRANSFER |
				 SNDRV_PCM_INFO_MMAP_VALID | SNDRV_PCM_INFO_INTERLEAVED |
				 SNDRV_PCM_INFO_PAUSE | SNDRV_PCM_INFO_RESUME |
				 SNDRV_PCM_INFO_NO_REWINDS | SNDRV_PCM_INFO_SYNC_APPLPTR |
				 SNDRV_PCM_INFO_BATCH),
	.formats =              (SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
				 SNDRV_PCM_FMTBIT_S32_LE),
	.rates =                SNDRV_PCM_RATE_8000_192000,
	.rate_min =             8000,
	.rate_max =             192000,
	.channels_min =         2,
	.channels_max =         8,
	.buffer_bytes_max =     (PLAYBACK_MAX_NUM_PERIODS * PLAYBACK_MAX_PERIOD_SIZE),
	.period_bytes_min =	PLAYBACK_MIN_PERIOD_SIZE,
	.period_bytes_max =     PLAYBACK_MAX_PERIOD_SIZE,
	.periods_min =          PLAYBACK_MIN_NUM_PERIODS,
	.periods_max =          PLAYBACK_MAX_NUM_PERIODS,
	.fifo_size =            0,
};

static void event_handler(uint32_t opcode, uint32_t token, void *payload, void *priv)
{
	struct q6apm_dai_rtd *prtd = priv;
	struct snd_pcm_substream *substream = prtd->substream;

	switch (opcode) {
	case APM_CLIENT_EVENT_WATERMARK_EVENT:
		snd_pcm_period_elapsed(substream);
		break;
	case APM_CLIENT_EVENT_CMD_EOS_DONE:
		prtd->state = Q6APM_STREAM_STOPPED;
		break;
	case APM_CLIENT_EVENT_DATA_WRITE_DONE:
		snd_pcm_period_elapsed(substream);

		break;
	case APM_CLIENT_EVENT_DATA_READ_DONE:
		snd_pcm_period_elapsed(substream);
		if (prtd->state == Q6APM_STREAM_RUNNING)
			q6apm_read(prtd->graph);

		break;
	default:
		break;
	}
}

static void event_handler_compr(uint32_t opcode, uint32_t token,
				void *payload, void *priv)
{
	struct q6apm_dai_rtd *prtd = priv;
	struct snd_compr_stream *substream = prtd->cstream;
	uint32_t wflags = 0;
	uint64_t avail;
	uint32_t bytes_written, bytes_to_write;
	bool is_last_buffer = false;

	guard(spinlock_irqsave)(&prtd->lock);
	switch (opcode) {
	case APM_CLIENT_EVENT_CMD_EOS_DONE:
		if (prtd->notify_on_drain) {
			snd_compr_drain_notify(prtd->cstream);
			prtd->notify_on_drain = false;
		} else {
			prtd->state = Q6APM_STREAM_STOPPED;
		}
		break;
	case APM_CLIENT_EVENT_DATA_WRITE_DONE:
		bytes_written = token >> APM_WRITE_TOKEN_LEN_SHIFT;
		prtd->copied_total += bytes_written;
		snd_compr_fragment_elapsed(substream);

		if (prtd->state != Q6APM_STREAM_RUNNING)
			break;

		avail = prtd->bytes_received - prtd->bytes_sent;

		if (avail > prtd->pcm_count) {
			bytes_to_write = prtd->pcm_count;
		} else {
			if (substream->partial_drain || prtd->notify_on_drain)
				is_last_buffer = true;
			bytes_to_write = avail;
		}

		if (bytes_to_write) {
			if (substream->partial_drain && is_last_buffer)
				wflags |= APM_LAST_BUFFER_FLAG;

			q6apm_write_async(prtd->graph,
						bytes_to_write, 0, 0, wflags);

			prtd->bytes_sent += bytes_to_write;

			if (prtd->notify_on_drain && is_last_buffer)
				audioreach_shared_memory_send_eos(prtd->graph);
		}

		break;
	default:
		break;
	}
}

static bool q6apm_dai_is_voice(int graph_id)
{
	return graph_id == VOICE_DAI_ID_PLAYBACK ||
	       graph_id == VOICE_DAI_ID_CAPTURE;
}

/* Voice HPCM Silent data path (F0902 3.3).  The GPR callback (atomic) only
 * records which slot the DSP finished; the work item copies the data and
 * resubmits the slot in process context.
 */
static u32 q6apm_hpcm_period_bytes(int stream)
{
	return stream == SNDRV_PCM_STREAM_PLAYBACK ? VOICE_HPCM_WR_PERIOD_BYTES :
						       VOICE_HPCM_RD_PERIOD_BYTES;
}

static u32 q6apm_hpcm_periods(int stream)
{
	return stream == SNDRV_PCM_STREAM_PLAYBACK ? VOICE_HPCM_WR_PERIODS :
						       VOICE_HPCM_PERIODS;
}

static void q6apm_hpcm_advance(struct q6apm_dai_rtd *prtd)
{
	struct snd_pcm_runtime *runtime = prtd->substream->runtime;
	snd_pcm_uframes_t hw = READ_ONCE(prtd->voice_hw_ptr) + runtime->period_size;

	if (hw >= runtime->buffer_size)
		hw -= runtime->buffer_size;
	WRITE_ONCE(prtd->voice_hw_ptr, hw);
}

/* 1m debug: counts and first sends/DONE events of the HPCM data path */
static atomic_t hpcm_cnt[4];	/* 0 WR send, 1 RD send, 2 WR DONE, 3 RD DONE */
/* voice-callmusic F1031: WR counters, once per second, outside the HPCM_LOG_FIRST cap */
static atomic_t hpcm_timer_cnt;	/* playback hrtimer ticks */
static u64 hpcm_rate_next_ns;
static u32 hpcm_last_done_status;
static atomic_t hpcm_stop_dump = ATOMIC_INIT(0);
#define HPCM_LOG_FIRST 8
/* voice-hpcm 71 (F0985): RD send and RD DONE events are logged for the first 32 */
#define HPCM_RD_LOG_FIRST 32

/* callrec-dl-15 (F1113) debug switch. 1 (default in this test image; /sys/module/q6apm_dai/parameters/hpcm_rd_dbg):
 * the capture prime fills the RD ring and the ALSA capture ring with 0x5a before the first RD send, and every RD DONE
 * logs the first 8 bytes and the non-zero byte count of its 960 B slot as the driver reads it, before the copy.
 * 0: the stock path (no fill, no per-slot log). */
static bool hpcm_rd_dbg = true;
module_param(hpcm_rd_dbg, bool, 0644);
MODULE_PARM_DESC(hpcm_rd_dbg, "callrec-dl-15: fill the RD rings with 0x5a and log each RD slot as read");
static atomic_t hpcm_rd_dbg_cls[3];	/* 0 all 0x5a (not written), 1 all zero, 2 other data */

static void q6apm_hpcm_rd_dbg_log(int slot, const u8 *src)
{
	u32 i, nz = 0;
	bool pat = true;
	int cls;

	for (i = 0; i < VOICE_HPCM_RD_PERIOD_BYTES; i++) {
		if (src[i])
			nz++;
		if (src[i] != 0x5a)
			pat = false;
	}
	cls = pat ? 0 : (nz ? 2 : 1);
	atomic_inc(&hpcm_rd_dbg_cls[cls]);
	dev_info(voice_shared.hpcm_map.dev,
		 "callrec-dl-15 RD read slot %d first8 %02x%02x%02x%02x%02x%02x%02x%02x nonzero %u/%u class %s\n",
		 slot, src[0], src[1], src[2], src[3], src[4], src[5], src[6], src[7],
		 nz, VOICE_HPCM_RD_PERIOD_BYTES, cls == 0 ? "pattern" : (cls == 1 ? "zero" : "data"));
}

static void q6apm_hpcm_wr_send(int slot)
{
	struct apm_data_cmd_wr_sh_mem_ep_data_buffer_v2 *cmd;
	struct gpr_pkt *pkt __free(kfree);
	dma_addr_t addr = voice_shared.hpcm_map.addr + VOICE_HPCM_WR_OFF +
			  slot * VOICE_HPCM_WR_PERIOD_BYTES;

	if (!voice_shared.tx.port)
		return;
	/* voice-hpcm 8 (F0919): token and flags as the stock PCM WR (q6apm_write_async):
	 * token = buffer index | length << 16 (the DONE accounting reads the length), flags = NO_TIMESTAMP.
	 * voice-hpcm 9 (F0920): sent from the TX port, the one the WR endpoint 0x43af is formatted,
	 * prepared and started on (its format ack is "src 0x43af dst 0x2012"); the RX port sent no answer.
	 */
	pkt = audioreach_alloc_pkt(sizeof(*cmd), DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2,
				   slot | (VOICE_HPCM_WR_PERIOD_BYTES << APM_WRITE_TOKEN_LEN_SHIFT),
				   voice_shared.tx.port->id, VOICE_INCALL_WR_IID);
	if (IS_ERR(pkt))
		return;
	cmd = (void *)pkt + GPR_HDR_SIZE;
	cmd->flags = NO_TIMESTAMP;
	cmd->buf_addr_lsw = lower_32_bits(addr);
	cmd->buf_addr_msw = upper_32_bits(addr);
	cmd->mem_map_handle = voice_shared.hpcm_map.handle;
	cmd->buf_size = VOICE_HPCM_WR_PERIOD_BYTES;
	if (atomic_inc_return(&hpcm_cnt[0]) <= HPCM_LOG_FIRST)
		dev_info(voice_shared.hpcm_map.dev,
			 "voice: HPCM WR send 0x0400100A slot %d addr %pad size %u\n",
			 slot, &addr, VOICE_HPCM_WR_PERIOD_BYTES);
	if (atomic_read(&hpcm_cnt[0]) == 1)
		dev_info(voice_shared.hpcm_map.dev,
			 "voice: first WR cmd: token 0x%08x flags 0x%x mem_map_handle 0x%x buf_addr 0x%08x%08x buf_size %u payload_size %zu\n",
			 pkt->hdr.token, cmd->flags, cmd->mem_map_handle, cmd->buf_addr_msw,
			 cmd->buf_addr_lsw, cmd->buf_size, sizeof(*cmd));
	gpr_send_port_pkt(voice_shared.tx.port, pkt);
}

static void q6apm_hpcm_rd_send(int slot)
{
	struct data_cmd_rd_sh_mem_ep_data_buffer_v2 *cmd;
	struct gpr_pkt *pkt __free(kfree);
	dma_addr_t addr = voice_shared.hpcm_map.addr + VOICE_HPCM_RD_OFF +
			  slot * VOICE_HPCM_RD_PERIOD_BYTES;

	if (!voice_shared.rx.port)
		return;
	pkt = audioreach_alloc_pkt(sizeof(*cmd), DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2,
				   slot, voice_shared.rx.port->id, VOICE_INCALL_RD_IID);
	if (IS_ERR(pkt))
		return;
	cmd = (void *)pkt + GPR_HDR_SIZE;
	cmd->buf_addr_lsw = lower_32_bits(addr);
	cmd->buf_addr_msw = upper_32_bits(addr);
	cmd->mem_map_handle = voice_shared.hpcm_map.handle;
	cmd->buf_size = VOICE_HPCM_RD_PERIOD_BYTES;
	if (atomic_inc_return(&hpcm_cnt[1]) <= HPCM_RD_LOG_FIRST)
		dev_info(voice_shared.hpcm_map.dev,
			 "voice: HPCM RD send 0x0400100B slot %d addr %pad size %u\n",
			 slot, &addr, VOICE_HPCM_RD_PERIOD_BYTES);
	if (atomic_read(&hpcm_cnt[1]) == 1)
		dev_info(voice_shared.hpcm_map.dev,
			 "voice: first RD cmd: mem_map_handle 0x%x buf_addr 0x%08x%08x buf_size %u payload_size %zu\n",
			 cmd->mem_map_handle, cmd->buf_addr_msw, cmd->buf_addr_lsw,
			 cmd->buf_size, sizeof(*cmd));
	gpr_send_port_pkt(voice_shared.rx.port, pkt);
}

static void q6apm_hpcm_wr_slot(struct q6apm_dai_rtd *prtd, int slot, bool elapsed)
{
	struct snd_pcm_substream *sub = prtd->substream;
	u32 pos = prtd->hpcm_pos;
	u32 bytes = snd_pcm_lib_buffer_bytes(sub);

	memcpy((u8 *)voice_shared.hpcm_map.buf + VOICE_HPCM_WR_OFF +
	       slot * VOICE_HPCM_WR_PERIOD_BYTES,
	       sub->runtime->dma_area + pos, VOICE_HPCM_WR_PERIOD_BYTES);
	prtd->hpcm_pos = (pos + VOICE_HPCM_WR_PERIOD_BYTES) % bytes;
	q6apm_hpcm_wr_send(slot);
	if (elapsed) {
		q6apm_hpcm_advance(prtd);
		snd_pcm_period_elapsed(sub);
	}
}

static void q6apm_hpcm_rd_slot(struct q6apm_dai_rtd *prtd, int slot, u32 size)
{
	struct snd_pcm_substream *sub = prtd->substream;
	u32 pos = prtd->hpcm_pos;
	u32 bytes = snd_pcm_lib_buffer_bytes(sub);
	u8 *dst = sub->runtime->dma_area + pos;
	u8 *src = (u8 *)voice_shared.hpcm_map.buf + VOICE_HPCM_RD_OFF +
		  slot * VOICE_HPCM_RD_PERIOD_BYTES;

	if (size > VOICE_HPCM_RD_PERIOD_BYTES)
		size = VOICE_HPCM_RD_PERIOD_BYTES;
	if (hpcm_rd_dbg)
		q6apm_hpcm_rd_dbg_log(slot, src);
	memcpy(dst, src, size);
	memset(dst + size, 0, VOICE_HPCM_RD_PERIOD_BYTES - size);
	prtd->hpcm_pos = (pos + VOICE_HPCM_RD_PERIOD_BYTES) % bytes;
	q6apm_hpcm_rd_send(slot);
	q6apm_hpcm_advance(prtd);
	snd_pcm_period_elapsed(sub);
}

static void q6apm_hpcm_work(struct work_struct *work)
{
	struct q6apm_dai_rtd *play, *cap;
	u32 sizes[VOICE_HPCM_PERIODS];
	unsigned long flags;
	u8 rd;
	int ticks;
	int s;

	spin_lock_irqsave(&voice_shared.hpcm_lock, flags);
	if (!voice_shared.hpcm_running) {
		spin_unlock_irqrestore(&voice_shared.hpcm_lock, flags);
		return;
	}
	rd = voice_shared.hpcm_rd_done;
	voice_shared.hpcm_wr_done = 0;
	voice_shared.hpcm_rd_done = 0;
	memcpy(sizes, voice_shared.hpcm_rd_size, sizeof(sizes));
	play = voice_shared.hpcm_play;
	cap = voice_shared.hpcm_cap;
	spin_unlock_irqrestore(&voice_shared.hpcm_lock, flags);

	/* voice-hpcm 36 (F0953): WR DONE only records the slot; the playback
	 * timer tick submits the next WR slot, paced at 10 ms. */
	ticks = atomic_xchg(&voice_shared.hpcm_wr_ticks, 0);
	for (; ticks > 0 && play; ticks--) {
		q6apm_hpcm_wr_slot(play, voice_shared.hpcm_wr_next, true);
		voice_shared.hpcm_wr_next = (voice_shared.hpcm_wr_next + 1) %
					    VOICE_HPCM_WR_PERIODS;
	}

	for (s = 0; s < VOICE_HPCM_PERIODS; s++) {
		if ((rd & BIT(s)) && cap)
			q6apm_hpcm_rd_slot(cap, s, sizes[s]);
	}
}

/* Callback context: record the finished slot and queue the work item. */
static void q6apm_hpcm_done(const void *payload, u32 size, bool rd)
{
	const u32 *w = payload;
	u32 region = rd ? VOICE_HPCM_RD_OFF : VOICE_HPCM_WR_OFF;
	u32 ring = rd ? VOICE_HPCM_RD_RING_BYTES : VOICE_HPCM_WR_RING_BYTES;
	u32 period = rd ? VOICE_HPCM_RD_PERIOD_BYTES : VOICE_HPCM_WR_PERIOD_BYTES;
	struct q6apm_voice *m = &voice_shared.hpcm_map;
	u64 addr, off;
	unsigned long flags;
	u32 dsz = 0, status = 0, handle = 0;
	int slot;
	bool matched;

	if (!payload)
		return;
	if (rd) {
		if (size < 20)
			return;
		addr = ((u64)w[2] << 32) | w[1];
		dsz = w[4];
		status = w[0];
		handle = w[3];
	} else {
		if (size < 16)
			return;
		addr = ((u64)w[1] << 32) | w[0];
		handle = w[2];
		status = w[3];
	}
	matched = addr >= m->addr && addr - m->addr >= region &&
		  addr - m->addr < region + ring;
	off = matched ? addr - m->addr : 0;
	if (!matched || (off - region) % period) {
		if (atomic_read(&hpcm_cnt[rd ? 3 : 2]) < (rd ? HPCM_RD_LOG_FIRST : HPCM_LOG_FIRST))
			dev_info(m->dev, "voice: HPCM %s DONE opcode 0x%08x addr %#llx not a slot (matched 0)\n",
				 rd ? "RD" : "WR", rd ? DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_V2 :
				 DATA_CMD_RSP_WR_SH_MEM_EP_DATA_BUFFER_DONE_V2, addr);
		return;
	}
	slot = (off - region) / period;
	if (!rd)
		hpcm_last_done_status = status;
	if (atomic_inc_return(&hpcm_cnt[rd ? 3 : 2]) <= (rd ? HPCM_RD_LOG_FIRST : HPCM_LOG_FIRST))
		dev_info(m->dev,
			 "voice: HPCM %s DONE opcode 0x%08x status %u addr %#llx handle 0x%x slot %d dsz %u matched 1 running %d; work calls snd_pcm_period_elapsed\n",
			 rd ? "RD" : "WR",
			 rd ? DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_V2 :
			 DATA_CMD_RSP_WR_SH_MEM_EP_DATA_BUFFER_DONE_V2,
			 status, addr, handle, slot, dsz, voice_shared.hpcm_running);

	spin_lock_irqsave(&voice_shared.hpcm_lock, flags);
	if (rd) {
		voice_shared.hpcm_rd_done |= BIT(slot);
		voice_shared.hpcm_rd_size[slot] = dsz;
	} else {
		voice_shared.hpcm_wr_done |= BIT(slot);
	}
	spin_unlock_irqrestore(&voice_shared.hpcm_lock, flags);
	schedule_work(&voice_shared.hpcm_work);
}

static int q6apm_voice_callback(const struct gpr_resp_pkt *data, void *priv,
				int op)
{
	struct q6apm_voice *vg = priv;
	const struct gpr_hdr *hdr = &data->hdr;
	struct audioreach_graph_info *info;
	struct gpr_ibasic_rsp_result_t *result;
	struct apm_cmd_rsp_shared_mem_map_regions *rsp;

	switch (hdr->opcode) {
	case APM_CMD_RSP_SHARED_MEM_MAP_REGIONS:
		vg->result.opcode = hdr->opcode;
		vg->result.status = 0;
		if (data->payload_size >= sizeof(*rsp)) {
			rsp = data->payload;
			if (vg->map_out)
				*vg->map_out = rsp->mem_map_handle;
			info = idr_find(&vg->apm->graph_info_idr,
					hdr->token & APM_MMAP_TOKEN_GID_MASK);
			if (info)
				info->mem_map_handle = rsp->mem_map_handle;
		}
		wake_up(&vg->wait);
		break;
	case DATA_CMD_RSP_WR_SH_MEM_EP_DATA_BUFFER_DONE_V2:
		q6apm_hpcm_done(data->payload, data->payload_size, false);
		break;
	case DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_V2:
		q6apm_hpcm_done(data->payload, data->payload_size, true);
		break;
	case GPR_BASIC_RSP_RESULT:
		if (data->payload_size < sizeof(*result))
			break;
		result = data->payload;
		/* voice-hpcm 6 (F0916): the HPCM WR format's ack is logged only; it must not
		 * overwrite the slot a TX GRAPH_START waiter is watching.
		 */
		if (result->opcode == DATA_CMD_WR_SH_MEM_EP_MEDIA_FORMAT) {
			dev_info(vg->apm->dev,
				 "voice: WR format ack status %u token 0x%08x src 0x%x dst 0x%x (not in result slot)\n",
				 result->status, hdr->token, hdr->src_port, hdr->dest_port);
			break;
		}
		vg->result.opcode = result->opcode;
		vg->result.status = result->status;
		dev_info(vg->apm->dev,
			 "voice: basic result opcode 0x%08x status %u token 0x%08x src 0x%x dst 0x%x\n",
			 result->opcode, result->status, hdr->token, hdr->src_port, hdr->dest_port);
		if (result->opcode == APM_CMD_SHARED_MEM_UNMAP_REGIONS &&
		    !result->status) {
			if (vg->map_out)
				*vg->map_out = 0;
			info = idr_find(&vg->apm->graph_info_idr,
					hdr->token & APM_MMAP_TOKEN_GID_MASK);
			if (info)
				info->mem_map_handle = 0;
		}
		wake_up(&vg->wait);
		break;
	default:
		break;
	}

	return 0;
}

static int q6apm_voice_send_sync(struct q6apm_voice *vg, struct gpr_pkt *pkt,
				 u32 rsp_opcode)
{
	const struct gpr_hdr *hdr = &pkt->hdr;
	int rc;

	if (!vg || !vg->port)
		return -EINVAL;

	mutex_lock(&vg->lock);
	vg->result.opcode = 0;
	vg->result.status = 0;
	pkt->hdr.src_port = vg->port->id;
	rc = gpr_send_port_pkt(vg->port, pkt);
	if (rc < 0)
		goto out;

	if (rsp_opcode)
		rc = wait_event_timeout(vg->wait,
					vg->result.opcode == hdr->opcode ||
					vg->result.opcode == rsp_opcode, 5 * HZ);
	else
		rc = wait_event_timeout(vg->wait,
					vg->result.opcode == hdr->opcode, 5 * HZ);

	if (!rc) {
		dev_err(vg->dev, "voice: CMD timeout for [%x] opcode\n",
			hdr->opcode);
		rc = -ETIMEDOUT;
	} else if (vg->result.status > 0) {
		dev_err(vg->dev, "voice: DSP returned error[%x] %x\n",
			hdr->opcode, vg->result.status);
		rc = -EINVAL;
	} else {
		rc = 0;
	}

out:
	mutex_unlock(&vg->lock);
	return rc;
}

static int q6apm_voice_map(struct q6apm_voice *vg, u32 token,
			   void **bufp, dma_addr_t *physp, u32 *handlep,
			   dma_addr_t *addrp, size_t sz)
{
	struct q6apm_voice *sender = vg->map ? vg->map : vg;
	struct apm_shared_map_region_payload *mregions;
	struct apm_cmd_shared_mem_map_regions *cmd;
	dma_addr_t map_addr;
	int payload_size = sizeof(*cmd) + sizeof(*mregions);
	struct gpr_pkt *pkt;
	int ret;

	if (*handlep)
		return 0;

	*bufp = dma_alloc_coherent(vg->dev, sz, physp, GFP_KERNEL);
	if (!*bufp)
		return -ENOMEM;

	pkt = audioreach_alloc_apm_cmd_pkt(payload_size,
					   APM_CMD_SHARED_MEM_MAP_REGIONS,
					   token);
	if (IS_ERR(pkt)) {
		ret = PTR_ERR(pkt);
		dma_free_coherent(vg->dev, sz, *bufp, *physp);
		*bufp = NULL;
		return ret;
	}

	map_addr = *physp;
	if (vg->sid >= 0)
		map_addr |= (dma_addr_t)vg->sid << 32;
	*addrp = map_addr;

	cmd = (void *)pkt + GPR_HDR_SIZE;
	cmd->mem_pool_id = APM_MEMORY_MAP_SHMEM8_4K_POOL;
	cmd->num_regions = 1;
	cmd->property_flag = VOICE_MAP_PROPERTY_FLAG;
	mregions = (void *)cmd + sizeof(*cmd);
	mregions->shm_addr_lsw = lower_32_bits(map_addr);
	mregions->shm_addr_msw = upper_32_bits(map_addr);
	mregions->mem_size_bytes = sz;

	sender->map_out = handlep;
	ret = q6apm_voice_send_sync(sender, pkt,
				    APM_CMD_RSP_SHARED_MEM_MAP_REGIONS);
	sender->map_out = NULL;
	kfree(pkt);
	if (ret) {
		dma_free_coherent(vg->dev, sz, *bufp, *physp);
		*bufp = NULL;
	}
	return ret;
}

static int q6apm_voice_unmap(struct q6apm_voice *vg, u32 token,
			     u32 *handlep)
{
	struct q6apm_voice *sender = vg->map ? vg->map : vg;
	struct apm_cmd_shared_mem_unmap_regions *cmd;
	struct gpr_pkt *pkt;
	int ret;

	if (!*handlep)
		return 0;

	pkt = audioreach_alloc_apm_cmd_pkt(sizeof(*cmd),
					   APM_CMD_SHARED_MEM_UNMAP_REGIONS,
					   token);
	if (IS_ERR(pkt))
		return PTR_ERR(pkt);

	cmd = (void *)pkt + GPR_HDR_SIZE;
	cmd->mem_map_handle = *handlep;

	sender->map_out = handlep;
	ret = q6apm_voice_send_sync(sender, pkt, 0);
	sender->map_out = NULL;
	kfree(pkt);
	return ret;
}

static int q6apm_voice_oob_send(struct device *dev, struct q6apm_voice *vg,
				u32 opcode, dma_addr_t addr, u32 handle, u32 size)
{
	struct apm_cmd_header *hdr;
	struct gpr_pkt *pkt;
	int ret;

	/* voice-callmusic F1031: caller of every voice GRAPH_OPEN */
	if (opcode == APM_CMD_GRAPH_OPEN) {
		dev_info(dev, "voice: F1031 GRAPH_OPEN send (voice oob) from:\n");
		dump_stack();
	}
	pkt = audioreach_alloc_apm_cmd_pkt(0, opcode, 0);
	if (IS_ERR(pkt))
		return PTR_ERR(pkt);

	hdr = (void *)pkt + GPR_HDR_SIZE;
	hdr->payload_address_lsw = lower_32_bits(addr);
	hdr->payload_address_msw = upper_32_bits(addr);
	hdr->mem_map_handle = handle;
	hdr->payload_size = size;

	ret = q6apm_voice_send_sync(vg, pkt, 0);
	kfree(pkt);
	dev_info(dev, "voice: opcode %#x size %u status %d\n", opcode, size, ret);
	return ret;
}

static int q6apm_voice_mgmt(struct device *dev, struct q6apm_voice *vg,
			    u32 opcode, const u32 *sgs, int n)
{
	struct q6apm_voice_mgmt *cmd;
	int psize = VOICE_MGMT_PSIZE(cmd, n);
	struct gpr_pkt *pkt;
	int ret;

	pkt = audioreach_alloc_apm_cmd_pkt(psize, opcode, 0);
	if (IS_ERR(pkt))
		return PTR_ERR(pkt);

	cmd = (void *)pkt + GPR_HDR_SIZE + APM_CMD_HDR_SIZE;
	cmd->param_data.module_instance_id = APM_MODULE_INSTANCE_ID;
	cmd->param_data.param_id = APM_PARAM_ID_SUB_GRAPH_LIST;
	cmd->param_data.param_size = psize - APM_MODULE_PARAM_DATA_SIZE;
	cmd->num_sub_graphs = n;
	memcpy(cmd->sub_graph_id_list, sgs, n * sizeof(u32));

	ret = q6apm_voice_send_sync(vg, pkt, 0);
	kfree(pkt);
	dev_info(dev, "voice: opcode %#x sub-graphs %d status %d\n", opcode, n, ret);
	return ret;
}

static int q6apm_voice_setup_graph(struct device *dev, struct q6apm *apm,
				   struct q6apm_dai_data *pdata,
				   struct q6apm_voice *vg, int graph_id,
				   bool capture, struct q6apm_voice *sh)
{
	const char *side = capture ? "TX" : "RX";
	int ret;

	vg->buf = sh->buf;
	vg->addr = sh->addr;
	vg->handle = sh->handle;
	vg->sid = pdata->sid;
	vg->graph_id = graph_id;
	vg->apm = apm;
	vg->dev = dev;
	vg->map = sh->map;
	init_waitqueue_head(&vg->wait);
	mutex_init(&vg->lock);
	vg->port = gpr_alloc_port_id(apm->gdev, dev, q6apm_voice_callback, vg,
				     capture ? VOICE_TX_GPR_PORT : VOICE_RX_GPR_PORT);
	if (IS_ERR(vg->port)) {
		ret = PTR_ERR(vg->port);
		vg->port = NULL;
		vg->buf = NULL;
		vg->addr = 0;
		vg->handle = 0;
		vg->map = NULL;
		return ret;
	}
	dev_info(dev, "voice: %s GPR src port %#x\n", side, vg->port->id);
	dev_info(dev, "voice: %s shared map graph %d handle %#x off %#x\n",
		 side, graph_id, vg->handle, VOICE_GRAPH_OFF);
	return 0;
}

static int q6apm_voice_post_open_cfg(struct device *dev,
				     struct q6apm_voice *vg, bool capture)
{
	const u8 *cfg_blob = capture ? vg_tx_open_cfg_spf : vg_open_cfg_spf;
	size_t cfg_len = capture ? VG_TX_OPEN_CFG_LEN : VG_OPEN_CFG_LEN;
	u32 cfg_off = capture ? VOICE_TX_SETCFG_OFF : VOICE_RX_CFG_OFF;
	const char *side = capture ? "TX" : "RX";
	int ret;

	/* Stock sends a graph-module SET_CFG right after each GRAPH_OPEN,
	 * before the VCPM REGISTER_CFG tables (F0845). RX 232 B targets
	 * b0000045, TX 208 B targets b0000039 (F0869).
	 */
	memcpy((u8 *)vg->buf + cfg_off, cfg_blob, cfg_len);
	ret = q6apm_voice_oob_send(dev, vg, APM_CMD_SET_CFG,
				   vg->addr + cfg_off, vg->handle, cfg_len);
	dev_info(dev, "voice: %s post-open SET_CFG %zu B lsw %#x status %d\n",
		 side, cfg_len, cfg_off, ret);
	return ret;
}

static int q6apm_voice_incall_music_cfg(struct device *dev, struct q6apm_voice *tx);
static int q6apm_voice_callmusic_mix_cal(struct device *dev, struct q6apm_voice *tx);
static int q6apm_voice_incall_record_cfg(struct device *dev, struct q6apm_voice *tx);
static int q6apm_voice_inband_cfg(struct device *dev, struct q6apm_voice *vg,
				  const char *label, u32 iid, u32 pid,
				  const void *val, u32 bytes);

/* voice-callmusic-stockpair (F1071): StockPair opens the stock VoLTE pair in stock's order (12-15 gsl trace, F1061):
 * RX GRAPH_OPEN 3,264 B, RX SET_CFG 232 B, TX GRAPH_OPEN 3,704 B, TX SET_CFG 208 B. The SH graph is opened before
 * this (the pair references 0x4612 and 0x4614). The combined, non-proxy, mix-cal and record cfgs are not sent. */
static int q6apm_voice_stockpair_open(struct device *dev, struct q6apm_voice *rx,
				      struct q6apm_voice *tx)
{
	int ret;

	memcpy((u8 *)rx->buf + VOICE_GRAPH_OFF, vg_stockpair_rx_open_spf, VG_STOCKPAIR_RX_OPEN_LEN);
	ret = q6apm_voice_oob_send(dev, rx, APM_CMD_GRAPH_OPEN, rx->addr + VOICE_GRAPH_OFF,
				   rx->handle, VG_STOCKPAIR_RX_OPEN_LEN);
	dev_info(dev, "voice: StockPair RX GRAPH_OPEN %u B status %d\n", VG_STOCKPAIR_RX_OPEN_LEN, ret);
	if (ret)
		return ret;
	rx->open = true;
	ret = q6apm_voice_post_open_cfg(dev, rx, false);
	if (ret)
		return ret;

	/* voice-callmusic-stockpair2 (F1073): StockPair2 sends the TX open with five dangling connections removed */
	if (voice_shared.hpcm == VOICE_HPCM_STOCKPAIR2) {
		memcpy((u8 *)tx->buf + VOICE_GRAPH_OFF, vg_stockpair2_tx_open_spf, VG_STOCKPAIR2_TX_OPEN_LEN);
		ret = q6apm_voice_oob_send(dev, tx, APM_CMD_GRAPH_OPEN, tx->addr + VOICE_GRAPH_OFF,
					   tx->handle, VG_STOCKPAIR2_TX_OPEN_LEN);
		dev_info(dev, "voice: StockPair2 TX GRAPH_OPEN %u B status %d\n", VG_STOCKPAIR2_TX_OPEN_LEN, ret);
	} else {
		memcpy((u8 *)tx->buf + VOICE_GRAPH_OFF, vg_tx_open_spf, VG_TX_OPEN_LEN);
		ret = q6apm_voice_oob_send(dev, tx, APM_CMD_GRAPH_OPEN, tx->addr + VOICE_GRAPH_OFF,
					   tx->handle, VG_TX_OPEN_LEN);
		dev_info(dev, "voice: StockPair TX GRAPH_OPEN %u B status %d\n", VG_TX_OPEN_LEN, ret);
	}
	if (ret)
		return ret;
	tx->open = true;
	return q6apm_voice_post_open_cfg(dev, tx, true);
}

/* callrec-dl-5 (F1098): the CallMusicChainRec RX blob of the selected variant; 0 is the F1094 blob.
 * callrec-dl-7 (F1100): variants 5..9 are the bisection of the three added modules (V4 = all three). */
static const u8 *chainrx_variant_blob(int v, u32 *len)
{
	switch (v) {
	case 1: *len = VG_CHAINRX_V1_LEN; return vg_chainrx_v1_spf;
	case 2: *len = VG_CHAINRX_V2_LEN; return vg_chainrx_v2_spf;
	case 3: *len = VG_CHAINRX_V3_LEN; return vg_chainrx_v3_spf;
	case 4: *len = VG_CHAINRX_V4_LEN; return vg_chainrx_v4_spf;
	case 5: *len = VG_CHAINRX_V5_LEN; return vg_chainrx_v5_spf;
	case 6: *len = VG_CHAINRX_V6_LEN; return vg_chainrx_v6_spf;
	case 7: *len = VG_CHAINRX_V7_LEN; return vg_chainrx_v7_spf;
	case 8: *len = VG_CHAINRX_V8_LEN; return vg_chainrx_v8_spf;
	case 9: *len = VG_CHAINRX_V9_LEN; return vg_chainrx_v9_spf;
	case 10:
	case 12: *len = VG_CHAINRX_V10_LEN; return vg_chainrx_v10_spf;
	case 11: *len = VG_CHAINRX_V11_LEN; return vg_chainrx_v11_spf;
	/* callrec-dl-12 (F1108): V13 = V10 + dangling 0x4560:3->0x429a:2; V14 uses V13; V15 uses V10 */
	case 13:
	case 14:
	/* callrec-dl-16 (F1115): variants 16 and 17 use the V14 combined open; only their record differs */
	case 16:
	case 17: *len = VG_CHAINRX_V13_LEN; return vg_chainrx_v13_spf;
	/* callrec-dl-18 (F1118): V18 = V13 + sub-graph 0xb0000041 (0x41b7, 0x41b8); V19 = V18 + 0x4561 in b41 (stock) */
	case 18: *len = VG_CHAINRX_V18_LEN; return vg_chainrx_v18_spf;
	case 19: *len = VG_CHAINRX_V19_LEN; return vg_chainrx_v19_spf;
	case 15: *len = VG_CHAINRX_V10_LEN; return vg_chainrx_v10_spf;
	default: *len = VG_CALLMUSIC_CHAINRX_LEN; return vg_callmusic_chainrx_spf;
	}
}

static int q6apm_voice_open_paired(struct device *dev, struct q6apm *apm,
				   struct q6apm_dai_data *pdata,
				   struct q6apm_voice *rx,
				   struct q6apm_voice *tx,
				   struct q6apm_voice *sh)
{
	int ret;

	BUILD_BUG_ON(VOICE_OPEN_COMBINED_LEN != 2432);
	BUILD_BUG_ON(VOICE_OPEN_COMBINED_FALLBACK_LEN != 2224);
	BUILD_BUG_ON(VOICE_GRAPH_OFF + VG_CALLMUSIC_CHAIN_LEN > VOICE_CALLMUSIC_CAL_OFF);
	BUILD_BUG_ON(VOICE_GRAPH_OFF + VG_CALLMUSIC_CHAINRX_LEN > VOICE_CALLMUSIC_CAL_OFF);
	BUILD_BUG_ON(VOICE_GRAPH_OFF + VG_CHAINRX_V1_LEN > VOICE_CALLMUSIC_CAL_OFF);
	BUILD_BUG_ON(VOICE_GRAPH_OFF + VG_CHAINRX_V2_LEN > VOICE_CALLMUSIC_CAL_OFF);
	BUILD_BUG_ON(VOICE_GRAPH_OFF + VG_CHAINRX_V3_LEN > VOICE_CALLMUSIC_CAL_OFF);
	BUILD_BUG_ON(VOICE_GRAPH_OFF + VG_CHAINRX_V4_LEN > VOICE_CALLMUSIC_CAL_OFF);
	BUILD_BUG_ON(VOICE_GRAPH_OFF + VG_CHAINRX_V10_LEN > VOICE_CALLMUSIC_CAL_OFF);
	BUILD_BUG_ON(VOICE_GRAPH_OFF + VG_CHAINRX_V11_LEN > VOICE_CALLMUSIC_CAL_OFF);
	BUILD_BUG_ON(VOICE_GRAPH_OFF + VG_CHAINRX_V18_LEN > VOICE_CALLMUSIC_CAL_OFF);
	BUILD_BUG_ON(VOICE_GRAPH_OFF + VG_CHAINRX_V19_LEN > VOICE_CALLMUSIC_CAL_OFF);
	ret = q6apm_voice_setup_graph(dev, apm, pdata, rx,
				      VOICE_DAI_ID_PLAYBACK, false, sh);
	if (ret)
		return ret;
	ret = q6apm_voice_setup_graph(dev, apm, pdata, tx,
				      VOICE_DAI_ID_CAPTURE, true, sh);
	if (ret) {
		gpr_free_port(rx->port);
		rx->port = NULL;
		rx->buf = NULL;
		rx->addr = 0;
		rx->handle = 0;
		rx->map = NULL;
		return ret;
	}

	/* voice-callmusic-stockpair (F1071): the stock pair replaces the combined and non-proxy opens */
	if (voice_shared.hpcm == VOICE_HPCM_STOCKPAIR || voice_shared.hpcm == VOICE_HPCM_STOCKPAIR2)
		return q6apm_voice_stockpair_open(dev, rx, tx);

	/* One 4-proxy-SG combined GRAPH_OPEN (F0873/F0880/F0882/F0883: RX
	 * 0xb0000044 + 0xb0000040, TX 0xb000003f + 0xb00000b1) sent via the RX
	 * port, so APM/VCPM creates one VSID object (F0860). F0881's 15/16-module
	 * timeouts were opened after the 14-module 3-SG SH graph; the SH graph is
	 * now pruned to 3 modules/480 B (F0883), freeing ADSP heap 0x40. The
	 * 20-module 2,464 B, 16-module 2,272 B and 15-module 0x4598-only
	 * blobs still timed out -110; probe the 15-module 2,208 B blob
	 * restoring 0x4447 only.
	 */
	/* voice-callmusic-port-3 (F1057): CallMusic opens the 2,320 B voice base (MFC 0x458b, no INCALL_MUSIC);
	 * INCALL_MUSIC is its own GRAPH_OPEN after the TX START (q6apm_voice_callmusic_music_start). */
	{
		u32 rec_len = 0;
		const u8 *rec_blob = chainrx_variant_blob(voice_shared.chainrx_variant, &rec_len);
		const u8 *open_blob = voice_shared.hpcm == VOICE_HPCM_CALLMUSICCHAINREC ? rec_blob :
				      voice_shared.hpcm == VOICE_HPCM_CALLMUSICCHAIN ? vg_callmusic_chain_spf :
				      voice_shared.callmusic ? vg_callmusic_base_spf :
				      voice_shared.hpcm_on ? vg_hpcm_open_combined_spf : vg_open_combined_fallback_spf;
		u32 open_len = voice_shared.hpcm == VOICE_HPCM_CALLMUSICCHAINREC ? rec_len :
			       voice_shared.hpcm == VOICE_HPCM_CALLMUSICCHAIN ? VG_CALLMUSIC_CHAIN_LEN :
			       voice_shared.callmusic ? VG_CALLMUSIC_BASE_LEN :
			       voice_shared.hpcm_on ? VG_HPCM_OPEN_COMBINED_LEN : VG_OPEN_COMBINED_FALLBACK_LEN;

		memcpy((u8 *)rx->buf + VOICE_GRAPH_OFF, open_blob, open_len);
		ret = q6apm_voice_oob_send(dev, rx, APM_CMD_GRAPH_OPEN,
					   rx->addr + VOICE_GRAPH_OFF, rx->handle, open_len);
		dev_info(dev, "voice: RX TX combined GRAPH_OPEN %u B status %d\n", open_len, ret);
	}
	if (ret)
		return ret;
	rx->open = true;
	tx->open = true;

	/* callrec-dl-18 step 3 (F1144): stock's 656 B RX OOB SET_CFG, after the first RX open (variant 19) */
	if (voice_shared.callrec && voice_shared.chainrx_variant == 19) {
		BUILD_BUG_ON(VOICE_RX_CAL656_OFF + VG_RX_CAL656_LEN > VOICE_MAP_SIZE);
		memcpy((u8 *)rx->buf + VOICE_RX_CAL656_OFF, vg_rx_cal656_spf, VG_RX_CAL656_LEN);
		ret = q6apm_voice_oob_send(dev, rx, APM_CMD_SET_CFG, rx->addr + VOICE_RX_CAL656_OFF,
					   rx->handle, VG_RX_CAL656_LEN);
		dev_info(dev, "voice: RX OOB SET_CFG %u B (stock 656 B) status %d\n", VG_RX_CAL656_LEN, ret);
		if (ret)
			return ret;
	}

	/* voice-hpcm 21 (F0936): Silent's INCALL_MUSIC sub-graph is part of this open (CallMusic opens it later). */
	if (voice_shared.hpcm_on) {
		ret = q6apm_voice_incall_music_cfg(dev, tx);
		if (ret)
			return ret;
	}
	if (voice_shared.callmusic) {
		ret = q6apm_voice_callmusic_mix_cal(dev, tx);
		if (ret)
			return ret;
	}
	if (voice_shared.hpcm_on) {
		/* voice-hpcm 49 (F0964): INCALL_RECORD 0xb00000d0 is in this open; its cal and RD cfg follow it */
		ret = q6apm_voice_incall_record_cfg(dev, tx);
		if (ret)
			dev_warn(dev, "voice: INCALL_RECORD cfg failed (%d); playback continues\n", ret);
	}

	/* Separate non-proxy GRAPH_OPEN for the hardware endpoint SGs
	 * 0xb0000045 (RX) + 0xb0000039 (TX mic 0x43af): no proxy SGs, so
	 * VCPM's graph-info stays at the 4-proxy-SG combined open's budget
	 * (F0873/F0872/F0869).
	 */
	/* voice-hpcm 72 (F0986): the stock non-proxy blob keeps 0x4167:15 -> 0x4448:2, so 0x4448:2 keeps an
	 * input now that 0x4597:1 feeds 0x4085:2 (offline loopback) instead of 0x4448:2.
	 */
	memcpy((u8 *)rx->buf + VOICE_GRAPH_OFF,
	       vg_open_nonproxy_spf, VG_OPEN_NONPROXY_LEN);
	ret = q6apm_voice_oob_send(dev, rx, APM_CMD_GRAPH_OPEN,
				   rx->addr + VOICE_GRAPH_OFF, rx->handle,
				   VG_OPEN_NONPROXY_LEN);
	dev_info(dev, "voice: RX TX non-proxy GRAPH_OPEN %u B status %d\n",
		 VG_OPEN_NONPROXY_LEN, ret);
	if (ret)
		return ret;

	ret = q6apm_voice_post_open_cfg(dev, rx, false);
	if (ret)
		return ret;
	return q6apm_voice_post_open_cfg(dev, tx, true);
}

static int q6apm_voice_inband_cfg(struct device *dev, struct q6apm_voice *vg,
				  const char *label, u32 iid, u32 pid,
				  const void *val, u32 bytes)
{
	u32 psize = ALIGN(APM_MODULE_PARAM_DATA_SIZE + bytes, 8);
	struct apm_module_param_data *pd;
	struct gpr_pkt *pkt;
	int ret;

	pkt = audioreach_alloc_apm_cmd_pkt(psize, APM_CMD_SET_CFG, 0);
	if (IS_ERR(pkt))
		return PTR_ERR(pkt);

	pkt->hdr.dest_port = iid;
	pd = (void *)pkt + GPR_HDR_SIZE + APM_CMD_HDR_SIZE;
	pd->module_instance_id = iid;
	pd->param_id = pid;
	pd->param_size = bytes;
	pd->error_code = 0;
	memcpy(pd + 1, val, bytes);

	ret = q6apm_voice_send_sync(vg, pkt, 0);
	kfree(pkt);
	dev_info(dev, "voice: in-band %s dest %#x iid %#x pid %#x size %u status %d\n",
		 label, iid, iid, pid, bytes, ret);
	return ret;
}

static void q6apm_voice_shared_teardown(struct device *dev,
					struct q6apm_voice *vg)
{
	struct q6apm_voice *map = vg->map;
	int ret;

	if (vg->open)
		q6apm_voice_mgmt(dev, vg, APM_CMD_GRAPH_STOP,
				 voice_sh_sg, ARRAY_SIZE(voice_sh_sg));
	if (vg->buf && vg->port) {
		ret = q6apm_voice_unmap(vg, VOICE_SHARED_GRAPH_ID, &vg->handle);
		dev_info(dev, "voice: SH unmap status %d\n", ret);
	}
	if (vg->open) {
		q6apm_voice_mgmt(dev, vg, APM_CMD_GRAPH_CLOSE,
				 voice_sh_sg, ARRAY_SIZE(voice_sh_sg));
		vg->open = false;
	}
	if (vg->buf) {
		dma_free_coherent(dev, VOICE_MAP_SIZE, vg->buf, vg->phys);
		vg->buf = NULL;
	}
	vg->phys = 0;
	vg->addr = 0;
	vg->handle = 0;
	if (vg->port) {
		gpr_free_port(vg->port);
		vg->port = NULL;
	}
	vg->map = NULL;
	if (map) {
		if (map->port) {
			gpr_free_port(map->port);
			map->port = NULL;
		}
		map->map = NULL;
	}
}

static int q6apm_voice_map_port_start(struct device *dev, struct q6apm *apm,
				      struct q6apm_dai_data *pdata,
				      struct q6apm_voice *vg)
{
	int ret;

	vg->apm = apm;
	vg->dev = dev;
	vg->sid = pdata->sid;
	init_waitqueue_head(&vg->wait);
	mutex_init(&vg->lock);
	vg->port = gpr_alloc_port_id(apm->gdev, dev, q6apm_voice_callback, vg,
				     VOICE_MAP_GPR_PORT);
	if (IS_ERR(vg->port)) {
		ret = PTR_ERR(vg->port);
		vg->port = NULL;
		return ret;
	}
	dev_info(dev, "voice: map GPR src port %#x\n", vg->port->id);
	return 0;
}

static int q6apm_voice_hpcm_map(struct device *dev, struct q6apm_dai_data *pdata);

static int q6apm_voice_shared_open(struct device *dev, struct q6apm *apm,
				   struct q6apm_dai_data *pdata,
				   struct q6apm_voice *vg,
				   struct q6apm_voice *map)
{
	const u8 *sh_blob;
	int ret;

	ret = q6apm_voice_map_port_start(dev, apm, pdata, map);
	if (ret)
		return ret;
	/* HPCM (1e): the RD endpoint's GRAPH_START needs the ring mapped; CallMusic maps it for WR. */
	if (voice_shared.hpcm_on || voice_shared.callmusic || voice_shared.callrec) {
		ret = q6apm_voice_hpcm_map(dev, pdata);
		if (ret) {
			/* the map port would leak and starve later opens (-28) */
			if (map->port)
				gpr_free_port(map->port);
			map->port = NULL;
			goto err;
		}
	}

	vg->apm = apm;
	vg->dev = dev;
	vg->sid = pdata->sid;
	vg->map = map;
	init_waitqueue_head(&vg->wait);
	mutex_init(&vg->lock);
	vg->port = gpr_alloc_port_id(apm->gdev, dev, q6apm_voice_callback, vg,
				     VOICE_SH_GPR_PORT);
	if (IS_ERR(vg->port)) {
		ret = PTR_ERR(vg->port);
		vg->port = NULL;
		goto err;
	}
	dev_info(dev, "voice: SH GPR src port %#x\n", vg->port->id);

	ret = q6apm_voice_map(vg, VOICE_SHARED_GRAPH_ID, &vg->buf, &vg->phys,
			      &vg->handle, &vg->addr, VOICE_MAP_SIZE);
	if (ret)
		goto err;
	dev_info(dev, "voice: SH shared map handle %#x addr %pad size %u\n",
		 vg->handle, &vg->addr, VOICE_MAP_SIZE);
	/* voice_shared.map is still set for the SH graph's own mapping (F0923);
	 * the RD ring no longer reads it (F0976).
	 */
	voice_shared.map.buf = vg->buf;
	voice_shared.map.addr = vg->addr;
	voice_shared.map.handle = vg->handle;

	BUILD_BUG_ON(VG_SH_MIN_OPEN_LEN != 480);
	BUILD_BUG_ON(VG_HPCM_SH_OPEN_LEN != 480);
	sh_blob = vg_sh_min_open_spf;
	memcpy((u8 *)vg->buf + VOICE_GRAPH_OFF, sh_blob,
	       VG_SH_MIN_OPEN_LEN);
	ret = q6apm_voice_oob_send(dev, vg, APM_CMD_GRAPH_OPEN,
				   vg->addr + VOICE_GRAPH_OFF,
				   vg->handle, VG_SH_MIN_OPEN_LEN);
	dev_info(dev, "voice: SH 3-module GRAPH_OPEN %u B status %d\n",
		 VG_SH_MIN_OPEN_LEN, ret);
	if (ret)
		goto err;
	vg->open = true;
	return 0;

err:
	q6apm_voice_shared_teardown(dev, vg);
	return ret;
}

static int q6apm_voice_shared_cfg_start(struct device *dev,
					struct q6apm_voice *vg)
{
	const u32 i2s_mf[3] = { 48000, 0x00020018, 1 };
	const u32 i2s_cfg[3] = { 0, 1, 0x00010002 };
	int ret;

	BUILD_BUG_ON(VG_SH_MIN_CFG_LEN != 344);
	memcpy((u8 *)vg->buf + VOICE_SH_CFG_OFF, vg_sh_min_cfg_spf,
	       VG_SH_MIN_CFG_LEN);
	ret = q6apm_voice_oob_send(dev, vg, APM_CMD_SET_CFG,
				   vg->addr + VOICE_SH_CFG_OFF,
				   vg->handle, VG_SH_MIN_CFG_LEN);
	dev_info(dev, "voice: SH post-open SET_CFG %u B status %d\n",
		 VG_SH_MIN_CFG_LEN, ret);
	if (ret)
		goto err;

	ret = q6apm_voice_inband_cfg(dev, vg, "SH hw-ep mf",
				     MODULE_IID_I2S_SINK,
				     PARAM_ID_HW_EP_MF_CFG, i2s_mf,
				     sizeof(i2s_mf));
	if (ret)
		goto err;
	ret = q6apm_voice_inband_cfg(dev, vg, "SH i2s intf",
				     MODULE_IID_I2S_SINK,
				     PARAM_ID_I2S_INTF_CFG, i2s_cfg,
				     sizeof(i2s_cfg));
	if (ret)
		goto err;
	ret = q6apm_voice_mgmt(dev, vg, APM_CMD_GRAPH_START,
			       voice_sh_sg, ARRAY_SIZE(voice_sh_sg));
	dev_info(dev, "voice: SH GRAPH_START status %d\n", ret);
	if (ret)
		goto err;
	return 0;

err:
	q6apm_voice_shared_teardown(dev, vg);
	return ret;
}

static int q6apm_voice_shared_start(struct device *dev, struct q6apm *apm,
				    struct q6apm_dai_data *pdata,
				    struct q6apm_voice *vg,
				    struct q6apm_voice *map)
{
	int ret;

	ret = q6apm_voice_shared_open(dev, apm, pdata, vg, map);
	if (ret)
		return ret;
	return q6apm_voice_shared_cfg_start(dev, vg);
}

static bool q6apm_voice_vcpm_big(bool capture, int i)
{
	return capture ? i == 1 : i == 0;
}

static u32 q6apm_voice_vcpm_off(bool capture, int i)
{
	if (q6apm_voice_vcpm_big(capture, i))
		return VOICE_VCPM_MAP_OFF;
	if (capture)
		return VOICE_TX_VCPM0_OFF;
	return i == 1 ? VOICE_RX_VCPM1_OFF : VOICE_RX_VCPM2_OFF;
}

static int q6apm_voice_register_vcpm(struct device *dev,
				     struct q6apm_voice *vg, bool capture,
				     const u32 *sgs, int nsg)
{
	const struct vg_vcpm_sg *vcpm = capture ? vg_tx_vcpm_sg : vg_vcpm_sg;
	int nvcpm = capture ? ARRAY_SIZE(vg_tx_vcpm_sg) : ARRAY_SIZE(vg_vcpm_sg);
	const char *side = capture ? "TX" : "RX";
	int i, ret;

	for (i = 0; i < nvcpm; i++) {
		u32 off = q6apm_voice_vcpm_off(capture, i);
		u32 handle;
		u8 *dst;

		if (!q6apm_voice_sg_in(sgs, nsg, vcpm[i].sg_id)) {
			dev_info(dev, "voice: %s VCPM REGISTER skip %u B sg %#x (not opened)\n",
				 side, vcpm[i].len, vcpm[i].sg_id);
			continue;
		}
		if (q6apm_voice_vcpm_big(capture, i)) {
			vg->vcpm_size = ALIGN(vcpm[i].len, 4096);
			ret = q6apm_voice_map(vg, vg->graph_id, &vg->vcpm_buf,
					      &vg->vcpm_phys, &vg->vcpm_handle,
					      &vg->vcpm_addr, vg->vcpm_size);
			if (ret)
				return ret;
			dst = (u8 *)vg->vcpm_buf + off;
			handle = vg->vcpm_handle;
		} else {
			dst = (u8 *)vg->buf + off;
			handle = vg->handle;
		}
		memcpy(dst, vcpm[i].data, vcpm[i].len);
		ret = q6apm_voice_oob_send(dev, vg, APM_CMD_REGISTER_CFG,
					   (q6apm_voice_vcpm_big(capture, i) ?
					    vg->vcpm_addr : vg->addr) + off,
					   handle, vcpm[i].len);
		dev_info(dev, "voice: %s VCPM REGISTER %u B off %#x handle %#x status %d\n",
			 side, vcpm[i].len, off, handle, ret);
		if (ret)
			return ret;
	}
	return 0;
}

static void q6apm_voice_deregister_vcpm(struct device *dev,
					struct q6apm_voice *vg, bool capture,
					const u32 *sgs, int nsg)
{
	const struct vg_vcpm_sg *vcpm = capture ? vg_tx_vcpm_sg : vg_vcpm_sg;
	int nvcpm = capture ? ARRAY_SIZE(vg_tx_vcpm_sg) : ARRAY_SIZE(vg_vcpm_sg);
	int i;

	for (i = 0; i < nvcpm; i++) {
		u32 off = q6apm_voice_vcpm_off(capture, i);
		u32 handle = q6apm_voice_vcpm_big(capture, i) ?
			vg->vcpm_handle : vg->handle;

		if (!q6apm_voice_sg_in(sgs, nsg, vcpm[i].sg_id))
			continue;
		q6apm_voice_oob_send(dev, vg, APM_CMD_DEREGISTER_CFG,
				     (q6apm_voice_vcpm_big(capture, i) ?
				      vg->vcpm_addr : vg->addr) + off,
				     handle, vcpm[i].len);
	}
}

static void q6apm_voice_teardown_sgs(struct device *dev, int graph_id,
				     struct q6apm_voice *vg, bool capture,
				     const u32 *sgs, int nsg)
{
	const char *side = capture ? "TX" : "RX";
	int ret;

	if (!vg || !vg->port || !vg->buf)
		return;

	if (vg->open) {
		q6apm_voice_mgmt(dev, vg, APM_CMD_GRAPH_STOP, sgs, nsg);
		q6apm_voice_deregister_vcpm(dev, vg, capture, sgs, nsg);
	}
	if (vg->vcpm_handle && vg->port) {
		ret = q6apm_voice_unmap(vg, graph_id, &vg->vcpm_handle);
		dev_info(dev, "voice: %s VCPM unmap status %d\n", side, ret);
	}
	vg->vcpm_handle = 0;
	if (vg->open) {
		q6apm_voice_mgmt(dev, vg, APM_CMD_GRAPH_CLOSE, sgs, nsg);
		vg->open = false;
	}
	if (vg->vcpm_buf) {
		dma_free_coherent(dev, vg->vcpm_size, vg->vcpm_buf,
				  vg->vcpm_phys);
		vg->vcpm_buf = NULL;
		vg->vcpm_phys = 0;
		vg->vcpm_addr = 0;
		vg->vcpm_size = 0;
	}
	if (vg->port) {
		gpr_free_port(vg->port);
		vg->port = NULL;
	}
	vg->buf = NULL;
	vg->addr = 0;
	vg->handle = 0;
	vg->map = NULL;
}

/* DATA_CMD_WR_SH_MEM_EP_MEDIA_FORMAT to the TX source iid 0x43af (F0902 3.2b):
 * 48 kHz S16_LE stereo, the format of the 10 ms ring.
 */
static int q6apm_voice_hpcm_wr_fmt(struct device *dev, struct q6apm_voice *vg)
{
	struct hpcm_wr_fmt {
		struct media_format hdr;
		struct payload_media_fmt_pcm pcm;
		u8 map[2];
		u8 pad[2];	/* GPR packets are 4-byte aligned (1h) */
	} __packed;
	struct hpcm_wr_fmt *fmt;
	struct gpr_pkt *pkt __free(kfree);
	int ret;

	/* With the APM command header, as audioreach_compr_set_param does (1i). */
	pkt = audioreach_alloc_cmd_pkt(sizeof(*fmt), DATA_CMD_WR_SH_MEM_EP_MEDIA_FORMAT, 0,
				       vg->port->id, VOICE_INCALL_WR_IID);
	if (IS_ERR(pkt))
		return PTR_ERR(pkt);
	fmt = (void *)pkt + GPR_HDR_SIZE;
	fmt->hdr.data_format = DATA_FORMAT_FIXED_POINT;
	fmt->hdr.fmt_id = MEDIA_FMT_ID_PCM;
	fmt->hdr.payload_size = sizeof(fmt->pcm) + sizeof(fmt->map);
	fmt->pcm.sample_rate = 48000;
	fmt->pcm.bit_width = 32;
	fmt->pcm.alignment = PCM_LSB_ALIGNED;
	fmt->pcm.bits_per_sample = 32;
	fmt->pcm.q_factor = 31;
	fmt->pcm.endianness = PCM_LITTLE_ENDIAN;
	fmt->pcm.num_channels = 2;
	fmt->map[0] = 1;	/* PCM_CHANNEL_L */
	fmt->map[1] = 2;	/* PCM_CHANNEL_R */
	/* voice-hpcm 6 (F0916): sent without a wait; its ack does not use the result slot
	 * (q6apm_voice_callback() skips it), so no command's waiter can be satisfied by it.
	 */
	ret = gpr_send_port_pkt(vg->port, pkt);
	dev_info(dev, "voice: HPCM WR media format 48k S32 2ch to %#x status %d\n",
		 VOICE_INCALL_WR_IID, ret);
	/* gpr_send_port_pkt returns the packet size on success; only a negative value is a failure. */
	return ret < 0 ? ret : 0;
}

static int q6apm_voice_hpcm_map(struct device *dev, struct q6apm_dai_data *pdata)
{
	struct q6apm_voice *m = &voice_shared.hpcm_map;
	struct q6apm_voice *base = &voice_shared.map;
	int ret;

	m->apm = base->apm;
	m->dev = dev;
	m->sid = pdata->sid;
	m->map = base;
	init_waitqueue_head(&m->wait);
	ret = q6apm_voice_map(m, VOICE_HPCM_GRAPH_ID, &m->buf, &m->phys,
			      &m->handle, &m->addr, VOICE_HPCM_MAP_SIZE);
	if (ret)
		return ret;
	memset(m->buf, 0, VOICE_HPCM_MAP_SIZE);
	dev_info(dev, "voice: HPCM ring map handle %#x addr %pad size %u\n",
		 m->handle, &m->addr, VOICE_HPCM_MAP_SIZE);
	return 0;
}

static void q6apm_voice_hpcm_unmap(struct device *dev)
{
	struct q6apm_voice *m = &voice_shared.hpcm_map;
	int ret = 0;

	if (!m->buf)
		return;
	if (m->handle)
		ret = q6apm_voice_unmap(m, VOICE_HPCM_GRAPH_ID, &m->handle);
	dev_info(dev, "voice: HPCM ring unmap status %d (sends WR %d RD %d, DONE WR %d RD %d)\n",
		 ret, atomic_read(&hpcm_cnt[0]), atomic_read(&hpcm_cnt[1]),
		 atomic_read(&hpcm_cnt[2]), atomic_read(&hpcm_cnt[3]));
	if (hpcm_rd_dbg)
		dev_info(dev, "callrec-dl-15 RD read totals: pattern %d zero %d data %d\n",
			 atomic_read(&hpcm_rd_dbg_cls[0]), atomic_read(&hpcm_rd_dbg_cls[1]),
			 atomic_read(&hpcm_rd_dbg_cls[2]));
	dma_free_coherent(dev, VOICE_HPCM_MAP_SIZE, m->buf, m->phys);
	m->buf = NULL;
	m->handle = 0;
	m->addr = 0;
}

/* voice-callmusic (F1021): WR playback runs in Silent (both streams) and in CallMusic (playback only);
 * capture and RD stay Silent-only. */
static bool q6apm_hpcm_wr_path(struct snd_pcm_substream *sub)
{
	return voice_shared.hpcm_on ||
	       (voice_shared.callmusic && sub->stream == SNDRV_PCM_STREAM_PLAYBACK) ||
	       (voice_shared.callrec && sub->stream == SNDRV_PCM_STREAM_CAPTURE);
}

static int q6apm_hpcm_prime(struct device *dev, struct q6apm_dai_rtd *prtd)
{
	struct snd_pcm_substream *sub = prtd->substream;
	int s;

	u32 period = q6apm_hpcm_period_bytes(sub->stream);
	u32 periods = q6apm_hpcm_periods(sub->stream);

	if (!sub->runtime->dma_area || !voice_shared.hpcm_map.buf ||
	    snd_pcm_lib_period_bytes(sub) != period ||
	    snd_pcm_lib_buffer_bytes(sub) != period * periods) {
		dev_err(dev, "voice: HPCM needs %u periods of %u B\n",
			periods, period);
		return -EINVAL;
	}
	prtd->hpcm_pos = 0;
	/* voice-hpcm 69 (F0983): PLAYBACK primes all WR periods; CAPTURE still primes half the RD ring (F0922). */
	periods /= 2;
	if (sub->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		voice_shared.hpcm_play = prtd;
		for (s = 0; s < periods; s++)
			q6apm_hpcm_wr_slot(prtd, s, false);
		/* voice-hpcm 36 (F0953): the timer continues the WR ring after the primed slots */
		voice_shared.hpcm_wr_next = periods % VOICE_HPCM_WR_PERIODS;
	} else {
		voice_shared.hpcm_cap = prtd;
		/* callrec-dl-15 (F1113): the pattern is in place before the first RD send (and before START) */
		if (hpcm_rd_dbg) {
			memset(voice_shared.hpcm_map.buf + VOICE_HPCM_RD_OFF, 0x5a, VOICE_HPCM_RD_RING_BYTES);
			memset(sub->runtime->dma_area, 0x5a, snd_pcm_lib_buffer_bytes(sub));
			for (s = 0; s < ARRAY_SIZE(hpcm_rd_dbg_cls); s++)
				atomic_set(&hpcm_rd_dbg_cls[s], 0);
			dev_info(dev, "callrec-dl-15 RD pattern: RD ring %u B and ALSA capture ring %zu B filled 0x5a\n",
				 VOICE_HPCM_RD_RING_BYTES, snd_pcm_lib_buffer_bytes(sub));
		}
		for (s = 0; s < periods; s++)
			q6apm_hpcm_rd_send(s);
	}
	dev_info(dev, "voice: HPCM %s primed %u periods\n",
		 sub->stream == SNDRV_PCM_STREAM_PLAYBACK ? "playback" : "capture",
		 periods);
	return 0;
}

static int q6apm_voice_endpoint_cfg(struct device *dev,
				    struct q6apm_voice *vg, size_t cfg_off,
				    bool capture)
{
	const u32 fs_factor[1] = { 1 };
	int ret;

	if (capture) {
		/* Stock 0x08001063 active-channel mask is {1, 4, 3} (F0879);
		 * the three single-module params go in-band to dest 0x43af.
		 */
		const u32 cdma_cfg[3] = { 1, 4, 0x3 };
		const u32 tx_ep_mf[3] = { 48000, 0x00020010, 1 };

		ret = q6apm_voice_inband_cfg(dev, vg, "TX endpoint intf",
					     MODULE_IID_CODEC_DMA_SOURCE,
					     PARAM_ID_CODEC_DMA_INTF_CFG,
					     cdma_cfg, sizeof(cdma_cfg));
		if (ret)
			return ret;
		ret = q6apm_voice_inband_cfg(dev, vg, "TX endpoint mf",
					     MODULE_IID_CODEC_DMA_SOURCE,
					     PARAM_ID_HW_EP_MF_CFG,
					     tx_ep_mf, sizeof(tx_ep_mf));
		if (ret)
			return ret;
		ret = q6apm_voice_inband_cfg(dev, vg, "TX endpoint fs",
					     MODULE_IID_CODEC_DMA_SOURCE,
					     PARAM_ID_HW_EP_FRAME_SIZE_FACTOR,
					     fs_factor, sizeof(fs_factor));
		if (ret)
			return ret;
	} else {
		const u32 mfc_out[3] = { 48000, 0x00020018, 0x00020001 };
		u32 *w = (u32 *)((u8 *)vg->buf + cfg_off);

		/* Stock's four-SGID RX graph configures modules 0x465b and
		 * 0x41dd (0x08001024) in one 64 B SET_CFG (F0845).
		 */
		w[0] = MODULE_IID_MFC_0;
		w[1] = PARAM_ID_MFC_OUT_MEDIA_FMT;
		w[2] = sizeof(mfc_out);
		w[3] = 0;
		memcpy(&w[4], mfc_out, sizeof(mfc_out));
		w[7] = 0;
		w[8] = MODULE_IID_MFC_1;
		w[9] = PARAM_ID_MFC_OUT_MEDIA_FMT;
		w[10] = sizeof(mfc_out);
		w[11] = 0;
		memcpy(&w[12], mfc_out, sizeof(mfc_out));
		w[15] = 0;

		ret = q6apm_voice_oob_send(dev, vg, APM_CMD_SET_CFG,
					   vg->addr + cfg_off, vg->handle,
					   16 * sizeof(u32));
		dev_info(dev, "voice: RX endpoint SET_CFG 64 B status %d\n", ret);
		if (ret)
			return ret;
	}

	return 0;
}

static int q6apm_voice_cal_keys(struct device *dev, struct q6apm_voice *vg)
{
	/* Stock's active volume key is 3 (post-start .859 CAL_KEYS, F0845/F0879). */
	const u32 cal_keys[8] = {
		VOICEMMODE1, 3,
		VCPM_CAL_KEY_ID_VOLUME_LEVEL, 3,
		VCPM_CAL_KEY_ID_VOL_BOOST, 0,
		VCPM_CAL_KEY_ID_BWE, 0,
	};

	return q6apm_voice_inband_cfg(dev, vg, "RX CAL_KEYS",
				      VCPM_MODULE_INSTANCE_ID,
				      VCPM_PARAM_ID_CAL_KEYS,
				      cal_keys, sizeof(cal_keys));
}

static int q6apm_voice_cmd(struct device *dev, struct q6apm_voice *vg,
			   u32 opcode, const u32 *sgs, int nsg,
			   const char *label)
{
	int ret = q6apm_voice_mgmt(dev, vg, opcode, sgs, nsg);

	dev_info(dev, "voice: %s status %d\n", label, ret);
	return ret;
}

/*
 * The hostless voice graph owns the DSP endpoints (I2S sink on the secondary
 * MI2S and the codec DMA source on TX_CODEC_DMA_TX_3), so the normal DPCM BE
 * links never run to power the Linux-side TFA9873 pair, the WCD937x ADCs, the
 * SoundWire TX master or the TX macro.  Drive those existing BE DAIs and codec
 * DAIs directly off the shared voice graph lifetime, without opening any
 * MultiMedia or BE DSP graph.
 */
static struct snd_soc_pcm_runtime *
q6apm_voice_find_rtd(struct snd_soc_card *card, int cpu_id)
{
	struct snd_soc_pcm_runtime *rtd;

	for_each_card_rtds(card, rtd) {
		if (rtd->dai_link->num_cpus != 1)
			continue;
		if (snd_soc_rtd_to_cpu(rtd, 0)->id == cpu_id)
			return rtd;
	}
	return NULL;
}

static void q6apm_voice_params_init(struct snd_pcm_hw_params *params,
				    unsigned int rate, unsigned int channels,
				    snd_pcm_format_t format)
{
	struct snd_interval *rate_i, *chan_i;

	memset(params, 0, sizeof(*params));
	params_set_format(params, format);
	rate_i = hw_param_interval(params, SNDRV_PCM_HW_PARAM_RATE);
	rate_i->min = rate_i->max = rate;
	chan_i = hw_param_interval(params, SNDRV_PCM_HW_PARAM_CHANNELS);
	chan_i->min = chan_i->max = channels;
}

static int q6apm_voice_dai_trigger(struct snd_soc_dai *dai,
				   struct snd_pcm_substream *substream, int cmd)
{
	if (!dai->driver->ops || !dai->driver->ops->trigger)
		return 0;
	return dai->driver->ops->trigger(substream, cmd, dai);
}

static int q6apm_voice_rtd_pm_get(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_component *component;
	int i;

	for (i = 0; i < rtd->num_components; i++) {
		int ret;

		component = rtd->components[i];
		ret = pm_runtime_get_sync(component->dev);
		if (ret < 0 && ret != -EACCES) {
			pm_runtime_put_noidle(component->dev);
			while (--i >= 0)
				pm_runtime_put_autosuspend(rtd->components[i]->dev);
			return ret;
		}
	}
	return 0;
}

static void q6apm_voice_rtd_pm_put(struct snd_soc_pcm_runtime *rtd)
{
	int i;

	for (i = 0; i < rtd->num_components; i++)
		pm_runtime_put_autosuspend(rtd->components[i]->dev);
}

static void q6apm_voice_rx_release(struct snd_soc_pcm_runtime *rtd,
				   struct snd_pcm_substream *sub,
				   int started, int hwparam, int triggered)
{
	int i;

	for (i = triggered - 1; i >= 0; i--)
		q6apm_voice_dai_trigger(snd_soc_rtd_to_codec(rtd, i), sub,
					SNDRV_PCM_TRIGGER_STOP);
	for (i = hwparam - 1; i >= 0; i--)
		snd_soc_dai_hw_free(snd_soc_rtd_to_codec(rtd, i), sub, 0);
	for (i = started - 1; i >= 0; i--)
		snd_soc_dai_shutdown(snd_soc_rtd_to_codec(rtd, i), sub, 0);
}

static int q6apm_voice_rx_start(struct device *dev,
				struct snd_soc_pcm_runtime *rtd,
				struct snd_pcm_substream *sub)
{
	struct snd_pcm_hw_params params;
	struct snd_soc_dai *dai;
	int n = rtd->dai_link->num_codecs;
	int i, started = 0, hwparam = 0, triggered = 0, ret;

	q6apm_voice_params_init(&params, 48000, 2, SNDRV_PCM_FORMAT_S32_LE);

	for (i = 0; i < n; i++) {
		dai = snd_soc_rtd_to_codec(rtd, i);
		ret = snd_soc_dai_startup(dai, sub);
		if (ret) {
			dev_err(dev, "voice: RX %s startup failed %d\n",
				dai->name, ret);
			goto err;
		}
		started++;
	}
	for (i = 0; i < n; i++) {
		dai = snd_soc_rtd_to_codec(rtd, i);
		ret = snd_soc_dai_hw_params(dai, sub, &params);
		if (ret) {
			dev_err(dev, "voice: RX %s hw_params failed %d\n",
				dai->name, ret);
			goto err;
		}
		hwparam++;
	}
	for (i = 0; i < n; i++) {
		dai = snd_soc_rtd_to_codec(rtd, i);
		ret = q6apm_voice_dai_trigger(dai, sub,
					      SNDRV_PCM_TRIGGER_START);
		if (ret) {
			dev_err(dev, "voice: RX %s unmute failed %d\n",
				dai->name, ret);
			goto err;
		}
		triggered++;
	}
	dev_info(dev, "voice: Linux RX amps unmuted\n");
	return 0;
err:
	q6apm_voice_rx_release(rtd, sub, started, hwparam, triggered);
	return ret;
}

static int q6apm_voice_tx_start(struct snd_soc_component *component,
				struct snd_soc_pcm_runtime *rtd,
				struct snd_pcm_substream *sub)
{
	struct device *dev = component->dev;
	struct snd_pcm_hw_params params;
	struct snd_soc_dai *dai;
	int n = rtd->dai_link->num_codecs;
	int i, started = 0, hwparam = 0, ret;
	bool dapm_started = false;

	q6apm_voice_params_init(&params, 48000, 2, SNDRV_PCM_FORMAT_S16_LE);

	ret = qcom_snd_sdw_startup(sub);
	if (ret) {
		dev_err(dev, "voice: TX soundwire startup failed %d\n", ret);
		return ret;
	}

	for (i = 0; i < n; i++) {
		dai = snd_soc_rtd_to_codec(rtd, i);
		ret = snd_soc_dai_startup(dai, sub);
		if (ret) {
			dev_err(dev, "voice: TX %s startup failed %d\n",
				dai->name, ret);
			goto err;
		}
		started++;
	}
	for (i = 0; i < n; i++) {
		dai = snd_soc_rtd_to_codec(rtd, i);
		ret = snd_soc_dai_hw_params(dai, sub, &params);
		if (ret) {
			dev_err(dev, "voice: TX %s hw_params failed %d\n",
				dai->name, ret);
			goto err;
		}
		hwparam++;
	}

	/* Power TX_SWR_CLK and the ADCs before sdw_enable_stream(). */
	snd_soc_dapm_stream_event(rtd, SNDRV_PCM_STREAM_CAPTURE,
				  SND_SOC_DAPM_STREAM_START);
	dapm_started = true;
	voice_shared.sdw_prepared = false;
	ret = qcom_snd_sdw_prepare(sub, &voice_shared.sdw_prepared);
	if (ret) {
		dev_err(dev, "voice: TX soundwire prepare failed %d\n", ret);
		goto err;
	}

	for (i = 0; i < n; i++)
		snd_soc_dai_digital_mute(snd_soc_rtd_to_codec(rtd, i), 0,
					 SNDRV_PCM_STREAM_CAPTURE);
	return 0;

err:
	if (dapm_started)
		snd_soc_dapm_stream_stop(rtd, SNDRV_PCM_STREAM_CAPTURE);
	qcom_snd_sdw_hw_free(sub, &voice_shared.sdw_prepared);
	q6apm_voice_rx_release(rtd, sub, started, hwparam, 0);
	qcom_snd_sdw_shutdown(sub);
	return ret;
}

static void q6apm_voice_tx_stop(struct snd_soc_pcm_runtime *rtd,
				struct snd_pcm_substream *sub)
{
	struct snd_soc_dai *dai;
	int n = rtd->dai_link->num_codecs;
	int i;

	for (i = 0; i < n; i++) {
		dai = snd_soc_rtd_to_codec(rtd, i);
		snd_soc_dai_digital_mute(dai, 1, SNDRV_PCM_STREAM_CAPTURE);
	}
	snd_soc_dapm_stream_stop(rtd, SNDRV_PCM_STREAM_CAPTURE);
	qcom_snd_sdw_hw_free(sub, &voice_shared.sdw_prepared);
	for (i = n - 1; i >= 0; i--)
		snd_soc_dai_hw_free(snd_soc_rtd_to_codec(rtd, i), sub, 0);
	for (i = n - 1; i >= 0; i--)
		snd_soc_dai_shutdown(snd_soc_rtd_to_codec(rtd, i), sub, 0);
	qcom_snd_sdw_shutdown(sub);
}

static int q6apm_voice_linux_start(struct snd_soc_component *component)
{
	struct snd_soc_card *card = component->card;
	struct device *dev = component->dev;
	struct snd_soc_pcm_runtime *rx_rtd, *tx_rtd;
	struct snd_pcm_substream *rx_sub, *tx_sub;
	int ret;

	if (!card)
		return -EINVAL;

	rx_rtd = q6apm_voice_find_rtd(card, SECONDARY_MI2S_RX);
	tx_rtd = q6apm_voice_find_rtd(card, TX_CODEC_DMA_TX_3);
	if (!rx_rtd || !tx_rtd) {
		dev_err(dev, "voice: Linux BE links missing (rx=%d tx=%d)\n",
			rx_rtd != NULL, tx_rtd != NULL);
		return -ENODEV;
	}
	rx_sub = snd_soc_dpcm_get_substream(rx_rtd,
					    SNDRV_PCM_STREAM_PLAYBACK);
	tx_sub = snd_soc_dpcm_get_substream(tx_rtd,
					    SNDRV_PCM_STREAM_CAPTURE);
	if (!rx_sub || !tx_sub) {
		dev_err(dev, "voice: Linux BE substreams missing\n");
		return -EINVAL;
	}

	ret = q6apm_lpass_sec_mi2s_clk_enable(48000, 2, 32);
	if (ret) {
		dev_err(dev, "voice: secondary MI2S clock vote failed %d\n", ret);
		return ret;
	}

	ret = q6apm_voice_rtd_pm_get(rx_rtd);
	if (ret)
		goto err_clk;
	ret = q6apm_voice_rx_start(dev, rx_rtd, rx_sub);
	if (ret)
		goto err_pm_rx;

	ret = q6apm_voice_rtd_pm_get(tx_rtd);
	if (ret)
		goto err_rx;
	ret = q6apm_voice_tx_start(component, tx_rtd, tx_sub);
	if (ret)
		goto err_pm_tx;

	voice_shared.rx_rtd = rx_rtd;
	voice_shared.rx_sub = rx_sub;
	voice_shared.tx_rtd = tx_rtd;
	voice_shared.tx_sub = tx_sub;
	voice_shared.amp_up = true;
	voice_shared.linux_started = true;
	dev_info(dev, "voice: Linux RX/TX codec path started\n");
	return 0;

err_pm_tx:
	q6apm_voice_rtd_pm_put(tx_rtd);
err_rx:
	q6apm_voice_rx_release(rx_rtd, rx_sub,
			       rx_rtd->dai_link->num_codecs,
			       rx_rtd->dai_link->num_codecs,
			       rx_rtd->dai_link->num_codecs);
err_pm_rx:
	q6apm_voice_rtd_pm_put(rx_rtd);
err_clk:
	q6apm_lpass_sec_mi2s_clk_disable();
	return ret;
}

static void q6apm_voice_linux_stop(struct snd_soc_component *component)
{
	struct snd_soc_pcm_runtime *rx_rtd, *tx_rtd;
	struct snd_pcm_substream *rx_sub, *tx_sub;

	if (!voice_shared.linux_started)
		return;

	rx_rtd = voice_shared.rx_rtd;
	rx_sub = voice_shared.rx_sub;
	tx_rtd = voice_shared.tx_rtd;
	tx_sub = voice_shared.tx_sub;

	if (tx_rtd && tx_sub) {
		q6apm_voice_tx_stop(tx_rtd, tx_sub);
		q6apm_voice_rtd_pm_put(tx_rtd);
	}
	if (rx_rtd && rx_sub) {
		int n = rx_rtd->dai_link->num_codecs;
		int triggered = voice_shared.amp_up ? n : 0;

		if (voice_shared.amp_up)
			dev_info(component->dev, "voice: Linux RX amps muted\n");
		q6apm_voice_rx_release(rx_rtd, rx_sub, n, n, triggered);
		q6apm_voice_rtd_pm_put(rx_rtd);
	}
	voice_shared.rx_rtd = NULL;
	voice_shared.rx_sub = NULL;
	voice_shared.tx_rtd = NULL;
	voice_shared.tx_sub = NULL;
	voice_shared.amp_up = false;
	voice_shared.linux_started = false;
	dev_info(component->dev, "voice: Linux RX/TX codec path stopped\n");
}

/* voice-hpcm 18 (F0933): PLAYBACK only. INCALL_MUSIC (0xb00000d6, WR 0x458e feeds voice TX MFC 0x458b) is
 * opened before TX PREPARE and prepared/started before TX PREPARE (F0934), so the 0x4597:1 -> 0x458b:2 connection
 * links at TX prepare. INCALL_RECORD (0xb00000d0) is not opened in Silent playback (F0932: its START returns DSP status 1).
 */
/* voice-hpcm 22 (F0937): INCALL_MUSIC 0xb00000d6 is in the combined Silent GRAPH_OPEN
 * (voice_hpcm_combined_blob.h, no SUM; 0x4597:1 -> 0x41ae:2), so there is no separate open. This
 * sends only its post-open SET_CFG.
 */
static int q6apm_voice_incall_music_cfg(struct device *dev, struct q6apm_voice *tx)
{
	int ret;

	BUILD_BUG_ON(VOICE_GRAPH_OFF + VG_HPCM_OPEN_COMBINED_LEN > VOICE_MUSIC_CAL_OFF);
	BUILD_BUG_ON(VOICE_MUSIC_CAL_OFF + VG_MUSIC_CAL_LEN > VOICE_MAP_SIZE);
	voice_shared.incall_open = true;

	/* F0934: stock post-open APM_CMD_SET_CFG for 0xb00000d6, 712 B, from MTP_cliffs_acdb_cal.acdb
	 * (9 INCALL_MUSIC modules, 0x458f..0x4597; results/audio/2026-12-17-voice-hpcm19/). */
	memcpy((u8 *)tx->buf + VOICE_MUSIC_CAL_OFF, vg_music_cal_spf, VG_MUSIC_CAL_LEN);
	ret = q6apm_voice_oob_send(dev, tx, APM_CMD_SET_CFG,
				   tx->addr + VOICE_MUSIC_CAL_OFF, tx->handle,
				   VG_MUSIC_CAL_LEN);
	dev_info(dev, "voice: INCALL_MUSIC 0xb00000d6 post-open SET_CFG %u B status %d\n",
		 VG_MUSIC_CAL_LEN, ret);
	return ret;
}

/* voice-callmusic (F1021): the MFC 0x458b / mixer 0x458c calibration (cal-subset of the phone ACDB, F1020),
 * sent after the open like the music cal. */
static int q6apm_voice_callmusic_mix_cal(struct device *dev, struct q6apm_voice *tx)
{
	int ret;

	BUILD_BUG_ON(VOICE_CALLMUSIC_CAL_OFF + VG_CALLMUSIC_MIX_CAL_LEN > VOICE_MAP_SIZE);
	memcpy((u8 *)tx->buf + VOICE_CALLMUSIC_CAL_OFF, vg_callmusic_mix_cal_spf, VG_CALLMUSIC_MIX_CAL_LEN);
	ret = q6apm_voice_oob_send(dev, tx, APM_CMD_SET_CFG,
				   tx->addr + VOICE_CALLMUSIC_CAL_OFF, tx->handle,
				   VG_CALLMUSIC_MIX_CAL_LEN);
	dev_info(dev, "voice: CallMusic 0x458b/0x458c post-open SET_CFG %u B status %d\n",
		 VG_CALLMUSIC_MIX_CAL_LEN, ret);
	return ret;
}

/* voice-callmusic-port-5 (F1061, CS-3): the stock in-band configs of the CallMusic music path, sent before the
 * INCALL_MUSIC PREPARE in stock's order (C3b: 0x458e at 22:01:06.558, 0x4590 at .572, 0x4591 at .582, PREPARE .596).
 * The 30 B payloads are the stock bytes (results/audio/2026-12-19-callmusic-port-5-step1/inband-c3b-music.tsv):
 * 0x458e PARAM_ID_MEDIA_FORMAT (48 kHz, 16-bit, 2 ch), 0x4590 and 0x4591 PARAM_ID_PCM_OUTPUT_FORMAT_CFG.
 */
static const u8 vg_callmusic_wr_fmt_cfg[30] = {
	0x01, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x09, 0x12, 0x00, 0x00, 0x00,
	0x80, 0xbb, 0x00, 0x00, 0x10, 0x00, 0x01, 0x00, 0x10, 0x00, 0x0f, 0x00,
	0x01, 0x00, 0x02, 0x00, 0x01, 0x02,
};
static const u8 vg_callmusic_pcm_4590_cfg[30] = {
	0x01, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x09, 0x12, 0x00, 0x00, 0x00,
	0x10, 0x00, 0x01, 0x00, 0x10, 0x00, 0x0f, 0x00, 0x01, 0x00, 0x03, 0x00,
	0x00, 0x00, 0x02, 0x00, 0x01, 0x02,
};
static const u8 vg_callmusic_pcm_4591_cfg[30] = {
	0x01, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x09, 0x12, 0x00, 0x00, 0x00,
	0x10, 0x00, 0x01, 0x00, 0x10, 0x00, 0x0f, 0x00, 0x01, 0x00, 0x03, 0x00,
	0x00, 0x00, 0xff, 0xff, 0x01, 0x02,
};

static int q6apm_voice_callmusic_stock_cfg(struct device *dev, struct q6apm_voice *tx)
{
	int ret;

	ret = q6apm_voice_inband_cfg(dev, tx, "CallMusic WR fmt 0x458e", VOICE_INCALL_WR_IID,
				     PARAM_ID_MEDIA_FORMAT, vg_callmusic_wr_fmt_cfg,
				     sizeof(vg_callmusic_wr_fmt_cfg));
	if (ret)
		return ret;
	ret = q6apm_voice_inband_cfg(dev, tx, "CallMusic PCM fmt 0x4590", 0x4590,
				     PARAM_ID_PCM_OUTPUT_FORMAT_CFG, vg_callmusic_pcm_4590_cfg,
				     sizeof(vg_callmusic_pcm_4590_cfg));
	if (ret)
		return ret;
	return q6apm_voice_inband_cfg(dev, tx, "CallMusic PCM fmt 0x4591", 0x4591,
				      PARAM_ID_PCM_OUTPUT_FORMAT_CFG, vg_callmusic_pcm_4591_cfg,
				      sizeof(vg_callmusic_pcm_4591_cfg));
}

/* voice-hpcm 20 (F0935): one GRAPH_PREPARE and one GRAPH_START for TX, plus INCALL_MUSIC in Silent.
 * The WR format is set between them, as before.
 */
/* voice-callmusic-port-3 (F1057): INCALL_MUSIC 0xb00000d6 alone (CallMusic). Stock opens it as its own graph
 * after the voice TX START (F1054, 22:01:06.452). Its cal SET_CFG, PREPARE, WR format and START follow.
 */
static const u32 voice_callmusic_music_sg[] = { 0xb00000d6 };

/* voice-callmusic-port-4 (F1058): the stock 712 B INCALL_MUSIC cal (26 records, 0x458f and 0x4591..0x4597), sent
 * after the separate music GRAPH_OPEN in place of the 168 B lane cal (F0988 pruned). Silent keeps its 168 B cal.
 */
static int q6apm_voice_callmusic_music_cal(struct device *dev, struct q6apm_voice *tx)
{
	int ret;

	BUILD_BUG_ON(VOICE_CALLMUSIC_MUSIC_CAL_OFF + VG_CALLMUSIC_MUSIC_CAL_LEN > VOICE_RECORD_CAL_OFF);
	voice_shared.incall_open = true;
	memcpy((u8 *)tx->buf + VOICE_CALLMUSIC_MUSIC_CAL_OFF, vg_callmusic_music_cal_spf,
	       VG_CALLMUSIC_MUSIC_CAL_LEN);
	ret = q6apm_voice_oob_send(dev, tx, APM_CMD_SET_CFG,
				   tx->addr + VOICE_CALLMUSIC_MUSIC_CAL_OFF, tx->handle,
				   VG_CALLMUSIC_MUSIC_CAL_LEN);
	dev_info(dev, "voice: CallMusic INCALL_MUSIC 0xb00000d6 post-open SET_CFG %u B (stock 712 B) status %d\n",
		 VG_CALLMUSIC_MUSIC_CAL_LEN, ret);
	return ret;
}

static int q6apm_voice_callmusic_music_start(struct device *dev, struct q6apm_voice *tx)
{
	int ret;

	BUILD_BUG_ON(VOICE_MUSIC_OPEN_OFF + VG_CALLMUSIC_MUSIC_LEN > VOICE_MAP_SIZE);
	memcpy((u8 *)tx->buf + VOICE_MUSIC_OPEN_OFF, vg_callmusic_music_spf, VG_CALLMUSIC_MUSIC_LEN);
	ret = q6apm_voice_oob_send(dev, tx, APM_CMD_GRAPH_OPEN,
				   tx->addr + VOICE_MUSIC_OPEN_OFF, tx->handle,
				   VG_CALLMUSIC_MUSIC_LEN);
	dev_info(dev, "voice: CallMusic INCALL_MUSIC 0xb00000d6 GRAPH_OPEN %u B status %d\n",
		 VG_CALLMUSIC_MUSIC_LEN, ret);
	if (ret)
		return ret;
	ret = q6apm_voice_callmusic_music_cal(dev, tx);
	if (ret)
		return ret;
	/* voice-callmusic-port-5 (F1061, CS-3): stock's WR format and PCM output configs, before PREPARE */
	ret = q6apm_voice_callmusic_stock_cfg(dev, tx);
	if (ret)
		return ret;
	ret = q6apm_voice_cmd(dev, tx, APM_CMD_GRAPH_PREPARE, voice_callmusic_music_sg,
			      ARRAY_SIZE(voice_callmusic_music_sg),
			      "CallMusic INCALL_MUSIC GRAPH_PREPARE");
	if (ret)
		return ret;
	return q6apm_voice_cmd(dev, tx, APM_CMD_GRAPH_START, voice_callmusic_music_sg,
			       ARRAY_SIZE(voice_callmusic_music_sg),
			       "CallMusic INCALL_MUSIC GRAPH_START");
}

/* voice-callmusic-port-3 (F1057): INCALL_MUSIC is stopped and closed alone; the TX graph and the call stay up.
 * Uses the music sub-graph list only and leaves the shared TX open flag alone.
 */
static void q6apm_voice_callmusic_music_down(struct device *dev, struct q6apm_voice *tx)
{
	if (!voice_shared.incall_open || !tx->port)
		return;
	q6apm_voice_cmd(dev, tx, APM_CMD_GRAPH_STOP, voice_callmusic_music_sg,
			ARRAY_SIZE(voice_callmusic_music_sg), "CallMusic INCALL_MUSIC GRAPH_STOP");
	q6apm_voice_cmd(dev, tx, APM_CMD_GRAPH_CLOSE, voice_callmusic_music_sg,
			ARRAY_SIZE(voice_callmusic_music_sg), "CallMusic INCALL_MUSIC GRAPH_CLOSE");
	voice_shared.incall_open = false;
}

static int q6apm_voice_tx_prepare_start(struct device *dev, struct q6apm_voice *tx, bool music)
{
	const u32 *sgs = music ? voice_tx_music_sg : voice_tx_paired_sg;
	int nsg = music ? ARRAY_SIZE(voice_tx_music_sg) : ARRAY_SIZE(voice_tx_paired_sg);
	int ret;

	ret = q6apm_voice_cmd(dev, tx, APM_CMD_GRAPH_PREPARE, sgs, nsg,
			      "TX GRAPH_PREPARE");
	if (ret)
		return ret;
	if (music) {
		ret = q6apm_voice_hpcm_wr_fmt(dev, tx);
		if (ret)
			return ret;
	}
	return q6apm_voice_cmd(dev, tx, APM_CMD_GRAPH_START, sgs, nsg,
			       "TX GRAPH_START");
}

/* voice-hpcm 20 (F0935): TX and INCALL_MUSIC are stopped and closed in one call each. */
static void q6apm_voice_tx_teardown(struct device *dev, struct q6apm_voice *tx)
{
	bool music = voice_shared.incall_open;

	q6apm_voice_teardown_sgs(dev, VOICE_DAI_ID_CAPTURE, tx, true,
				 music ? voice_tx_music_sg : voice_tx_paired_sg,
				 music ? ARRAY_SIZE(voice_tx_music_sg) :
					 ARRAY_SIZE(voice_tx_paired_sg));
	voice_shared.incall_open = false;
}

/* voice-hpcm 49 (F0964): INCALL_RECORD 0xb00000d0 is a sub-graph of the Silent combined open, so it needs only its
 * post-open SET_CFG (14-record cal, voice_record_cal_blob.h, 376 B; F0969 dropped 0x4081 and 0x429a) and
 * PARAM_ID_RD_SH_MEM_CFG {480, 0} on 0x455d.
 * Its PREPARE, START, STOP and CLOSE are in the TX group (voice_tx_music_sg).
 */
static int q6apm_voice_incall_record_cfg(struct device *dev, struct q6apm_voice *tx)
{
	const u32 rd_cfg[2] = { 0, 0 };
	int ret;

	BUILD_BUG_ON(VOICE_RECORD_CAL_OFF + VG_RECORD_CAL_LEN > VOICE_MAP_SIZE);
	memcpy((u8 *)tx->buf + VOICE_RECORD_CAL_OFF, vg_record_cal_spf, VG_RECORD_CAL_LEN);
	ret = q6apm_voice_oob_send(dev, tx, APM_CMD_SET_CFG,
				   tx->addr + VOICE_RECORD_CAL_OFF, tx->handle,
				   VG_RECORD_CAL_LEN);
	dev_info(dev, "voice: INCALL_RECORD 0xb00000d0 post-open SET_CFG %u B status %d\n",
		 VG_RECORD_CAL_LEN, ret);
	if (ret)
		return ret;
	ret = q6apm_voice_inband_cfg(dev, tx, "INCALL RD cfg",
				     VOICE_INCALL_RD_IID,
				     PARAM_ID_RD_SH_MEM_CFG, rd_cfg,
				     sizeof(rd_cfg));
	if (ret)
		return ret;

	/* voice-hpcm 69 (F0983): PCM output format on PCM_ENC 0x455b, 16-bit 1 ch (matches 0x4085 in
	 * voice_record_cal_blob.h). No override on PCM_CNV 0x455a: its format is left to the graph. */
	struct {
		struct param_id_pcm_output_format_cfg hdr;
		struct payload_pcm_output_format_cfg fmt;
		u8 ch_map[1];
	} __packed pcm = {
		.hdr = {
			.data_format = DATA_FORMAT_FIXED_POINT,
			.fmt_id = MEDIA_FMT_ID_PCM,
			.payload_size = sizeof(struct payload_pcm_output_format_cfg) + 1,
		},
		.fmt = {
			.bit_width = 16,
			.alignment = PCM_LSB_ALIGNED,
			.bits_per_sample = 16,
			.q_factor = 15,
			.endianness = PCM_LITTLE_ENDIAN,
			.interleaved = 1,
			.reserved = 0,
			.num_channels = 1,
		},
		.ch_map = { 1 },
	};

	return q6apm_voice_inband_cfg(dev, tx, "INCALL PCM_ENC fmt", VOICE_INCALL_ENC_IID,
				      PARAM_ID_PCM_OUTPUT_FORMAT_CFG, &pcm, sizeof(pcm));
}

/* voice-callrec (F1066): CallRecord opens INCALL_RECORD 0xb00000d0 as its own GRAPH_OPEN after the voice TX START
 * (stock order, F1054). The open is the 992 B record with 0x4654 removed (voice_callrec_record_blob.h). Its in-band
 * SET_CFGs are stock's: 0x4086 (72 B), then 0x455b and 0x455a (88 B each); stock's 0x4654 80 B cfg has no module to go
 * to, so it is not sent. RD 0x455d gets no SET_CFG (callrec-dl-26, F1117 item 3; F0964 sent {480, 0}). PREPARE and START follow.
 * STOP and CLOSE are sent alone at the record capture's end, and before the voice graph at hang-up.
 */
static const u32 voice_callrec_record_sg[] = { 0xb00000d0 };

/* voice-callrec (F1066): 0x4086 fmt, stock 72 B SET_CFG, pid 0x08001024 */
static const u8 vg_callrec_4086_cfg[10] = {
	0x80, 0x3e, 0x00, 0x00, 0x10, 0x00, 0x01, 0x00,
	0x03, 0x00,
};

/* voice-callrec (F1066): 0x455b and 0x455a PCM fmt, stock 88 B SET_CFG each, pid 0x08001008 */
static const u8 vg_callrec_pcm_enc_cfg[29] = {
	0x01, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x09,
	0x11, 0x00, 0x00, 0x00, 0x10, 0x00, 0x01, 0x00,
	0x10, 0x00, 0x0f, 0x00, 0x01, 0x00, 0x01, 0x00,
	0x00, 0x00, 0xff, 0xff, 0x03,
};

/* callrec-dl-12 (F1108): the 0x4654 config of the 992 B record (variants 14, 15): stock's 18 B row (F1107,
 * inband-c3b-music.tsv row 2, pid 0x080010d0), sent after the RD cfg and before PREPARE. */
static const u8 vg_callrec_4654_cfg[18] = {
	0x80, 0xbb, 0x00, 0x00, 0x10, 0x00, 0x0f, 0x00, 0x01, 0x00,
	0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x03, 0x00,
};

static int q6apm_voice_callrec_start(struct device *dev, struct q6apm_voice *tx)
{
	/* callrec-dl-12 (F1108): variants 14 and 15 open the 992 B record (0x4654 back); 13 keeps the 944 B record */
	const bool rec992 = voice_shared.chainrx_variant == 14 || voice_shared.chainrx_variant == 15 ||
			    voice_shared.chainrx_variant == 16 || voice_shared.chainrx_variant == 17 ||
			    voice_shared.chainrx_variant == 18 || voice_shared.chainrx_variant == 19;
	/* callrec-dl-16 (F1115): variant 16 = 992 B record + both stock cross-graph edges; 17 = + downlink edge only.
	 * callrec-dl-18 (F1118): variants 18 and 19 use the variant 16 record. */
	const bool rec16 = voice_shared.chainrx_variant == 16 || voice_shared.chainrx_variant == 18 ||
			   voice_shared.chainrx_variant == 19;
	const u8 *rec_open = rec16 ? vg_callrec_v16_rec_spf :
			     voice_shared.chainrx_variant == 17 ? vg_callrec_v17_rec_spf :
			     rec992 ? vg_incall_record_open_spf : vg_callrec_record_open_spf;
	const u32 rec_open_len = rec16 ? VG_CALLREC_V16_REC_LEN :
				 voice_shared.chainrx_variant == 17 ? VG_CALLREC_V17_REC_LEN :
				 rec992 ? VG_INCALL_RECORD_OPEN_LEN : VG_CALLREC_RECORD_OPEN_LEN;
	int ret;

	/* callrec-dl-30 (F1168): stock opens the record 4.6-9.5 s after TX START; wait 5 s before GRAPH_OPEN */
	dev_info(dev, "callrec delay 5000 ms\n");
	msleep(5000);

	BUILD_BUG_ON(VOICE_CALLREC_OPEN_OFF + VG_CALLREC_V16_REC_LEN > VOICE_MAP_SIZE);
	memcpy((u8 *)tx->buf + VOICE_CALLREC_OPEN_OFF, rec_open, rec_open_len);
	ret = q6apm_voice_oob_send(dev, tx, APM_CMD_GRAPH_OPEN,
				   tx->addr + VOICE_CALLREC_OPEN_OFF, tx->handle,
				   rec_open_len);
	dev_info(dev, "voice: CallRecord INCALL_RECORD 0xb00000d0 GRAPH_OPEN %u B status %d (variant %d)\n",
		 rec_open_len, ret, voice_shared.chainrx_variant);
	if (ret)
		return ret;
	voice_shared.record_open = true;
	/* callrec-dl-18 step 3 (F1144): stock's 496 B record OOB SET_CFG, after GRAPH_OPEN and before 0x4086 (variant 19) */
	if (voice_shared.chainrx_variant == 19) {
		BUILD_BUG_ON(VOICE_CALLREC_OPEN_OFF + VG_CALLREC_V16_REC_LEN > VOICE_CALLREC_CAL496_OFF);
		BUILD_BUG_ON(VOICE_CALLREC_CAL496_OFF + VG_CALLREC_CAL496_LEN > VOICE_CALLREC_CFG80_OFF);
		BUILD_BUG_ON(VOICE_CALLREC_CFG80_OFF + VG_CALLREC_CFG80_LEN > VOICE_MAP_SIZE);
		memcpy((u8 *)tx->buf + VOICE_CALLREC_CAL496_OFF, vg_callrec_cal496_spf, VG_CALLREC_CAL496_LEN);
		ret = q6apm_voice_oob_send(dev, tx, APM_CMD_SET_CFG, tx->addr + VOICE_CALLREC_CAL496_OFF,
					   tx->handle, VG_CALLREC_CAL496_LEN);
		dev_info(dev, "voice: CallRecord record OOB SET_CFG %u B (stock 496 B) status %d\n",
			 VG_CALLREC_CAL496_LEN, ret);
		if (ret)
			return ret;
	}
	ret = q6apm_voice_inband_cfg(dev, tx, "CallRecord 0x4086 fmt", 0x4086, 0x08001024,
				     vg_callrec_4086_cfg, sizeof(vg_callrec_4086_cfg));
	if (ret)
		return ret;
	/* callrec-dl-36 (F1186): variant 19 uses stock's order: 0x4654 before 0x455b/0x455a, with the 80 B record
	 * OOB SET_CFG between them (stock: OPEN, OOB 496, 0x4086, 0x4654, OOB 80, 0x455b, 0x455a, PREPARE). */
	if (voice_shared.chainrx_variant == 19) {
		ret = q6apm_voice_inband_cfg(dev, tx, "CallRecord 0x4654 cfg", 0x4654, 0x080010d0,
					     vg_callrec_4654_cfg, sizeof(vg_callrec_4654_cfg));
		if (ret)
			return ret;
		BUILD_BUG_ON(VOICE_CALLREC_CFG80_OFF + VG_CALLREC_CFG80_LEN > VOICE_MAP_SIZE);
		memcpy((u8 *)tx->buf + VOICE_CALLREC_CFG80_OFF, vg_callrec_cfg80_spf, VG_CALLREC_CFG80_LEN);
		ret = q6apm_voice_oob_send(dev, tx, APM_CMD_SET_CFG, tx->addr + VOICE_CALLREC_CFG80_OFF,
					   tx->handle, VG_CALLREC_CFG80_LEN);
		dev_info(dev, "voice: CallRecord record OOB SET_CFG %u B (stock 80 B row) status %d\n",
			 VG_CALLREC_CFG80_LEN, ret);
		if (ret)
			return ret;
	}
	ret = q6apm_voice_inband_cfg(dev, tx, "CallRecord 0x455b PCM fmt", 0x455b, 0x08001008,
				     vg_callrec_pcm_enc_cfg, sizeof(vg_callrec_pcm_enc_cfg));
	if (ret)
		return ret;
	ret = q6apm_voice_inband_cfg(dev, tx, "CallRecord 0x455a PCM fmt", 0x455a, 0x08001008,
				     vg_callrec_pcm_enc_cfg, sizeof(vg_callrec_pcm_enc_cfg));
	if (ret)
		return ret;
	/* callrec-dl-26 (F1117 item 3): no 0x455d SET_CFG; stock sends none, so the RD module keeps its default. */
	if (rec992 && voice_shared.chainrx_variant != 19) {
		ret = q6apm_voice_inband_cfg(dev, tx, "CallRecord 0x4654 cfg", 0x4654, 0x080010d0,
					     vg_callrec_4654_cfg, sizeof(vg_callrec_4654_cfg));
		if (ret)
			return ret;
	}
	ret = q6apm_voice_cmd(dev, tx, APM_CMD_GRAPH_PREPARE, voice_callrec_record_sg,
			      ARRAY_SIZE(voice_callrec_record_sg),
			      "CallRecord INCALL_RECORD GRAPH_PREPARE");
	if (ret)
		return ret;
	return q6apm_voice_cmd(dev, tx, APM_CMD_GRAPH_START, voice_callrec_record_sg,
			       ARRAY_SIZE(voice_callrec_record_sg),
			       "CallRecord INCALL_RECORD GRAPH_START");
}

/* voice-callrec (F1066): INCALL_RECORD is stopped and closed alone; the TX graph and the call stay up. */
static void q6apm_voice_callrec_down(struct device *dev, struct q6apm_voice *tx)
{
	if (!voice_shared.record_open || !tx->port)
		return;
	q6apm_voice_cmd(dev, tx, APM_CMD_GRAPH_STOP, voice_callrec_record_sg,
			ARRAY_SIZE(voice_callrec_record_sg), "CallRecord INCALL_RECORD GRAPH_STOP");
	q6apm_voice_cmd(dev, tx, APM_CMD_GRAPH_CLOSE, voice_callrec_record_sg,
			ARRAY_SIZE(voice_callrec_record_sg), "CallRecord INCALL_RECORD GRAPH_CLOSE");
	voice_shared.record_open = false;
}

/* callrec-dl-18 (F1118): CallMusicChainRec variants 18 and 19 open 0xb0000041 in the combined open (the stock RX
 * member, 0x41b7 and 0x41b8; 19 also 0x4561), so the RX group starts, stops and closes it with the other RX SGs.
 * Its 968 B VCPM table is not in vg_vcpm_sg and is not registered (F0872). */
static const u32 voice_rx_callrec18_sg[] = {
	0xb0000045, 0xb0000044, 0xb0000040, 0xb0000041,
};

static bool q6apm_voice_rx_b41(void)
{
	return voice_shared.hpcm == VOICE_HPCM_CALLMUSICCHAINREC &&
	       (voice_shared.chainrx_variant == 18 || voice_shared.chainrx_variant == 19);
}

/* voice-hpcm 49 (F0964): Silent's RX group includes 0xb0000041; Off keeps the stock three SGs. */
static const u32 *q6apm_voice_rx_sgs(void)
{
	if (q6apm_voice_rx_b41())
		return voice_rx_callrec18_sg;
	return voice_shared.hpcm_on ? voice_rx_hpcm_sg : voice_rx_paired_sg;
}

static int q6apm_voice_rx_nsg(void)
{
	if (q6apm_voice_rx_b41())
		return ARRAY_SIZE(voice_rx_callrec18_sg);
	return voice_shared.hpcm_on ? ARRAY_SIZE(voice_rx_hpcm_sg) : ARRAY_SIZE(voice_rx_paired_sg);
}

static int q6apm_voice_paired_start(struct snd_soc_component *component,
				    struct q6apm_dai_rtd *prtd)
{
	struct q6apm_dai_data *pdata;
	struct device *dev = component->dev;
	struct q6apm_voice *rx = &voice_shared.rx;
	struct q6apm_voice *tx = &voice_shared.tx;
	struct q6apm_voice *sh = &voice_shared.sh;
	struct q6apm *apm;
	const u32 rx_vsid = VOICEMMODE1;
	const u32 tx_channel_info[2] = { VOICEMMODE1, 2 };
	const u8 module_enable[2] = { 1, 0 };
	int ret;

	pdata = snd_soc_component_get_drvdata(component);
	apm = dev_get_drvdata(dev->parent);
	if (!pdata || !apm)
		return -EINVAL;

	voice_shared.hpcm_on = voice_shared.hpcm == VOICE_HPCM_SILENT;
	voice_shared.callmusic = voice_shared.hpcm == VOICE_HPCM_CALLMUSIC ||
				 voice_shared.hpcm == VOICE_HPCM_STOCKPAIR ||
				 voice_shared.hpcm == VOICE_HPCM_STOCKPAIR2 ||
				 voice_shared.hpcm == VOICE_HPCM_CALLMUSICCHAIN ||
				 voice_shared.hpcm == VOICE_HPCM_CALLMUSICCHAINREC;
	voice_shared.callrec = voice_shared.hpcm == VOICE_HPCM_CALLREC ||
			       voice_shared.hpcm == VOICE_HPCM_CALLMUSICCHAINREC;

	/* Stock opens the shared 3-SG graph (b000016a,b000002d,b000002e)
	 * first so its modules 0x4612/0x4614 exist as connection endpoints
	 * of the RX and TX voice graphs (F0845/F0848).
	 */
	ret = q6apm_voice_shared_start(dev, apm, pdata, sh,
				       &voice_shared.map);
	if (ret)
		goto err;

	/* One 4-proxy-SG combined GRAPH_OPEN (F0880 full 2,432 B, fallback
	 * 2,144 B) via the RX port, then each side's post-open SET_CFG.
	 */
	ret = q6apm_voice_open_paired(dev, apm, pdata, rx, tx, sh);
	if (ret)
		goto err;

	/* Register both graphs' VCPM tables before any VSID configuration:
	 * only the opened proxy SGs' tables (RX 14,736 B 0xb0000044 +
	 * 1,048 B 0xb0000040, TX 3,824 B 0xb000003f + 19,368 B
	 * 0xb00000b1); 0xb0000041's 968 B table is skipped (F0872).
	 */
	ret = q6apm_voice_register_vcpm(dev, rx, false, q6apm_voice_rx_sgs(),
					q6apm_voice_rx_nsg());
	if (ret)
		goto err;
	ret = q6apm_voice_register_vcpm(dev, tx, true, voice_tx_paired_sg,
					ARRAY_SIZE(voice_tx_paired_sg));
	if (ret)
		goto err;

	/* Stock sequence (F0879/F0845): RX VSID, TX channel info (no TX VSID),
	 * RX CAL_KEYS, all single-module configs in-band to dest=iid.
	 */
	ret = q6apm_voice_inband_cfg(dev, rx, "RX VSID",
				     VCPM_MODULE_INSTANCE_ID,
				     VCPM_PARAM_ID_VSID,
				     &rx_vsid, sizeof(rx_vsid));
	if (ret)
		goto err;
	ret = q6apm_voice_inband_cfg(dev, tx, "TX channel info",
				     VCPM_MODULE_INSTANCE_ID,
				     VCPM_PARAM_ID_TX_DEV_PP_CHANNEL_INFO,
				     tx_channel_info, sizeof(tx_channel_info));
	if (ret)
		goto err;
	ret = q6apm_voice_cal_keys(dev, rx);
	if (ret)
		goto err;

	/* RX endpoint -> RX PREPARE/START -> TX endpoint -> TX PREPARE/START. */
	ret = q6apm_voice_endpoint_cfg(dev, rx, VOICE_CFG_OFF, false);
	if (ret)
		goto err;

	ret = q6apm_voice_cmd(dev, rx, APM_CMD_GRAPH_PREPARE,
			      q6apm_voice_rx_sgs(), q6apm_voice_rx_nsg(),
			      "RX GRAPH_PREPARE");
	if (ret)
		goto err;
	ret = q6apm_voice_cmd(dev, rx, APM_CMD_GRAPH_START,
			      q6apm_voice_rx_sgs(), q6apm_voice_rx_nsg(),
			      "RX GRAPH_START");
	if (ret)
		goto err;
	dev_info(dev, "voice: RX GRAPH STARTED status 0\n");

	ret = q6apm_voice_endpoint_cfg(dev, tx, VOICE_TX_CFG_OFF, true);
	if (ret)
		goto err;

	/* voice-hpcm 20 (F0935): TX and INCALL_MUSIC in one GRAPH_PREPARE and one GRAPH_START */
	ret = q6apm_voice_tx_prepare_start(dev, tx, voice_shared.hpcm_on);
	if (ret)
		goto err;
	dev_info(dev, "voice: TX GRAPH STARTED status 0\n");
	/* voice-callmusic-port-3 (F1057): CallMusic's INCALL_MUSIC is its own graph after the TX START */
	/* callrec-dl-12 (F1108): variants 12..15 are record-only: no INCALL_MUSIC open, prepare or start */
	/* callrec-dl-16 (F1115): variants 16 and 17 are record-only too */
	if (voice_shared.callmusic && !(voice_shared.chainrx_variant >= 12 && voice_shared.chainrx_variant <= 19)) {
		ret = q6apm_voice_callmusic_music_start(dev, tx);
		if (ret)
			goto err;
	}
	/* voice-callrec (F1066): CallRecord's INCALL_RECORD is its own GRAPH_OPEN after the TX START, before the RD prime */
	if (voice_shared.callrec) {
		ret = q6apm_voice_callrec_start(dev, tx);
		if (ret)
			goto err;
	}
	/* HPCM (1n), stock order: the first stream's slots are queued after
	 * both graphs have started, never before TX GRAPH_START */
	if (q6apm_hpcm_wr_path(prtd->substream)) {
		ret = q6apm_hpcm_prime(dev, prtd);
		if (ret)
			goto err;
	}

	/* Post-start module enables 0x1000109a=1 on RX 0x42f8 (port 0x2010)
	 * and TX 0x42f4 (port 0x2012), in-band to dest=iid (F0879).
	 */
	ret = q6apm_voice_inband_cfg(dev, rx, "RX 0x42f8 enable",
				     MODULE_IID_RX_1132,
				     PARAM_ID_MODULE_ENABLE_1132,
				     module_enable, sizeof(module_enable));
	if (ret)
		goto err;
	ret = q6apm_voice_inband_cfg(dev, tx, "TX 0x42f4 enable",
				     MODULE_IID_TX_1132,
				     PARAM_ID_MODULE_ENABLE_1132,
				     module_enable, sizeof(module_enable));
	if (ret)
		goto err;
	if (voice_shared.hpcm_on)
		return 0;
	ret = q6apm_voice_linux_start(component);
	if (ret) {
		dev_err(dev, "voice: Linux codec power-up failed %d\n", ret);
		goto err;
	}
	return 0;

err:
	q6apm_voice_teardown_sgs(dev, VOICE_DAI_ID_PLAYBACK, rx, false,
				 q6apm_voice_rx_sgs(), q6apm_voice_rx_nsg());
	q6apm_voice_callrec_down(dev, tx);
	q6apm_voice_callmusic_music_down(dev, tx);
	q6apm_voice_tx_teardown(dev, tx);
	/* the HPCM unmap is sent through the base map's port, which the
	 * shared teardown frees: unmap first */
	q6apm_voice_hpcm_unmap(dev);
	q6apm_voice_shared_teardown(dev, sh);
	return ret;
}

static int q6apm_voice_start(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream)
{
	struct q6apm_dai_rtd *prtd = substream->runtime->private_data;
	struct device *dev = component->dev;
	int ret;

	mutex_lock(&voice_shared.lock);
	if (prtd->voice_prepared) {
		ret = 0;
		goto out;
	}
	if (!voice_shared.users) {
		ret = q6apm_voice_paired_start(component, prtd);
		if (ret)
			goto out;
	}
	/* the first stream primed inside the paired start (before TX START) */
	if (voice_shared.users && q6apm_hpcm_wr_path(prtd->substream)) {
		ret = q6apm_hpcm_prime(dev, prtd);
		if (ret)
			goto out;
	}
	/* voice-callmusic F1029: in CallMusic the graph is held as one user (taken after the prime above), so the
	 * playback FE's close does not tear the graph down while the call is up; released by the mode going Off. */
	if (voice_shared.callmusic && !voice_shared.call_hold) {
		voice_shared.call_hold = true;
		voice_shared.users++;
		dev_info(dev, "voice: CallMusic call hold, users %d\n", voice_shared.users);
	}
	voice_shared.users++;
	prtd->voice_prepared = true;
	dev_info(dev, "voice: shared voice graph prepared, users %d\n",
		 voice_shared.users);
	ret = 0;
out:
	mutex_unlock(&voice_shared.lock);
	return ret;
}

/* voice-callmusic F1029: the shared teardown (caller holds voice_shared.lock and users is 0). */
static void q6apm_voice_shared_down(struct snd_soc_component *component)
{
	struct device *dev = component->dev;

	q6apm_voice_linux_stop(component);
	q6apm_voice_teardown_sgs(dev, VOICE_DAI_ID_PLAYBACK,
				 &voice_shared.rx, false,
				 q6apm_voice_rx_sgs(), q6apm_voice_rx_nsg());
	/* voice-callmusic-port-3 (F1057): hang-up or mode Off closes INCALL_MUSIC first, then the voice graph */
	q6apm_voice_callrec_down(dev, &voice_shared.tx);
	q6apm_voice_callmusic_music_down(dev, &voice_shared.tx);
	q6apm_voice_tx_teardown(dev, &voice_shared.tx);
	/* unmap before the shared teardown frees the base map's port */
	q6apm_voice_hpcm_unmap(dev);
	q6apm_voice_shared_teardown(dev, &voice_shared.sh);
	q6apm_lpass_sec_mi2s_clk_disable();
}

static void q6apm_voice_cleanup(struct snd_soc_component *component,
				struct q6apm_dai_rtd *prtd)
{
	struct device *dev = component->dev;

	mutex_lock(&voice_shared.lock);
	if (!prtd->voice_prepared) {
		mutex_unlock(&voice_shared.lock);
		return;
	}
	prtd->voice_prepared = false;
	/* voice-callmusic-port-3 (F1057): the playback end stops and closes INCALL_MUSIC alone; the call stays up */
	if (voice_shared.callmusic && q6apm_hpcm_wr_path(prtd->substream))
		q6apm_voice_callmusic_music_down(dev, &voice_shared.tx);
	/* voice-callrec (F1066): the record capture's end stops and closes INCALL_RECORD alone */
	if (voice_shared.callrec && prtd->substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		q6apm_voice_callrec_down(dev, &voice_shared.tx);
	if (q6apm_hpcm_wr_path(prtd->substream)) {
		cancel_work_sync(&voice_shared.hpcm_work);
		spin_lock_irq(&voice_shared.hpcm_lock);
		if (voice_shared.hpcm_play == prtd)
			voice_shared.hpcm_play = NULL;
		if (voice_shared.hpcm_cap == prtd)
			voice_shared.hpcm_cap = NULL;
		/* voice-callmusic F1029: the call hold is one user, so the last FE is users 2 */
		if (voice_shared.users <= (voice_shared.call_hold ? 2 : 1)) {
			voice_shared.hpcm_play_running = false;
			voice_shared.hpcm_cap_running = false;
			voice_shared.hpcm_running = false;
		}
		spin_unlock_irq(&voice_shared.hpcm_lock);
	}
	if (voice_shared.users > 0)
		voice_shared.users--;
	dev_info(dev, "voice: shared voice graph cleanup, users %d\n",
		 voice_shared.users);
	if (voice_shared.users) {
		mutex_unlock(&voice_shared.lock);
		return;
	}
	q6apm_voice_shared_down(component);
	mutex_unlock(&voice_shared.lock);
}

static int q6apm_dai_prepare(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6apm_dai_rtd *prtd = runtime->private_data;
	struct audioreach_module_config cfg;
	struct device *dev = component->dev;
	struct q6apm_dai_data *pdata;
	int ret;

	pdata = snd_soc_component_get_drvdata(component);
	if (!pdata)
		return -EINVAL;

	if (prtd && prtd->voice) {
		ret = q6apm_voice_start(component, substream);
		if (ret)
			return ret;
		prtd->state = Q6APM_STREAM_RUNNING;
		return 0;
	}

	if (!prtd || !prtd->graph) {
		dev_err(dev, "%s: private data null or audio client freed\n", __func__);
		return -EINVAL;
	}

	cfg.direction = substream->stream;
	cfg.sample_rate = runtime->rate;
	cfg.num_channels = runtime->channels;
	cfg.bit_width = prtd->bits_per_sample;
	cfg.fmt = SND_AUDIOCODEC_PCM;
	audioreach_set_default_channel_mapping(cfg.channel_map, runtime->channels);
	if (prtd->state) {
		/* clear the previous setup if any  */
		q6apm_graph_stop(prtd->graph);
		q6apm_free_fragments(prtd->graph, substream->stream);
	}

	prtd->last_pos_index = 0;
	prtd->pcm_count = snd_pcm_lib_period_bytes(substream);
	if (q6apm_is_graph_in_push_pull_mode(prtd->graph)) {
		if (prtd->pcm_size != prtd->push_pull_size) {
			ret = q6apm_push_pull_config(prtd->graph, prtd->phys, prtd->pos_phys,
						     prtd->pcm_size);
			if (ret < 0) {
				dev_err(dev, "Push/Pull config failed rc = %d\n", ret);
				return ret;
			}

			ret = q6apm_register_watermark_event(prtd->graph,
							     prtd->pcm_size / prtd->periods,
							     prtd->periods);
			if (ret < 0) {
				dev_err(dev, "WaterMark event config failed rc = %d\n", ret);
				return ret;
			}
			prtd->push_pull_size = prtd->pcm_size;
		}
	} else {
		ret = q6apm_alloc_fragments(prtd->graph, substream->stream, prtd->phys,
					(prtd->pcm_size / prtd->periods), prtd->periods);
		if (ret < 0) {
			dev_err(dev, "Audio Start: Buffer Allocation failed rc = %d\n",	ret);
			return ret;
		}

	}

	ret = q6apm_graph_media_format_pcm(prtd->graph, &cfg);
	if (ret < 0) {
		dev_err(dev, "%s: CMD Format block failed\n", __func__);
		return ret;
	}

	/* rate and channels are sent to audio driver */
	ret = q6apm_graph_media_format_shmem(prtd->graph, &cfg);
	if (ret < 0) {
		dev_err(dev, "Failed to set media format %d\n", ret);
		return ret;
	}

	ret = q6apm_graph_prepare(prtd->graph);
	if (ret) {
		dev_err(dev, "Failed to prepare Graph %d\n", ret);
		return ret;
	}

	ret = q6apm_graph_start(prtd->graph);
	if (ret) {
		dev_err(dev, "Failed to Start Graph %d\n", ret);
		return ret;
	}
	if (!q6apm_is_graph_in_push_pull_mode(prtd->graph)) {
		if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
			int i;
			/* Queue the buffers for Capture ONLY after graph is started */
			for (i = 0; i < runtime->periods; i++)
				q6apm_read(prtd->graph);
		}
	}

	/* Now that graph as been prepared and started update the internal state accordingly */
	prtd->state = Q6APM_STREAM_RUNNING;

	return 0;
}

static int q6apm_dai_ack(struct snd_soc_component *component, struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6apm_dai_rtd *prtd = runtime->private_data;
	int i, ret = 0, avail_periods;

	if (prtd->voice)
		return 0;

	if (q6apm_is_graph_in_push_pull_mode(prtd->graph))
		return 0;

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		avail_periods = (runtime->control->appl_ptr - prtd->queue_ptr)/runtime->period_size;
		for (i = 0; i < avail_periods; i++) {
			ret = q6apm_write_async(prtd->graph, prtd->pcm_count, 0, 0, NO_TIMESTAMP);
			if (ret < 0) {
				dev_err(component->dev, "Error queuing playback buffer %d\n", ret);
				return ret;
			}
			prtd->queue_ptr += runtime->period_size;
		}
	}

	return ret;
}

/*
 * Hostless voice streams have no shared-memory data path or DSP client
 * events, so drive the ALSA hw pointer from a period hrtimer: callers such
 * as arecord then complete normally instead of starving at pcm_read.
 */
static void q6apm_hpcm_wr_rate(struct q6apm_dai_rtd *prtd)
{
	struct snd_pcm_runtime *rt = prtd->substream->runtime;
	u64 now = ktime_get_ns();

	if (now < hpcm_rate_next_ns)
		return;
	hpcm_rate_next_ns = now + NSEC_PER_SEC;
	dev_info(voice_shared.hpcm_map.dev,
		 "voice: HPCM WR 1s: timer_ticks %d wr_ticks_pending %d sends %d DONE %d last_done_status %u "
		 "hw_ptr %lu appl_ptr %lu running play %d timer %d\n",
		 atomic_read(&hpcm_timer_cnt), atomic_read(&voice_shared.hpcm_wr_ticks),
		 atomic_read(&hpcm_cnt[0]), atomic_read(&hpcm_cnt[2]), hpcm_last_done_status,
		 (unsigned long)rt->status->hw_ptr, (unsigned long)rt->control->appl_ptr,
		 voice_shared.hpcm_play_running, atomic_read(&prtd->voice_running));
}

static void q6apm_voice_timer_stop(struct q6apm_dai_rtd *prtd)
{
	atomic_set(&prtd->voice_running, 0);
	if (!hrtimer_callback_running(&prtd->voice_timer))
		hrtimer_cancel(&prtd->voice_timer);
}

static void q6apm_voice_timer_start(struct q6apm_dai_rtd *prtd)
{
	struct snd_pcm_runtime *runtime = prtd->substream->runtime;
	u64 period_ns = div_u64((u64)runtime->period_size * NSEC_PER_SEC,
				runtime->rate);

	WRITE_ONCE(prtd->voice_hw_ptr, 0);
	atomic_set(&prtd->voice_running, 1);
	hrtimer_start(&prtd->voice_timer, ns_to_ktime(period_ns),
		      HRTIMER_MODE_REL_SOFT);
}

static enum hrtimer_restart q6apm_voice_timer(struct hrtimer *timer)
{
	struct q6apm_dai_rtd *prtd = container_of(timer, struct q6apm_dai_rtd,
						  voice_timer);
	struct snd_pcm_runtime *runtime = prtd->substream->runtime;
	snd_pcm_uframes_t hw_ptr;
	u64 period_ns;

	if (!atomic_read(&prtd->voice_running))
		return HRTIMER_NORESTART;

	/* voice-hpcm 77 (F0991): HPCM playback submits one WR slot per tick in the work item,
	 * which advances the hw pointer and reports the period after the memcpy. */
	if (q6apm_hpcm_wr_path(prtd->substream) && prtd->substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		atomic_inc(&voice_shared.hpcm_wr_ticks);
		atomic_inc(&hpcm_timer_cnt);
		q6apm_hpcm_wr_rate(prtd);
		schedule_work(&voice_shared.hpcm_work);
		goto rearm;
	}

	hw_ptr = READ_ONCE(prtd->voice_hw_ptr) + runtime->period_size;
	if (hw_ptr >= runtime->buffer_size)
		hw_ptr -= runtime->buffer_size;
	WRITE_ONCE(prtd->voice_hw_ptr, hw_ptr);

	snd_pcm_period_elapsed(prtd->substream);
rearm:
	if (!atomic_read(&prtd->voice_running))
		return HRTIMER_NORESTART;

	period_ns = div_u64((u64)runtime->period_size * NSEC_PER_SEC,
			    runtime->rate);
	hrtimer_forward_now(timer, ns_to_ktime(period_ns));
	return HRTIMER_RESTART;
}

static int q6apm_dai_trigger(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream, int cmd)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6apm_dai_rtd *prtd = runtime->private_data;
	int ret = 0;

	if (prtd->voice && q6apm_hpcm_wr_path(substream)) {
		dev_info(component->dev, "voice: HPCM trigger cmd %d stream %d\n",
			 cmd, substream->stream);
		switch (cmd) {
		case SNDRV_PCM_TRIGGER_START:
		case SNDRV_PCM_TRIGGER_RESUME:
		case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
			spin_lock_irq(&voice_shared.hpcm_lock);
			if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
				voice_shared.hpcm_play_running = true;
			else
				voice_shared.hpcm_cap_running = true;
			voice_shared.hpcm_running = voice_shared.hpcm_play_running ||
						    voice_shared.hpcm_cap_running;
			atomic_set(&voice_shared.hpcm_wr_ticks, 0);
			spin_unlock_irq(&voice_shared.hpcm_lock);
			/* voice-hpcm 36 (F0953): Silent playback is paced by the 10 ms timer */
			if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
				q6apm_voice_timer_start(prtd);
			schedule_work(&voice_shared.hpcm_work);
			return 0;
		case SNDRV_PCM_TRIGGER_STOP:
		case SNDRV_PCM_TRIGGER_SUSPEND:
		case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
			/* voice-hpcm 7 (F0918): ALSA state at each STOP, and the caller once. */
			dev_info(component->dev,
				 "voice: HPCM STOP state %d hw_ptr %lu appl_ptr %lu avail %ld period %lu buffer %lu\n",
				 runtime->status->state, (unsigned long)runtime->status->hw_ptr,
				 (unsigned long)runtime->control->appl_ptr,
				 (long)snd_pcm_playback_avail(runtime), runtime->period_size,
				 runtime->buffer_size);
			if (atomic_inc_return(&hpcm_stop_dump) == 1)
				dump_stack();
			if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
				q6apm_voice_timer_stop(prtd);
			spin_lock_irq(&voice_shared.hpcm_lock);
			if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
				voice_shared.hpcm_play_running = false;
			else
				voice_shared.hpcm_cap_running = false;
			voice_shared.hpcm_running = voice_shared.hpcm_play_running ||
						    voice_shared.hpcm_cap_running;
			if (!voice_shared.hpcm_running) {
				voice_shared.hpcm_wr_done = 0;
				voice_shared.hpcm_rd_done = 0;
			}
			spin_unlock_irq(&voice_shared.hpcm_lock);
			return 0;
		default:
			return -EINVAL;
		}
	}
	if (prtd->voice) {
		switch (cmd) {
		case SNDRV_PCM_TRIGGER_START:
		case SNDRV_PCM_TRIGGER_RESUME:
		case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
			q6apm_voice_timer_start(prtd);
			break;
		case SNDRV_PCM_TRIGGER_STOP:
		case SNDRV_PCM_TRIGGER_SUSPEND:
		case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
			q6apm_voice_timer_stop(prtd);
			break;
		default:
			return -EINVAL;
		}
		return 0;
	}

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		break;
	case SNDRV_PCM_TRIGGER_STOP:
		/* TODO support be handled via SoftPause Module */
		prtd->state = Q6APM_STREAM_STOPPED;
		prtd->queue_ptr = 0;
		prtd->last_pos_index = 0;
		break;
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		break;
	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}

static int q6apm_dai_open(struct snd_soc_component *component,
			  struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct snd_soc_pcm_runtime *soc_prtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(soc_prtd, 0);
	struct device *dev = component->dev;
	struct q6apm_dai_data *pdata;
	struct q6apm_dai_rtd *prtd;
	unsigned int step;
	int graph_id, ret;

	graph_id = cpu_dai->driver->id;

	pdata = snd_soc_component_get_drvdata(component);
	if (!pdata) {
		dev_err(dev, "Drv data not found ..\n");
		return -EINVAL;
	}

	prtd = kzalloc_obj(*prtd);
	if (prtd == NULL)
		return -ENOMEM;

	spin_lock_init(&prtd->lock);
	prtd->substream = substream;
	prtd->voice = q6apm_dai_is_voice(graph_id);
	if (prtd->voice) {
		hrtimer_setup(&prtd->voice_timer, q6apm_voice_timer,
			      CLOCK_MONOTONIC, HRTIMER_MODE_REL_SOFT);
		atomic_set(&prtd->voice_running, 0);
		dev_info(dev, "voice: FE %s id %d opened\n",
			 cpu_dai->name, graph_id);
	} else {
		prtd->graph = q6apm_graph_open(dev, event_handler, prtd, graph_id,
					       substream->stream);
		if (IS_ERR(prtd->graph)) {
			dev_err(dev, "%s: Could not allocate memory\n", __func__);
			ret = PTR_ERR(prtd->graph);
			goto err;
		}
	}

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		runtime->hw = q6apm_dai_hardware_playback;
	else if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		runtime->hw = q6apm_dai_hardware_capture;
	/* voice-hpcm 53 (F0968): hpcm_on is latched only at voice start, so an
	 * open after an Off run read the stale value and kept the stock
	 * constraints.  The open takes the mode from the control itself.
	 */
	voice_shared.hpcm_on = voice_shared.hpcm == VOICE_HPCM_SILENT;
	voice_shared.callmusic = voice_shared.hpcm == VOICE_HPCM_CALLMUSIC ||
				 voice_shared.hpcm == VOICE_HPCM_STOCKPAIR ||
				 voice_shared.hpcm == VOICE_HPCM_STOCKPAIR2 ||
				 voice_shared.hpcm == VOICE_HPCM_CALLMUSICCHAIN ||
				 voice_shared.hpcm == VOICE_HPCM_CALLMUSICCHAINREC;
	voice_shared.callrec = voice_shared.hpcm == VOICE_HPCM_CALLREC ||
			       voice_shared.hpcm == VOICE_HPCM_CALLMUSICCHAINREC;
	/* voice-hpcm 68 (F0982): Silent capture waits up to 5 s for the RD ring, not the 100 ms default */
	if ((voice_shared.hpcm_on || voice_shared.callrec) && prtd->voice &&
	    substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		substream->wait_time = 5000;
	/* HPCM Silent: one fixed 10 ms period and the ring's period count per
	 * stream (WR 4, RD 8); the stock capture minimum (6,144 B) would reject
	 * 1,920 B.
	 */
	if (q6apm_hpcm_wr_path(substream)) {
		u32 pb = q6apm_hpcm_period_bytes(substream->stream);
		u32 pn = q6apm_hpcm_periods(substream->stream);

		runtime->hw.period_bytes_min = pb;
		runtime->hw.period_bytes_max = pb;
		runtime->hw.periods_min = pn;
		runtime->hw.periods_max = pn;
		/* voice-hpcm 76 (F0990): the WR stream is 1 ch, so 1,920 B is one 10 ms period */
		if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
			runtime->hw.channels_min = 1;
			runtime->hw.channels_max = 1;
		}
	}

	/* Ensure that buffer size is a multiple of period size */
	ret = snd_pcm_hw_constraint_integer(runtime, SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret < 0) {
		dev_err(dev, "snd_pcm_hw_constraint_integer failed\n");
		goto err;
	}

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		ret = snd_pcm_hw_constraint_minmax(runtime, SNDRV_PCM_HW_PARAM_BUFFER_BYTES,
						   BUFFER_BYTES_MIN, BUFFER_BYTES_MAX);
		if (ret < 0) {
			dev_err(dev, "constraint for buffer bytes min max ret = %d\n", ret);
			goto err;
		}
	}

	/* setup 10ms latency to accommodate DSP restrictions */
	/* callrec-dl-26 step 2 (F1161): the callrec capture's period is the RD buffer, 640 B of mono S16 = 320 frames
	 * (stock's 20 ms at 16 kHz), so its step is 320 frames; every other path keeps 480 frames. */
	step = voice_shared.callrec && substream->stream == SNDRV_PCM_STREAM_CAPTURE ?
	       VOICE_HPCM_RD_PERIOD_BYTES / 2 : 480;
	ret = snd_pcm_hw_constraint_step(runtime, 0, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, step);
	if (ret < 0) {
		dev_err(dev, "constraint for period bytes step ret = %d\n", ret);
		goto err;
	}

	ret = snd_pcm_hw_constraint_step(runtime, 0, SNDRV_PCM_HW_PARAM_BUFFER_SIZE, step);
	if (ret < 0) {
		dev_err(dev, "constraint for buffer bytes step ret = %d\n", ret);
		goto err;
	}

	runtime->private_data = prtd;
	runtime->dma_bytes = BUFFER_BYTES_MAX;
	if (pdata->sid < 0)
		prtd->phys = substream->dma_buffer.addr;
	else
		prtd->phys = substream->dma_buffer.addr | (pdata->sid << 32);

	if (!prtd->voice && q6apm_is_graph_in_push_pull_mode(prtd->graph)) {
		void *pos_buffer;

		prtd->pos_phys = prtd->phys + BUFFER_BYTES_MAX;
		pos_buffer = (void *)(substream->dma_buffer.area + BUFFER_BYTES_MAX);
		prtd->pos_buffer = (struct sh_mem_pull_push_mode_position_buffer *)(pos_buffer);
	}

	return 0;
err:
	kfree(prtd);

	return ret;
}

static int q6apm_dai_close(struct snd_soc_component *component,
			   struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6apm_dai_rtd *prtd = runtime->private_data;

	if (prtd->voice) {
		dev_info(component->dev, "voice: DAI close stream %d (1o)\n",
			 substream->stream);
		atomic_set(&prtd->voice_running, 0);
		hrtimer_cancel(&prtd->voice_timer);
		q6apm_voice_cleanup(component, prtd);
		prtd->graph = NULL;
		kfree(prtd);
		runtime->private_data = NULL;
		return 0;
	}

	if (prtd->state) {
		/* only stop graph that is started */
		q6apm_graph_stop(prtd->graph);
		q6apm_free_fragments(prtd->graph, substream->stream);
	}

	q6apm_graph_close(prtd->graph);
	prtd->graph = NULL;
	kfree(prtd);
	runtime->private_data = NULL;

	return 0;
}

static snd_pcm_uframes_t q6apm_dai_pointer(struct snd_soc_component *component,
					   struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6apm_dai_rtd *prtd = runtime->private_data;
	snd_pcm_uframes_t ptr;

	if (prtd->voice)
		return READ_ONCE(prtd->voice_hw_ptr);

	if (q6apm_is_graph_in_push_pull_mode(prtd->graph)) {
		int retries = 10;
		uint32_t index, fc1, fc2;

		/* index is valid if frame_counter does not change while reading. */
		do {
			fc1 = READ_ONCE(prtd->pos_buffer->frame_counter);
			index = READ_ONCE(prtd->pos_buffer->index);
			fc2 = READ_ONCE(prtd->pos_buffer->frame_counter);
		} while (fc1 != fc2 && --retries);

		if (fc1 != fc2)
			index = prtd->last_pos_index;
		else
			prtd->last_pos_index = index;

		ptr = bytes_to_frames(runtime, index);
		return ptr;
	}
	ptr = q6apm_get_hw_pointer(prtd->graph, substream->stream) * runtime->period_size;
	if (ptr)
		return ptr - 1;

	return 0;
}

static int q6apm_dai_hw_params(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6apm_dai_rtd *prtd = runtime->private_data;

	prtd->pcm_size = params_buffer_bytes(params);
	prtd->periods = params_periods(params);

	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_S16_LE:
		prtd->bits_per_sample = 16;
		break;
	case SNDRV_PCM_FORMAT_S24_LE:
		prtd->bits_per_sample = 24;
		break;
	case SNDRV_PCM_FORMAT_S32_LE:
		prtd->bits_per_sample = 32;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int q6apm_dai_memory_map(struct snd_soc_component *component,
				struct snd_pcm_substream *substream,
				int graph_id, bool is_push_pull)
{
	struct q6apm_dai_data *pdata;
	struct device *dev = component->dev;
	phys_addr_t phys;
	int ret;

	pdata = snd_soc_component_get_drvdata(component);
	if (!pdata) {
		dev_err(component->dev, "Drv data not found ..\n");
		return -EINVAL;
	}

	if (pdata->sid < 0)
		phys = substream->dma_buffer.addr;
	else
		phys = substream->dma_buffer.addr | (pdata->sid << 32);

	ret = q6apm_map_memory_fixed_region(dev, graph_id, phys, BUFFER_BYTES_MAX);
	if (ret < 0)
		dev_err(dev, "Audio Start: Buffer Allocation failed rc = %d\n",	ret);

	if (is_push_pull) {
		if (pdata->sid < 0)
			phys = substream->dma_buffer.addr + BUFFER_BYTES_MAX;
		else
			phys = (substream->dma_buffer.addr + BUFFER_BYTES_MAX) | (pdata->sid << 32);

		ret = q6apm_map_pos_buffer(dev, graph_id, phys, POS_BUFFER_BYTES);
		if (ret < 0)
			dev_err(dev, "Audio Start: Buffer Allocation failed rc = %d\n",	ret);
	} else {

	}

	return ret;
}

static int q6apm_dai_pcm_new(struct snd_soc_component *component, struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_pcm *pcm = rtd->pcm;
	/*
	 * Allocate one extra page as a workaround for a DSP bug where 32-bit
	 * address arithmetic can overflow when the buffer is placed near the
	 * end of the addressable range.
	 */
	int size = BUFFER_BYTES_MAX + PAGE_SIZE;
	int graph_id, ret;
	bool is_push_pull;
	struct snd_pcm_substream *substream = NULL;

	graph_id = cpu_dai->driver->id;

	/* Note: DSP backend dais are uni-directional ONLY(either playback or capture) */
	if (pcm->streams[SNDRV_PCM_STREAM_PLAYBACK].substream)
		substream = pcm->streams[SNDRV_PCM_STREAM_PLAYBACK].substream;
	else  if (pcm->streams[SNDRV_PCM_STREAM_CAPTURE].substream)
		substream = pcm->streams[SNDRV_PCM_STREAM_CAPTURE].substream;

	/* The voice FE's graph lives in its own coherent map, not in this PCM buffer. */
	if (q6apm_dai_is_voice(graph_id)) {
		if (!substream)
			return 0;
		return snd_pcm_set_fixed_buffer_all(pcm, SNDRV_DMA_TYPE_DEV,
						    component->dev, size);
	}

	if (substream) {
		is_push_pull = q6apm_is_graph_in_push_pull_mode_from_id(component->dev,
									graph_id,
									substream->stream);
		if (is_push_pull)
			size += POS_BUFFER_BYTES;

		ret = snd_pcm_set_fixed_buffer_all(pcm, SNDRV_DMA_TYPE_DEV, component->dev, size);
		if (ret)
			return ret;

		ret = q6apm_dai_memory_map(component, substream, graph_id, is_push_pull);
		if (ret)
			return ret;
	}

	return 0;
}

static void q6apm_dai_memory_unmap(struct snd_soc_component *component,
				   struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *soc_prtd;
	struct snd_soc_dai *cpu_dai;
	int graph_id;

	soc_prtd = snd_soc_substream_to_rtd(substream);
	if (!soc_prtd)
		return;

	cpu_dai = snd_soc_rtd_to_cpu(soc_prtd, 0);
	if (!cpu_dai)
		return;

	graph_id = cpu_dai->driver->id;
	q6apm_unmap_memory_fixed_region(component->dev, graph_id);

	if (q6apm_is_graph_in_push_pull_mode_from_id(component->dev, graph_id, substream->stream))
		q6apm_unmap_pos_buffer(component->dev, graph_id);
}

static void q6apm_dai_pcm_free(struct snd_soc_component *component, struct snd_pcm *pcm)
{
	struct snd_pcm_substream *substream;

	substream = pcm->streams[SNDRV_PCM_STREAM_CAPTURE].substream;
	if (substream)
		q6apm_dai_memory_unmap(component, substream);

	substream = pcm->streams[SNDRV_PCM_STREAM_PLAYBACK].substream;
	if (substream)
		q6apm_dai_memory_unmap(component, substream);
}

static int q6apm_dai_compr_open(struct snd_soc_component *component,
				struct snd_compr_stream *stream)
{
	struct snd_soc_pcm_runtime *rtd = stream->private_data;
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6apm_dai_rtd *prtd;
	struct q6apm_dai_data *pdata;
	struct device *dev = component->dev;
	int ret, size;
	int graph_id;

	graph_id = cpu_dai->driver->id;
	pdata = snd_soc_component_get_drvdata(component);
	if (!pdata)
		return -EINVAL;

	prtd = kzalloc_obj(*prtd);
	if (prtd == NULL)
		return -ENOMEM;

	prtd->cstream = stream;
	prtd->graph = q6apm_graph_open(dev, event_handler_compr, prtd, graph_id,
					SNDRV_PCM_STREAM_PLAYBACK);
	if (IS_ERR(prtd->graph)) {
		ret = PTR_ERR(prtd->graph);
		kfree(prtd);
		return ret;
	}

	runtime->private_data = prtd;
	runtime->dma_bytes = BUFFER_BYTES_MAX;
	size = COMPR_PLAYBACK_MAX_FRAGMENT_SIZE * COMPR_PLAYBACK_MAX_NUM_FRAGMENTS;
	ret = snd_dma_alloc_pages(SNDRV_DMA_TYPE_DEV, dev, size, &prtd->dma_buffer);
	if (ret)
		return ret;

	if (pdata->sid < 0)
		prtd->phys = prtd->dma_buffer.addr;
	else
		prtd->phys = prtd->dma_buffer.addr | (pdata->sid << 32);

	snd_compr_set_runtime_buffer(stream, &prtd->dma_buffer);
	spin_lock_init(&prtd->lock);

	q6apm_enable_compress_module(dev, prtd->graph, true);
	return 0;
}

static int q6apm_dai_compr_free(struct snd_soc_component *component,
				struct snd_compr_stream *stream)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6apm_dai_rtd *prtd = runtime->private_data;

	q6apm_graph_stop(prtd->graph);
	q6apm_free_fragments(prtd->graph, SNDRV_PCM_STREAM_PLAYBACK);
	q6apm_unmap_memory_fixed_region(component->dev, prtd->graph->id);
	q6apm_graph_close(prtd->graph);
	snd_dma_free_pages(&prtd->dma_buffer);
	prtd->graph = NULL;
	kfree(prtd);
	runtime->private_data = NULL;

	return 0;
}

static int q6apm_dai_compr_get_caps(struct snd_soc_component *component,
				    struct snd_compr_stream *stream,
				    struct snd_compr_caps *caps)
{
	caps->direction = SND_COMPRESS_PLAYBACK;
	caps->min_fragment_size = COMPR_PLAYBACK_MIN_FRAGMENT_SIZE;
	caps->max_fragment_size = COMPR_PLAYBACK_MAX_FRAGMENT_SIZE;
	caps->min_fragments = COMPR_PLAYBACK_MIN_NUM_FRAGMENTS;
	caps->max_fragments = COMPR_PLAYBACK_MAX_NUM_FRAGMENTS;
	caps->num_codecs = 4;
	caps->codecs[0] = SND_AUDIOCODEC_MP3;
	caps->codecs[1] = SND_AUDIOCODEC_AAC;
	caps->codecs[2] = SND_AUDIOCODEC_FLAC;
	caps->codecs[3] = SND_AUDIOCODEC_OPUS_RAW;

	return 0;
}

static int q6apm_dai_compr_get_codec_caps(struct snd_soc_component *component,
					  struct snd_compr_stream *stream,
					  struct snd_compr_codec_caps *codec)
{
	switch (codec->codec) {
	case SND_AUDIOCODEC_MP3:
		*codec = q6apm_compr_caps;
		break;
	default:
		break;
	}

	return 0;
}

static int q6apm_dai_compr_pointer(struct snd_soc_component *component,
				   struct snd_compr_stream *stream,
				   struct snd_compr_tstamp64 *tstamp)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6apm_dai_rtd *prtd = runtime->private_data;
	uint64_t temp_copied_total;

	guard(spinlock_irqsave)(&prtd->lock);
	tstamp->copied_total = prtd->copied_total;
	temp_copied_total = tstamp->copied_total;
	tstamp->byte_offset = do_div(temp_copied_total, prtd->pcm_size);

	return 0;
}

static int q6apm_dai_compr_trigger(struct snd_soc_component *component,
			    struct snd_compr_stream *stream, int cmd)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6apm_dai_rtd *prtd = runtime->private_data;
	int ret = 0;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		ret = q6apm_write_async(prtd->graph, prtd->pcm_count, 0, 0, NO_TIMESTAMP);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
		break;
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		break;
	case SND_COMPR_TRIGGER_NEXT_TRACK:
		prtd->next_track = true;
		break;
	case SND_COMPR_TRIGGER_DRAIN:
	case SND_COMPR_TRIGGER_PARTIAL_DRAIN:
		prtd->notify_on_drain = true;
		break;
	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}

static int q6apm_dai_compr_ack(struct snd_soc_component *component, struct snd_compr_stream *stream,
			size_t count)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6apm_dai_rtd *prtd = runtime->private_data;

	guard(spinlock_irqsave)(&prtd->lock);
	prtd->bytes_received += count;

	return count;
}

static int q6apm_dai_compr_set_params(struct snd_soc_component *component,
				      struct snd_compr_stream *stream,
				      struct snd_compr_params *params)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6apm_dai_rtd *prtd = runtime->private_data;
	struct q6apm_dai_data *pdata;
	struct audioreach_module_config cfg;
	struct snd_codec *codec = &params->codec;
	int dir = stream->direction;
	int ret;

	pdata = snd_soc_component_get_drvdata(component);
	if (!pdata)
		return -EINVAL;

	prtd->periods = runtime->fragments;
	prtd->pcm_count = runtime->fragment_size;
	prtd->pcm_size = runtime->fragments * runtime->fragment_size;
	prtd->bits_per_sample = 16;

	if (prtd->next_track != true) {
		memcpy(&prtd->codec, codec, sizeof(*codec));

		ret = q6apm_set_real_module_id(component->dev, prtd->graph, codec->id);
		if (ret)
			return ret;

		cfg.direction = dir;
		cfg.sample_rate = codec->sample_rate;
		cfg.num_channels = 2;
		cfg.bit_width = prtd->bits_per_sample;
		cfg.fmt = codec->id;
		audioreach_set_default_channel_mapping(cfg.channel_map,
						       cfg.num_channels);
		memcpy(&cfg.codec, codec, sizeof(*codec));

		ret = q6apm_graph_media_format_shmem(prtd->graph, &cfg);
		if (ret < 0)
			return ret;

		ret = q6apm_graph_media_format_pcm(prtd->graph, &cfg);
		if (ret)
			return ret;

		ret = q6apm_alloc_fragments(prtd->graph, SNDRV_PCM_STREAM_PLAYBACK,
					prtd->phys, (prtd->pcm_size / prtd->periods),
					prtd->periods);
		if (ret < 0)
			return -ENOMEM;

		ret = q6apm_graph_prepare(prtd->graph);
		if (ret)
			return ret;

		ret = q6apm_graph_start(prtd->graph);
		if (ret)
			return ret;

	} else {
		cfg.direction = dir;
		cfg.sample_rate = codec->sample_rate;
		cfg.num_channels = 2;
		cfg.bit_width = prtd->bits_per_sample;
		cfg.fmt = codec->id;
		memcpy(&cfg.codec, codec, sizeof(*codec));

		ret = audioreach_compr_set_param(prtd->graph,  &cfg);
		if (ret < 0)
			return ret;
	}
	prtd->state = Q6APM_STREAM_RUNNING;

	return 0;
}

static int q6apm_dai_compr_set_metadata(struct snd_soc_component *component,
					struct snd_compr_stream *stream,
					struct snd_compr_metadata *metadata)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6apm_dai_rtd *prtd = runtime->private_data;
	int ret = 0;

	switch (metadata->key) {
	case SNDRV_COMPRESS_ENCODER_PADDING:
		q6apm_remove_trailing_silence(component->dev, prtd->graph,
					      metadata->value[0]);
		break;
	case SNDRV_COMPRESS_ENCODER_DELAY:
		q6apm_remove_initial_silence(component->dev, prtd->graph,
					     metadata->value[0]);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}

static int q6apm_dai_compr_mmap(struct snd_soc_component *component,
				struct snd_compr_stream *stream,
				struct vm_area_struct *vma)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6apm_dai_rtd *prtd = runtime->private_data;
	struct device *dev = component->dev;

	return dma_mmap_coherent(dev, vma, prtd->dma_buffer.area, prtd->dma_buffer.addr,
				 prtd->dma_buffer.bytes);
}

static int q6apm_compr_copy(struct snd_soc_component *component,
			    struct snd_compr_stream *stream, char __user *buf,
			    size_t count)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6apm_dai_rtd *prtd = runtime->private_data;
	void *dstn;
	size_t copy;
	u32 wflags = 0;
	u32 app_pointer;
	uint64_t bytes_received;
	uint64_t temp_bytes_received;
	uint32_t bytes_to_write;
	uint64_t avail, bytes_in_flight = 0;

	bytes_received = prtd->bytes_received;
	temp_bytes_received = bytes_received;

	/**
	 * Make sure that next track data pointer is aligned at 32 bit boundary
	 * This is a Mandatory requirement from DSP data buffers alignment
	 */
	if (prtd->next_track) {
		bytes_received = ALIGN(prtd->bytes_received, prtd->pcm_count);
		temp_bytes_received = bytes_received;
	}

	app_pointer = do_div(temp_bytes_received, prtd->pcm_size);
	dstn = prtd->dma_buffer.area + app_pointer;

	if (count < prtd->pcm_size - app_pointer) {
		if (copy_from_user(dstn, buf, count))
			return -EFAULT;
	} else {
		copy = prtd->pcm_size - app_pointer;
		if (copy_from_user(dstn, buf, copy))
			return -EFAULT;
		if (copy_from_user(prtd->dma_buffer.area, buf + copy, count - copy))
			return -EFAULT;
	}

	guard(spinlock_irqsave)(&prtd->lock);
	bytes_in_flight = prtd->bytes_received - prtd->copied_total;

	if (prtd->next_track) {
		prtd->next_track = false;
		prtd->copied_total = ALIGN(prtd->copied_total, prtd->pcm_count);
		prtd->bytes_sent = ALIGN(prtd->bytes_sent, prtd->pcm_count);
	}

	prtd->bytes_received = bytes_received + count;

	/* Kick off the data to dsp if its starving!! */
	if (prtd->state == Q6APM_STREAM_RUNNING && (bytes_in_flight == 0)) {
		bytes_to_write = prtd->pcm_count;
		avail = prtd->bytes_received - prtd->bytes_sent;

		if (avail < prtd->pcm_count)
			bytes_to_write = avail;

		q6apm_write_async(prtd->graph, bytes_to_write, 0, 0, wflags);
		prtd->bytes_sent += bytes_to_write;
	}

	return count;
}

static const struct snd_compress_ops q6apm_dai_compress_ops = {
	.open		= q6apm_dai_compr_open,
	.free		= q6apm_dai_compr_free,
	.get_caps	= q6apm_dai_compr_get_caps,
	.get_codec_caps	= q6apm_dai_compr_get_codec_caps,
	.pointer	= q6apm_dai_compr_pointer,
	.trigger	= q6apm_dai_compr_trigger,
	.ack		= q6apm_dai_compr_ack,
	.set_params	= q6apm_dai_compr_set_params,
	.set_metadata	= q6apm_dai_compr_set_metadata,
	.mmap		= q6apm_dai_compr_mmap,
	.copy		= q6apm_compr_copy,
};

static struct snd_soc_dai_driver q6apm_voice_dais[] = {
	{
		.name = "VOICEMMODE1p",
		.id = VOICE_DAI_ID_PLAYBACK,
		.playback = {
			.stream_name = "VOICEMMODE1p",
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE,
			.rates = SNDRV_PCM_RATE_48000,
			.rate_min = 48000,
			.rate_max = 48000,
			.channels_min = 1,
			.channels_max = 2,
		},
	},
	{
		.name = "VOICEMMODE1c",
		.id = VOICE_DAI_ID_CAPTURE,
		.capture = {
			.stream_name = "VOICEMMODE1c",
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.rates = SNDRV_PCM_RATE_48000,
			.rate_min = 48000,
			.rate_max = 48000,
			.channels_min = 1,
			.channels_max = 2,
		},
	},
};

static const char * const q6apm_voice_hpcm_texts[] = { "Off", "Silent", "CallMusic", "StockPair", "StockPair2", "CallMusicChain", "CallRecord", "CallMusicChainRec" };
static SOC_ENUM_SINGLE_EXT_DECL(q6apm_voice_hpcm_enum, q6apm_voice_hpcm_texts);

static int q6apm_voice_hpcm_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.enumerated.item[0] = READ_ONCE(voice_shared.hpcm);
	return 0;
}

/* Latched per voice graph: refused while a voice stream holds the graph. */
static int q6apm_voice_hpcm_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	int val = ucontrol->value.enumerated.item[0];
	int ret = 0;

	if (val < VOICE_HPCM_OFF || val > VOICE_HPCM_CALLMUSICCHAINREC)
		return -EINVAL;
	mutex_lock(&voice_shared.lock);
	/* voice-callmusic F1029: leaving CallMusic releases the call hold (the last user) and tears the graph down */
	if (voice_shared.call_hold && val != VOICE_HPCM_CALLMUSIC && val != VOICE_HPCM_STOCKPAIR &&
	    val != VOICE_HPCM_STOCKPAIR2 && val != VOICE_HPCM_CALLMUSICCHAIN &&
	    val != VOICE_HPCM_CALLMUSICCHAINREC &&
	    voice_shared.users == 1) {
		voice_shared.call_hold = false;
		voice_shared.users = 0;
		q6apm_voice_shared_down(snd_kcontrol_chip(kcontrol));
	}
	if (voice_shared.users) {
		ret = -EBUSY;
	} else if (voice_shared.hpcm != val) {
		voice_shared.hpcm = val;
		ret = 1;
	}
	mutex_unlock(&voice_shared.lock);
	return ret;
}

/* callrec-dl-5 (F1098): "Callrec Variant" 0..4 selects the CallMusicChainRec RX blob; refused during a voice stream */
static int q6apm_voice_chainrx_variant_get(struct snd_kcontrol *kcontrol,
					   struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.integer.value[0] = READ_ONCE(voice_shared.chainrx_variant);
	return 0;
}

static int q6apm_voice_chainrx_variant_put(struct snd_kcontrol *kcontrol,
					   struct snd_ctl_elem_value *ucontrol)
{
	long val = ucontrol->value.integer.value[0];
	int ret = 0;

	/* callrec-dl-18 (F1118): the range is 0..19 (the control's max) */
	if (val < 0 || val > 19)
		return -EINVAL;
	mutex_lock(&voice_shared.lock);
	if (voice_shared.users) {
		ret = -EBUSY;
	} else if (voice_shared.chainrx_variant != val) {
		voice_shared.chainrx_variant = val;
		ret = 1;
	}
	mutex_unlock(&voice_shared.lock);
	return ret;
}

static const struct snd_kcontrol_new q6apm_voice_hpcm_controls[] = {
	SOC_ENUM_EXT("Voice HPCM Mode", q6apm_voice_hpcm_enum,
		     q6apm_voice_hpcm_get, q6apm_voice_hpcm_put),
	SOC_SINGLE_EXT("Callrec Variant", 0, 0, 19, 0,
		       q6apm_voice_chainrx_variant_get, q6apm_voice_chainrx_variant_put),
};

static const struct snd_soc_component_driver q6apm_fe_dai_component = {
	.name		= DRV_NAME,
	.open		= q6apm_dai_open,
	.close		= q6apm_dai_close,
	.prepare	= q6apm_dai_prepare,
	.pcm_new	= q6apm_dai_pcm_new,
	.pcm_free	= q6apm_dai_pcm_free,
	.hw_params	= q6apm_dai_hw_params,
	.pointer	= q6apm_dai_pointer,
	.trigger	= q6apm_dai_trigger,
	.ack		= q6apm_dai_ack,
	.compress_ops	= &q6apm_dai_compress_ops,
	.controls	= q6apm_voice_hpcm_controls,
	.num_controls	= ARRAY_SIZE(q6apm_voice_hpcm_controls),
	.use_dai_pcm_id = true,
	.remove_order   = SND_SOC_COMP_ORDER_EARLY,
};

static int q6apm_dai_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct q6apm_dai_data *pdata;
	struct of_phandle_args args;
	int rc;

	pdata = devm_kzalloc(dev, sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return -ENOMEM;

	rc = of_parse_phandle_with_fixed_args(node, "iommus", 1, 0, &args);
	if (rc < 0)
		pdata->sid = -1;
	else
		pdata->sid = args.args[0] & SID_MASK_DEFAULT;

	dev_set_drvdata(dev, pdata);

	return devm_snd_soc_register_component(dev, &q6apm_fe_dai_component,
					       q6apm_voice_dais,
					       ARRAY_SIZE(q6apm_voice_dais));
}

#ifdef CONFIG_OF
static const struct of_device_id q6apm_dai_device_id[] = {
	{ .compatible = "qcom,q6apm-dais" },
	{},
};
MODULE_DEVICE_TABLE(of, q6apm_dai_device_id);
#endif

static struct platform_driver q6apm_dai_platform_driver = {
	.driver = {
		.name = "q6apm-dai",
		.of_match_table = of_match_ptr(q6apm_dai_device_id),
	},
	.probe = q6apm_dai_probe,
};
module_platform_driver(q6apm_dai_platform_driver);

MODULE_DESCRIPTION("Q6APM dai driver");
MODULE_LICENSE("GPL");
