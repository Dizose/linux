// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm APQ8064 VIDC H.264 encoder and decoder.
 *
 * Mailbox commands follow downstream drivers/video/msm/vidc/1080p/ddl/. One
 * running firmware serves all streams, whose commands take turns. The CPU
 * copies frames between client buffers and those of the firmware, except for
 * pictures the encoder can read where they are.
 */

#include <linux/align.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/dma-resv.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/kref.h>
#include <linux/limits.h>
#include <linux/list.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <linux/msm8960-vidc.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-vmalloc.h>

#include <asm/simd.h>

#define VIDC_FIRMWARE			"vidc_1080p.fw"
#define VIDC_FW_SIZE			SZ_1M
#define VIDC_FW_ALIGN			SZ_128K
#define VIDC_GLOBAL_CONTEXT_SIZE		(800 * SZ_1K)
#define VIDC_ENC_CONTEXT_SIZE		(20 * SZ_1K)
#define VIDC_ENC_HEADER_MAX		SZ_4K
#define VIDC_DEC_CONTEXT_SIZE		(800 * SZ_1K)
#define VIDC_DEC_DESC_SIZE		SZ_128K
/*
 * Room for one access unit, chosen by the client with the size of its OUTPUT
 * buffers. 1920x1088 takes up to 1.5 MiB at level 4.
 */
#define VIDC_DEC_STREAM_MIN		SZ_64K
#define VIDC_DEC_STREAM_DEFAULT		SZ_1M
#define VIDC_DEC_STREAM_MAX		SZ_2M
#define VIDC_DEC_MAX_DPB		32
/*
 * Slots on top of those the firmware asks for: one is copied out while it
 * decodes the next picture into another.
 */
#define VIDC_DEC_EXTRA_DPB		2
/*
 * Large intra frames take 60-100 ms to decode. Queue enough buffers to hide
 * this at 30 fps; GStreamer also uses this value for latency.
 */
#define VIDC_DEC_CAPTURE_MIN		8
/* Downstream takes 32x16 and up. */
#define VIDC_DEC_MIN_SIZE		32
/* Decoder buffers from the start of its work area. */
#define VIDC_DEC_SHARED_OFFSET		VIDC_DEC_CONTEXT_SIZE
#define VIDC_DEC_DESC_OFFSET		(VIDC_DEC_SHARED_OFFSET + SZ_4K)
#define VIDC_DEC_VERT_NBOR_OFFSET	ALIGN(VIDC_DEC_DESC_OFFSET + VIDC_DEC_DESC_SIZE, SZ_8K)
#define VIDC_DEC_NBOR_IP_OFFSET		(VIDC_DEC_VERT_NBOR_OFFSET + SZ_16K)
#define VIDC_DEC_STREAM_OFFSET		(VIDC_DEC_NBOR_IP_OFFSET + SZ_32K)

/* The codec only reaches addresses above its firmware, and these in 2 KiB steps. */
#define VIDC_ADDRESS_RANGE		SZ_256M
#define VIDC_ADDRESS_STEP		SZ_2K
/* As many as downstream lets in. */
#define VIDC_MAX_STREAMS		4

#define VIDC_DEFAULT_WIDTH		128
#define VIDC_DEFAULT_HEIGHT		128
#define VIDC_DEFAULT_QP			26
#define VIDC_DEFAULT_GOP		30
#define VIDC_DEFAULT_FPS		30
/*
 * The clock has to stay as it is while the codec is powered, and another
 * stream can join at any time. So all of them get the rate of 1080p30.
 */
#define VIDC_CORE_RATE			200000000
/* Firmware errors that only reject one input; downstream carries on with the next one. */
#define VIDC_ERR_PROFILE		27	/* a feature outside of the profile */
#define VIDC_ERR_RESOLUTION		28
#define VIDC_ERR_HEADER_NOT_FOUND	52
#define VIDC_ERR_STREAM_EXHAUSTED	82	/* up to VIDC_ERR_BITPLANE */
#define VIDC_ERR_DMA_NOT_COMPLETE	84	/* except this one */
#define VIDC_ERR_BITPLANE		89
#define VIDC_ERR_RESOLUTION_MISMATCH	112	/* up to VIDC_ERR_NO_FRAME_DATA */
#define VIDC_ERR_UNPAIRED_FIELD		122
#define VIDC_ERR_NO_FRAME_DATA		123	/* input holds no slice data */
#define VIDC_ERR_NALU_HEADER		128	/* up to VIDC_ERR_NON_IDR */
#define VIDC_ERR_NON_IDR		132
#define VIDC_ERR_NO_SYNC_POINT		171	/* no IDR or recovery point yet */
/* Warnings come with a good result, for example of a concealed picture. */
#define VIDC_WARN_FLUSHED		145	/* up to VIDC_WARN_NO_METADATA */
#define VIDC_WARN_NO_METADATA		170
#define VIDC_WARN_NOT_DEBLOCKED		178	/* up to VIDC_WARN_MISSING_MB */
#define VIDC_WARN_MISSING_MB		191
#define VIDC_RET_ERROR			32
#define VIDC_RC_RATE_SCALE		1000
#define VIDC_TIME_RESOLUTION		30000
#define VIDC_MIN_WIDTH			128
#define VIDC_MIN_HEIGHT			128
/* Either way up: 1920x1088 or 1088x1920, 8160 macroblocks. */
#define VIDC_MAX_WIDTH			1920
#define VIDC_MAX_HEIGHT			1920
#define VIDC_MAX_MBS			8160
#define VIDC_MAX_STRIDE			2048
#define VIDC_MIN_BITRATE			16000
#define VIDC_MAX_BITRATE			20000000
#define VIDC_DEFAULT_BITRATE		128000

#define VIDC_SW_RESET			0x0000
#define VIDC_INTERRUPT			0x0008
#define VIDC_HOST2RISC_CMD		0x0030
#define VIDC_HOST2RISC_ARG(n)		(0x0034 + 4 * (n))
#define VIDC_RISC2HOST_CMD		0x0044
#define VIDC_RISC2HOST_ARG(n)		(0x0048 + 4 * (n))
#define VIDC_FW_STATUS			0x0080
#define VIDC_DRAM_BASE_A			0x0508
#define VIDC_DRAM_BASE_B			0x050c
#define VIDC_MC_STATUS			0x0510
#define VIDC_ENC_MV			0x0600
#define VIDC_ENC_NBOR			0x0604
#define VIDC_ENC_MD			0x0608
#define VIDC_ENC_COLZERO			0x0610
#define VIDC_ENC_LUMA0			0x061c
#define VIDC_ENC_LUMA2			0x0620
#define VIDC_ENC_CHROMA0			0x0700
#define VIDC_ENC_CHROMA2			0x0704
#define VIDC_ENC_CHROMA1			0x0708
#define VIDC_ENC_CHROMA3			0x070c
#define VIDC_ENC_LUMA1			0x0710
#define VIDC_ENC_LUMA3			0x0714
#define VIDC_DEC_VERT_NBOR		0x068c
#define VIDC_DEC_NBOR_IP			0x0690
#define VIDC_DEC_LUMA(n)			(0x0700 + 4 * (n))
#define VIDC_DEC_CHROMA(n)			(0x0600 + 4 * (n))
#define VIDC_DEC_MV(n)			(0x0780 + 4 * (n))
#define VIDC_ENC_MBINFO			0x0720
#define VIDC_ENC_PRED			0x0740
#define VIDC_ENC_WIDTH			0x0818
#define VIDC_ENC_HEIGHT			0x081c
#define VIDC_ENC_PROFILE_LEVEL		0x0830
#define VIDC_ENC_FIELD			0x083c
#define VIDC_ENC_LOOP_FILTER		0x0848
#define VIDC_ENC_ALPHA			0x084c
#define VIDC_ENC_BETA			0x0850
#define VIDC_DEC_HEIGHT			0x2004
#define VIDC_DEC_WIDTH			0x2008
#define VIDC_DEC_MIN_DPB			0x200c
#define VIDC_DEC_CONSUMED			0x2018
#define VIDC_DEC_DISPLAY_STATUS		0x201c
#define VIDC_DEC_DECODE_STATUS		0x202c
/* Resolution-change bits; bit 3 tells interlaced coding, bit 8 only flags crop. */
#define VIDC_DEC_DECODE_UNSUPPORTED	GENMASK(7, 6)
#define VIDC_DEC_DISPLAY_Y		0x2010
#define VIDC_DEC_DISPLAY_C		0x2014
#define VIDC_DEC_FRAME_TYPE		0x2020
#define VIDC_DEC_DECODE_Y			0x2024
#define VIDC_DEC_DECODE_C			0x2028
#define VIDC_RETURNED_INST_ID		0x2000
#define VIDC_ENC_HEADER_SIZE		0x2004
#define VIDC_ENC_PICTURE_COUNT		0x2008
#define VIDC_ENC_FRAME_TYPE		0x2010
#define VIDC_ENC_RETURNED_Y		0x2014
#define VIDC_ENC_RETURNED_C		0x2018
#define VIDC_CH0_INST_ID			0x2040
#define VIDC_CH0_STREAM			0x2044
#define VIDC_CH0_STREAM_SIZE		0x204c
#define VIDC_CH0_INPUT_Y			0x2050
#define VIDC_CH0_INPUT_C			0x2054
#define VIDC_CH0_INTRA			0x2058
#define VIDC_CH0_SHARED			0x2064
#define VIDC_CH0_INPUT_CTRL		0x2068
#define VIDC_CH0_CMD_SEQ			0x206c
/* Decoder channel registers alias encoder header/input registers. */
#define VIDC_DEC_CH0_STREAM_SIZE		0x2048
#define VIDC_DEC_CH0_DESC			0x204c
#define VIDC_DEC_CH0_HEIGHT		0x2050
#define VIDC_DEC_CH0_WIDTH			0x2054
#define VIDC_DEC_CH0_CPB_SIZE		0x2058
#define VIDC_DEC_CH0_DESC_SIZE		0x205c
#define VIDC_DEC_CH0_RELEASE		0x2060
#define VIDC_CH1_INST_ID			0x2080
#define VIDC_INVALID_INST_ID		0xffff
#define VIDC_ENC_PICTURE			0xc504
#define VIDC_ENC_SLICE_MODE		0xc50c
#define VIDC_ENC_SLICE_MB			0xc510
#define VIDC_ENC_SLICE_BITS		0xc514
#define VIDC_ENC_INTRA_REFRESH		0xc518
#define VIDC_ENC_INPUT_FORMAT		0xc51c
#define VIDC_ENC_PADDING			0xc520
#define VIDC_ENC_NV21			0xc548
#define VIDC_ENC_RC			0xc5a0
#define VIDC_ENC_RC_FRAME_ENABLE		BIT(9)
#define VIDC_ENC_BITRATE			0xc5a8
#define VIDC_ENC_QP_BOUNDS		0xc5ac
#define VIDC_ENC_RC_REACTION		0xc5b0
#define VIDC_ENC_ENTROPY			0xd004
#define VIDC_ENC_REFERENCES		0xd010
#define VIDC_ENC_TRANSFORM8X8		0xd034
#define VIDC_ENC_RC_FRAME_RATE		0xd0d0
#define VIDC_AXI_READ_ORDER		0x80004
#define VIDC_AXI_WRITE_ORDER		0x80008
#define VIDC_AXI_CTRL			0x80014
#define VIDC_AXI_STATUS			0x80018
#define VIDC_AXI_ERROR_A			0x8001c
#define VIDC_AXI_ERROR_B			0x80020
#define VIDC_AXI_BURST			0x8003c
#define VIDC_AXI_HALT			BIT(0)
#define VIDC_AXI_RESET			BIT(4)
#define VIDC_AXI_INTERRUPT_CLEAR		BIT(31)
#define VIDC_AXI_ERRORS			(GENMASK(9, 8) | GENMASK(13, 12))
#define VIDC_AXI_HALT_ACK			GENMASK(1, 0)
#define VIDC_PCACHE_RESET			0xc0014
#define VIDC_PCACHE_CONFIG		0xc0018
#define VIDC_PCACHE_FRAME_SIZE		0xc001c
#define VIDC_PCACHE_FRAME_RANGE		0xc0020
#define VIDC_PCACHE_LUMA(n)		(0xc0024 + 4 * (n))
#define VIDC_PCACHE_CHROMA(n)		(0xc0070 + 4 * (n))
#define VIDC_PCACHE_STATUS		0xc00bc
#define VIDC_PCACHE_TAG_CLEAR		BIT(0)
#define VIDC_PCACHE_ENABLE		BIT(1)
#define VIDC_PCACHE_PREFETCH		BIT(3)
#define VIDC_PCACHE_PORT_B		BIT(4)
#define VIDC_PCACHE_HALT			BIT(12)
#define VIDC_PCACHE_IDLE			BIT(0)
#define VIDC_PCACHE_UNUSED		0xfffffff8
#define VIDC_PCACHE_SLOTS			19

/* Shared command memory fields use byte offsets, unlike buffer registers. */
#define VIDC_SHARED_PARAM_CHANGE		0x2c
#define VIDC_PARAM_CHANGE_BITRATE	BIT(2)
#define VIDC_SHARED_NEW_BITRATE		0x90
#define VIDC_SHARED_VOP_TIMING		0x30
#define VIDC_VOP_TIMING_ENABLE		BIT(31)
#define VIDC_SHARED_PB_QP			0x70
#define VIDC_SHARED_INIT_RC		0x11c
#define VIDC_SHARED_DEC_LUMA_SIZE		0xb0
#define VIDC_SHARED_DEC_CHROMA_SIZE	0xbc
#define VIDC_SHARED_CONCEAL_COLOR		0xf0
#define VIDC_SHARED_CONCEAL_CONFIG	0x154
#define VIDC_SHARED_DEC_SEI		0x180
#define VIDC_SHARED_DEC_CROP_LR		0x20
#define VIDC_SHARED_DEC_CROP_TB		0x24
#define VIDC_SHARED_DEC_ALLOC_LUMA	0x64
#define VIDC_SHARED_DEC_ALLOC_CHROMA	0x68
#define VIDC_SHARED_DEC_ALLOC_MV		0x6c
#define VIDC_SHARED_DEC_START_BYTE	0x18
#define VIDC_SHARED_DEC_STATUS		0x00
#define VIDC_DEC_MORE_FIELD		BIT(2)

#define VIDC_CMD_OPEN_CH			1
#define VIDC_CMD_CLOSE_CH			2
#define VIDC_CMD_SYS_INIT			3
/* Downstream does not have these two; the firmware does, like that of Samsung's MFC v5. */
#define VIDC_CMD_SLEEP			5
#define VIDC_CMD_WAKEUP			6
#define VIDC_RET_OPEN_CH			1
#define VIDC_RET_CLOSE_CH			2
#define VIDC_RET_SEQ_DONE			4
#define VIDC_RET_FRAME_DONE		5
#define VIDC_RET_SYS_INIT			8
#define VIDC_RET_FW_STATUS		9
#define VIDC_RET_SLEEP			10
#define VIDC_RET_WAKEUP			11
#define VIDC_RET_INIT_BUFFERS		15
/* Longer than between two pictures of a slow video. */
#define VIDC_IDLE_MS			500
#define VIDC_CODEC_H264_ENCODE		16
#define VIDC_CODEC_H264_DECODE		0
#define VIDC_CONTEXT_INITIALIZED		BIT(29)
#define VIDC_ENC_PCACHE_ENABLE		0
#define VIDC_DEC_PCACHE_DISABLE		3
#define VIDC_DEC_SEQ_HEADER		BIT(16)
#define VIDC_DEC_INIT_BUFFERS		(4 << 16)
#define VIDC_DEC_FRAME_DATA		(2 << 16)
#define VIDC_DEC_LAST_FRAME		(3 << 16)
#define VIDC_DEC_DISPLAY_ONLY		2
#define VIDC_DEC_DPB_EMPTY			3
#define VIDC_DEC_NOOP			4
#define VIDC_ENC_SEQ_HEADER		BIT(16)
#define VIDC_ENC_FRAME_DATA		(2 << 16)
#define VIDC_ENC_FRAME_I			1
#define VIDC_ENC_FRAME_P			2

struct vidc_picture {
	unsigned int index;
	bool force_keyframe;
	u16 delta;
	u32 bitrate;		/* new target, or 0 */
	u32 input_y, input_c;	/* offsets from the firmware base */
	u32 size;
	u32 type;
	u32 count;
};

struct vidc_layout {
	u32 width, height, level;
	u32 stride;		/* of the pictures the encoder reads */
	u32 context, shared, header;
	u32 luma[4], chroma[4];
	u32 recon_y_size, recon_c_size;
	u32 mv, colzero, md, pred, nbor, mbinfo;
	u32 work_end;
	u32 input_y, input_c, input_y_size, input_c_size;
	u32 stream, stream_size, end;
};

/*
 * Buffer layout from downstream ddl_get_yuv_buf_size() and
 * ddl_calc_enc_hw_buffers_size(). Reserve four tiled recon surfaces and MB
 * info. The offsets start at zero until vidc_layout_move(). The decoder uses
 * the size only.
 */
static void vidc_layout_init(struct vidc_layout *l, u32 width, u32 height)
{
	u32 mb_x = DIV_ROUND_UP(width, 16), mb_y = DIV_ROUND_UP(height, 16);
	u32 mbs = mb_x * mb_y;
	u32 y_size = ALIGN(ALIGN(width, 128) * ALIGN(height, 32), SZ_8K);
	u32 c_size = ALIGN(ALIGN(width, 128) * ALIGN(height / 2, 32), SZ_8K);
	u32 cursor = 0;
	unsigned int i;

	*l = (struct vidc_layout) {
		.width = width,
		.height = height,
		.stride = ALIGN(width, 16),
		.recon_y_size = y_size,
		.recon_c_size = c_size,
		/*
		 * 30 fps limits: level 1.1 up to 100 MBs, 1.3 up to 396, 3.0
		 * up to 1350, 3.1 up to 3600. Level 3.0 also caps each
		 * dimension at 113 MBs; 1920x1088 needs level 4.0.
		 */
		.level = mbs <= 100 ? 11 : mbs <= 396 ? 13 :
			 mbs <= 1350 && max(mb_x, mb_y) <= 113 ? 30 :
			 mbs <= 3600 ? 31 : 40,
	};
	l->context = cursor;
	cursor += VIDC_ENC_CONTEXT_SIZE;
	l->shared = cursor;
	cursor += SZ_4K;
	l->header = cursor;
	cursor = ALIGN(cursor + VIDC_ENC_HEADER_MAX, SZ_8K);
	for (i = 0; i < ARRAY_SIZE(l->luma); i++) {
		l->luma[i] = cursor;
		cursor += y_size;
	}
	for (i = 0; i < ARRAY_SIZE(l->chroma); i++) {
		l->chroma[i] = cursor;
		cursor += c_size;
	}
	l->mv = cursor;
	cursor += ALIGN(2 * mb_x * 8, SZ_2K);
	l->colzero = cursor;
	cursor += ALIGN(DIV_ROUND_UP(mb_x * mb_y, 8) * 8, SZ_2K);
	l->md = cursor;
	cursor += ALIGN(mb_x * 48, SZ_2K);
	l->pred = cursor;
	cursor += SZ_16K;
	l->nbor = cursor;
	cursor += ALIGN(8 * 8 * mb_x, SZ_2K);
	l->mbinfo = cursor;
	cursor += ALIGN(mb_x * mb_y * 6 * 8, SZ_2K);
	l->work_end = cursor;
	l->input_y_size = ALIGN(l->stride * height, SZ_2K);
	l->input_c_size = ALIGN(l->stride * (height / 2), SZ_2K);
	l->input_y = ALIGN(cursor, SZ_8K);
	l->input_c = l->input_y + l->input_y_size;
	l->stream = l->input_c + l->input_c_size;
	/* Give compressed data twice the aligned raw size, at least 64 KiB. */
	l->stream_size = max_t(u32, SZ_64K,
			       ALIGN(2 * (l->input_y_size + l->input_c_size), SZ_4K));
	l->end = l->stream + l->stream_size;
}

/* Turns the offsets into ones from the firmware base. */
static void vidc_layout_move(struct vidc_layout *l, u32 base)
{
	unsigned int i;

	l->context += base;
	l->shared += base;
	l->header += base;
	for (i = 0; i < ARRAY_SIZE(l->luma); i++) {
		l->luma[i] += base;
		l->chroma[i] += base;
	}
	l->mv += base;
	l->colzero += base;
	l->md += base;
	l->pred += base;
	l->nbor += base;
	l->mbinfo += base;
	l->work_end += base;
	l->input_y += base;
	l->input_c += base;
	l->stream += base;
	l->end += base;
}

struct vidc_enc_params {
	u32 qp_i;
	u32 qp_p;
	u32 gop_size;
	u32 bitrate;
	u32 fps;
	u32 level;
	bool frame_rc;
	bool nv21;
};

static const struct vidc_enc_params vidc_default_params = {
	.qp_i = VIDC_DEFAULT_QP,
	.qp_p = VIDC_DEFAULT_QP,
	.gop_size = VIDC_DEFAULT_GOP,
	.bitrate = VIDC_DEFAULT_BITRATE,
	.fps = VIDC_DEFAULT_FPS,
};

/* Exact frame intervals on the 30000 Hz VOP clock; keep 30 fps at index 0. */
static const u32 vidc_frame_rates[] = { 30, 25, 24, 15 };

/* Memory of one stream that the codec reaches. */
struct vidc_area {
	void *buffer;
	dma_addr_t addr;
	size_t size;
	void *start;		/* aligned for the codec */
	u32 base;		/* offset of "start" from the firmware base */
};

struct vidc_session {
	struct list_head node;	/* empty: not known to the firmware */
	struct vidc_layout layout;
	struct vidc_enc_params params;
	struct vidc_area work;
	struct vidc_area dpb;	/* decoder: tiled pictures and a guard against overruns */
	u32 dpb_guard;
	size_t header_size;	/* encoder: SPS and PPS */
	u32 stream_size;	/* decoder: room for one access unit */
	u32 stream_dirty;	/* bytes of it that may be non-zero */
	u32 dec_hold;		/* DPB slots the next command must not release */
	bool bitrate_changed;	/* the last picture carried a new bit rate */
};

/* CPU address of an encoder buffer from its offset in the layout. */
static void *vidc_work(const struct vidc_session *session, u32 offset)
{
	return session->work.start + (offset - session->work.base);
}

/* CPU address of a decoder buffer, and what the codec's registers take. */
static void *vidc_dec_work(const struct vidc_session *session, u32 offset)
{
	return session->work.start + offset;
}

static u32 vidc_dec_address(const struct vidc_session *session, u32 offset)
{
	return (session->work.base + offset) >> 11;
}

struct vidc_ctx;

struct vidc_dec_info {
	u32 width;
	u32 height;
	u32 header_consumed;
	u32 dpb_count;
	u32 luma_size;
	u32 chroma_size;
	u32 mv_size;
	u32 crop_left, crop_right, crop_top, crop_bottom;
	bool interlaced;
};

/* GPU and display importers need 32/64-byte aligned pitches. */
static u32 vidc_dec_stride(u32 width)
{
	return ALIGN(width, 64);
}

static u32 vidc_decoder_plane_size(u32 width, u32 height)
{
	return ALIGN(ALIGN(width, 128) * ALIGN(height, 32), SZ_8K);
}

/* Coded sizes are whole macroblocks; display sizes come from the crop rectangle. */
static bool vidc_decoder_geometry(u32 width, u32 height)
{
	return IS_ALIGNED(width, 16) && IS_ALIGNED(height, 16) &&
	       width >= VIDC_DEC_MIN_SIZE && width <= VIDC_MAX_WIDTH &&
	       height >= VIDC_DEC_MIN_SIZE && height <= VIDC_MAX_HEIGHT &&
	       width / 16 * (height / 16) <= VIDC_MAX_MBS;
}

struct vidc_dec_result {
	u32 decoded_y, decoded_c;
	u32 display_y, display_c;
	u32 display_status, decode_status;
	u32 type, consumed;
	u32 error;	/* if the input is refused */
	bool more;	/* the second field of the picture has yet to come */
};

/*
 * Use an unbound high-priority queue: waiting behind browser work on a per-
 * CPU queue caused gaps of up to 11 ms and missed 720p60 deadlines.
 */
static struct workqueue_struct *vidc_wq;

struct msm8960_vidc {
	struct device *dev;
	struct kref ref;
	struct v4l2_device v4l2;
	struct video_device *vdev;
	struct video_device *dec_vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex video_lock;
	/* The firmware runs or sleeps while this has entries. */
	struct list_head sessions;
	bool removing;
	void __iomem *base;
	const struct firmware *image;
	/*
	 * The running firmware and its global context. This is allocated
	 * first, so every other buffer of this device gets an address above it.
	 */
	void *fw;
	dma_addr_t fw_addr;
	u32 sequence;		/* number of the last channel command */
	bool pixel_cache;
	struct clk *core_clk;
	struct mutex lock;
	struct completion response;
	u32 cmd;
	u32 args[4];
	u32 returned_instance;
	int response_error;
	int irq;
	bool irq_enabled;	/* together with the RISC */
	bool asleep;		/* the streams wait in memory for the firmware's wakeup */
};

static void vidc_dump(struct msm8960_vidc *vidc, const char *stage)
{
	dev_err(vidc->dev,
		"%s: reset=%#x fw=%#x hostcmd=%#x risccmd=%#x mc=%#x axi=%#x\n",
		stage, readl(vidc->base + VIDC_SW_RESET),
		readl(vidc->base + VIDC_FW_STATUS),
		readl(vidc->base + VIDC_HOST2RISC_CMD),
		readl(vidc->base + VIDC_RISC2HOST_CMD),
		readl(vidc->base + VIDC_MC_STATUS),
		readl(vidc->base + VIDC_AXI_STATUS));
	dev_err(vidc->dev,
		"%s: dram-a=%#x dram-b=%#x axi-ctrl=%#x error-a=%#x error-b=%#x\n",
		stage, readl(vidc->base + VIDC_DRAM_BASE_A),
		readl(vidc->base + VIDC_DRAM_BASE_B),
		readl(vidc->base + VIDC_AXI_CTRL),
		readl(vidc->base + VIDC_AXI_ERROR_A),
		readl(vidc->base + VIDC_AXI_ERROR_B));
}

static irqreturn_t vidc_irq_thread(int irq, void *data)
{
	struct msm8960_vidc *vidc = data;
	u32 cmd = readl(vidc->base + VIDC_RISC2HOST_CMD);
	u32 axi = readl(vidc->base + VIDC_AXI_STATUS);
	u32 ctrl;
	unsigned int i;

	if (axi & VIDC_AXI_ERRORS) {
		vidc->response_error = -EIO;
		vidc_dump(vidc, "AXI fault interrupt");
		/*
		 * Stop firmware fetches before clearing the fault. Hold
		 * MGEN2AXI clear for 20 ms, as downstream does.
		 */
		writel(0x3fe, vidc->base + VIDC_SW_RESET);
		ctrl = readl(vidc->base + VIDC_AXI_CTRL);
		writel(ctrl | VIDC_AXI_INTERRUPT_CLEAR, vidc->base + VIDC_AXI_CTRL);
		msleep(20);
		writel(ctrl & ~VIDC_AXI_INTERRUPT_CLEAR, vidc->base + VIDC_AXI_CTRL);
		writel(0, vidc->base + VIDC_RISC2HOST_CMD);
		writel(0, vidc->base + VIDC_INTERRUPT);
		complete(&vidc->response);
		return IRQ_HANDLED;
	}

	if (!cmd) {
		if (!(readl(vidc->base + VIDC_INTERRUPT) & BIT(0)))
			return IRQ_NONE;
		writel(0, vidc->base + VIDC_INTERRUPT);
		dev_warn_ratelimited(vidc->dev, "Interrupt without firmware response\n");
		return IRQ_HANDLED;
	}
	vidc->cmd = cmd;
	for (i = 0; i < ARRAY_SIZE(vidc->args); i++)
		vidc->args[i] = readl(vidc->base + VIDC_RISC2HOST_ARG(i));
	/*
	 * The first argument only names the command channel here, not the
	 * stream. Consume the returned instance ID, or firmware waits before
	 * posting the next result.
	 */
	if (cmd == VIDC_RET_SEQ_DONE || cmd == VIDC_RET_FRAME_DONE ||
	    cmd == VIDC_RET_INIT_BUFFERS || cmd == VIDC_RET_ERROR) {
		vidc->returned_instance = readl(vidc->base + VIDC_RETURNED_INST_ID);
		writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_RETURNED_INST_ID);
	}
	writel(0, vidc->base + VIDC_RISC2HOST_CMD);
	writel(0, vidc->base + VIDC_INTERRUPT);
	complete(&vidc->response);
	return IRQ_HANDLED;
}

static bool vidc_is_input_error(u32 status)
{
	return status == VIDC_ERR_PROFILE || status == VIDC_ERR_RESOLUTION ||
	       status == VIDC_ERR_HEADER_NOT_FOUND || status == VIDC_ERR_NO_SYNC_POINT ||
	       (status >= VIDC_ERR_STREAM_EXHAUSTED && status <= VIDC_ERR_BITPLANE &&
		status != VIDC_ERR_DMA_NOT_COMPLETE) ||
	       (status >= VIDC_ERR_RESOLUTION_MISMATCH && status <= VIDC_ERR_NO_FRAME_DATA) ||
	       (status >= VIDC_ERR_NALU_HEADER && status <= VIDC_ERR_NON_IDR);
}

static bool vidc_is_warning(u32 status)
{
	return (status >= VIDC_WARN_FLUSHED && status <= VIDC_WARN_NO_METADATA) ||
	       (status >= VIDC_WARN_NOT_DEBLOCKED && status <= VIDC_WARN_MISSING_MB);
}

/*
 * -ENODATA: this input is unusable, but the stream goes on. A set
 * response_error means that the firmware is lost, and all streams with it.
 */
static int vidc_wait(struct msm8960_vidc *vidc, u32 expected)
{
	u32 status;

	if (READ_ONCE(vidc->response_error))
		return READ_ONCE(vidc->response_error);

	if (!wait_for_completion_timeout(&vidc->response, msecs_to_jiffies(1000))) {
		if (READ_ONCE(vidc->response_error))
			return READ_ONCE(vidc->response_error);
		dev_err(vidc->dev, "Timed out waiting for firmware response %u\n",
			expected);
		vidc_dump(vidc, "mailbox timeout");
		vidc->response_error = -ETIMEDOUT;
		return -ETIMEDOUT;
	}
	if (vidc->response_error)
		return vidc->response_error;

	status = vidc->args[1] & 0xffff;
	if (vidc_is_warning(status)) {
		dev_dbg(vidc->dev, "Firmware warning %u\n", status);
		status = 0;
	}
	/* These arrive as the expected response or as an error response. */
	if ((expected == VIDC_RET_FRAME_DONE || expected == VIDC_RET_SEQ_DONE) &&
	    (vidc->cmd == expected || vidc->cmd == VIDC_RET_ERROR) &&
	    vidc_is_input_error(status)) {
		dev_dbg(vidc->dev, "Firmware rejects an input: %u\n", status);
		return -ENODATA;
	}
	if (vidc->cmd != expected || status) {
		dev_err(vidc->dev, "Unexpected firmware response %u (expected %u): %#x %#x %#x %#x\n",
			vidc->cmd, expected, vidc->args[0], vidc->args[1],
			vidc->args[2], vidc->args[3]);
		return -EIO;
	}
	return 0;
}

/*
 * The firmware is used only between these two, which may nest; the caller
 * holds the device lock. A moment after the last use it is put to sleep and
 * the codec is switched off, for a paused video would drain the battery.
 */
static int vidc_power_get(struct msm8960_vidc *vidc)
{
	int ret = pm_runtime_resume_and_get(vidc->dev);

	if (ret) {
		dev_err(vidc->dev, "Cannot switch the codec on: %d\n", ret);
		vidc->response_error = ret;
	}
	return ret;
}

static void vidc_power_put(struct msm8960_vidc *vidc)
{
	pm_runtime_put_autosuspend(vidc->dev);
}

static int vidc_axi_halt(struct msm8960_vidc *vidc)
{
	u32 status;

	writel(VIDC_AXI_HALT, vidc->base + VIDC_AXI_CTRL);
	return readl_poll_timeout(vidc->base + VIDC_AXI_STATUS, status,
				 (status & VIDC_AXI_HALT_ACK) == VIDC_AXI_HALT_ACK,
				 10, 100000);
}

static int vidc_check_instance(struct msm8960_vidc *vidc, u32 instance)
{
	if (vidc->returned_instance == instance)
		return 0;
	dev_err(vidc->dev, "Firmware answers for stream %#x instead of %#x\n",
		vidc->returned_instance, instance);
	return -EIO;
}

static int vidc_command(struct msm8960_vidc *vidc, u32 cmd, u32 expected,
			u32 arg0, u32 arg1, u32 arg2, u32 arg3)
{
	u32 value;
	int ret;

	if (READ_ONCE(vidc->response_error))
		return READ_ONCE(vidc->response_error);
	ret = readl_poll_timeout(vidc->base + VIDC_HOST2RISC_CMD, value,
				 !value, 10, 100000);
	if (ret) {
		vidc_dump(vidc, "host mailbox busy");
		vidc->response_error = ret;
		return ret;
	}

	reinit_completion(&vidc->response);
	writel(arg0, vidc->base + VIDC_HOST2RISC_ARG(0));
	writel(arg1, vidc->base + VIDC_HOST2RISC_ARG(1));
	writel(arg2, vidc->base + VIDC_HOST2RISC_ARG(2));
	writel(arg3, vidc->base + VIDC_HOST2RISC_ARG(3));
	writel(cmd, vidc->base + VIDC_HOST2RISC_CMD);
	return vidc_wait(vidc, expected);
}

static void vidc_pixel_cache_start(struct msm8960_vidc *vidc)
{
	u32 value = readl(vidc->base + VIDC_PCACHE_RESET);

	writel(value | BIT(1), vidc->base + VIDC_PCACHE_RESET);
	value = readl(vidc->base + VIDC_PCACHE_RESET);
	writel(value & ~BIT(1), vidc->base + VIDC_PCACHE_RESET);
	/* Downstream: cache/prefetch on, port B, 1 KiB pages, statistics off. */
	writel(VIDC_PCACHE_ENABLE | VIDC_PCACHE_PREFETCH | VIDC_PCACHE_PORT_B,
	       vidc->base + VIDC_PCACHE_CONFIG);
}

static int vidc_pixel_cache_halt(struct msm8960_vidc *vidc)
{
	u32 value = readl(vidc->base + VIDC_PCACHE_CONFIG);

	writel(value | VIDC_PCACHE_HALT, vidc->base + VIDC_PCACHE_CONFIG);
	return readl_poll_timeout(vidc->base + VIDC_PCACHE_STATUS, value,
				 value & VIDC_PCACHE_IDLE, 10, 100000);
}

static void vidc_set_vop_time(struct vidc_session *session, u16 delta)
{
	__le32 *shared = vidc_work(session, session->layout.shared);
	u32 timing = VIDC_VOP_TIMING_ENABLE |
		     (VIDC_TIME_RESOLUTION << 16) | delta;

	shared[VIDC_SHARED_VOP_TIMING / sizeof(*shared)] = cpu_to_le32(timing);
}

static int vidc_encoder_header(struct msm8960_vidc *vidc, u32 instance,
			       struct vidc_session *session)
{
	static const u32 luma_regs[] = {
		VIDC_ENC_LUMA0, VIDC_ENC_LUMA1, VIDC_ENC_LUMA2, VIDC_ENC_LUMA3,
	};
	static const u32 chroma_regs[] = {
		VIDC_ENC_CHROMA0, VIDC_ENC_CHROMA1,
		VIDC_ENC_CHROMA2, VIDC_ENC_CHROMA3,
	};
	const struct vidc_layout *l = &session->layout;
	const struct vidc_enc_params *params = &session->params;
	static const u32 work_regs[] = {
		VIDC_ENC_MV, VIDC_ENC_COLZERO, VIDC_ENC_MD,
		VIDC_ENC_PRED, VIDC_ENC_NBOR, VIDC_ENC_MBINFO,
	};
	const u32 work_offsets[] = { l->mv, l->colzero, l->md, l->pred, l->nbor, l->mbinfo };
	__le32 *shared = vidc_work(session, l->shared);
	u32 size, level = max(params->level, params->frame_rc ? max(l->level, 30U) : l->level);
	u32 qp_i = params->frame_rc ? max(params->qp_i, 1U) : params->qp_i;
	unsigned int i;
	int ret;

	/*
	 * Progressive constrained baseline, CAVLC, one reference and periodic
	 * IDRs. No B frames, slices, padding or metadata. Rate control
	 * requires at least level 3.0 up to 10 Mbit/s; allow userspace to
	 * select a higher level.
	 */
	writel((level << 8) | 3, vidc->base + VIDC_ENC_PROFILE_LEVEL);
	writel(l->width, vidc->base + VIDC_ENC_WIDTH);
	writel(l->height, vidc->base + VIDC_ENC_HEIGHT);
	writel((51 << 8) | (params->frame_rc ? 1 : 0),
	       vidc->base + VIDC_ENC_QP_BOUNDS);
	writel(qp_i | (params->frame_rc ? VIDC_ENC_RC_FRAME_ENABLE : 0),
	       vidc->base + VIDC_ENC_RC);
	/* Downstream VBR_CFR reaction coefficient, with MB RC and skipping off. */
	writel(params->frame_rc ? params->fps * VIDC_RC_RATE_SCALE : 0,
	       vidc->base + VIDC_ENC_RC_FRAME_RATE);
	writel(params->frame_rc ? params->bitrate : 0, vidc->base + VIDC_ENC_BITRATE);
	writel(params->frame_rc ? 500 : 0, vidc->base + VIDC_ENC_RC_REACTION);
	shared[VIDC_SHARED_INIT_RC / sizeof(*shared)] =
		cpu_to_le32(params->frame_rc ? params->bitrate : 0);
	writel(0, vidc->base + VIDC_ENC_ENTROPY);
	writel(0, vidc->base + VIDC_ENC_LOOP_FILTER);
	writel(0, vidc->base + VIDC_ENC_ALPHA);
	writel(0, vidc->base + VIDC_ENC_BETA);
	writel(1 << 5, vidc->base + VIDC_ENC_REFERENCES);
	writel(0, vidc->base + VIDC_ENC_TRANSFORM8X8);
	writel(BIT(18) | params->gop_size, vidc->base + VIDC_ENC_PICTURE);
	writel(0, vidc->base + VIDC_ENC_INTRA_REFRESH);
	writel(0, vidc->base + VIDC_ENC_SLICE_MODE);
	writel(0, vidc->base + VIDC_ENC_SLICE_MB);
	writel(0, vidc->base + VIDC_ENC_SLICE_BITS);
	writel(0, vidc->base + VIDC_ENC_INPUT_FORMAT);
	writel(params->nv21, vidc->base + VIDC_ENC_NV21);
	writel(0, vidc->base + VIDC_ENC_PADDING);
	writel(0, vidc->base + VIDC_ENC_FIELD);
	shared[VIDC_SHARED_PB_QP / sizeof(*shared)] =
		cpu_to_le32(params->frame_rc ? 0 : (params->qp_p << 6) | params->qp_p);
	/* Downstream supplies VOP timing even for fixed-QP H.264 sessions. */
	vidc_set_vop_time(session, 0);

	/* Four distinct tiled recon surfaces. Both DRAM bases are identical. */
	for (i = 0; i < ARRAY_SIZE(luma_regs); i++) {
		writel(l->luma[i] >> 11, vidc->base + luma_regs[i]);
		writel(l->chroma[i] >> 11,
		       vidc->base + chroma_regs[i]);
	}
	for (i = 0; i < ARRAY_SIZE(work_regs); i++)
		writel(work_offsets[i] >> 11, vidc->base + work_regs[i]);

	reinit_completion(&vidc->response);
	writel(0, vidc->base + VIDC_RISC2HOST_CMD);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_CH0_INST_ID);
	writel(l->header >> 11, vidc->base + VIDC_CH0_STREAM);
	writel(VIDC_ENC_HEADER_MAX, vidc->base + VIDC_CH0_STREAM_SIZE);
	writel(l->shared, vidc->base + VIDC_CH0_SHARED);
	writel(++vidc->sequence, vidc->base + VIDC_CH0_CMD_SEQ);
	/* writel orders the shared-memory setup before the channel command. */
	writel(VIDC_ENC_SEQ_HEADER | instance, vidc->base + VIDC_CH0_INST_ID);
	ret = vidc_wait(vidc, VIDC_RET_SEQ_DONE) ?: vidc_check_instance(vidc, instance);
	if (ret)
		return ret;
	size = readl(vidc->base + VIDC_ENC_HEADER_SIZE);
	if (!size || size > VIDC_ENC_HEADER_MAX) {
		dev_err(vidc->dev, "Invalid sequence header size %u\n", size);
		return -EOVERFLOW;
	}
	session->header_size = size;
	return 0;
}

static int vidc_encode_picture(struct msm8960_vidc *vidc, u32 instance,
			       struct vidc_session *session,
			       struct vidc_picture *picture)
{
	const struct vidc_layout *l = &session->layout;
	__le32 *shared = vidc_work(session, l->shared);
	dma_addr_t fw_addr = vidc->fw_addr;
	u32 value, size, type, count, y_offset, c_offset;
	u32 input_y = picture->input_y;
	u32 input_c = picture->input_c;
	u32 luma, chroma;
	unsigned int i;
	int ret;

	vidc_set_vop_time(session, picture->delta);
	/* Set for one picture and taken back with the next one, as downstream does. */
	if (picture->bitrate || session->bitrate_changed) {
		if (picture->bitrate)
			shared[VIDC_SHARED_NEW_BITRATE / sizeof(*shared)] =
				cpu_to_le32(picture->bitrate);
		shared[VIDC_SHARED_PARAM_CHANGE / sizeof(*shared)] =
			cpu_to_le32(picture->bitrate ? VIDC_PARAM_CHANGE_BITRATE : 0);
		session->bitrate_changed = picture->bitrate;
	}
	/*
	 * With one reference and no B frames, use two recon surfaces and
	 * cache slot 2 for linear input. Cache registers take full IOVAs, not
	 * 2 KiB offsets.
	 */
	for (i = 0; i < VIDC_PCACHE_SLOTS; i++) {
		luma = VIDC_PCACHE_UNUSED;
		chroma = VIDC_PCACHE_UNUSED;
		if (i < 2) {
			chroma = fw_addr + l->chroma[i];
		} else if (i == 2) {
			luma = fw_addr + input_y;
			chroma = fw_addr + input_c;
		}
		writel(luma, vidc->base + VIDC_PCACHE_LUMA(i));
		writel(chroma, vidc->base + VIDC_PCACHE_CHROMA(i));
	}
	writel((l->height << 16) | l->width,
	       vidc->base + VIDC_PCACHE_FRAME_SIZE);
	/* Cache address matching covers each tiled recon plane in 8 KiB units. */
	writel(((l->recon_y_size / SZ_8K) << 8) | (l->recon_c_size / SZ_8K),
	       vidc->base + VIDC_PCACHE_FRAME_RANGE);
	value = readl(vidc->base + VIDC_PCACHE_CONFIG);
	writel(value | VIDC_PCACHE_TAG_CLEAR, vidc->base + VIDC_PCACHE_CONFIG);
	value = readl(vidc->base + VIDC_PCACHE_CONFIG);
	writel(value & ~VIDC_PCACHE_TAG_CLEAR, vidc->base + VIDC_PCACHE_CONFIG);

	reinit_completion(&vidc->response);
	writel(0, vidc->base + VIDC_RISC2HOST_CMD);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_CH0_INST_ID);
	writel(l->stream >> 11, vidc->base + VIDC_CH0_STREAM);
	writel(l->stream_size, vidc->base + VIDC_CH0_STREAM_SIZE);
	writel(input_y >> 11, vidc->base + VIDC_CH0_INPUT_Y);
	writel(input_c >> 11, vidc->base + VIDC_CH0_INPUT_C);
	/*
	 * Firmware chooses the first GOP picture. Later requests set
	 * intra_frame_insertion on the input buffer.
	 */
	writel(picture->index && picture->force_keyframe,
	       vidc->base + VIDC_CH0_INTRA);
	writel(l->shared, vidc->base + VIDC_CH0_SHARED);
	writel(0, vidc->base + VIDC_CH0_INPUT_CTRL);
	writel(++vidc->sequence, vidc->base + VIDC_CH0_CMD_SEQ);
	writel(VIDC_ENC_FRAME_DATA | instance, vidc->base + VIDC_CH0_INST_ID);
	ret = vidc_wait(vidc, VIDC_RET_FRAME_DONE) ?: vidc_check_instance(vidc, instance);
	if (ret)
		return ret;
	size = readl(vidc->base + VIDC_ENC_HEADER_SIZE);
	type = readl(vidc->base + VIDC_ENC_FRAME_TYPE);
	count = readl(vidc->base + VIDC_ENC_PICTURE_COUNT);
	y_offset = readl(vidc->base + VIDC_ENC_RETURNED_Y) << 11;
	c_offset = readl(vidc->base + VIDC_ENC_RETURNED_C) << 11;
	if (!size || size > l->stream_size ||
	    (type != VIDC_ENC_FRAME_P && type != VIDC_ENC_FRAME_I) ||
	    (!picture->index && type != VIDC_ENC_FRAME_I) ||
	    y_offset != input_y || c_offset != input_c) {
		dev_err(vidc->dev,
			"Invalid FRAME_DONE: bytes=%u type=%u count=%u input Y=%#x C=%#x\n",
			size, type, count, y_offset, c_offset);
		return -EIO;
	}

	picture->size = size;
	picture->type = type;
	picture->count = count;
	return 0;
}

/* "context" is zeroed memory for the firmware, as an offset from its base. */
static int vidc_open_channel(struct msm8960_vidc *vidc, bool decoder, u32 context, u32 *id)
{
	u32 instance;
	int ret;

	/* OPEN_CH takes a 2 KiB offset and a byte size, without shared command memory. */
	ret = vidc_command(vidc, VIDC_CMD_OPEN_CH, VIDC_RET_OPEN_CH,
			   (decoder ? VIDC_CODEC_H264_DECODE : VIDC_CODEC_H264_ENCODE) |
			   VIDC_CONTEXT_INITIALIZED,
			   decoder ? VIDC_DEC_PCACHE_DISABLE : VIDC_ENC_PCACHE_ENABLE,
			   context >> 11,
			   decoder ? VIDC_DEC_CONTEXT_SIZE : VIDC_ENC_CONTEXT_SIZE);
	if (ret)
		return ret;
	instance = vidc->args[0];
	if (instance >= VIDC_INVALID_INST_ID) {
		dev_err(vidc->dev, "Invalid instance ID %#x\n", instance);
		return -EIO;
	}
	*id = instance;
	return 0;
}

static int vidc_close_channel(struct msm8960_vidc *vidc, u32 instance)
{
	int ret = vidc_power_get(vidc);

	if (ret)
		return ret;
	ret = vidc_command(vidc, VIDC_CMD_CLOSE_CH, VIDC_RET_CLOSE_CH, instance, 0, 0, 0);
	vidc_power_put(vidc);
	return ret;
}

static void vidc_area_free(struct msm8960_vidc *vidc, struct vidc_area *area)
{
	if (area->buffer)
		dma_free_coherent(vidc->dev, area->size, area->buffer, area->addr);
	*area = (struct vidc_area) { };
}

static int vidc_area_alloc(struct msm8960_vidc *vidc, struct vidc_area *area, size_t size)
{
	size_t offset;

	area->size = size + SZ_8K;
	area->buffer = dma_alloc_coherent(vidc->dev, area->size, &area->addr, GFP_KERNEL);
	if (!area->buffer)
		return -ENOMEM;
	if (area->addr < vidc->fw_addr ||
	    area->addr + area->size - vidc->fw_addr > VIDC_ADDRESS_RANGE) {
		dev_err(vidc->dev, "Buffers at %pad are out of reach\n", &area->addr);
		vidc_area_free(vidc, area);
		return -ENOMEM;
	}
	offset = ALIGN(area->addr, SZ_8K) - area->addr;
	area->start = area->buffer + offset;
	area->base = area->addr + offset - vidc->fw_addr;
	return 0;
}

/*
 * Firmware needs zero padding after each access unit. Clear only what the
 * previous one left there: the memory is uncached.
 */
static void vidc_decoder_load(struct vidc_session *session, const u8 *data, u32 size)
{
	u8 *stream = vidc_dec_work(session, VIDC_DEC_STREAM_OFFSET);

	memcpy(stream, data, size);
	if (session->stream_dirty > size)
		memset(stream + size, 0, session->stream_dirty - size);
	session->stream_dirty = size;
}

static int vidc_decoder_parse(struct msm8960_vidc *vidc, u32 instance,
			      struct vidc_session *session, const u8 *data, u32 size,
			      struct vidc_dec_info *info)
{
	__le32 *shared = vidc_dec_work(session, VIDC_DEC_SHARED_OFFSET);
	u32 width, height, dpb, consumed, display, decode, luma, chroma, status;
	int ret;

	if (!data || !size || size > session->stream_size)
		return -EINVAL;
	vidc_decoder_load(session, data, size);
	/*
	 * Downstream defaults: black concealment, inter-slice MB copy, intra-
	 * slice colour concealment and recovery-point SEI. No metadata.
	 */
	shared[VIDC_SHARED_CONCEAL_COLOR / sizeof(*shared)] = cpu_to_le32(0x1080);
	shared[VIDC_SHARED_CONCEAL_CONFIG / sizeof(*shared)] = cpu_to_le32(0xb);
	shared[VIDC_SHARED_DEC_SEI / sizeof(*shared)] = cpu_to_le32(1);
	writel(0, vidc->base + VIDC_ENC_LOOP_FILTER);
	writel(0, vidc->base + VIDC_DEC_CH0_HEIGHT);
	writel(0, vidc->base + VIDC_DEC_CH0_WIDTH);

	reinit_completion(&vidc->response);
	writel(0, vidc->base + VIDC_RISC2HOST_CMD);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_CH0_INST_ID);
	writel(vidc_dec_address(session, VIDC_DEC_STREAM_OFFSET), vidc->base + VIDC_CH0_STREAM);
	writel(size, vidc->base + VIDC_DEC_CH0_STREAM_SIZE);
	writel(vidc_dec_address(session, VIDC_DEC_DESC_OFFSET), vidc->base + VIDC_DEC_CH0_DESC);
	writel(session->stream_size, vidc->base + VIDC_DEC_CH0_CPB_SIZE);
	writel(VIDC_DEC_DESC_SIZE, vidc->base + VIDC_DEC_CH0_DESC_SIZE);
	writel(session->work.base + VIDC_DEC_SHARED_OFFSET, vidc->base + VIDC_CH0_SHARED);
	writel(0, vidc->base + VIDC_CH0_INPUT_CTRL);
	writel(++vidc->sequence, vidc->base + VIDC_CH0_CMD_SEQ);
	/* Header parsing only: no DPB addresses or frame command are issued. */
	writel(VIDC_DEC_SEQ_HEADER | instance, vidc->base + VIDC_CH0_INST_ID);
	ret = vidc_wait(vidc, VIDC_RET_SEQ_DONE);
	status = vidc->args[1] & 0xffff;
	/* That is not about this input: the codec cannot do such a stream. */
	if (ret == -ENODATA &&
	    (status == VIDC_ERR_PROFILE || status == VIDC_ERR_RESOLUTION))
		ret = -EOPNOTSUPP;

	width = readl(vidc->base + VIDC_DEC_WIDTH);
	height = readl(vidc->base + VIDC_DEC_HEIGHT);
	dpb = readl(vidc->base + VIDC_DEC_MIN_DPB);
	consumed = readl(vidc->base + VIDC_DEC_CONSUMED);
	display = readl(vidc->base + VIDC_DEC_DISPLAY_STATUS);
	decode = readl(vidc->base + VIDC_DEC_DECODE_STATUS);
	luma = le32_to_cpu(shared[VIDC_SHARED_DEC_LUMA_SIZE / sizeof(*shared)]);
	chroma = le32_to_cpu(shared[VIDC_SHARED_DEC_CHROMA_SIZE / sizeof(*shared)]);
	ret = ret ?: vidc_check_instance(vidc, instance);
	if (ret)
		return ret;
	if (!vidc_decoder_geometry(width, height) ||
	    !dpb || dpb > VIDC_DEC_MAX_DPB || consumed > size) {
		dev_err(vidc->dev, "Unsupported H.264 stream: %ux%u, %u pictures, header %u of %u\n",
			width, height, dpb, consumed, size);
		return -EOPNOTSUPP;
	}
	*info = (struct vidc_dec_info) { };
	if (display & BIT(6)) {
		u32 lr = le32_to_cpu(shared[VIDC_SHARED_DEC_CROP_LR / sizeof(*shared)]);
		u32 tb = le32_to_cpu(shared[VIDC_SHARED_DEC_CROP_TB / sizeof(*shared)]);

		info->crop_left = lr & 0xffff;
		info->crop_right = lr >> 16;
		info->crop_top = tb & 0xffff;
		info->crop_bottom = tb >> 16;
		if (info->crop_left + info->crop_right >= width ||
		    info->crop_top + info->crop_bottom >= height) {
			dev_err(vidc->dev, "Invalid decoder crop %u/%u/%u/%u for %ux%u\n",
				info->crop_left, info->crop_right, info->crop_top,
				info->crop_bottom, width, height);
			return -EIO;
		}
	}
	info->width = width;
	info->height = height;
	info->header_consumed = consumed;
	info->dpb_count = min(dpb + VIDC_DEC_EXTRA_DPB, VIDC_DEC_MAX_DPB);
	info->interlaced = (display | decode) & BIT(3);
	info->luma_size = luma;
	info->chroma_size = chroma;
	info->mv_size = vidc_decoder_plane_size(width, height / 4);

	return 0;
}

static u32 vidc_decoder_slot_size(const struct vidc_dec_info *info)
{
	return info->luma_size + info->chroma_size + info->mv_size;
}

static int vidc_decoder_buffers(struct msm8960_vidc *vidc, u32 instance,
				struct vidc_session *session,
				const struct vidc_dec_info *info)
{
	__le32 *shared = vidc_dec_work(session, VIDC_DEC_SHARED_OFFSET);
	size_t size = info->dpb_count * vidc_decoder_slot_size(info) + SZ_8K;
	u32 luma, chroma, mv;
	unsigned int i;
	bool fresh = false;
	u8 *guard;
	int ret;

	/* Downstream H.264 MV storage uses tiled(width, height / 4). */
	if (info->luma_size != vidc_decoder_plane_size(info->width, info->height) ||
	    info->chroma_size != vidc_decoder_plane_size(info->width, info->height / 2)) {
		dev_err(vidc->dev, "Unexpected decoder picture size %u/%u for %ux%u\n",
			info->luma_size, info->chroma_size, info->width, info->height);
		return -EOPNOTSUPP;
	}
	/* A seek finds its memory here. */
	if (session->dpb.size < size + SZ_8K) {
		vidc_area_free(vidc, &session->dpb);
		ret = vidc_area_alloc(vidc, &session->dpb, size);
		if (ret)
			return ret;
		fresh = true;
	}
	session->dpb_guard = size - SZ_8K;
	guard = session->dpb.start + session->dpb_guard;
	memset(guard, 0xa5, SZ_8K);
	writel(vidc_dec_address(session, VIDC_DEC_VERT_NBOR_OFFSET),
	       vidc->base + VIDC_DEC_VERT_NBOR);
	writel(vidc_dec_address(session, VIDC_DEC_NBOR_IP_OFFSET),
	       vidc->base + VIDC_DEC_NBOR_IP);
	for (i = 0; i < info->dpb_count; i++) {
		luma = i * vidc_decoder_slot_size(info);
		chroma = luma + info->luma_size;
		mv = chroma + info->chroma_size;
		/* Black where a broken stream refers to pictures it does not have. */
		if (fresh) {
			memset(session->dpb.start + luma, 16, info->luma_size);
			memset(session->dpb.start + chroma, 128, info->chroma_size);
		}
		writel((session->dpb.base + luma) >> 11, vidc->base + VIDC_DEC_LUMA(i));
		writel((session->dpb.base + chroma) >> 11, vidc->base + VIDC_DEC_CHROMA(i));
		writel((session->dpb.base + mv) >> 11, vidc->base + VIDC_DEC_MV(i));
	}
	shared[VIDC_SHARED_DEC_ALLOC_LUMA / sizeof(*shared)] =
		cpu_to_le32(info->luma_size);
	shared[VIDC_SHARED_DEC_ALLOC_CHROMA / sizeof(*shared)] =
		cpu_to_le32(info->chroma_size);
	shared[VIDC_SHARED_DEC_ALLOC_MV / sizeof(*shared)] =
		cpu_to_le32(info->mv_size);

	reinit_completion(&vidc->response);
	writel(0, vidc->base + VIDC_RISC2HOST_CMD);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_CH0_INST_ID);
	writel(session->work.base + VIDC_DEC_SHARED_OFFSET, vidc->base + VIDC_CH0_SHARED);
	/* The existing hardware demux remains enabled, matching downstream. */
	writel(info->dpb_count, vidc->base + VIDC_CH0_INPUT_CTRL);
	writel(++vidc->sequence, vidc->base + VIDC_CH0_CMD_SEQ);
	writel(VIDC_DEC_INIT_BUFFERS | instance, vidc->base + VIDC_CH0_INST_ID);
	ret = vidc_wait(vidc, VIDC_RET_INIT_BUFFERS);
	if (memchr_inv(guard, 0xa5, SZ_8K)) {
		dev_err(vidc->dev, "Decoder DMA guard was overwritten\n");
		return ret ? ret : -EOVERFLOW;
	}
	return ret ?: vidc_check_instance(vidc, instance);
}

static int vidc_decoder_submit(struct msm8960_vidc *vidc, u32 instance,
			       struct vidc_session *session,
			       const struct vidc_dec_info *info, const u8 *data,
			       u32 size, bool draining,
			       struct vidc_dec_result *result)
{
	__le32 *shared = vidc_dec_work(session, VIDC_DEC_SHARED_OFFSET);
	u32 command = draining ? VIDC_DEC_LAST_FRAME : VIDC_DEC_FRAME_DATA;
	int ret;

	memset(result, 0, sizeof(*result));
	if (draining ? data || size : !data || !size || size > session->stream_size)
		return -EINVAL;
	if (!draining) {
		vidc_decoder_load(session, data, size);
		shared[VIDC_SHARED_DEC_START_BYTE / sizeof(*shared)] = 0;
	}
	reinit_completion(&vidc->response);
	writel(0, vidc->base + VIDC_RISC2HOST_CMD);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_CH0_INST_ID);
	writel(draining ? 0 : vidc_dec_address(session, VIDC_DEC_STREAM_OFFSET),
	       vidc->base + VIDC_CH0_STREAM);
	writel(size, vidc->base + VIDC_DEC_CH0_STREAM_SIZE);
	writel(draining ? 0 : session->stream_size, vidc->base + VIDC_DEC_CH0_CPB_SIZE);
	writel(vidc_dec_address(session, VIDC_DEC_DESC_OFFSET), vidc->base + VIDC_DEC_CH0_DESC);
	writel(VIDC_DEC_DESC_SIZE, vidc->base + VIDC_DEC_CH0_DESC_SIZE);
	writel(GENMASK(info->dpb_count - 1, 0) & ~session->dec_hold,
	       vidc->base + VIDC_DEC_CH0_RELEASE);
	writel(session->work.base + VIDC_DEC_SHARED_OFFSET, vidc->base + VIDC_CH0_SHARED);
	writel(info->dpb_count, vidc->base + VIDC_CH0_INPUT_CTRL);
	writel(++vidc->sequence, vidc->base + VIDC_CH0_CMD_SEQ);
	writel(command | instance, vidc->base + VIDC_CH0_INST_ID);
	ret = vidc_wait(vidc, VIDC_RET_FRAME_DONE);
	result->decoded_y = readl(vidc->base + VIDC_DEC_DECODE_Y);
	result->decoded_c = readl(vidc->base + VIDC_DEC_DECODE_C);
	result->display_y = readl(vidc->base + VIDC_DEC_DISPLAY_Y);
	result->display_c = readl(vidc->base + VIDC_DEC_DISPLAY_C);
	result->display_status = readl(vidc->base + VIDC_DEC_DISPLAY_STATUS);
	result->decode_status = readl(vidc->base + VIDC_DEC_DECODE_STATUS);
	result->type = readl(vidc->base + VIDC_DEC_FRAME_TYPE);
	result->consumed = readl(vidc->base + VIDC_DEC_CONSUMED);
	result->error = vidc->args[1] & 0xffff;
	result->more = le32_to_cpu(shared[VIDC_SHARED_DEC_STATUS / sizeof(*shared)]) &
		       VIDC_DEC_MORE_FIELD;
	if (memchr_inv(session->dpb.start + session->dpb_guard, 0xa5, SZ_8K)) {
		dev_err(vidc->dev, "Decoder command DMA guard was overwritten\n");
		return ret ? ret : -EOVERFLOW;
	}
	ret = ret ?: vidc_check_instance(vidc, instance);
	if (ret)
		return ret;
	return !draining && result->consumed > size ? -EIO : 0;
}

struct vidc_detile {
	const struct vidc_dec_info *info;
	const u8 *tiled;
	u8 *linear;
	u32 stride, lines;	/* of the luma in linear memory */
};

/*
 * Pictures lie in uncached memory, where the size of the loads counts: this
 * is more than twice as fast as memcpy().
 */
static void vidc_detile_line(u8 *dst, const u8 *src)
{
	asm volatile(
	"	.fpu	neon\n"
	"	vldm	%1, {d0-d7}\n"
	"	vstm	%0, {d0-d7}\n"
	: : "r" (dst), "r" (src) : "memory");
}

/* Copy one row of 64x32 tiles. */
static void vidc_detile_row(const struct vidc_detile *job, bool chroma, u32 y)
{
	const struct vidc_dec_info *info = job->info;
	u32 cols = ALIGN(info->width, 128) / 64;
	u32 rows = DIV_ROUND_UP(info->height >> chroma, 32);
	u32 lines = min_t(u32, 32, (info->height >> chroma) - y * 32);
	const u8 *src;
	u32 x, line, tile;
	u8 *dst;

	for (x = 0; x < DIV_ROUND_UP(info->width, 64); x++) {
		/* Alternating 2x2 Z and flipped-Z groups. */
		tile = (y / 2) * cols * 2 + (x / 2) * 4 + ((y ^ (x / 2)) & 1) * 2 + (x & 1);
		/* A final unpaired tile row uses plain horizontal order. */
		if ((rows & 1) && y == rows - 1)
			tile = y * cols + x;
		dst = job->linear + (chroma ? job->stride * job->lines : 0) +
		      y * 32 * job->stride + x * 64;
		src = job->tiled + (chroma ? info->luma_size : 0) + tile * 2048;
		for (line = 0; line < lines; line++, dst += job->stride, src += 64) {
			if (x * 64 + 64 <= info->width)
				vidc_detile_line(dst, src);
			else
				memcpy(dst, src, info->width - x * 64);
		}
	}
}

static void vidc_decoder_to_nv12(const struct vidc_detile *job)
{
	unsigned int plane;
	u32 y;

	for (plane = 0; plane < 2; plane++) {
		for (y = 0; y * 32 < job->info->height >> plane; y++) {
			/* Row by row: this keeps others off the CPU. */
			scoped_ksimd()
				vidc_detile_row(job, plane, y);
		}
	}
}

/* Reset the core and let the RISC run into this command, or none. */
static int vidc_boot(struct msm8960_vidc *vidc, u32 cmd, u32 expected)
{
	u32 value = readl(vidc->base + VIDC_SW_RESET);
	int ret;

	/* Assert VI, RISC, then core/demux in the downstream order. */
	value &= ~BIT(3);
	writel(value, vidc->base + VIDC_SW_RESET);
	value &= ~BIT(0);
	writel(value, vidc->base + VIDC_SW_RESET);
	value &= ~(BIT(2) | BIT(4));
	writel(value, vidc->base + VIDC_SW_RESET);
	usleep_range(1000, 1500);
	writel(0, vidc->base + VIDC_SW_RESET);
	writel(0x3fe, vidc->base + VIDC_SW_RESET);

	writel(vidc->fw_addr, vidc->base + VIDC_DRAM_BASE_A);
	writel(vidc->fw_addr, vidc->base + VIDC_DRAM_BASE_B);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_RETURNED_INST_ID);
	writel(1, vidc->base + VIDC_AXI_READ_ORDER);
	writel(1, vidc->base + VIDC_AXI_WRITE_ORDER);
	ret = vidc_axi_halt(vidc);
	if (ret) {
		vidc_dump(vidc, "startup AXI halt timeout");
		return ret;
	}
	writel(VIDC_AXI_RESET, vidc->base + VIDC_AXI_CTRL);
	writel(0, vidc->base + VIDC_AXI_CTRL);
	writel(0x808, vidc->base + VIDC_AXI_BURST);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_CH0_INST_ID);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_CH1_INST_ID);
	writel(cmd, vidc->base + VIDC_HOST2RISC_CMD);
	writel(0, vidc->base + VIDC_RISC2HOST_CMD);
	writel(0, vidc->base + VIDC_INTERRUPT);
	reinit_completion(&vidc->response);
	enable_irq(vidc->irq);
	vidc->irq_enabled = true;
	/* writel orders the coherent firmware copy before releasing the RISC. */
	writel(0x3ff, vidc->base + VIDC_SW_RESET);

	return vidc_wait(vidc, expected);
}

static int vidc_start(struct msm8960_vidc *vidc)
{
	int ret;

	vidc->response_error = 0;
	ret = vidc_boot(vidc, 0, VIDC_RET_FW_STATUS);
	if (ret)
		return ret;
	ret = vidc_command(vidc, VIDC_CMD_SYS_INIT, VIDC_RET_SYS_INIT,
			   VIDC_GLOBAL_CONTEXT_SIZE, 0, 0, 0);
	if (ret)
		return ret;
	if (vidc->args[0] > VIDC_GLOBAL_CONTEXT_SIZE)
		return -ENOSPC;

	return 0;
}

static void vidc_halt(struct msm8960_vidc *vidc)
{
	/* Stop instruction fetch before draining AXI and freeing buffers. */
	writel(0x3fe, vidc->base + VIDC_SW_RESET);
	readl(vidc->base + VIDC_SW_RESET);
	if (vidc->irq_enabled) {
		disable_irq(vidc->irq);
		vidc->irq_enabled = false;
	}
	if (vidc->pixel_cache && vidc_pixel_cache_halt(vidc))
		dev_err(vidc->dev, "Pixel cache halt timed out\n");
	if (vidc_axi_halt(vidc))
		vidc_dump(vidc, "shutdown AXI halt timeout");
	writel(0, vidc->base + VIDC_SW_RESET);
	readl(vidc->base + VIDC_SW_RESET);
}

static int vidc_runtime_resume(struct device *dev)
{
	struct msm8960_vidc *vidc = dev_get_drvdata(dev);
	int ret;

	/*
	 * genpd has enabled the clocks and released reset. Stop the RISC
	 * until its firmware arena is ready.
	 */
	writel(0, vidc->base + VIDC_SW_RESET);
	readl(vidc->base + VIDC_SW_RESET);
	if (!vidc->asleep)
		return 0;

	vidc->asleep = false;
	ret = vidc_boot(vidc, VIDC_CMD_WAKEUP, VIDC_RET_WAKEUP);
	if (ret) {
		/* The codec is on, but the streams are lost. The next command says so. */
		dev_err(dev, "The firmware does not wake up: %d\n", ret);
		vidc->response_error = ret;
	} else if (vidc->pixel_cache) {
		vidc_pixel_cache_start(vidc);
	}
	return 0;
}

static int vidc_runtime_suspend(struct device *dev)
{
	struct msm8960_vidc *vidc = dev_get_drvdata(dev);
	int ret;

	/* genpd releases power after this callback. */
	if (!vidc->irq_enabled)
		return 0;

	ret = vidc_command(vidc, VIDC_CMD_SLEEP, VIDC_RET_SLEEP, 0, 0, 0, 0);
	if (ret) {
		dev_err(dev, "The firmware does not go to sleep: %d\n", ret);
		vidc->response_error = ret;
	} else {
		vidc->asleep = true;
	}
	vidc_halt(vidc);
	return 0;
}

/*
 * Streams stay open and go on afterwards. Usually the codec has been switched
 * off by now; if not, let the running picture finish. The provider keeps the
 * power on then, because its RPM requests need interrupts.
 */
static int vidc_pm_prepare(struct device *dev)
{
	struct msm8960_vidc *vidc = dev_get_drvdata(dev);

	v4l2_m2m_suspend(vidc->m2m_dev);
	return 0;
}

static void vidc_pm_complete(struct device *dev)
{
	struct msm8960_vidc *vidc = dev_get_drvdata(dev);

	v4l2_m2m_resume(vidc->m2m_dev);
}

static void vidc_core_stop(struct msm8960_vidc *vidc)
{
	/* This wakes a sleeping firmware, but that is rare. */
	if (!vidc_power_get(vidc)) {
		vidc_halt(vidc);
		vidc_power_put(vidc);
	}
	vidc->pixel_cache = false;
	vidc->asleep = false;
}

static int vidc_core_start(struct msm8960_vidc *vidc)
{
	int ret;

	if (!vidc->image) {
		ret = request_firmware(&vidc->image, VIDC_FIRMWARE, vidc->dev);
		if (ret) {
			vidc->image = NULL;
			return dev_err_probe(vidc->dev, ret, "Cannot load %s\n", VIDC_FIRMWARE);
		}
		if (!vidc->image->size || vidc->image->size > VIDC_GLOBAL_CONTEXT_SIZE) {
			dev_err(vidc->dev, "Firmware size is outside the global context\n");
			release_firmware(vidc->image);
			vidc->image = NULL;
			return -EINVAL;
		}
	}
	memset(vidc->fw, 0, VIDC_FW_SIZE);
	memcpy(vidc->fw, vidc->image->data, vidc->image->size);
	vidc->sequence = 0;
	ret = clk_set_rate(vidc->core_clk, VIDC_CORE_RATE);
	if (ret)
		return ret;
	ret = vidc_power_get(vidc);
	if (ret)
		return ret;
	ret = vidc_start(vidc);
	if (ret)
		vidc_core_stop(vidc);
	vidc_power_put(vidc);
	return ret;
}

/* Join the running firmware; the first stream starts it. Caller holds the device lock. */
static int vidc_session_begin(struct msm8960_vidc *vidc, struct vidc_session *session)
{
	int ret;

	if (list_count_nodes(&vidc->sessions) >= VIDC_MAX_STREAMS)
		return -EBUSY;
	if (list_empty(&vidc->sessions)) {
		ret = vidc_core_start(vidc);
		if (ret)
			return ret;
	}
	list_add_tail(&session->node, &vidc->sessions);
	return 0;
}

static void vidc_session_end(struct msm8960_vidc *vidc, struct vidc_session *session)
{
	if (list_empty(&session->node))
		return;
	list_del_init(&session->node);
	if (list_empty(&vidc->sessions))
		vidc_core_stop(vidc);
}

struct vidc_buffer {
	struct v4l2_m2m_buffer m2m;
	/* Where the encoder reads the planes; zero: they have to be copied. */
	u32 input_y, input_c;
	bool force_keyframe;
	bool cpu_access;
};

struct vidc_colorimetry {
	u32 colorspace;
	u32 ycbcr_enc;
	u32 quantization;
	u32 xfer_func;
};

struct vidc_dec_stamp {
	struct v4l2_timecode timecode;
	u64 timestamp;
	u32 flags;
	bool valid;
};

static const struct vidc_colorimetry vidc_default_colorimetry = {
	.colorspace = V4L2_COLORSPACE_REC709,
	.ycbcr_enc = V4L2_YCBCR_ENC_709,
	.quantization = V4L2_QUANTIZATION_LIM_RANGE,
	.xfer_func = V4L2_XFER_FUNC_709,
};

struct vidc_ctx {
	struct v4l2_fh fh;
	struct v4l2_ctrl_handler controls;
	struct v4l2_ctrl *qp_i;
	struct v4l2_ctrl *qp_p;
	struct v4l2_ctrl *gop;
	struct v4l2_ctrl *frame_rc;
	struct v4l2_ctrl *bitrate;
	struct v4l2_ctrl *level;
	struct msm8960_vidc *vidc;
	struct mutex lock;	/* of the queues; taken before the device lock */
	struct work_struct work;
	spinlock_t state_lock;
	struct vidc_session session;
	struct vidc_layout layout;
	struct vidc_colorimetry colorimetry;
	u32 stride;
	u32 pixelformat;
	u32 fps;
	bool force_keyframe;
	u32 instance;
	unsigned int sequence;
	bool streaming[2];
	bool started;
	bool failed;
	bool decoder;
	struct vidc_dec_info dec_info;
	struct vidc_dec_stamp dec_stamps[VIDC_DEC_MAX_DPB];	/* of the picture in a slot */
	int dec_field;		/* the slot that waits for a second field, or negative */
	bool dec_has_picture;	/* the current input has begun one */
	struct vb2_v4l2_buffer *dec_last_src;
	u32 dec_input, dec_source_sequence, dec_offset, dec_drain_steps;
	u32 dec_noop_runs;
	bool dec_header, dec_stopping, dec_draining;
	bool dec_format_known;
	u32 cap_stride, cap_lines;	/* of the luma in the CAPTURE buffers */
	/* Output decoded pictures in decode order (V4L2_CID_MSM8960_VIDC_DECODE_ORDER). */
	bool dec_decode_order;
	/*
	 * Copy a picture to its CAPTURE buffer while firmware decodes the
	 * next. Its DPB slot stays in dec_hold until the worker finishes.
	 */
	struct work_struct dt_work;
	struct vb2_v4l2_buffer *dt_src, *dt_dst;
	const u8 *dt_pixels;
	int dt_ret;
	bool dt_pending;
};

static struct vidc_ctx *vidc_file_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct vidc_ctx, fh);
}

#define VIDC_H264_LEVEL_MASK (BIT_ULL(V4L2_MPEG_VIDEO_H264_LEVEL_1_1) | \
			     BIT_ULL(V4L2_MPEG_VIDEO_H264_LEVEL_1_3) | \
			     BIT_ULL(V4L2_MPEG_VIDEO_H264_LEVEL_3_0) | \
			     BIT_ULL(V4L2_MPEG_VIDEO_H264_LEVEL_3_1) | \
			     BIT_ULL(V4L2_MPEG_VIDEO_H264_LEVEL_4_0))

static const u32 vidc_h264_levels[] = {
	[V4L2_MPEG_VIDEO_H264_LEVEL_1_1] = 11,
	[V4L2_MPEG_VIDEO_H264_LEVEL_1_3] = 13,
	[V4L2_MPEG_VIDEO_H264_LEVEL_3_0] = 30,
	[V4L2_MPEG_VIDEO_H264_LEVEL_3_1] = 31,
	[V4L2_MPEG_VIDEO_H264_LEVEL_4_0] = 40,
};

static enum v4l2_mpeg_video_h264_level
vidc_min_level(struct vidc_ctx *ctx, bool frame_rc, u32 bitrate)
{
	u32 level = ctx->layout.level;
	enum v4l2_mpeg_video_h264_level value;

	/* Baseline streams have up to 10, 14 and 20 Mbit/s at levels 3.0, 3.1 and 4.0. */
	if (frame_rc)
		level = max(level, bitrate > 14000000 ? 40U : bitrate > 10000000 ? 31U : 30U);
	switch (level) {
	case 11:
		value = V4L2_MPEG_VIDEO_H264_LEVEL_1_1;
		break;
	case 13:
		value = V4L2_MPEG_VIDEO_H264_LEVEL_1_3;
		break;
	case 30:
		value = V4L2_MPEG_VIDEO_H264_LEVEL_3_0;
		break;
	case 31:
		value = V4L2_MPEG_VIDEO_H264_LEVEL_3_1;
		break;
	default:
		value = V4L2_MPEG_VIDEO_H264_LEVEL_4_0;
		break;
	}
	return value;
}

/* Clamp to the session minimum without changing the advertised limits. */
static int vidc_try_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vidc_ctx *ctx = container_of(ctrl->handler, struct vidc_ctx, controls);

	if (ctrl->id == V4L2_CID_MPEG_VIDEO_H264_LEVEL)
		ctrl->val = max(ctrl->val, (s32)vidc_min_level(ctx, ctx->frame_rc->cur.val,
							       ctx->bitrate->cur.val));
	return 0;
}

/* Caller holds the control-handler lock. Keep a higher selected level. */
static int vidc_update_level(struct vidc_ctx *ctx, bool frame_rc, u32 bitrate)
{
	s32 value = vidc_min_level(ctx, frame_rc, bitrate);
	int ret;

	ret = __v4l2_ctrl_modify_range(ctx->level, V4L2_MPEG_VIDEO_H264_LEVEL_1_1,
				       V4L2_MPEG_VIDEO_H264_LEVEL_4_0,
				       ~VIDC_H264_LEVEL_MASK, value);
	if (ret)
		return ret;
	return __v4l2_ctrl_s_ctrl(ctx->level, max(ctx->level->cur.val, value));
}

static int vidc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vidc_ctx *ctx = container_of(ctrl->handler, struct vidc_ctx, controls);
	unsigned long flags;

	if (ctrl->id == V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME) {
		spin_lock_irqsave(&ctx->state_lock, flags);
		ctx->force_keyframe = true;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		return 0;
	}
	if (READ_ONCE(ctx->started)) {
		/* The next picture takes a new bit rate; the level stays. */
		if (ctrl->id == V4L2_CID_MPEG_VIDEO_BITRATE)
			return 0;
		/* Header parameters stay fixed until CAPTURE stops the session. */
		return -EBUSY;
	}
	if (ctrl->id == V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE)
		return vidc_update_level(ctx, ctrl->val, ctx->bitrate->cur.val);
	if (ctrl->id == V4L2_CID_MPEG_VIDEO_BITRATE)
		return vidc_update_level(ctx, ctx->frame_rc->cur.val, ctrl->val);
	return 0;
}

static const struct v4l2_ctrl_ops vidc_ctrl_ops = {
	.try_ctrl = vidc_try_ctrl,
	.s_ctrl = vidc_s_ctrl,
};

static int vidc_controls_init(struct vidc_ctx *ctx)
{
	const struct v4l2_ctrl_config level = {
		.ops = &vidc_ctrl_ops,
		.id = V4L2_CID_MPEG_VIDEO_H264_LEVEL,
		.min = V4L2_MPEG_VIDEO_H264_LEVEL_1_1,
		.max = V4L2_MPEG_VIDEO_H264_LEVEL_4_0,
		.def = V4L2_MPEG_VIDEO_H264_LEVEL_1_1,
		.menu_skip_mask = ~VIDC_H264_LEVEL_MASK,
	};
	struct v4l2_ctrl_handler *handler = &ctx->controls;
	struct v4l2_ctrl *ctrl;
	int ret;

	ret = v4l2_ctrl_handler_init(handler, 10);
	if (ret)
		return ret;
	ctx->qp_i = v4l2_ctrl_new_std(handler, &vidc_ctrl_ops,
				      V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP,
				      0, 51, 1, VIDC_DEFAULT_QP);
	ctx->qp_p = v4l2_ctrl_new_std(handler, &vidc_ctrl_ops,
				      V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP,
				      0, 51, 1, VIDC_DEFAULT_QP);
	ctx->gop = v4l2_ctrl_new_std(handler, &vidc_ctrl_ops,
				     V4L2_CID_MPEG_VIDEO_GOP_SIZE,
				     0, 65535, 1, VIDC_DEFAULT_GOP);
	v4l2_ctrl_new_std(handler, &vidc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
	ctrl = v4l2_ctrl_new_std(handler, NULL,
				 V4L2_CID_MPEG_VIDEO_B_FRAMES, 0, 0, 1, 0);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctx->frame_rc = v4l2_ctrl_new_std(handler, &vidc_ctrl_ops,
					  V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 0, 1, 1, 0);
	ctx->bitrate = v4l2_ctrl_new_std(handler, &vidc_ctrl_ops,
					 V4L2_CID_MPEG_VIDEO_BITRATE,
					 VIDC_MIN_BITRATE, VIDC_MAX_BITRATE, 1,
					 VIDC_DEFAULT_BITRATE);
	ctrl = v4l2_ctrl_new_std_menu(handler, NULL,
				      V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
				      V4L2_MPEG_VIDEO_BITRATE_MODE_VBR, 0,
				      V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	/* Applications negotiate by selecting this single supported profile. */
	v4l2_ctrl_new_std_menu(handler, NULL,
			       V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			       V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE,
			       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE),
			       V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE);
	/* Advertise all supported levels before userspace sets the raw format. */
	ctx->level = v4l2_ctrl_new_custom(handler, &level, NULL);
	return handler->error;
}

/* Control callbacks hold the handler lock and never take the device lock. */
static void vidc_controls_grab(struct vidc_ctx *ctx, bool grabbed)
{
	if (ctx->decoder)
		return;
	v4l2_ctrl_grab(ctx->qp_i, grabbed);
	v4l2_ctrl_grab(ctx->qp_p, grabbed);
	v4l2_ctrl_grab(ctx->gop, grabbed);
	v4l2_ctrl_grab(ctx->frame_rc, grabbed);
	v4l2_ctrl_grab(ctx->level, grabbed);
}

static void vidc_eos(struct vidc_ctx *ctx)
{
	static const struct v4l2_event event = { .type = V4L2_EVENT_EOS };

	v4l2_event_queue_fh(&ctx->fh, &event);
}

static void vidc_return_buffers(struct vidc_ctx *ctx, enum v4l2_buf_type type,
				enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *buf;

	for (;;) {
		buf = V4L2_TYPE_IS_OUTPUT(type) ?
			v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
			v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!buf)
			break;
		v4l2_m2m_buf_done(buf, state);
	}
}

/* Caller holds the device lock; streamoff has waited for running jobs. */
static void vidc_dec_dt_wait(struct vidc_ctx *ctx);

/* The stream has no channel any more, so the firmware writes nothing for it. */
static void vidc_ctx_stopped(struct vidc_ctx *ctx)
{
	unsigned long flags;

	if (ctx->decoder) {
		vidc_dec_dt_wait(ctx);
		ctx->dec_header = false;
		WRITE_ONCE(ctx->dec_stopping, false);
		ctx->dec_draining = false;
		ctx->dec_last_src = NULL;
	}
	WRITE_ONCE(ctx->started, false);
	vidc_controls_grab(ctx, false);
	spin_lock_irqsave(&ctx->state_lock, flags);
	ctx->force_keyframe = false;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

static void vidc_ctx_free(struct vidc_ctx *ctx)
{
	vidc_area_free(ctx->vidc, &ctx->session.work);
	vidc_area_free(ctx->vidc, &ctx->session.dpb);
	ctx->session.stream_dirty = 0;
}

/* Without firmware no stream can go on: it is lost, or the driver goes. */
static void vidc_end_all(struct msm8960_vidc *vidc)
{
	struct vidc_session *session, *next;
	struct vidc_ctx *ctx;

	if (list_empty(&vidc->sessions))
		return;
	vidc_core_stop(vidc);
	list_for_each_entry_safe(session, next, &vidc->sessions, node) {
		ctx = container_of(session, struct vidc_ctx, session);
		list_del_init(&session->node);
		WRITE_ONCE(ctx->failed, true);
		vidc_ctx_stopped(ctx);
		vidc_ctx_free(ctx);
		vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
		vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	}
}

/* Close the channel. Memory and firmware stay: a decoder goes on after a seek. */
static void vidc_ctx_close(struct vidc_ctx *ctx)
{
	int ret;

	if (!ctx->started)
		return;
	vidc_ctx_stopped(ctx);
	ret = vidc_close_channel(ctx->vidc, ctx->instance);
	if (ret) {
		dev_err(ctx->vidc->dev, "Cannot close a stream (%d), restarting the firmware\n",
			ret);
		vidc_end_all(ctx->vidc);
	}
}

static void vidc_ctx_release(struct vidc_ctx *ctx)
{
	vidc_ctx_close(ctx);
	vidc_session_end(ctx->vidc, &ctx->session);
	vidc_ctx_free(ctx);
}

static void vidc_ctx_fail(struct vidc_ctx *ctx)
{
	if (ctx->vidc->response_error)
		vidc_end_all(ctx->vidc);
	vidc_ctx_release(ctx);
	WRITE_ONCE(ctx->failed, true);
}

static unsigned int vidc_queue_size(struct vidc_ctx *ctx, enum v4l2_buf_type type)
{
	if (ctx->decoder)
		return V4L2_TYPE_IS_OUTPUT(type) ? ctx->session.stream_size :
		       ctx->cap_stride * ctx->cap_lines * 3 / 2;
	return V4L2_TYPE_IS_OUTPUT(type) ?
	       ctx->stride * ctx->layout.height * 3 / 2 :
	       SZ_4K + ctx->layout.stream_size;
}

static void vidc_copy_plane(const struct vidc_ctx *ctx, u8 *output, const u8 *input,
			    unsigned int lines)
{
	const struct vidc_layout *l = &ctx->session.layout;
	unsigned int y;

	if (ctx->stride == l->stride) {
		memcpy(output, input, l->stride * lines);
		return;
	}
	for (y = 0; y < lines; y++)
		memcpy(output + y * l->stride, input + y * ctx->stride, l->stride);
}

static int vidc_queue_setup(struct vb2_queue *q, unsigned int *nbufs,
			    unsigned int *nplanes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct vidc_ctx *ctx = vb2_get_drv_priv(q);
	unsigned int size = vidc_queue_size(ctx, q->type);

	if (*nplanes)
		return *nplanes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

/*
 * Offset of a plane from the firmware base, if the encoder can read it in
 * place: with its own stride, at a 2 KiB step and in the range above the
 * firmware.
 */
static u32 vidc_input_offset(struct vidc_ctx *ctx, struct vb2_buffer *vb, u32 plane)
{
	dma_addr_t base = ctx->vidc->fw_addr;
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(vb, 0);

	if (ctx->stride != ctx->layout.stride || addr < base ||
	    addr - base + vb2_plane_size(vb, 0) > VIDC_ADDRESS_RANGE ||
	    !IS_ALIGNED(addr - base + plane, VIDC_ADDRESS_STEP))
		return 0;
	return addr - base + plane;
}

static int vidc_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *buf = to_vb2_v4l2_buffer(vb);
	struct vidc_buffer *buffer = container_of(buf, struct vidc_buffer, m2m.vb);
	bool output = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type);
	struct vidc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	unsigned int size = vidc_queue_size(ctx, vb->vb2_queue->type);
	long timeout;
	int ret;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	if (ctx->decoder && output) {
		if (!vb2_get_plane_payload(vb, 0) || vb2_get_plane_payload(vb, 0) > size)
			return -EINVAL;
		if (buf->field != V4L2_FIELD_ANY && buf->field != V4L2_FIELD_NONE)
			return -EINVAL;
		buf->field = V4L2_FIELD_NONE;
		return 0;
	}
	if (output) {
		if (vb2_get_plane_payload(vb, 0) < size)
			return -EINVAL;
		if (buf->field == V4L2_FIELD_ANY)
			buf->field = V4L2_FIELD_NONE;
		if (buf->field != V4L2_FIELD_NONE)
			return -EINVAL;
		buffer->input_y = vidc_input_offset(ctx, vb, 0);
		buffer->input_c = vidc_input_offset(ctx, vb, ctx->stride * ctx->layout.height);
		if (vb->memory != VB2_MEMORY_DMABUF)
			return 0;
		/* Wait for producers in the ioctl, before queuing work or taking the device lock. */
		if (buffer->input_y && buffer->input_c) {
			timeout = dma_resv_wait_timeout(vb->planes[0].dbuf->resv,
							DMA_RESV_USAGE_WRITE, true,
							MAX_SCHEDULE_TIMEOUT);
			return timeout < 0 ? timeout : 0;
		}
		if (!vb2_plane_vaddr(vb, 0))
			return -EFAULT;
		ret = dma_buf_begin_cpu_access(vb->planes[0].dbuf, DMA_FROM_DEVICE);
		if (ret)
			return ret;
		buffer->cpu_access = true;
	} else {
		vb2_set_plane_payload(vb, 0, 0);
		buf->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
				V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	}
	return 0;
}

static int vidc_end_cpu_access(struct vb2_buffer *vb)
{
	struct vidc_buffer *buffer = container_of(to_vb2_v4l2_buffer(vb),
						struct vidc_buffer, m2m.vb);
	struct vidc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	int ret;

	if (!buffer->cpu_access)
		return 0;
	buffer->cpu_access = false;
	ret = dma_buf_end_cpu_access(vb->planes[0].dbuf, DMA_FROM_DEVICE);
	if (ret)
		dev_err(ctx->vidc->dev, "DMA-BUF CPU access completion failed: %d\n", ret);
	return ret;
}

static int vidc_prepare_input(struct vidc_ctx *ctx, struct vb2_buffer *vb,
			      struct vidc_picture *picture)
{
	struct vidc_buffer *buffer = container_of(to_vb2_v4l2_buffer(vb),
						struct vidc_buffer, m2m.vb);
	const struct vidc_layout *l = &ctx->session.layout;
	const u8 *input;

	picture->input_y = buffer->input_y ?: l->input_y;
	picture->input_c = buffer->input_c ?: l->input_c;
	if (buffer->input_y && buffer->input_c)
		return 0;
	input = vb2_plane_vaddr(vb, 0);
	if (!input)
		return -EFAULT;
	if (!buffer->input_y)
		vidc_copy_plane(ctx, vidc_work(&ctx->session, l->input_y), input, l->height);
	if (!buffer->input_c)
		vidc_copy_plane(ctx, vidc_work(&ctx->session, l->input_c),
				input + ctx->stride * l->height, l->height / 2);
	return vidc_end_cpu_access(vb);
}

static void vidc_buf_finish(struct vb2_buffer *vb)
{
	/* Also covers cancellation and PREPARE_BUF without a later QBUF. */
	vidc_end_cpu_access(vb);
}

static void vidc_buf_queue(struct vb2_buffer *vb)
{
	struct vidc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *buf = to_vb2_v4l2_buffer(vb);
	unsigned long flags;

	spin_lock_irqsave(&ctx->state_lock, flags);
	if (V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type) &&
	    vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx)) {
		vb2_set_plane_payload(vb, 0, 0);
		buf->field = V4L2_FIELD_NONE;
		buf->sequence = ctx->sequence;
		v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, buf);
		vidc_eos(ctx);
	} else {
		v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, buf);
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

/* On failure the caller cleans up with vidc_ctx_fail(). */
static int vidc_enc_begin(struct vidc_ctx *ctx, const struct vidc_enc_params *params)
{
	struct vidc_session *session = &ctx->session;
	struct msm8960_vidc *vidc = ctx->vidc;
	int ret;

	session->layout = ctx->layout;
	session->params = *params;
	session->bitrate_changed = false;
	ret = vidc_area_alloc(vidc, &session->work, session->layout.end);
	if (ret)
		return ret;
	vidc_layout_move(&session->layout, session->work.base);
	ret = vidc_session_begin(vidc, session) ?: vidc_power_get(vidc);
	if (ret)
		return ret;
	if (!vidc->pixel_cache) {
		vidc_pixel_cache_start(vidc);
		vidc->pixel_cache = true;
	}
	ret = vidc_open_channel(vidc, false, session->layout.context, &ctx->instance);
	if (!ret) {
		WRITE_ONCE(ctx->started, true);
		ret = vidc_encoder_header(vidc, ctx->instance, session);
	}
	vidc_power_put(vidc);
	return ret;
}

static int vidc_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vidc_ctx *ctx = vb2_get_drv_priv(q);
	struct msm8960_vidc *vidc = ctx->vidc;
	struct vidc_enc_params params;
	unsigned int index = V4L2_TYPE_IS_OUTPUT(q->type);
	unsigned long flags;
	int ret = 0;

	ctx->streaming[index] = true;
	spin_lock_irqsave(&ctx->state_lock, flags);
	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, q);
	if (index) {
		v4l2_m2m_clear_state(ctx->fh.m2m_ctx);
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	if (!ctx->streaming[0] || !ctx->streaming[1] || ctx->started)
		return 0;

	mutex_lock(&vidc->lock);
	if (READ_ONCE(vidc->removing)) {
		ret = -EBUSY;
		goto unlock;
	}
	WRITE_ONCE(ctx->failed, false);
	ctx->sequence = 0;
	v4l2_ctrl_lock(ctx->qp_i);
	params = (struct vidc_enc_params) {
		.qp_i = ctx->qp_i->cur.val,
		.qp_p = ctx->qp_p->cur.val,
		.gop_size = ctx->gop->cur.val,
		.bitrate = ctx->bitrate->cur.val,
		.fps = ctx->fps,
		.level = vidc_h264_levels[ctx->level->cur.val],
		.frame_rc = ctx->frame_rc->cur.val,
		.nv21 = ctx->pixelformat == V4L2_PIX_FMT_NV21,
	};
	v4l2_ctrl_unlock(ctx->qp_i);
	ret = vidc_enc_begin(ctx, &params);
	if (ret)
		vidc_ctx_fail(ctx);
	else
		vidc_controls_grab(ctx, true);
unlock:
	mutex_unlock(&vidc->lock);
	if (ret) {
		ctx->streaming[index] = false;
		vidc_return_buffers(ctx, q->type, VB2_BUF_STATE_QUEUED);
	}
	return ret;
}

static void vidc_stop_streaming(struct vb2_queue *q)
{
	struct vidc_ctx *ctx = vb2_get_drv_priv(q);
	unsigned long flags;
	bool stopped;

	/* Wait for the canceled job to finish before changing the session or queues. */
	flush_work(&ctx->work);
	ctx->streaming[V4L2_TYPE_IS_OUTPUT(q->type)] = false;
	mutex_lock(&ctx->vidc->lock);
	if (V4L2_TYPE_IS_CAPTURE(q->type) || !ctx->streaming[0])
		vidc_ctx_release(ctx);
	mutex_unlock(&ctx->vidc->lock);
	vidc_return_buffers(ctx, q->type, VB2_BUF_STATE_ERROR);
	spin_lock_irqsave(&ctx->state_lock, flags);
	ctx->force_keyframe = false;
	stopped = v4l2_m2m_has_stopped(ctx->fh.m2m_ctx);
	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, q);
	if (!stopped && v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		vidc_eos(ctx);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

/* On failure the caller cleans up with vidc_ctx_fail(). */
static int vidc_dec_begin(struct vidc_ctx *ctx)
{
	struct vidc_session *session = &ctx->session;
	struct msm8960_vidc *vidc = ctx->vidc;
	int ret;

	session->layout = ctx->layout;
	session->params = vidc_default_params;
	session->dec_hold = 0;
	if (!session->work.buffer) {
		/* A page of zeroes ends the largest access unit. */
		ret = vidc_area_alloc(vidc, &session->work,
				      VIDC_DEC_STREAM_OFFSET + session->stream_size + SZ_4K);
		if (ret)
			return ret;
	} else {
		memset(session->work.start, 0, VIDC_DEC_STREAM_OFFSET);
	}
	if (list_empty(&session->node)) {
		ret = vidc_session_begin(vidc, session);
		if (ret)
			return ret;
	}
	ret = vidc_power_get(vidc);
	if (ret)
		return ret;
	ret = vidc_open_channel(vidc, true, session->work.base, &ctx->instance);
	if (!ret)
		WRITE_ONCE(ctx->started, true);
	vidc_power_put(vidc);
	return ret;
}

/* CAPTURE owns linear buffers; firmware keeps its tiled DPBs. */
static int vidc_dec_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vidc_ctx *ctx = vb2_get_drv_priv(q);
	struct msm8960_vidc *vidc = ctx->vidc;
	bool output = V4L2_TYPE_IS_OUTPUT(q->type);
	int ret = 0;

	mutex_lock(&vidc->lock);
	if (!output) {
		/* A seek may rearm an existing capture pool before OUTPUT. */
		if (!ctx->dec_format_known || ctx->failed)
			ret = -EPIPE;
		goto unlock;
	}
	if (READ_ONCE(vidc->removing)) {
		ret = -EBUSY;
		goto unlock;
	}
	WRITE_ONCE(ctx->failed, false);
	ctx->sequence = 0;
	ctx->dec_input = 0;
	ctx->dec_source_sequence = 0;
	ctx->dec_offset = 0;
	ctx->dec_drain_steps = 0;
	ctx->dec_noop_runs = 0;
	ctx->dt_ret = 0;
	ctx->dec_field = -1;
	ctx->dec_has_picture = false;
	memset(ctx->dec_stamps, 0, sizeof(ctx->dec_stamps));
	ret = vidc_dec_begin(ctx);
	if (ret) {
		vidc_ctx_fail(ctx);
		goto unlock;
	}
	v4l2_m2m_clear_state(ctx->fh.m2m_ctx);
	vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
unlock:
	if (!ret)
		WRITE_ONCE(ctx->streaming[output], true);
	mutex_unlock(&vidc->lock);
	if (ret)
		vidc_return_buffers(ctx, q->type, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void vidc_dec_stop_streaming(struct vb2_queue *q)
{
	struct vidc_ctx *ctx = vb2_get_drv_priv(q);
	bool output = V4L2_TYPE_IS_OUTPUT(q->type);

	flush_work(&ctx->work);
	mutex_lock(&ctx->vidc->lock);
	WRITE_ONCE(ctx->streaming[output], false);
	vidc_ctx_close(ctx);
	if (output) {
		/* Drop old EOS state before the first post-seek OUTPUT QBUF. */
		v4l2_m2m_clear_state(ctx->fh.m2m_ctx);
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	} else if (ctx->streaming[1]) {
		/*
		 * Mid-stream CAPTURE cancellation also requires restarting
		 * OUTPUT. Initial setup and rearming after LAST can reuse
		 * OUTPUT, as required after SOURCE_CHANGE.
		 */
		bool stopped = v4l2_m2m_has_stopped(ctx->fh.m2m_ctx);

		if (ctx->dec_input && !stopped) {
			WRITE_ONCE(ctx->failed, true);
			vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
		}
	}
	mutex_unlock(&ctx->vidc->lock);
	vidc_return_buffers(ctx, q->type, VB2_BUF_STATE_ERROR);
}

/* The DPB slot that a pair of plane addresses stands for. */
static int vidc_dec_slot(const struct vidc_ctx *ctx, u32 y, u32 c)
{
	const struct vidc_dec_info *info = &ctx->dec_info;
	u64 base = (u64)ctx->vidc->fw_addr + ctx->session.dpb.base;
	unsigned int i;

	for (i = 0; i < info->dpb_count; i++, base += vidc_decoder_slot_size(info)) {
		if ((u64)y << 11 == base && (u64)c << 11 == base + info->luma_size)
			return i;
	}
	return -EIO;
}

/*
 * An input that gives no picture comes back with an error, so the client need
 * not wait for one: refused inputs, and second fields.
 */
static enum vb2_buffer_state vidc_dec_source_state(const struct vidc_ctx *ctx)
{
	return ctx->dec_has_picture ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR;
}

static void vidc_dec_source_done(struct vidc_ctx *ctx, struct vb2_v4l2_buffer *src,
				 enum vb2_buffer_state state)
{
	if (ctx->dec_stopping && ctx->dec_last_src == src) {
		ctx->dec_draining = true;
		ctx->dec_last_src = NULL;
	}
	ctx->dec_offset = 0;
	ctx->dec_has_picture = false;
	src->sequence = ctx->dec_source_sequence++;
	v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	if (state != VB2_BUF_STATE_ACTIVE)
		v4l2_m2m_buf_done(src, state);
}

/* Copy the picture to its CAPTURE buffer and complete that, and the input if it waits. */
static void vidc_dec_copy_work(struct work_struct *work)
{
	struct vidc_ctx *ctx = container_of(work, struct vidc_ctx, dt_work);
	struct vb2_v4l2_buffer *src = ctx->dt_src, *dst = ctx->dt_dst;
	struct dma_buf *dbuf = dst->vb2_buf.planes[0].dbuf;
	const struct vidc_detile job = {
		.info = &ctx->dec_info,
		.tiled = ctx->dt_pixels,
		.linear = vb2_plane_vaddr(&dst->vb2_buf, 0),
		.stride = ctx->cap_stride,
		.lines = ctx->cap_lines,
	};
	int ret = 0;

	if (dbuf)
		ret = dma_buf_begin_cpu_access(dbuf, DMA_TO_DEVICE);
	if (!ret) {
		vidc_decoder_to_nv12(&job);
		if (dbuf)
			ret = dma_buf_end_cpu_access(dbuf, DMA_TO_DEVICE);
	}
	ctx->dt_ret = ret;
	v4l2_m2m_buf_done(dst, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	if (src)
		v4l2_m2m_buf_done(src, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

/* Wait for the copy of the previous picture; its DPB slot is free afterwards. */
static void vidc_dec_dt_wait(struct vidc_ctx *ctx)
{
	if (!ctx->dt_pending)
		return;
	flush_work(&ctx->dt_work);
	ctx->dt_pending = false;
	ctx->session.dec_hold = 0;
}

/* The next CAPTURE buffer, taken from the queue and described, but without its pixels. */
static struct vb2_v4l2_buffer *vidc_dec_next_picture(struct vidc_ctx *ctx,
						     const struct vidc_dec_stamp *stamp)
{
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	u32 size = vidc_queue_size(ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE);

	if (!dst || vb2_plane_size(&dst->vb2_buf, 0) < size)
		return ERR_PTR(-ENOSPC);
	if (!vb2_plane_vaddr(&dst->vb2_buf, 0))
		return ERR_PTR(-EFAULT);
	dst->field = V4L2_FIELD_NONE;
	dst->sequence = ctx->sequence++;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST | V4L2_BUF_FLAG_TIMECODE |
			V4L2_BUF_FLAG_TSTAMP_SRC_MASK);
	dst->flags |= stamp->flags;
	dst->vb2_buf.timestamp = stamp->timestamp;
	dst->vb2_buf.copied_timestamp = true;
	dst->timecode = stamp->timecode;
	vb2_set_plane_payload(&dst->vb2_buf, 0, size);
	v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	return dst;
}

static void vidc_dec_stamp(struct vidc_dec_stamp *stamp, const struct vb2_v4l2_buffer *src,
			   u32 type)
{
	stamp->timestamp = src->vb2_buf.timestamp;
	stamp->timecode = src->timecode;
	stamp->flags = src->flags & (V4L2_BUF_FLAG_TIMECODE | V4L2_BUF_FLAG_TSTAMP_SRC_MASK);
	stamp->flags |= (type & 7) == 1 ? V4L2_BUF_FLAG_KEYFRAME :
			(type & 7) == 2 ? V4L2_BUF_FLAG_PFRAME : V4L2_BUF_FLAG_BFRAME;
	stamp->valid = true;
}

/*
 * Start copying a decoded picture. "src", if any, is an input already taken
 * from its queue, which completes together with the picture.
 */
static int vidc_dec_emit(struct vidc_ctx *ctx, struct vb2_v4l2_buffer *src, unsigned int slot)
{
	struct vidc_dec_stamp *stamp = &ctx->dec_stamps[slot];
	struct vb2_v4l2_buffer *dst;

	/* One after the other, so the pictures stay in order. */
	vidc_dec_dt_wait(ctx);
	if (ctx->dt_ret)
		return ctx->dt_ret;
	dst = vidc_dec_next_picture(ctx, stamp);
	if (IS_ERR(dst))
		return PTR_ERR(dst);
	stamp->valid = false;
	ctx->dt_src = src;
	ctx->dt_dst = dst;
	ctx->dt_pixels = ctx->session.dpb.start + slot * vidc_decoder_slot_size(&ctx->dec_info);
	ctx->session.dec_hold = BIT(slot);
	ctx->dt_pending = true;
	queue_work(vidc_wq, &ctx->dt_work);
	return 0;
}

/* Return the picture that is due for display, or an empty LAST buffer at DPB_EMPTY. */
static int vidc_dec_display(struct vidc_ctx *ctx, const struct vidc_dec_result *result)
{
	struct vb2_v4l2_buffer *dst;
	u32 status = result->display_status & 7;
	int slot;

	/* Bit 3 tells interlaced coding, bit 6 the sequence crop; 5:4 a new size. */
	if (result->display_status & GENMASK(5, 4))
		return -EOPNOTSUPP;
	if (status == VIDC_DEC_NOOP || (!ctx->dec_draining && status == 0))
		return 0;
	if (status == VIDC_DEC_DPB_EMPTY) {
		if (!ctx->dec_draining)
			return -EIO;
		vidc_dec_dt_wait(ctx);
		if (ctx->dt_ret)
			return ctx->dt_ret;
		dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
		if (!dst)
			return -ENOSPC;
		dst->field = V4L2_FIELD_NONE;
		dst->sequence = ctx->sequence;
		dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
				V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_TIMECODE);
		dst->flags |= V4L2_BUF_FLAG_LAST;
		dst->vb2_buf.timestamp = 0;
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
		v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
		ctx->dec_draining = false;
		WRITE_ONCE(ctx->dec_stopping, false);
		vidc_eos(ctx);
		return 0;
	}
	slot = vidc_dec_slot(ctx, result->display_y, result->display_c);
	if (slot < 0)
		return slot;
	/* Firmware fills gaps in broken streams with pictures nobody sent. */
	return ctx->dec_stamps[slot].valid ? vidc_dec_emit(ctx, NULL, slot) : 0;
}

/*
 * Firmware needs an IDR or recovery point before decoding. In decode order,
 * return black pictures until then so the client can keep feeding input, as
 * downstream does.
 */
static int vidc_dec_emit_skipped(struct vidc_ctx *ctx, struct vb2_v4l2_buffer *src)
{
	u32 luma = ctx->cap_stride * ctx->cap_lines;
	struct vidc_dec_stamp stamp;
	struct vb2_v4l2_buffer *dst;
	u8 *output;

	/* Return the previous picture first. */
	vidc_dec_dt_wait(ctx);
	if (ctx->dt_ret)
		return ctx->dt_ret;
	vidc_dec_stamp(&stamp, src, 2);
	dst = vidc_dec_next_picture(ctx, &stamp);
	if (IS_ERR(dst))
		return PTR_ERR(dst);
	output = vb2_plane_vaddr(&dst->vb2_buf, 0);
	memset(output, 0x10, luma);
	memset(output + luma, 0x80, luma / 2);
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
	vidc_dec_source_done(ctx, src, VB2_BUF_STATE_DONE);
	return 0;
}

/* The header of a stream: its size and the pictures the firmware needs. */
static int vidc_dec_start(struct vidc_ctx *ctx, struct vb2_v4l2_buffer *src,
			  const u8 *input, u32 size)
{
	static const struct v4l2_event source_change = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};
	struct msm8960_vidc *vidc = ctx->vidc;
	struct vidc_dec_info *info = &ctx->dec_info;
	bool known = ctx->dec_format_known;
	int ret;

	ret = vidc_decoder_parse(vidc, ctx->instance, &ctx->session, input, size, info);
	if (ret == -ENODATA) {
		vidc_dec_source_done(ctx, src, VB2_BUF_STATE_ERROR);
		return 0;
	}
	if (ret)
		return ret;
	/* After a seek the client keeps its buffers. */
	if (known && (info->width != ctx->layout.width || info->height != ctx->layout.height))
		return -EOPNOTSUPP;
	ret = vidc_decoder_buffers(vidc, ctx->instance, &ctx->session, info);
	if (ret)
		return ret;
	if (!known) {
		vidc_layout_init(&ctx->layout, info->width, info->height);
		ctx->stride = info->width;
		ctx->cap_stride = vidc_dec_stride(info->width);
		ctx->cap_lines = info->height;
	}
	ctx->session.layout = ctx->layout;
	ctx->dec_format_known = true;
	WRITE_ONCE(ctx->dec_header, true);
	ctx->dec_offset = info->header_consumed;
	if (ctx->dec_offset == size)
		vidc_dec_source_done(ctx, src, VB2_BUF_STATE_DONE);
	if (!known)
		v4l2_event_queue_fh(&ctx->fh, &source_change);
	return 0;
}

static int vidc_dec_drain(struct vidc_ctx *ctx)
{
	struct vidc_dec_result result;
	int ret;

	if (++ctx->dec_drain_steps > VIDC_DEC_MAX_DPB + 1)
		return -ETIMEDOUT;
	ret = vidc_decoder_submit(ctx->vidc, ctx->instance, &ctx->session, &ctx->dec_info,
				  NULL, 0, true, &result);
	/* Decode-order pictures were already returned; only the end marker remains. */
	if (!ret && (!ctx->dec_decode_order ||
		     (result.display_status & 7) == VIDC_DEC_DPB_EMPTY))
		ret = vidc_dec_display(ctx, &result);
	return ret;
}

/* Whether these bytes hold a slice, and not only the end of the access unit. */
static bool vidc_has_slice(const u8 *data, u32 size)
{
	u32 i, type;

	for (i = 0; i + 3 < size; i++) {
		if (data[i] || data[i + 1] || data[i + 2] != 1)
			continue;
		type = data[i + 3] & 0x1f;
		if (type >= 1 && type <= 5)
			return true;
	}
	return false;
}

static int vidc_dec_decode(struct vidc_ctx *ctx, struct vb2_v4l2_buffer *src,
			   const u8 *input, u32 size)
{
	struct msm8960_vidc *vidc = ctx->vidc;
	struct vidc_dec_result result;
	int field, slot, ret;

	if (ctx->dt_pending && !work_busy(&ctx->dt_work))
		vidc_dec_dt_wait(ctx);
	ret = vidc_decoder_submit(vidc, ctx->instance, &ctx->session, &ctx->dec_info,
				  input, size, false, &result);
	/*
	 * DISPLAY_ONLY leaves the input unconsumed. Return the held picture,
	 * then resubmit the same source buffer, as downstream does.
	 */
	if (!ret && !result.consumed && (result.decode_status & 7) == VIDC_DEC_NOOP &&
	    (result.display_status & 7) == VIDC_DEC_DISPLAY_ONLY) {
		if (++ctx->dec_noop_runs > VIDC_DEC_MAX_DPB) {
			dev_err(vidc->dev, "Decoder input %u made no progress after %u displays\n",
				ctx->dec_input, ctx->dec_noop_runs - 1);
			return -EIO;
		}
		return ctx->dec_decode_order ? 0 : vidc_dec_display(ctx, &result);
	}
	ctx->dec_noop_runs = 0;
	field = ctx->dec_field;
	ctx->dec_field = -1;
	if (ret == -ENODATA) {
		/* A field stayed alone. That ends its picture, and this input can be decoded. */
		if (field >= 0 && result.error == VIDC_ERR_UNPAIRED_FIELD)
			return 0;
		/* No usable picture in this input, for example no sync point yet. */
		ctx->dec_input++;
		if (ctx->dec_decode_order && !ctx->dec_has_picture)
			return vidc_dec_emit_skipped(ctx, src);
		vidc_dec_source_done(ctx, src, vidc_dec_source_state(ctx));
		return 0;
	}
	if (ret)
		return ret;
	slot = vidc_dec_slot(ctx, result.decoded_y, result.decoded_c);
	if (slot < 0 || !result.consumed || (result.decode_status & 7) > 1 ||
	    (result.decode_status & VIDC_DEC_DECODE_UNSUPPORTED) ||
	    (result.type & 7) < 1 || (result.type & 7) > 3) {
		dev_err(vidc->dev,
			"Unsupported decoder result: input=%u consumed=%u/%u type=%#x decode=%#x display=%#x\n",
			ctx->dec_input, result.consumed, size, result.type,
			result.decode_status, result.display_status);
		return -EOPNOTSUPP;
	}
	/* A second field goes to the picture of the first. */
	if (slot != field) {
		vidc_dec_stamp(&ctx->dec_stamps[slot], src, result.type);
		ctx->dec_has_picture = true;
	}
	if (!ctx->dec_decode_order) {
		ret = vidc_dec_display(ctx, &result);
		if (ret)
			return ret;
	}
	if (result.more) {
		ctx->dec_field = slot;
		/* It is in this input, too, or in the next one. */
		if (vidc_has_slice(input + result.consumed, size - result.consumed)) {
			ctx->dec_offset += result.consumed;
			return 0;
		}
	}
	ctx->dec_input++;
	if (ctx->dec_decode_order && !result.more) {
		vidc_dec_source_done(ctx, src, VB2_BUF_STATE_ACTIVE);
		ret = vidc_dec_emit(ctx, src, slot);
		if (ret)
			v4l2_m2m_buf_done(src, VB2_BUF_STATE_ERROR);
		return ret;
	}
	vidc_dec_source_done(ctx, src, vidc_dec_source_state(ctx));
	return 0;
}

static void vidc_dec_device_work(struct work_struct *work)
{
	struct vidc_ctx *ctx = container_of(work, struct vidc_ctx, work);
	struct msm8960_vidc *vidc = ctx->vidc;
	struct vb2_v4l2_buffer *src;
	const u8 *input;
	u32 size;
	int ret = -EIO;

	mutex_lock(&vidc->lock);
	if (ctx->started && !ctx->failed && !READ_ONCE(vidc->removing))
		ret = vidc_power_get(vidc);
	if (!ret) {
		ret = -EIO;
		src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
		if (ctx->dec_draining) {
			ret = vidc_dec_drain(ctx);
		} else if (src) {
			input = vb2_plane_vaddr(&src->vb2_buf, 0);
			size = vb2_get_plane_payload(&src->vb2_buf, 0);
			if (input && !ctx->dec_header)
				ret = vidc_dec_start(ctx, src, input, size);
			else if (input && ctx->dec_offset < size)
				ret = vidc_dec_decode(ctx, src, input + ctx->dec_offset,
						      size - ctx->dec_offset);
		}
		vidc_power_put(vidc);
	}
	if (ret) {
		dev_err(vidc->dev, "V4L2 decoder input %u failed: %d\n", ctx->dec_input, ret);
		vidc_ctx_fail(ctx);
		vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
		vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
		vidc_return_buffers(ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT, VB2_BUF_STATE_ERROR);
		vidc_return_buffers(ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE, VB2_BUF_STATE_ERROR);
	}
	mutex_unlock(&vidc->lock);
	v4l2_m2m_job_finish(vidc->m2m_dev, ctx->fh.m2m_ctx);
}

static const struct vb2_ops vidc_dec_queue_ops = {
	.queue_setup = vidc_queue_setup,
	.buf_prepare = vidc_buf_prepare,
	.buf_queue = vidc_buf_queue,
	.start_streaming = vidc_dec_start_streaming,
	.stop_streaming = vidc_dec_stop_streaming,
};

static const struct vb2_ops vidc_queue_ops = {
	.queue_setup = vidc_queue_setup,
	.buf_prepare = vidc_buf_prepare,
	.buf_finish = vidc_buf_finish,
	.buf_queue = vidc_buf_queue,
	.start_streaming = vidc_start_streaming,
	.stop_streaming = vidc_stop_streaming,
};

static int vidc_queue_init(void *priv, struct vb2_queue *src,
			   struct vb2_queue *dst)
{
	struct vidc_ctx *ctx = priv;
	struct vb2_queue *queues[] = { src, dst };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(queues); i++) {
		struct vb2_queue *q = queues[i];

		q->type = i ? V4L2_BUF_TYPE_VIDEO_CAPTURE : V4L2_BUF_TYPE_VIDEO_OUTPUT;
		/* Pictures may be foreign buffers. */
		q->io_modes = VB2_MMAP | (i == ctx->decoder ? VB2_DMABUF : 0);
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct vidc_buffer);
		q->ops = ctx->decoder ? &vidc_dec_queue_ops : &vidc_queue_ops;
		/*
		 * The encoder reads its pictures without the CPU, and decoder
		 * pictures can be exported. See also vidc_dec_set_memory().
		 */
		if (i == ctx->decoder)
			q->mem_ops = &vb2_dma_contig_memops;
		else
			q->mem_ops = &vb2_vmalloc_memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->lock;
		q->dev = ctx->vidc->dev;
		q->max_num_buffers = 32;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static void vidc_device_work(struct work_struct *work)
{
	struct vidc_ctx *ctx = container_of(work, struct vidc_ctx, work);
	struct msm8960_vidc *vidc = ctx->vidc;
	struct vb2_v4l2_buffer *src, *dst;
	struct vidc_picture picture = { .index = ctx->sequence };
	struct vidc_buffer *buffer;
	enum vb2_buffer_state state = VB2_BUF_STATE_DONE;
	unsigned long flags;
	u32 bitrate;
	void *output;
	size_t size = 0;
	int ret = -EIO;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (WARN_ON(!src || !dst))
		goto finish;
	mutex_lock(&vidc->lock);
	buffer = container_of(src, struct vidc_buffer, m2m.vb);
	if (!ctx->started || ctx->failed || READ_ONCE(vidc->removing))
		goto failed;
	output = vb2_plane_vaddr(&dst->vb2_buf, 0);
	if (!output)
		goto failed;
	ret = vidc_prepare_input(ctx, &src->vb2_buf, &picture);
	if (ret)
		goto failed;
	bitrate = v4l2_ctrl_g_ctrl(ctx->bitrate);
	if (ctx->session.params.frame_rc && bitrate != ctx->session.params.bitrate) {
		picture.bitrate = bitrate;
		ctx->session.params.bitrate = bitrate;
	}
	picture.force_keyframe = buffer->force_keyframe;
	picture.delta = ctx->sequence ? VIDC_TIME_RESOLUTION / ctx->session.params.fps : 0;
	ret = vidc_power_get(vidc);
	if (ret)
		goto failed;
	ret = vidc_encode_picture(vidc, ctx->instance, &ctx->session, &picture);
	vidc_power_put(vidc);
	if (ret)
		goto failed;
	if (!ctx->sequence) {
		size = ctx->session.header_size;
		memcpy(output, vidc_work(&ctx->session, ctx->session.layout.header), size);
	}
	memcpy(output + size, vidc_work(&ctx->session, ctx->session.layout.stream),
	       picture.size);
	size += picture.size;
	mutex_unlock(&vidc->lock);
	goto done;

failed:
	vidc_end_cpu_access(&src->vb2_buf);
	dev_err(vidc->dev, "V4L2 picture %u failed: %d\n", ctx->sequence, ret);
	vidc_ctx_fail(ctx);
	mutex_unlock(&vidc->lock);
	vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
	vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	state = VB2_BUF_STATE_ERROR;
done:
	spin_lock_irqsave(&ctx->state_lock, flags);
	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->sequence;
	dst->sequence = ctx->sequence++;
	dst->field = V4L2_FIELD_NONE;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	if (state == VB2_BUF_STATE_DONE)
		dst->flags |= picture.type == VIDC_ENC_FRAME_I ?
			      V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;
	vb2_set_plane_payload(&dst->vb2_buf, 0, size);
	if (state == VB2_BUF_STATE_DONE &&
	    v4l2_m2m_is_last_draining_src_buf(ctx->fh.m2m_ctx, src)) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
		vidc_eos(ctx);
	}
	v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	v4l2_m2m_buf_done(dst, state);
	v4l2_m2m_buf_done(src, state);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
finish:
	v4l2_m2m_job_finish(vidc->m2m_dev, ctx->fh.m2m_ctx);
}

static void vidc_device_run(void *priv)
{
	struct vidc_ctx *ctx = priv;

	queue_work(vidc_wq, &ctx->work);
}

static int vidc_job_ready(void *priv)
{
	struct vidc_ctx *ctx = priv;

	if (ctx->decoder) {
		if (!READ_ONCE(ctx->started) || READ_ONCE(ctx->failed) ||
		    READ_ONCE(ctx->vidc->removing))
			return 0;
		if (!READ_ONCE(ctx->dec_header))
			return v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) != 0;
		/* Hold pictures until userspace has seen SOURCE_CHANGE and rearmed CAPTURE. */
		if (v4l2_event_pending(&ctx->fh))
			return 0;
		return READ_ONCE(ctx->streaming[0]) &&
		       v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx) &&
		       (READ_ONCE(ctx->dec_draining) ||
			v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx));
	}
	return READ_ONCE(ctx->started) && !READ_ONCE(ctx->failed) &&
	       !READ_ONCE(ctx->vidc->removing);
}

static const struct v4l2_m2m_ops vidc_m2m_ops = {
	.device_run = vidc_device_run,
	.job_ready = vidc_job_ready,
};

static int vidc_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct msm8960_vidc *vidc = video_drvdata(file);

	strscpy(cap->driver, "msm8960-vidc", sizeof(cap->driver));
	strscpy(cap->card, video_devdata(file) == vidc->dec_vdev ?
		"APQ8064 VIDC H.264 decoder" : "APQ8064 VIDC H.264 encoder", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", dev_name(vidc->dev));
	return 0;
}

static int vidc_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	bool output = V4L2_TYPE_IS_OUTPUT(f->type);

	if (f->index > (output ? 1 : 0))
		return -EINVAL;
	f->pixelformat = output ? (f->index ? V4L2_PIX_FMT_NV21 : V4L2_PIX_FMT_NV12) :
				 V4L2_PIX_FMT_H264;
	f->flags = V4L2_TYPE_IS_CAPTURE(f->type) ? V4L2_FMT_FLAG_COMPRESSED : 0;
	return 0;
}

static struct vidc_colorimetry vidc_colorimetry(const struct v4l2_pix_format *pix)
{
	struct vidc_colorimetry color;

	color.colorspace = v4l2_is_colorspace_valid(pix->colorspace) ?
			   pix->colorspace : V4L2_COLORSPACE_REC709;
	color.ycbcr_enc = pix->ycbcr_enc;
	if (!color.ycbcr_enc || color.ycbcr_enc >= V4L2_YCBCR_ENC_LAST)
		color.ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(color.colorspace);
	color.quantization = pix->quantization;
	if (color.quantization != V4L2_QUANTIZATION_FULL_RANGE &&
	    color.quantization != V4L2_QUANTIZATION_LIM_RANGE)
		color.quantization =
			V4L2_MAP_QUANTIZATION_DEFAULT(false, color.colorspace, color.ycbcr_enc);
	color.xfer_func = v4l2_is_xfer_func_valid(pix->xfer_func) ?
			  pix->xfer_func : V4L2_MAP_XFER_FUNC_DEFAULT(color.colorspace);
	return color;
}

static void vidc_fill_format(struct v4l2_pix_format *pix, bool output,
			     const struct vidc_layout *l, u32 stride, u32 input_format,
			     const struct vidc_colorimetry *color)
{
	memset(pix, 0, sizeof(*pix));
	pix->width = l->width;
	pix->height = l->height;
	pix->pixelformat = output ? input_format : V4L2_PIX_FMT_H264;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = output ? stride : 0;
	pix->sizeimage = output ? stride * l->height * 3 / 2 :
				 SZ_4K + l->stream_size;
	/* Input and encoded output use the same colour space. */
	pix->colorspace = color->colorspace;
	pix->ycbcr_enc = color->ycbcr_enc;
	pix->quantization = color->quantization;
	pix->xfer_func = color->xfer_func;
}

static int vidc_get_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	bool output = f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT;

	if (!output && f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	vidc_fill_format(&f->fmt.pix, output, &ctx->layout, ctx->stride,
			 ctx->pixelformat, &ctx->colorimetry);
	return 0;
}

static int vidc_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	struct vidc_layout l = ctx->layout;
	struct vidc_colorimetry color = ctx->colorimetry;
	struct v4l2_pix_format *pix = &f->fmt.pix;
	bool output = f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT;
	u32 width, height, stride = ctx->stride;
	u32 input_format = ctx->pixelformat;

	if (!output && f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	if (output) {
		color = vidc_colorimetry(pix);
		input_format = pix->pixelformat == V4L2_PIX_FMT_NV21 ?
			       V4L2_PIX_FMT_NV21 : V4L2_PIX_FMT_NV12;
		width = ALIGN(clamp_t(u32, pix->width, VIDC_MIN_WIDTH, VIDC_MAX_WIDTH), 2);
		height = ALIGN(clamp_t(u32, pix->height, VIDC_MIN_HEIGHT, VIDC_MAX_HEIGHT), 2);
		height = min(height, VIDC_MAX_MBS / DIV_ROUND_UP(width, 16) * 16);
		vidc_layout_init(&l, width, height);
		/* The encoder wants multiples of 16; wider rows are packed by the CPU. */
		stride = ALIGN(clamp_t(u32, pix->bytesperline, width, VIDC_MAX_STRIDE), 16);
	}
	vidc_fill_format(pix, output, &l, stride, input_format, &color);
	return 0;
}

static int vidc_set_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	int ret;

	if (vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;
	ret = vidc_try_fmt(file, priv, f);
	if (ret)
		return ret;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		mutex_lock(ctx->controls.lock);
		vidc_layout_init(&ctx->layout, f->fmt.pix.width, f->fmt.pix.height);
		ctx->stride = f->fmt.pix.bytesperline;
		ctx->pixelformat = f->fmt.pix.pixelformat;
		ctx->colorimetry = vidc_colorimetry(&f->fmt.pix);
		ret = vidc_update_level(ctx, ctx->frame_rc->cur.val, ctx->bitrate->cur.val);
		mutex_unlock(ctx->controls.lock);
	}
	return ret;
}

static int vidc_enum_framesizes(struct file *file, void *priv,
				struct v4l2_frmsizeenum *f)
{
	if (f->index || (f->pixel_format != V4L2_PIX_FMT_NV12 &&
			 f->pixel_format != V4L2_PIX_FMT_NV21 &&
			 f->pixel_format != V4L2_PIX_FMT_H264))
		return -EINVAL;
	f->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	f->stepwise.min_width = VIDC_MIN_WIDTH;
	f->stepwise.max_width = VIDC_MAX_WIDTH;
	f->stepwise.step_width = 2;
	f->stepwise.min_height = VIDC_MIN_HEIGHT;
	f->stepwise.max_height = VIDC_MAX_HEIGHT;
	f->stepwise.step_height = 2;
	return 0;
}

static int vidc_enum_frameintervals(struct file *file, void *priv,
				    struct v4l2_frmivalenum *f)
{
	if (f->index >= ARRAY_SIZE(vidc_frame_rates) ||
	    (f->pixel_format != V4L2_PIX_FMT_NV12 &&
	     f->pixel_format != V4L2_PIX_FMT_NV21 &&
	     f->pixel_format != V4L2_PIX_FMT_H264) ||
	    f->width < VIDC_MIN_WIDTH || f->width > VIDC_MAX_WIDTH ||
	    f->height < VIDC_MIN_HEIGHT || f->height > VIDC_MAX_HEIGHT ||
	    !IS_ALIGNED(f->width, 2) || !IS_ALIGNED(f->height, 2))
		return -EINVAL;
	f->type = V4L2_FRMIVAL_TYPE_DISCRETE;
	f->discrete.numerator = 1;
	f->discrete.denominator = vidc_frame_rates[f->index];
	return 0;
}

static int vidc_get_parm(struct file *file, void *priv, struct v4l2_streamparm *p)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);

	if (p->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	memset(&p->parm.output, 0, sizeof(p->parm.output));
	p->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	p->parm.output.timeperframe.numerator = 1;
	p->parm.output.timeperframe.denominator = ctx->fps;
	return 0;
}

static int vidc_set_parm(struct file *file, void *priv, struct v4l2_streamparm *p)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	struct v4l2_fract *tpf = &p->parm.output.timeperframe;
	u64 distance, scaled, best = U64_MAX;
	u32 fps = VIDC_DEFAULT_FPS;
	unsigned int i;

	if (p->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	/* OUTPUT streamoff retains the session and its timing parameters. */
	if (READ_ONCE(ctx->started))
		return -EBUSY;
	if (tpf->numerator && tpf->denominator) {
		for (i = 0; i < ARRAY_SIZE(vidc_frame_rates); i++) {
			/*
			 * Compare rational rates without division or 32-bit
			 * overflow. Ties keep the earlier, higher rate.
			 */
			scaled = (u64)tpf->numerator * vidc_frame_rates[i];
			distance = scaled > tpf->denominator ? scaled - tpf->denominator :
				   tpf->denominator - scaled;
			if (distance < best) {
				best = distance;
				fps = vidc_frame_rates[i];
			}
		}
	}
	ctx->fps = fps;
	return vidc_get_parm(file, priv, p);
}

static int vidc_encoder_cmd(struct file *file, void *priv, struct v4l2_encoder_cmd *cmd)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	unsigned long flags;
	bool stopped;
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, cmd);
	if (ret)
		return ret;
	if (!ctx->streaming[0] || !ctx->streaming[1])
		return 0;
	if (READ_ONCE(ctx->failed))
		return -EIO;
	spin_lock_irqsave(&ctx->state_lock, flags);
	stopped = v4l2_m2m_has_stopped(ctx->fh.m2m_ctx);
	ret = v4l2_m2m_encoder_cmd(file, ctx->fh.m2m_ctx, cmd);
	if (!ret && cmd->cmd == V4L2_ENC_CMD_STOP && !stopped &&
	    v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		vidc_eos(ctx);
	if (!ret && cmd->cmd == V4L2_ENC_CMD_START)
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	if (!ret)
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	return ret;
}

static int vidc_subscribe_event(struct v4l2_fh *fh,
				const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 1, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(fh, sub);
	default:
		return -EINVAL;
	}
}

static int vidc_qbuf(struct file *file, void *priv, struct v4l2_buffer *buf)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	struct vidc_buffer *buffer;
	struct vb2_buffer *vb;
	unsigned long flags;
	bool requested, previous;
	int ret;

	if (buf->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return v4l2_m2m_ioctl_qbuf(file, priv, buf);
	vb = vb2_get_buffer(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx), buf->index);
	if (!vb || READ_ONCE(vb->state) != VB2_BUF_STATE_DEQUEUED)
		return v4l2_m2m_ioctl_qbuf(file, priv, buf);
	buffer = container_of(to_vb2_v4l2_buffer(vb), struct vidc_buffer, m2m.vb);
	/* Tag before the QBUF helper can schedule work, including after PREPARE_BUF. */
	spin_lock_irqsave(&ctx->state_lock, flags);
	requested = ctx->force_keyframe;
	previous = buffer->force_keyframe;
	buffer->force_keyframe = requested;
	ctx->force_keyframe = false;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	ret = v4l2_m2m_ioctl_qbuf(file, priv, buf);
	if (ret) {
		spin_lock_irqsave(&ctx->state_lock, flags);
		buffer->force_keyframe = previous;
		ctx->force_keyframe |= requested;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
	}
	return ret;
}

static int vidc_dec_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_TYPE_IS_OUTPUT(f->type) ? V4L2_PIX_FMT_H264 : V4L2_PIX_FMT_NV12;
	/* The decoder raises SOURCE_CHANGE after header parsing, before CAPTURE setup. */
	f->flags = V4L2_TYPE_IS_OUTPUT(f->type) ?
		   V4L2_FMT_FLAG_COMPRESSED | V4L2_FMT_FLAG_DYN_RESOLUTION : 0;
	return 0;
}

/*
 * Clients choose the room for an access unit. Of the pictures they choose the
 * bytes per line and, with the height, where the chroma begins: buffers from
 * elsewhere may have more of both than the coded size needs.
 */
static void vidc_dec_format(struct v4l2_format *f, u32 width, u32 height)
{
	struct v4l2_pix_format *pix = &f->fmt.pix;
	struct v4l2_pix_format want = *pix;

	*pix = (struct v4l2_pix_format) {
		.width = width,
		.height = height,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_DEFAULT,
	};
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		pix->pixelformat = V4L2_PIX_FMT_H264;
		pix->sizeimage = want.sizeimage ?: VIDC_DEC_STREAM_DEFAULT;
		/* Firmware refuses other sizes than powers of two. */
		pix->sizeimage = roundup_pow_of_two(clamp_t(u32, pix->sizeimage,
							    VIDC_DEC_STREAM_MIN,
							    VIDC_DEC_STREAM_MAX));
	} else {
		pix->pixelformat = V4L2_PIX_FMT_NV12;
		pix->height = ALIGN(clamp_t(u32, want.height, height, VIDC_MAX_HEIGHT), 2);
		pix->bytesperline = vidc_dec_stride(clamp_t(u32, want.bytesperline, width,
							    VIDC_MAX_STRIDE));
		pix->sizeimage = pix->bytesperline * pix->height * 3 / 2;
	}
}

static int vidc_dec_get_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);

	if (f->type != V4L2_BUF_TYPE_VIDEO_OUTPUT && f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	mutex_lock(&ctx->vidc->lock);
	f->fmt.pix.sizeimage = ctx->session.stream_size;
	f->fmt.pix.bytesperline = ctx->cap_stride;
	f->fmt.pix.height = ctx->cap_lines;
	vidc_dec_format(f, ctx->layout.width, ctx->layout.height);
	mutex_unlock(&ctx->vidc->lock);
	return 0;
}

static int vidc_dec_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	struct v4l2_pix_format *pix = &f->fmt.pix;
	u32 width, height;

	if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE) {
		mutex_lock(&ctx->vidc->lock);
		vidc_dec_format(f, ctx->layout.width, ctx->layout.height);
		mutex_unlock(&ctx->vidc->lock);
		return 0;
	}
	if (f->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	/* Only a first guess: the stream header sets the coded size. */
	width = ALIGN(clamp_t(u32, pix->width, VIDC_DEC_MIN_SIZE, VIDC_MAX_WIDTH), 2);
	height = ALIGN(clamp_t(u32, pix->height, VIDC_DEC_MIN_SIZE, VIDC_MAX_HEIGHT), 2);
	height = min(height, VIDC_MAX_MBS / DIV_ROUND_UP(width, 16) * 16);
	vidc_dec_format(f, width, height);
	return 0;
}

static int vidc_dec_set_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	int ret;

	ret = vidc_dec_try_fmt(file, priv, f);
	if (ret)
		return ret;
	mutex_lock(&ctx->lock);
	if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)) ||
	    (V4L2_TYPE_IS_OUTPUT(f->type) &&
	     vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)))) {
		mutex_unlock(&ctx->lock);
		return -EBUSY;
	}
	mutex_lock(&ctx->vidc->lock);
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		vidc_layout_init(&ctx->layout, f->fmt.pix.width, f->fmt.pix.height);
		ctx->cap_stride = vidc_dec_stride(f->fmt.pix.width);
		ctx->cap_lines = f->fmt.pix.height;
		ctx->session.stream_size = f->fmt.pix.sizeimage;
		ctx->dec_format_known = false;
	} else {
		ctx->cap_stride = f->fmt.pix.bytesperline;
		ctx->cap_lines = f->fmt.pix.height;
	}
	mutex_unlock(&ctx->vidc->lock);
	mutex_unlock(&ctx->lock);
	return 0;
}

/*
 * Foreign pictures are only written by the CPU. Without a mapping for the
 * codec they take none of the addresses that it can reach.
 */
static void vidc_dec_set_memory(struct vidc_ctx *ctx, u32 type, u32 memory)
{
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);

	if (type == V4L2_BUF_TYPE_VIDEO_CAPTURE && !vb2_is_busy(q))
		q->mem_ops = memory == V4L2_MEMORY_DMABUF ? &vb2_vmalloc_memops :
							     &vb2_dma_contig_memops;
}

static int vidc_dec_reqbufs(struct file *file, void *priv, struct v4l2_requestbuffers *req)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	int ret;

	vidc_dec_set_memory(ctx, req->type, req->memory);
	ret = v4l2_m2m_ioctl_reqbufs(file, priv, req);
	if (!ret && req->type == V4L2_BUF_TYPE_VIDEO_OUTPUT && !req->count) {
		mutex_lock(&ctx->vidc->lock);
		vidc_ctx_release(ctx);
		ctx->dec_format_known = false;
		mutex_unlock(&ctx->vidc->lock);
	}
	return ret;
}

static int vidc_dec_create_bufs(struct file *file, void *priv,
				struct v4l2_create_buffers *create)
{
	vidc_dec_set_memory(vidc_file_ctx(file), create->format.type, create->memory);
	return v4l2_m2m_ioctl_create_bufs(file, priv, create);
}

static int vidc_dec_enum_framesizes(struct file *file, void *priv,
				    struct v4l2_frmsizeenum *f)
{
	if (f->index ||
	    (f->pixel_format != V4L2_PIX_FMT_H264 && f->pixel_format != V4L2_PIX_FMT_NV12))
		return -EINVAL;
	f->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	f->stepwise.min_width = VIDC_DEC_MIN_SIZE;
	f->stepwise.max_width = VIDC_MAX_WIDTH;
	f->stepwise.step_width = 2;
	f->stepwise.min_height = VIDC_DEC_MIN_SIZE;
	f->stepwise.max_height = VIDC_MAX_HEIGHT;
	f->stepwise.step_height = 2;
	return 0;
}

static int vidc_dec_get_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE ||
	    (s->target != V4L2_SEL_TGT_COMPOSE && s->target != V4L2_SEL_TGT_COMPOSE_DEFAULT &&
	     s->target != V4L2_SEL_TGT_COMPOSE_BOUNDS))
		return -EINVAL;
	mutex_lock(&ctx->vidc->lock);
	s->r = (struct v4l2_rect) { .width = ctx->layout.width, .height = ctx->layout.height };
	/* The buffer holds the coded size; the sequence crop is the visible rectangle. */
	if (s->target != V4L2_SEL_TGT_COMPOSE_BOUNDS && ctx->dec_format_known) {
		const struct vidc_dec_info *info = &ctx->dec_info;

		s->r.left = info->crop_left;
		s->r.top = info->crop_top;
		s->r.width = info->width - info->crop_left - info->crop_right;
		s->r.height = info->height - info->crop_top - info->crop_bottom;
	}
	mutex_unlock(&ctx->vidc->lock);
	return 0;
}

static int vidc_dec_cmd(struct file *file, void *priv, struct v4l2_decoder_cmd *cmd)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_decoder_cmd(file, priv, cmd);
	if (ret)
		return ret;
	mutex_lock(&ctx->vidc->lock);
	if (ctx->failed) {
		ret = -EIO;
	} else if (cmd->cmd == V4L2_DEC_CMD_START) {
		/* The adapter restarts both queues after draining. */
		if (v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
			ret = -EPIPE;
		else if (ctx->dec_stopping)
			ret = -EBUSY;
	} else if (ctx->started && ctx->dec_header) {
		if (ctx->dec_stopping) {
			ret = -EBUSY;
		} else if (!v4l2_m2m_has_stopped(ctx->fh.m2m_ctx)) {
			WRITE_ONCE(ctx->dec_stopping, true);
			ctx->dec_last_src = v4l2_m2m_last_src_buf(ctx->fh.m2m_ctx);
			ctx->dec_draining = !ctx->dec_last_src;
			ctx->dec_drain_steps = 0;
		}
	}
	mutex_unlock(&ctx->vidc->lock);
	if (!ret)
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	return ret;
}

static int vidc_dec_qbuf(struct file *file, void *priv, struct v4l2_buffer *buf)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);

	/* Without the device lock, which a picture in the codec holds for its whole time. */
	if (V4L2_TYPE_IS_OUTPUT(buf->type) &&
	    (READ_ONCE(ctx->dec_stopping) || v4l2_m2m_has_stopped(ctx->fh.m2m_ctx)))
		return -EPIPE;
	return v4l2_m2m_ioctl_qbuf(file, priv, buf);
}

static int vidc_dec_subscribe_event(struct v4l2_fh *fh,
				    const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_SOURCE_CHANGE)
		return v4l2_src_change_event_subscribe(fh, sub);
	return vidc_subscribe_event(fh, sub);
}

static const struct v4l2_ioctl_ops vidc_dec_ioctl_ops = {
	.vidioc_querycap = vidc_querycap,
	.vidioc_enum_fmt_vid_cap = vidc_dec_enum_fmt,
	.vidioc_enum_fmt_vid_out = vidc_dec_enum_fmt,
	.vidioc_g_fmt_vid_cap = vidc_dec_get_fmt,
	.vidioc_g_fmt_vid_out = vidc_dec_get_fmt,
	.vidioc_try_fmt_vid_cap = vidc_dec_try_fmt,
	.vidioc_try_fmt_vid_out = vidc_dec_try_fmt,
	.vidioc_s_fmt_vid_cap = vidc_dec_set_fmt,
	.vidioc_s_fmt_vid_out = vidc_dec_set_fmt,
	.vidioc_enum_framesizes = vidc_dec_enum_framesizes,
	.vidioc_g_selection = vidc_dec_get_selection,
	.vidioc_reqbufs = vidc_dec_reqbufs,
	.vidioc_create_bufs = vidc_dec_create_bufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = vidc_dec_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_try_decoder_cmd,
	.vidioc_decoder_cmd = vidc_dec_cmd,
	.vidioc_subscribe_event = vidc_dec_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_ioctl_ops vidc_ioctl_ops = {
	.vidioc_querycap = vidc_querycap,
	.vidioc_enum_fmt_vid_cap = vidc_enum_fmt,
	.vidioc_enum_fmt_vid_out = vidc_enum_fmt,
	.vidioc_g_fmt_vid_cap = vidc_get_fmt,
	.vidioc_g_fmt_vid_out = vidc_get_fmt,
	.vidioc_try_fmt_vid_cap = vidc_try_fmt,
	.vidioc_try_fmt_vid_out = vidc_try_fmt,
	.vidioc_s_fmt_vid_cap = vidc_set_fmt,
	.vidioc_s_fmt_vid_out = vidc_set_fmt,
	.vidioc_enum_framesizes = vidc_enum_framesizes,
	.vidioc_enum_frameintervals = vidc_enum_frameintervals,
	.vidioc_g_parm = vidc_get_parm,
	.vidioc_s_parm = vidc_set_parm,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = vidc_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = vidc_encoder_cmd,
	.vidioc_subscribe_event = vidc_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int vidc_dec_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vidc_ctx *ctx = container_of(ctrl->handler, struct vidc_ctx, controls);

	if (ctrl->id != V4L2_CID_MSM8960_VIDC_DECODE_ORDER)
		return -EINVAL;
	/* Changing the output order mid-stream would reorder pictures already queued. */
	if (READ_ONCE(ctx->started))
		return -EBUSY;
	WRITE_ONCE(ctx->dec_decode_order, ctrl->val);
	return 0;
}

static const struct v4l2_ctrl_ops vidc_dec_ctrl_ops = {
	.s_ctrl = vidc_dec_s_ctrl,
};

static const struct v4l2_ctrl_config vidc_dec_order_config = {
	.ops = &vidc_dec_ctrl_ops,
	.id = V4L2_CID_MSM8960_VIDC_DECODE_ORDER,
	.name = "Decode Order Output",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.min = 0,
	.max = 1,
	.step = 1,
	.def = 0,
};

static int vidc_open(struct file *file)
{
	struct msm8960_vidc *vidc = video_drvdata(file);
	struct vidc_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->vidc = vidc;
	ctx->decoder = video_devdata(file) == vidc->dec_vdev;
	vidc_layout_init(&ctx->layout, VIDC_DEFAULT_WIDTH, VIDC_DEFAULT_HEIGHT);
	ctx->stride = VIDC_DEFAULT_WIDTH;
	ctx->cap_stride = vidc_dec_stride(VIDC_DEFAULT_WIDTH);
	ctx->cap_lines = VIDC_DEFAULT_HEIGHT;
	ctx->session.stream_size = VIDC_DEC_STREAM_DEFAULT;
	INIT_LIST_HEAD(&ctx->session.node);
	mutex_init(&ctx->lock);
	ctx->pixelformat = V4L2_PIX_FMT_NV12;
	ctx->colorimetry = vidc_default_colorimetry;
	ctx->fps = VIDC_DEFAULT_FPS;
	INIT_WORK(&ctx->work, ctx->decoder ? vidc_dec_device_work : vidc_device_work);
	INIT_WORK(&ctx->dt_work, vidc_dec_copy_work);
	spin_lock_init(&ctx->state_lock);
	mutex_lock(&vidc->video_lock);
	if (vidc->removing) {
		ret = -ENODEV;
		goto free_ctx;
	}
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	if (ctx->decoder) {
		struct v4l2_ctrl *minimum;

		ret = v4l2_ctrl_handler_init(&ctx->controls, 2);
		if (!ret) {
			minimum = v4l2_ctrl_new_std(&ctx->controls, NULL,
						    V4L2_CID_MIN_BUFFERS_FOR_CAPTURE,
						    VIDC_DEC_CAPTURE_MIN, VIDC_DEC_CAPTURE_MIN,
						    1, VIDC_DEC_CAPTURE_MIN);
			if (minimum)
				minimum->flags |= V4L2_CTRL_FLAG_READ_ONLY;
			v4l2_ctrl_new_custom(&ctx->controls, &vidc_dec_order_config, NULL);
			ret = ctx->controls.error;
		}
	} else {
		ret = vidc_controls_init(ctx);
	}
	if (ret)
		goto free_controls;
	ctx->fh.ctrl_handler = &ctx->controls;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(vidc->m2m_dev, ctx, vidc_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto free_controls;
	}
	if (ctx->decoder) {
		ctx->fh.m2m_ctx->ignore_cap_streaming = true;
		v4l2_m2m_set_src_buffered(ctx->fh.m2m_ctx, true);
		v4l2_m2m_set_dst_buffered(ctx->fh.m2m_ctx, true);
	}
	v4l2_fh_add(&ctx->fh, file);
	mutex_unlock(&vidc->video_lock);
	return 0;

free_controls:
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->controls);
free_ctx:
	mutex_unlock(&vidc->video_lock);
	mutex_destroy(&ctx->lock);
	kfree(ctx);
	return ret;
}

static int vidc_release(struct file *file)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	struct msm8960_vidc *vidc = ctx->vidc;

	mutex_lock(&vidc->video_lock);
	mutex_lock(&ctx->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&ctx->lock);
	flush_work(&ctx->work);
	mutex_lock(&vidc->lock);
	vidc_ctx_release(ctx);
	mutex_unlock(&vidc->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->controls);
	mutex_unlock(&vidc->video_lock);
	mutex_destroy(&ctx->lock);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations vidc_fops = {
	.owner = THIS_MODULE,
	.open = vidc_open,
	.release = vidc_release,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static void vidc_free(struct kref *ref)
{
	struct msm8960_vidc *vidc = container_of(ref, struct msm8960_vidc, ref);

	if (vidc->m2m_dev)
		v4l2_m2m_release(vidc->m2m_dev);
	if (vidc_wq) {
		destroy_workqueue(vidc_wq);
		vidc_wq = NULL;
	}
	release_firmware(vidc->image);
	put_device(vidc->dev);
	kfree(vidc);
}

static void vidc_put(void *data)
{
	struct msm8960_vidc *vidc = data;

	kref_put(&vidc->ref, vidc_free);
}

static void vidc_video_release(struct video_device *vdev)
{
	struct msm8960_vidc *vidc = video_get_drvdata(vdev);

	video_device_release(vdev);
	vidc_put(vidc);
}

static int vidc_video_register(struct msm8960_vidc *vidc)
{
	struct video_device *vdev;
	int ret;

	ret = v4l2_device_register(vidc->dev, &vidc->v4l2);
	if (ret)
		return ret;
	vidc_wq = alloc_workqueue("msm8960-vidc", WQ_HIGHPRI | WQ_UNBOUND, 0);
	if (!vidc_wq) {
		ret = -ENOMEM;
		goto unregister;
	}
	vidc->m2m_dev = v4l2_m2m_init(&vidc_m2m_ops);
	if (IS_ERR(vidc->m2m_dev)) {
		ret = PTR_ERR(vidc->m2m_dev);
		vidc->m2m_dev = NULL;
		goto unregister;
	}
	vdev = video_device_alloc();
	if (!vdev) {
		ret = -ENOMEM;
		goto unregister;
	}
	strscpy(vdev->name, "msm8960-vidc-encoder", sizeof(vdev->name));
	vdev->v4l2_dev = &vidc->v4l2;
	vdev->fops = &vidc_fops;
	vdev->ioctl_ops = &vidc_ioctl_ops;
	vdev->lock = &vidc->video_lock;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	vdev->release = vidc_video_release;
	video_set_drvdata(vdev, vidc);
	kref_get(&vidc->ref);
	vidc->vdev = vdev;
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		vidc->vdev = NULL;
		video_device_release(vdev);
		vidc_put(vidc);
		goto unregister;
	}
	vdev = video_device_alloc();
	if (!vdev) {
		ret = -ENOMEM;
		goto unregister_encoder;
	}
	strscpy(vdev->name, "msm8960-vidc-decoder", sizeof(vdev->name));
	vdev->v4l2_dev = &vidc->v4l2;
	vdev->fops = &vidc_fops;
	vdev->ioctl_ops = &vidc_dec_ioctl_ops;
	vdev->lock = &vidc->video_lock;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	vdev->release = vidc_video_release;
	video_set_drvdata(vdev, vidc);
	kref_get(&vidc->ref);
	vidc->dec_vdev = vdev;
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		vidc->dec_vdev = NULL;
		video_device_release(vdev);
		vidc_put(vidc);
		goto unregister_encoder;
	}
	return 0;

unregister_encoder:
	video_unregister_device(vidc->vdev);
	vidc->vdev = NULL;
unregister:
	v4l2_device_unregister(&vidc->v4l2);
	return ret;
}

static void msm8960_vidc_remove(struct platform_device *pdev)
{
	struct msm8960_vidc *vidc = platform_get_drvdata(pdev);

	mutex_lock(&vidc->video_lock);
	WRITE_ONCE(vidc->removing, true);
	video_unregister_device(vidc->vdev);
	video_unregister_device(vidc->dec_vdev);
	v4l2_m2m_suspend(vidc->m2m_dev);
	mutex_lock(&vidc->lock);
	vidc_end_all(vidc);
	mutex_unlock(&vidc->lock);
	v4l2_device_unregister(&vidc->v4l2);
	mutex_unlock(&vidc->video_lock);
}

static int msm8960_vidc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct msm8960_vidc *vidc;
	struct iommu_domain *domain;
	dma_addr_t fw_addr;
	int ret;

	if (!dev->pm_domain)
		return dev_err_probe(dev, -ENODEV, "VIDC power domain required\n");

	vidc = kzalloc_obj(*vidc);
	if (!vidc)
		return -ENOMEM;
	vidc->dev = get_device(dev);
	kref_init(&vidc->ref);
	ret = devm_add_action_or_reset(dev, vidc_put, vidc);
	if (ret)
		return ret;
	mutex_init(&vidc->video_lock);
	mutex_init(&vidc->lock);
	INIT_LIST_HEAD(&vidc->sessions);
	platform_set_drvdata(pdev, vidc);
	vidc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(vidc->base))
		return PTR_ERR(vidc->base);
	vidc->core_clk = devm_clk_get(dev, "core");
	if (IS_ERR(vidc->core_clk))
		return dev_err_probe(dev, PTR_ERR(vidc->core_clk), "Cannot get core clock\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	/*
	 * Both codec ports must be attached to the IOMMU before firmware
	 * receives DMA addresses.
	 */
	domain = iommu_get_domain_for_dev(dev);
	if (!domain || !(domain->type & __IOMMU_DOMAIN_PAGING))
		return dev_err_probe(dev, -ENODEV, "No translating codec IOMMU domain\n");
	/* Foreign pictures must arrive in one piece. */
	vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));
	/* Before all other buffers, see struct msm8960_vidc. */
	vidc->fw = dmam_alloc_coherent(dev, VIDC_FW_SIZE + VIDC_FW_ALIGN, &vidc->fw_addr,
				       GFP_KERNEL);
	if (!vidc->fw)
		return -ENOMEM;
	/* Keep IOVA zero unused and satisfy the codec's 128 KiB alignment. */
	fw_addr = ALIGN(vidc->fw_addr + 1, VIDC_FW_ALIGN);
	vidc->fw += fw_addr - vidc->fw_addr;
	vidc->fw_addr = fw_addr;

	init_completion(&vidc->response);
	vidc->irq = platform_get_irq(pdev, 0);
	if (vidc->irq < 0)
		return vidc->irq;
	ret = devm_request_threaded_irq(dev, vidc->irq, NULL, vidc_irq_thread,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), vidc);
	if (ret)
		return ret;

	/*
	 * Platform attachment leaves the codec powered and in reset. Resume
	 * and idle it before a session changes the protected core clock.
	 */
	ret = pm_runtime_set_suspended(dev);
	if (ret)
		return ret;
	pm_runtime_set_autosuspend_delay(dev, VIDC_IDLE_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;
	ret = pm_runtime_put_sync_suspend(dev);
	if (ret < 0)
		return ret;
	/* Publish both nodes before open can use them. */
	mutex_lock(&vidc->video_lock);
	ret = vidc_video_register(vidc);
	if (ret)
		WRITE_ONCE(vidc->removing, true);
	mutex_unlock(&vidc->video_lock);
	return ret;
}

static const struct of_device_id msm8960_vidc_of_match[] = {
	{ .compatible = "qcom,apq8064-vidc" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm8960_vidc_of_match);

static const struct dev_pm_ops msm8960_vidc_pm_ops = {
	.prepare = vidc_pm_prepare,
	.complete = vidc_pm_complete,
	RUNTIME_PM_OPS(vidc_runtime_suspend, vidc_runtime_resume, NULL)
};

static struct platform_driver msm8960_vidc_driver = {
	.probe = msm8960_vidc_probe,
	.remove = msm8960_vidc_remove,
	.driver = {
		.name = "msm8960-vidc",
		.pm = pm_ptr(&msm8960_vidc_pm_ops),
		.of_match_table = msm8960_vidc_of_match,
	},
};
module_platform_driver(msm8960_vidc_driver);

MODULE_DESCRIPTION("Qualcomm APQ8064 VIDC H.264 encoder and decoder");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(VIDC_FIRMWARE);
MODULE_IMPORT_NS("DMA_BUF");
