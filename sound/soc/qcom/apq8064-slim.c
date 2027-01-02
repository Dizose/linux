// SPDX-License-Identifier: GPL-2.0-only
/*
 * APQ8064 SLIMbus host PCM support.
 *
 * The Apps processor supplies PCM data through BAM manager ports when
 * audio is used without the downstream DSP stack. The SLIMbus framework
 * gives a 1:1 mapping between stream channels and controller ports.
 *
 * The WCD9310 IFC is always configured for the two RX slave ports
 * (channels 138/139), so the SLIM transport is always run stereo:
 * a mono PCM stream is replicated to both channels, a stereo stream is
 * de-interleaved and one channel is driven per port.
 *
 * Playback keeps two half-period DMA blocks queued per port. This covers
 * one ALSA period, leaving the other period for the producer to refill.
 * Capture is mono, from the codec's SLIM TX7 port. The DMA writes straight
 * into the PCM buffer, one period per descriptor.
 */

#include <linux/atomic.h>
#include <linux/dma-mapping.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/slimbus.h>
#include <linux/slimbus/qcom.h>
#include <linux/workqueue.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "apq8064-slim.h"

#define APQ8064_SLIM_SCH_L	138	/* RX1, SLIM port 10 */
#define APQ8064_SLIM_SCH_R	139	/* RX2, SLIM port 11 */
#define APQ8064_SLIM_SCH_TX	134	/* TX7, SLIM port 6 */

/* Playback uses the first two manager data ports. */
#define APQ8064_SLIM_PLAYBACK_PORT	0
#define APQ8064_SLIM_CAPTURE_PORT	2

struct apq8064_slim_runtime {
	struct snd_pcm_substream *substream;
	struct slim_controller *ctrl;
	struct slim_stream_runtime *stream;
	struct slim_stream_config config;
	struct device *dma_dev;
	struct work_struct period_work;
	struct work_struct elapsed_work;
	atomic_t pending[2];
	unsigned int channels[2];
	unsigned int nchannels;	/* PCM stream channel count (1 or 2) */
	unsigned int nports;	/* SLIM ports in use, one DMA channel each */
	unsigned int mgr_port;	/* first manager data port */
	bool capture;
	bool voice;
	unsigned int pos;
	unsigned int submit_pos; /* capture only */
	snd_pcm_uframes_t next_frame; /* playback cursor, wraps at ALSA boundary */
	unsigned int next_buf;	/* playback DMA ping-pong index */
	bool refill_pair;	/* delayed completion left one descriptor queued */
	unsigned int half_done;	/* playback halves since last full period */
	unsigned int period_bytes;
	unsigned int buffer_bytes;
	unsigned int ch_bytes;	/* per-channel bytes per DMA descriptor */
	dma_addr_t l_dma[2];
	dma_addr_t r_dma[2];
	void *l_virt[2];
	void *r_virt[2];
	int error;
	bool running;
	bool prepared;
	bool enabled;
};

/*
 * MDM9215 and Tabla exchange samples directly on SLIMbus. ALSA holds
 * the duplex session open and clocks the codec. There are no AP samples
 * and no BAM descriptors. Reserve TX7 exclusively against normal capture.
 */
static bool apq8064_voice_link(struct snd_soc_pcm_runtime *rtd)
{
	return !strcmp(rtd->dai_link->cpus[0].dai_name, APQ8064_VOICE_DAI);
}

static const struct snd_pcm_hardware apq8064_voice_hardware = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = 2,
	.period_bytes_min = 1920,
	.period_bytes_max = 3840,
	.periods_min = 2,
	.periods_max = 2,
	.buffer_bytes_max = 7680,
};

static int apq8064_voice_open(struct apq8064_slim_runtime *sr)
{
	struct snd_pcm_runtime *rt = sr->substream->runtime;
	unsigned int n = sr->capture ? 2 : 1;

	rt->hw = apq8064_voice_hardware;
	rt->hw.channels_min = rt->hw.channels_max = n;
	rt->hw.period_bytes_min = rt->hw.period_bytes_max = 1920 * n;
	rt->hw.buffer_bytes_max = 3840 * n;
	sr->channels[0] = sr->capture ? 134 : 143;
	if (sr->capture)
		sr->channels[1] = 135;
	sr->config.rate = 48000;
	sr->config.bps = 16;
	sr->config.ch_count = n;
	sr->config.chs = sr->channels;
	sr->config.port_mask = sr->capture ? BIT(6) | BIT(7) : BIT(15);
	sr->config.direction = sr->substream->stream;
	sr->config.mgr_port = SLIM_MGR_PORT_NONE;
	rt->private_data = sr;
	return 0;
}

static void apq8064_slim_dma_done(struct apq8064_slim_runtime *sr,
				  unsigned int ch)
{
	if (!READ_ONCE(sr->running))
		return;
	atomic_inc(&sr->pending[ch]);
	queue_work(system_highpri_wq, &sr->period_work);
}

static void apq8064_slim_dma_done_l(void *cookie)
{
	apq8064_slim_dma_done(cookie, 0);
}

static void apq8064_slim_dma_done_r(void *cookie)
{
	apq8064_slim_dma_done(cookie, 1);
}

/*
 * The application can start playback with only a single ALSA period
 * committed. Never copy the uncommitted part of a short write or tail.
 * Keep advancing through silence so a half period cannot stall draining.
 * Use the absolute ALSA frame cursor, not the modulo-buffer offset: that
 * distinguishes a full buffer from an empty one, even across a wrap.
 */
static void apq8064_slim_fill_block(struct apq8064_slim_runtime *sr,
				    unsigned int buf)
{
	struct snd_pcm_runtime *rt = sr->substream->runtime;
	snd_pcm_uframes_t appl = smp_load_acquire(&rt->control->appl_ptr);
	snd_pcm_uframes_t avail = 0;
	unsigned int frames = sr->ch_bytes / sizeof(s16);
	const s16 *src = (const s16 *)rt->dma_area;
	unsigned int index = sr->next_frame % rt->buffer_size;
	s16 *left = sr->l_virt[buf], *right = sr->r_virt[buf];
	unsigned int valid, i;

	if (appl < rt->boundary) {
		avail = appl >= sr->next_frame ? appl - sr->next_frame :
			rt->boundary - sr->next_frame + appl;
		/* The producer is behind this block, not a wrap ahead. */
		if (avail > rt->buffer_size)
			avail = 0;
	}
	valid = min_t(snd_pcm_uframes_t, avail, frames);
	for (i = 0; i < valid; i++) {
		unsigned int sample = index * sr->nchannels;

		left[i] = src[sample];
		right[i] = sr->nchannels == 1 ? left[i] : src[sample + 1];
		if (++index == rt->buffer_size)
			index = 0;
	}
	if (valid < frames) {
		memset(left + valid, 0, (frames - valid) * sizeof(*left));
		memset(right + valid, 0, (frames - valid) * sizeof(*right));
	}

	sr->next_buf ^= 1;
	sr->next_frame += frames;
	if (sr->next_frame >= rt->boundary)
		sr->next_frame -= rt->boundary;
}

static int apq8064_slim_submit(struct apq8064_slim_runtime *sr,
			      unsigned int offset)
{
	struct scatterlist sg;
	unsigned int buf;
	int ret;

	if (sr->capture) {
		sg_init_table(&sg, 1);
		sg_dma_address(&sg) = sr->substream->runtime->dma_addr + offset;
		sg_dma_len(&sg) = sr->period_bytes;
		return qcom_slim_port_xfer(sr->ctrl, sr->mgr_port, &sg, 1,
					   apq8064_slim_dma_done_l, sr);
	}

	buf = sr->next_buf;
	apq8064_slim_fill_block(sr, buf);

	sg_init_table(&sg, 1);
	sg_dma_address(&sg) = sr->l_dma[buf];
	sg_dma_len(&sg) = sr->ch_bytes;
	ret = qcom_slim_port_xfer(sr->ctrl, sr->mgr_port, &sg, 1,
				  apq8064_slim_dma_done_l, sr);
	if (ret)
		return ret;

	sg_init_table(&sg, 1);
	sg_dma_address(&sg) = sr->r_dma[buf];
	sg_dma_len(&sg) = sr->ch_bytes;
	return qcom_slim_port_xfer(sr->ctrl, sr->mgr_port + 1, &sg, 1,
				   apq8064_slim_dma_done_r, sr);
}

static void apq8064_slim_elapsed_work(struct work_struct *work)
{
	struct apq8064_slim_runtime *sr =
		container_of(work, struct apq8064_slim_runtime, elapsed_work);

	if (!READ_ONCE(sr->running))
		return;
	if (READ_ONCE(sr->error))
		snd_pcm_stop_xrun(sr->substream);
	else
		snd_pcm_period_elapsed(sr->substream);
}

/*
 * A delayed interrupt may retire both descriptors across an ALSA period
 * boundary. In that case the producer has not yet been notified that it
 * can refill the next period. Queue only its predecessor's final half,
 * then restore the pair when that half completes. The DMA queue never
 * waits for userspace, even for an incomplete final period.
 */
static unsigned int apq8064_slim_account(struct apq8064_slim_runtime *sr,
					unsigned int complete,
					unsigned int *refill)
{
	unsigned int halves = sr->half_done + complete;

	*refill = complete + sr->refill_pair;
	sr->refill_pair = (halves == 3);
	if (sr->refill_pair)
		*refill = 1;
	sr->half_done = halves % 2;
	return halves / 2;
}

static void apq8064_slim_period_work(struct work_struct *work)
{
	struct apq8064_slim_runtime *sr =
		container_of(work, struct apq8064_slim_runtime, period_work);
	unsigned int complete, periods, refill, pos;
	int i, ret;

	if (!READ_ONCE(sr->running))
		return;
	/* A period is complete once every port is done with it. */
	complete = atomic_read(&sr->pending[0]);
	for (i = 1; i < sr->nports; i++)
		complete = min_t(unsigned int, complete,
				 atomic_read(&sr->pending[i]));
	if (!complete)
		return;
	for (i = 0; i < sr->nports; i++)
		atomic_sub(complete, &sr->pending[i]);

	periods = complete;
	refill = complete;
	if (!sr->capture) {
		/* Never reuse a DMA slot until both ports finished its block. */
		if (complete + sr->refill_pair > ARRAY_SIZE(sr->l_dma)) {
			WRITE_ONCE(sr->error, -EPIPE);
			queue_work(system_highpri_wq, &sr->elapsed_work);
			return;
		}
		periods = apq8064_slim_account(sr, complete, &refill);
	}
	if (periods) {
		pos = (READ_ONCE(sr->pos) + periods * sr->period_bytes) %
			sr->buffer_bytes;
		WRITE_ONCE(sr->pos, pos);
	}

	/* Replenish DMA before an elapsed notification can take the PCM lock. */
	for (i = 0; i < refill; i++) {
		ret = apq8064_slim_submit(sr, sr->submit_pos);
		if (ret) {
			WRITE_ONCE(sr->error, ret);
			break;
		}
		if (sr->capture)
			sr->submit_pos = (sr->submit_pos + sr->period_bytes) %
						sr->buffer_bytes;
	}
	if (periods || READ_ONCE(sr->error))
		queue_work(system_highpri_wq, &sr->elapsed_work);
}

/* Called with the PCM stream lock held: never wait for elapsed_work here. */
static int apq8064_slim_stop(struct apq8064_slim_runtime *sr)
{
	unsigned int i;
	int ret = 0;

	if (sr->voice) {
		if (sr->prepared) {
			ret = slim_stream_unprepare(sr->stream);
			pm_runtime_put_autosuspend(sr->dma_dev);
		}
		sr->prepared = sr->enabled = false;
		return ret;
	}

	WRITE_ONCE(sr->running, false);
	cancel_work_sync(&sr->period_work);
	for (i = 0; i < sr->nports; i++)
		qcom_slim_port_disable_hw(sr->ctrl, sr->mgr_port + i);
	for (i = 0; i < sr->nports; i++)
		qcom_slim_port_xfer_stop(sr->ctrl, sr->mgr_port + i);
	/* A callback already in flight may have queued one last work item. */
	cancel_work_sync(&sr->period_work);
	cancel_work(&sr->elapsed_work);
	atomic_set(&sr->pending[0], 0);
	atomic_set(&sr->pending[1], 0);

	if (sr->prepared) {
		ret = slim_stream_unprepare(sr->stream);
		sr->prepared = false;
	}
	sr->enabled = false;
	return ret;
}

static int apq8064_slim_sync_stop(struct snd_soc_component *component,
				  struct snd_pcm_substream *substream)
{
	struct apq8064_slim_runtime *sr = substream->runtime->private_data;

	if (sr->voice)
		return 0;
	/* ALSA invokes sync_stop outside the stream lock. */
	cancel_work_sync(&sr->period_work);
	cancel_work_sync(&sr->elapsed_work);
	return 0;
}

static const struct snd_pcm_hardware apq8064_slim_hardware = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_BATCH | SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_MMAP_VALID,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = 2,
	/* Two ALSA periods, each split into two DMA descriptors per port. */
	.period_bytes_min = 32768,
	.period_bytes_max = 32768,
	.periods_min = 2,
	.periods_max = 2,
	.buffer_bytes_max = 65536,
};

static const struct snd_pcm_hardware apq8064_slim_capture_hardware = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_BATCH | SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_MMAP_VALID,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = 1,
	/* 43 to 171 ms, each in one BAM descriptor */
	.period_bytes_min = 4096,
	.period_bytes_max = 16384,
	.periods_min = 4,
	.periods_max = 16,
	.buffer_bytes_max = 65536,
};

static int apq8064_slim_open(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *codec = snd_soc_rtd_to_codec(rtd, 0);
	struct slim_device *sdev = to_slim_device(codec->dev);
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct apq8064_slim_runtime *sr;
	struct snd_soc_pcm_runtime *other;
	bool voice = apq8064_voice_link(rtd);
	int ret;

	/* soc_pcm_open and soc_pcm_close hold the same card PCM mutex. */
	for_each_card_rtds(rtd->card, other) {
		if (voice != apq8064_voice_link(other) &&
		    snd_soc_dai_active(snd_soc_rtd_to_cpu(other, 0)))
			return -EBUSY;
	}

	sr = kzalloc_obj(*sr);
	if (!sr)
		return -ENOMEM;
	sr->substream = substream;
	sr->ctrl = sdev->ctrl;
	sr->dma_dev = sdev->dev.parent;
	sr->capture = substream->stream == SNDRV_PCM_STREAM_CAPTURE;
	sr->voice = voice;
	if (voice)
		return apq8064_voice_open(sr);
	if (sr->capture) {
		sr->channels[0] = APQ8064_SLIM_SCH_TX;
		sr->nports = 1;
		sr->mgr_port = APQ8064_SLIM_CAPTURE_PORT;
	} else {
		sr->channels[0] = APQ8064_SLIM_SCH_L;
		sr->channels[1] = APQ8064_SLIM_SCH_R;
		sr->nports = 2;
		sr->mgr_port = APQ8064_SLIM_PLAYBACK_PORT;
	}
	sr->nchannels = 1;
	INIT_WORK(&sr->period_work, apq8064_slim_period_work);
	INIT_WORK(&sr->elapsed_work, apq8064_slim_elapsed_work);
	atomic_set(&sr->pending[0], 0);
	atomic_set(&sr->pending[1], 0);

	runtime->hw = sr->capture ? apq8064_slim_capture_hardware :
				    apq8064_slim_hardware;
	ret = snd_pcm_hw_constraint_integer(runtime, SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret >= 0)
		/* The manager port moves data in 8 byte bursts. */
		ret = snd_pcm_hw_constraint_step(runtime, 0,
						 SNDRV_PCM_HW_PARAM_PERIOD_BYTES,
						 8);
	if (ret < 0) {
		kfree(sr);
		return ret;
	}
	runtime->private_data = sr;
	return 0;
}

static void apq8064_slim_free_bufs(struct apq8064_slim_runtime *sr)
{
	int i;

	for (i = 0; i < 2; i++) {
		if (sr->l_virt[i]) {
			dma_free_coherent(sr->dma_dev, sr->ch_bytes,
					  sr->l_virt[i], sr->l_dma[i]);
			sr->l_virt[i] = NULL;
		}
		if (sr->r_virt[i]) {
			dma_free_coherent(sr->dma_dev, sr->ch_bytes,
					  sr->r_virt[i], sr->r_dma[i]);
			sr->r_virt[i] = NULL;
		}
	}
}

static int apq8064_slim_close(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream)
{
	struct apq8064_slim_runtime *sr = substream->runtime->private_data;

	apq8064_slim_stop(sr);
	apq8064_slim_sync_stop(component, substream);
	if (sr->stream)
		slim_stream_free(sr->stream);
	sr->stream = NULL;
	apq8064_slim_free_bufs(sr);
	substream->runtime->private_data = NULL;
	kfree(sr);
	return 0;
}

static int apq8064_slim_hw_params(struct snd_soc_component *component,
				  struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct slim_device *sdev = to_slim_device(snd_soc_rtd_to_codec(rtd, 0)->dev);
	struct apq8064_slim_runtime *sr = substream->runtime->private_data;
	size_t buf_size;
	int i, ret;

	if (sr->stream)
		return -EBUSY;
	if (sr->voice) {
		sr->stream = slim_stream_allocate(sdev, sr->capture ?
						  "mdm-tx" : "mdm-rx");
		if (IS_ERR(sr->stream)) {
			ret = PTR_ERR(sr->stream);
			sr->stream = NULL;
			return ret;
		}
		return 0;
	}
	sr->nchannels = params_channels(params);
	sr->period_bytes = params_period_bytes(params);
	sr->buffer_bytes = params_buffer_bytes(params);
	sr->ch_bytes = sr->period_bytes / sr->nchannels;
	sr->config.rate = params_rate(params);
	sr->config.bps = params_width(params);
	/* The WCD9310 IFC always runs both RX slave ports. */
	sr->config.ch_count = sr->nports;
	sr->config.chs = sr->channels;
	sr->config.port_mask = sr->capture ? BIT(6) : BIT(10) | BIT(11);
	sr->config.direction = substream->stream;
	sr->config.mgr_port = sr->mgr_port;

	if (sr->capture) {
		sr->stream = slim_stream_allocate(sdev, "apq8064-capture");
		if (IS_ERR(sr->stream)) {
			ret = PTR_ERR(sr->stream);
			sr->stream = NULL;
			return ret;
		}
		return 0;
	}

	/* Keep the public ALSA geometry unchanged for mono and stereo. */
	if ((sr->nchannels != 1 && sr->nchannels != 2) ||
	    sr->buffer_bytes != 2 * sr->period_bytes || sr->ch_bytes % 16)
		return -EINVAL;
	sr->ch_bytes /= 2;
	buf_size = sr->ch_bytes;
	for (i = 0; i < 2; i++) {
		sr->l_virt[i] = dma_alloc_coherent(sr->dma_dev,
						  buf_size,
						  &sr->l_dma[i],
						  GFP_KERNEL);
		if (!sr->l_virt[i]) {
			ret = -ENOMEM;
			goto free_bufs;
		}
		sr->r_virt[i] = dma_alloc_coherent(sr->dma_dev,
						  buf_size,
						  &sr->r_dma[i],
						  GFP_KERNEL);
		if (!sr->r_virt[i]) {
			ret = -ENOMEM;
			goto free_bufs;
		}
	}

	sr->stream = slim_stream_allocate(sdev, "apq8064-playback");
	if (IS_ERR(sr->stream)) {
		ret = PTR_ERR(sr->stream);
		sr->stream = NULL;
		goto free_bufs;
	}
	snd_pcm_set_runtime_buffer(substream, &substream->dma_buffer);
	return 0;

free_bufs:
	apq8064_slim_free_bufs(sr);
	return ret;
}

static int apq8064_slim_hw_free(struct snd_soc_component *component,
				struct snd_pcm_substream *substream)
{
	struct apq8064_slim_runtime *sr = substream->runtime->private_data;
	int ret;

	ret = apq8064_slim_stop(sr);
	apq8064_slim_sync_stop(component, substream);
	if (sr->stream) {
		slim_stream_free(sr->stream);
		sr->stream = NULL;
	}
	apq8064_slim_free_bufs(sr);
	if (!sr->capture && !sr->voice)
		snd_pcm_set_runtime_buffer(substream, NULL);
	return ret;
}

static int apq8064_slim_prepare(struct snd_soc_component *component,
				struct snd_pcm_substream *substream)
{
	struct apq8064_slim_runtime *sr = substream->runtime->private_data;
	int ret;

	if (!sr->stream)
		return -EINVAL;
	if (sr->prepared) {
		ret = apq8064_slim_stop(sr);
		if (ret)
			return ret;
	}
	if (sr->voice) {
		/* No BAM allocation to hold the controller awake for us. */
		ret = pm_runtime_resume_and_get(sr->dma_dev);
		if (ret < 0)
			return ret;
	}
	ret = slim_stream_prepare(sr->stream, &sr->config);
	if (ret) {
		if (sr->voice)
			pm_runtime_put_autosuspend(sr->dma_dev);
		return ret;
	}
	sr->prepared = true;
	return 0;
}

static int apq8064_slim_trigger(struct snd_soc_component *component,
				struct snd_pcm_substream *substream, int cmd)
{
	struct apq8064_slim_runtime *sr = substream->runtime->private_data;
	unsigned int offset, i;
	int ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		if (!sr->prepared)
			return -EINVAL;
		if (sr->enabled)
			return 0;
		if (sr->voice) {
			ret = slim_stream_enable(sr->stream);
			if (ret)
				goto stop;
			sr->enabled = true;
			return 0;
		}
		WRITE_ONCE(sr->pos, 0);
		if (!sr->capture) {
			struct snd_pcm_runtime *rt = substream->runtime;

			if (!rt->dma_area || !rt->buffer_size ||
			    rt->boundary < 2 * rt->buffer_size ||
			    frames_to_bytes(rt, rt->buffer_size) != sr->buffer_bytes)
				return -EINVAL;
			sr->next_frame = READ_ONCE(rt->status->hw_ptr);
			if (sr->next_frame >= rt->boundary)
				return -EINVAL;
			sr->half_done = 0;
			sr->refill_pair = false;
			sr->next_buf = 0;
			WRITE_ONCE(sr->pos, frames_to_bytes(rt,
				   sr->next_frame % rt->buffer_size));
		}
		WRITE_ONCE(sr->error, 0);
		sr->submit_pos = 0;
		atomic_set(&sr->pending[0], 0);
		atomic_set(&sr->pending[1], 0);
		WRITE_ONCE(sr->running, true);

		/*
		 * Capture queues the entire ring. Playback queues exactly two
		 * blocks (one ALSA period) and uses its own frame cursor.
		 */
		for (offset = 0; offset < sr->buffer_bytes;
		     offset += sr->period_bytes) {
			ret = apq8064_slim_submit(sr, offset);
			if (ret)
				goto stop;
		}
		for (i = 0; i < sr->nports; i++) {
			ret = qcom_slim_port_enable_hw(sr->ctrl,
						       sr->mgr_port + i);
			if (ret)
				goto stop;
		}
		ret = slim_stream_enable(sr->stream);
		if (ret)
			goto stop;
		sr->enabled = true;
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		return apq8064_slim_stop(sr);
	default:
		return -EINVAL;
	}

stop:
	apq8064_slim_stop(sr);
	return ret;
}

static snd_pcm_uframes_t
apq8064_slim_pointer(struct snd_soc_component *component,
		     struct snd_pcm_substream *substream)
{
	struct apq8064_slim_runtime *sr = substream->runtime->private_data;

	return bytes_to_frames(substream->runtime, READ_ONCE(sr->pos));
}

static int apq8064_slim_mmap(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream,
			     struct vm_area_struct *vma)
{
	return snd_pcm_lib_default_mmap(substream, vma);
}

static int apq8064_slim_pcm_new(struct snd_soc_component *component,
				struct snd_soc_pcm_runtime *rtd)
{
	struct slim_device *sdev = to_slim_device(snd_soc_rtd_to_codec(rtd, 0)->dev);

	if (apq8064_voice_link(rtd))
		return snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_VMALLOC,
						      NULL, 7680, 7680);
	return snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV,
					      sdev->dev.parent, 65536, 65536);
}

const struct snd_soc_component_driver apq8064_slim_component = {
	.name = "apq8064-slim-pcm",
	.open = apq8064_slim_open,
	.close = apq8064_slim_close,
	.hw_params = apq8064_slim_hw_params,
	.hw_free = apq8064_slim_hw_free,
	.prepare = apq8064_slim_prepare,
	.trigger = apq8064_slim_trigger,
	.sync_stop = apq8064_slim_sync_stop,
	.pointer = apq8064_slim_pointer,
	.mmap = apq8064_slim_mmap,
	.pcm_new = apq8064_slim_pcm_new,
};

struct snd_soc_dai_driver apq8064_slim_dais[APQ8064_SLIM_NUM_DAIS] = {
	{
		.name = "apq8064-slim",
		.playback = {
			.stream_name = "CPU Playback",
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 2,
		},
	},
	{
		.name = "apq8064-slim-capture",
		.capture = {
			.stream_name = "CPU Capture",
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 1,
		},
	},
	{
		.name = APQ8064_VOICE_DAI,
		.playback = {
			.stream_name = "CPU Voice Playback",
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 1,
		},
		.capture = {
			.stream_name = "CPU Voice Capture",
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 2,
			.channels_max = 2,
		},
	},
};
