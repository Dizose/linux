// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2013 Red Hat
 * Author: Rob Clark <robdclark@gmail.com>
 */

#include <drm/drm_print.h>
#include <drm/drm_vblank.h>

#include "msm_drv.h"
#include "msm_gpu.h"
#include "mdp4_kms.h"

/* Exact underrun count for measurements (the log line is ratelimited). */
static unsigned int mdp4_underruns;
module_param(mdp4_underruns, uint, 0444);
MODULE_PARM_DESC(mdp4_underruns, "MDP4 interface underruns since boot");

void mdp4_set_irqmask(struct mdp_kms *mdp_kms, uint32_t irqmask,
		uint32_t old_irqmask)
{
	mdp4_write(to_mdp4_kms(mdp_kms), REG_MDP4_INTR_CLEAR,
		irqmask ^ (irqmask & old_irqmask));
	mdp4_write(to_mdp4_kms(mdp_kms), REG_MDP4_INTR_ENABLE, irqmask);
}

static void mdp4_irq_error_handler(struct mdp_irq *irq, uint32_t irqstatus)
{
	struct mdp4_kms *mdp4_kms = container_of(irq, struct mdp4_kms, error_handler);
	struct msm_drm_private *priv = mdp4_kms->dev->dev_private;
	static DEFINE_RATELIMIT_STATE(rs, 5*HZ, 1);
	ktime_t now = ktime_get();
	extern bool dumpstate;

	if (irqstatus & MDP4_IRQ_PRIMARY_INTF_UDERRUN)
		WRITE_ONCE(mdp4_underruns, mdp4_underruns + 1);
	/*
	 * us before now: plane set change, commit start, flush, last vsync;
	 * then height/width of the VG1, VG2 and RGB1 layers, source > screen
	 */
	DRM_ERROR_RATELIMITED("errors: %08x gpu=%d planes=%x<%x changed=%lld begin=%lld flush=%lld vsync=%lld pending=%08x %08x>%08x %08x>%08x %08x>%08x\n",
			      irqstatus,
			      priv->gpu ? READ_ONCE(priv->gpu->active_submits) : -1,
			      mdp4_kms->diag.planes, mdp4_kms->diag.old_planes,
			      ktime_us_delta(now, mdp4_kms->diag.changed),
			      ktime_us_delta(now, mdp4_kms->diag.begin),
			      ktime_us_delta(now, mdp4_kms->diag.flush),
			      ktime_us_delta(now, mdp4_kms->diag.vsync),
			      mdp4_read(mdp4_kms, REG_MDP4_OVERLAY_FLUSH),
			      mdp4_read(mdp4_kms, REG_MDP4_PIPE_SRC_SIZE(VG1)),
			      mdp4_read(mdp4_kms, REG_MDP4_PIPE_DST_SIZE(VG1)),
			      mdp4_read(mdp4_kms, REG_MDP4_PIPE_SRC_SIZE(VG2)),
			      mdp4_read(mdp4_kms, REG_MDP4_PIPE_DST_SIZE(VG2)),
			      mdp4_read(mdp4_kms, REG_MDP4_PIPE_SRC_SIZE(RGB1)),
			      mdp4_read(mdp4_kms, REG_MDP4_PIPE_DST_SIZE(RGB1)));

	if (dumpstate && __ratelimit(&rs)) {
		struct drm_printer p = drm_info_printer(mdp4_kms->dev->dev);
		drm_state_dump(mdp4_kms->dev, &p);
	}
}

void mdp4_irq_preinstall(struct msm_kms *kms)
{
	struct mdp4_kms *mdp4_kms = to_mdp4_kms(to_mdp_kms(kms));
	mdp4_enable(mdp4_kms);
	mdp4_write(mdp4_kms, REG_MDP4_INTR_CLEAR, 0xffffffff);
	mdp4_write(mdp4_kms, REG_MDP4_INTR_ENABLE, 0x00000000);
	mdp4_disable(mdp4_kms);
}

int mdp4_irq_postinstall(struct msm_kms *kms)
{
	struct mdp_kms *mdp_kms = to_mdp_kms(kms);
	struct mdp4_kms *mdp4_kms = to_mdp4_kms(mdp_kms);
	struct mdp_irq *error_handler = &mdp4_kms->error_handler;

	error_handler->irq = mdp4_irq_error_handler;
	error_handler->irqmask = MDP4_IRQ_PRIMARY_INTF_UDERRUN |
			MDP4_IRQ_EXTERNAL_INTF_UDERRUN;

	mdp_irq_register(mdp_kms, error_handler);

	return 0;
}

void mdp4_irq_uninstall(struct msm_kms *kms)
{
	struct mdp4_kms *mdp4_kms = to_mdp4_kms(to_mdp_kms(kms));
	mdp4_enable(mdp4_kms);
	mdp4_write(mdp4_kms, REG_MDP4_INTR_ENABLE, 0x00000000);
	mdp4_disable(mdp4_kms);
}

irqreturn_t mdp4_irq(struct msm_kms *kms)
{
	struct mdp_kms *mdp_kms = to_mdp_kms(kms);
	struct mdp4_kms *mdp4_kms = to_mdp4_kms(mdp_kms);
	struct drm_device *dev = mdp4_kms->dev;
	struct drm_crtc *crtc;
	uint32_t status, enable;

	enable = mdp4_read(mdp4_kms, REG_MDP4_INTR_ENABLE);
	status = mdp4_read(mdp4_kms, REG_MDP4_INTR_STATUS) & enable;
	mdp4_write(mdp4_kms, REG_MDP4_INTR_CLEAR, status);

	VERB("status=%08x", status);

	mdp_dispatch_irqs(mdp_kms, status);

	drm_for_each_crtc(crtc, dev)
		if (status & mdp4_crtc_vblank(crtc)) {
			mdp4_kms->diag.vsync = ktime_get();
			drm_crtc_handle_vblank(crtc);
		}

	return IRQ_HANDLED;
}

int mdp4_enable_vblank(struct msm_kms *kms, struct drm_crtc *crtc)
{
	struct mdp4_kms *mdp4_kms = to_mdp4_kms(to_mdp_kms(kms));

	mdp4_enable(mdp4_kms);
	mdp_update_vblank_mask(to_mdp_kms(kms),
			mdp4_crtc_vblank(crtc), true);
	mdp4_disable(mdp4_kms);

	return 0;
}

void mdp4_disable_vblank(struct msm_kms *kms, struct drm_crtc *crtc)
{
	struct mdp4_kms *mdp4_kms = to_mdp4_kms(to_mdp_kms(kms));

	mdp4_enable(mdp4_kms);
	mdp_update_vblank_mask(to_mdp_kms(kms),
			mdp4_crtc_vblank(crtc), false);
	mdp4_disable(mdp4_kms);
}
