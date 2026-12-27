/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __DRM_PANEL_NOVATEK_NT36532_H__
#define __DRM_PANEL_NOVATEK_NT36532_H__

#include <linux/errno.h>
#include <linux/kconfig.h>

struct drm_connector;
struct drm_display_mode;
struct drm_panel;
struct mipi_dsi_device;

/* Submit one command set, not one DMA trigger per register. */
typedef int nt36532_write_set_fn(struct mipi_dsi_device *dsi,
				const u8 (*regs)[2], unsigned int count, bool lp);

#if IS_REACHABLE(CONFIG_DRM_PANEL_NOVATEK_NT36532)
bool nt36532_touch_wake_power(struct drm_panel *panel, bool hold);
void nt36532_connector_init(struct drm_panel *panel,
			    struct drm_connector *connector);
void nt36532_touch_watchdog(struct drm_panel *panel);
void nt36532_pen_set_present(struct drm_panel *panel, bool present);
void nt36532_require_reset(struct drm_panel *panel);
void nt36532_pre_kickoff(struct drm_panel *panel, nt36532_write_set_fn *write_set);
void nt36532_post_kickoff(struct drm_panel *panel, nt36532_write_set_fn *write_set);
void nt36532_commit_mode(struct drm_panel *panel,
			 const struct drm_display_mode *mode);
const struct drm_display_mode *
nt36532_pen_link_mode(struct drm_panel *panel,
		      const struct drm_display_mode *requested);
const struct drm_display_mode *
nt36532_link_mode(struct drm_panel *panel,
		  const struct drm_display_mode *requested);
unsigned int nt36532_vrr_min_fps(struct drm_panel *panel,
				 const struct drm_display_mode *mode);
#else
static inline bool nt36532_touch_wake_power(struct drm_panel *panel, bool hold)
{
	return false;
}

static inline void nt36532_connector_init(struct drm_panel *panel,
					  struct drm_connector *connector)
{
}

static inline void nt36532_touch_watchdog(struct drm_panel *panel)
{
}

static inline void nt36532_pen_set_present(struct drm_panel *panel, bool present)
{
}

static inline void nt36532_require_reset(struct drm_panel *panel)
{
}

static inline void nt36532_pre_kickoff(struct drm_panel *panel,
				       nt36532_write_set_fn *write_set)
{
}

static inline void nt36532_post_kickoff(struct drm_panel *panel,
					nt36532_write_set_fn *write_set)
{
}

static inline void nt36532_commit_mode(struct drm_panel *panel,
				       const struct drm_display_mode *mode)
{
}

static inline const struct drm_display_mode *
nt36532_pen_link_mode(struct drm_panel *panel,
		      const struct drm_display_mode *requested)
{
	return NULL;
}

static inline const struct drm_display_mode *
nt36532_link_mode(struct drm_panel *panel,
		  const struct drm_display_mode *requested)
{
	return NULL;
}

static inline unsigned int nt36532_vrr_min_fps(struct drm_panel *panel,
					       const struct drm_display_mode *mode)
{
	return 0;
}
#endif

#endif
