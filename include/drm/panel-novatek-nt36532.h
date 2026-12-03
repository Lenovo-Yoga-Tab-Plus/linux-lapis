/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __DRM_PANEL_NOVATEK_NT36532_H__
#define __DRM_PANEL_NOVATEK_NT36532_H__

#include <linux/kconfig.h>

struct drm_display_mode;
struct drm_panel;

#if IS_REACHABLE(CONFIG_DRM_PANEL_NOVATEK_NT36532)
void nt36532_pen_set_present(struct drm_panel *panel, bool present);
const struct drm_display_mode *
nt36532_pen_link_mode(struct drm_panel *panel,
		      const struct drm_display_mode *requested);
#else
static inline void nt36532_pen_set_present(struct drm_panel *panel, bool present)
{
}

static inline const struct drm_display_mode *
nt36532_pen_link_mode(struct drm_panel *panel,
		      const struct drm_display_mode *requested)
{
	return NULL;
}
#endif

#endif
