/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __DPU_PQ_PANEL_H__
#define __DPU_PQ_PANEL_H__

#include <linux/types.h>

/*
 * 10-bit panel codes for a 1024-entry PQ input. See dpu_pq_panel.c.
 * Expand with drm_color_lut_extract(..., 10) before programming the DSPP.
 */
extern const u16 dpu_pq_panel_code[1024];

#endif
