// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/math64.h>
#include <linux/moduleparam.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <media/v4l2-mem2mem.h>

#include "iris_buffer.h"
#include "iris_instance.h"
#include "iris_power.h"
#include "iris_resources.h"
#include "iris_vpu_common.h"

static unsigned int dec_headroom_pct = 150;
module_param(dec_headroom_pct, uint, 0644);
MODULE_PARM_DESC(dec_headroom_pct,
		 "Decoder clock headroom percentage when the measured frame rate is above 30 (100 disables; default 150)");

static unsigned int dec_highres_floor_mhz = 300;
module_param(dec_highres_floor_mhz, uint, 0644);
MODULE_PARM_DESC(dec_highres_floor_mhz,
		 "Minimum decoder VPU clock in MHz above dec_highres_min_mbpf (0 disables; default 300)");

static unsigned int dec_highres_min_mbpf = 8160;
module_param(dec_highres_min_mbpf, uint, 0644);
MODULE_PARM_DESC(dec_highres_min_mbpf,
		 "Macroblocks-per-frame threshold for the decoder clock floor (default 8160, above 1080p)");

static u32 iris_calc_bw(struct iris_inst *inst, struct icc_vote_data *data)
{
	const struct bw_info *bw_tbl = NULL;
	struct iris_core *core = inst->core;
	u32 num_rows, i, mbs, mbps;
	u32 icc_bw = 0;

	mbs = DIV_ROUND_UP(data->height, 16) * DIV_ROUND_UP(data->width, 16);
	mbps = mbs * data->fps;
	if (mbps == 0)
		goto exit;

	bw_tbl = core->iris_platform_data->bw_tbl_dec;
	num_rows = core->iris_platform_data->bw_tbl_dec_size;

	for (i = 0; i < num_rows; i++) {
		if (i != 0 && mbps > bw_tbl[i].mbs_per_sec)
			break;

		icc_bw = bw_tbl[i].bw_ddr;
	}

exit:
	return icc_bw;
}

static int iris_set_interconnects(struct iris_inst *inst)
{
	struct iris_core *core = inst->core;
	struct iris_inst *instance;
	u64 total_bw_ddr = 0;
	int ret;

	mutex_lock(&core->lock);
	list_for_each_entry(instance, &core->instances, list) {
		if (!instance->max_input_data_size)
			continue;

		total_bw_ddr += instance->power.icc_bw;
	}

	ret = iris_set_icc_bw(core, total_bw_ddr);

	mutex_unlock(&core->lock);

	return ret;
}

static int iris_vote_interconnects(struct iris_inst *inst)
{
	struct icc_vote_data *vote_data = &inst->icc_data;
	struct v4l2_format *inp_f = inst->fmt_src;

	vote_data->width = inp_f->fmt.pix_mp.width;
	vote_data->height = inp_f->fmt.pix_mp.height;
	/*
	 * frame_rate starts at MAXIMUM_FPS until a second of buffers has been
	 * measured. Vote that sentinel as 30fps so the first second does not
	 * request a 480fps DDR bandwidth.
	 */
	vote_data->fps = inst->frame_rate > DEFAULT_FPS &&
			 inst->frame_rate < MAXIMUM_FPS ?
			 inst->frame_rate : DEFAULT_FPS;

	inst->power.icc_bw = iris_calc_bw(inst, vote_data);

	return iris_set_interconnects(inst);
}

static int iris_set_clocks(struct iris_inst *inst)
{
	struct iris_core *core = inst->core;
	struct iris_inst *instance;
	u64 freq = 0;
	int ret;

	mutex_lock(&core->lock);
	list_for_each_entry(instance, &core->instances, list) {
		if (!instance->max_input_data_size)
			continue;

		freq += instance->power.min_freq;
	}

	core->power.clk_freq = freq;
	ret = iris_opp_set_rate(core->dev, freq);
	mutex_unlock(&core->lock);

	return ret;
}

static int iris_scale_clocks(struct iris_inst *inst)
{
	const struct vpu_ops *vpu_ops = inst->core->iris_platform_data->vpu_ops;
	struct v4l2_m2m_ctx *m2m_ctx = inst->m2m_ctx;
	struct v4l2_m2m_buffer *buffer, *n;
	struct iris_buffer *buf;
	size_t data_size = 0;

	v4l2_m2m_for_each_src_buf_safe(m2m_ctx, buffer, n) {
		buf = to_iris_buffer(&buffer->vb);
		data_size = max(data_size, buf->data_size);
	}

	inst->max_input_data_size = data_size;
	if (!inst->max_input_data_size)
		return 0;

	inst->power.min_freq = vpu_ops->calc_freq(inst, inst->max_input_data_size);

	/*
	 * Decoder headroom sits on top of calc_freq(). The unmeasured sentinel
	 * is MAXIMUM_FPS, and calc_freq() already scales with that, so the
	 * percentage is applied only after a real measurement below the cap.
	 * The high-resolution floor still applies immediately: a 4K stream
	 * that has not yet reported a rate otherwise stays on the low OPP.
	 */
	if (inst->domain == DECODER) {
		u32 mbpf = DIV_ROUND_UP(inst->fmt_src->fmt.pix_mp.height, 16) *
			   DIV_ROUND_UP(inst->fmt_src->fmt.pix_mp.width, 16);
		unsigned int headroom = READ_ONCE(dec_headroom_pct);
		unsigned int floor_mhz = READ_ONCE(dec_highres_floor_mhz);
		unsigned int min_mbpf = READ_ONCE(dec_highres_min_mbpf);

		if (inst->frame_rate > DEFAULT_FPS &&
		    inst->frame_rate < MAXIMUM_FPS &&
		    headroom > 100)
			inst->power.min_freq = div_u64(inst->power.min_freq * headroom, 100);
		if (floor_mhz && mbpf > min_mbpf)
			inst->power.min_freq = max_t(u64, inst->power.min_freq,
						     (u64)floor_mhz * 1000000ULL);
	}

	return iris_set_clocks(inst);
}

int iris_scale_power(struct iris_inst *inst)
{
	struct iris_core *core = inst->core;
	int ret;

	if (pm_runtime_suspended(core->dev)) {
		ret = pm_runtime_resume_and_get(core->dev);
		if (ret < 0)
			return ret;

		pm_runtime_put_autosuspend(core->dev);
	}

	ret = iris_scale_clocks(inst);
	if (ret)
		return ret;

	return iris_vote_interconnects(inst);
}
