// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>
/*
 * Novatek NT36532E no-flash SPI touchscreen/pen driver.
 * Standalone mainline-style port; no Oplus touchpanel framework dependency.
 */
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/spi/spi.h>
#include <linux/workqueue.h>
#include <drm/drm_panel.h>
#include <drm/panel-novatek-nt36532.h>

#define NVT_MAX_TOUCHES 10
#define NVT_POINT_DATA_LEN 120
#define NVT_POINT_CSUM_INDEX 65
#define NVT_PEN_DATA_OFFSET 66
#define NVT_PEN_DATA_LEN 14
#define NVT_XFER_LEN 4096
#define NVT_MAX_PARTITIONS 64
#define NVT_SECTOR_SIZE 4096

#define NVT_EVENT_BUF_ADDR 0x125800
#define NVT_CHIP_VER_TRIM_ADDR 0x1fb104
#define NVT_SWRST_SIF_ADDR 0x1fb43e
#define NVT_ENB_CASC_ADDR 0x1fb12c
#define NVT_BOOT_RDY_ADDR 0x1fb50d
#define NVT_TX_AUTO_COPY_EN 0x1fc925
#define NVT_ILM_LENGTH_ADDR 0x1fb518
#define NVT_DLM_LENGTH_ADDR 0x1fb530
#define NVT_ILM_DES_ADDR 0x1fb528
#define NVT_DLM_DES_ADDR 0x1fb52c
#define NVT_G_ILM_CSUM_ADDR 0x1fb500
#define NVT_G_DLM_CSUM_ADDR 0x1fb504
#define NVT_EVENT_HOST_CMD 0x50
#define NVT_EVENT_RESET_COMPLETE 0x60
#define NVT_EVENT_FWINFO 0x78
#define NVT_EVENTBUF_PROT_HIGH_RESO 0xf1
#define NVT_RESET_STATE_INIT 0xa0
#define NVT_RESET_STATE_MAX 0xaf
#define NVT_CMD_SLEEP 0x11
#define NVT_CMD_GESTURE 0x13
#define NVT_DOUBLE_TAP 15
#define NVT_EXT_CMD 0x7f
#define NVT_CMD_SUPPORT_PEN 0x7b
/* Lenovo NT36XXX extended commands. 0x7C is the pen uplink, not the vibrator. */
#define NVT_CMD_GAME_MODE 0x79
#define NVT_CMD_PEN_ID 0x7a
#define NVT_CMD_PEN_UPLINK 0x7c
#define NVT_EXT_EDGE_GRID 0x01
#define NVT_PEN_VIBRATOR_ON 0x16
#define NVT_PEN_VIBRATOR_OFF 0x17
/* Firmware status packets: byte 1 carries ID 30, byte 2 the function page. */
#define NVT_DATA_PROTOCOL 30
#define NVT_FUNCPAGE_STYLUS 5
#define NVT_STYLUS_LEAVE 0
#define NVT_STYLUS_DETECT 1
#define NVT_STYLUS_ENTER 2

struct nvt_partition {
	u32 bin, sram, size, crc;
};

struct nt36532e {
	struct spi_device *spi;
	struct gpio_desc *reset_gpio;
	struct input_dev *input, *pen;
	struct touchscreen_properties prop, pen_prop;
	struct mutex lock;
	struct drm_panel_follower panel_follower;
	struct work_struct resume_work;
	struct work_struct pen_rate_work;
	struct delayed_work pen_detect_work;
	bool pen_wants_rate;
	bool pen_detect_pending;
	const struct firmware *fw;
	bool panel_ready, suspended, detected;
	u64 starts, start_failures, stops;
	int start_error, sleep_error;
	const char *fw_name;
	u32 max_x, max_y, max_pressure;
	u32 pen_max_pressure, pen_max_tilt, pen_x_mm, pen_y_mm;
	bool pen_support, high_res, cascade;
	bool irq_enabled;
	bool gesture_armed, gesture_pending;
	u64 double_taps, gesture_irqs;
	u8 gesture_reply, gesture_id;
	u8 fw_version, event_protocol;
	u8 last_event[NVT_POINT_DATA_LEN + 1];
	u8 pen_hit[NVT_POINT_DATA_LEN + 1];
	bool pen_hit_valid;
	u8 active_hdr[16];
	u64 irq_count, event_reads, touch_frames, touch_contacts;
	u64 watchdog_resets;
	u8 watchdog_reports;
	u64 spi_errors, checksum_errors, out_of_range, boot_events;
	u64 pen_packets, pen_reports, pen_checksum_errors, pen_out_of_range;
	u64 pen_unknown_formats;
	u64 stylus_detects, stylus_enters, stylus_leaves;
	int fw_pen_state;
	u16 pen_x, pen_y, pen_pressure, pen_distance;
	u8 pen_format, pen_buttons;
	bool pen_in_range, pen_contact;
	int pen_scan_type, pen_command_error;
	int pen_vibrator, pen_vibrator_error;
	u8 pen_uplink, game_mode;
	u8 panel_direction;
	u8 edge_deg, edge_dir;
	u16 edge_y1, edge_y2;
	u8 pen_id[9];
	bool pen_id_valid;
	int last_error;
	u8 *tx, *rx;
	size_t xfer_size;
};

static void nvt_hw_reset(struct nt36532e *ts)
{
	if (!ts->reset_gpio)
		return;

	/* reset-gpios is active-low: logical 1 asserts reset. */
	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(20);
}

static u32 nvt_le32(const u8 *p)
{
	return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) |
	       ((u32)p[3] << 24);
}

static int nvt_spi_write(struct nt36532e *ts, const u8 *src, size_t len)
{
	if (!len || len > ts->xfer_size)
		return -EINVAL;
	memcpy(ts->tx, src, len);
	ts->tx[0] |= 0x80;
	return spi_write(ts->spi, ts->tx, len);
}

static int nvt_spi_read(struct nt36532e *ts, u8 *buf, size_t len)
{
	struct spi_transfer xfer = {};
	int ret;

	if (len < 2 || len + 1 > ts->xfer_size)
		return -EINVAL;
	memset(ts->tx, 0, len + 1);
	memset(ts->rx, 0, len + 1);
	memcpy(ts->tx, buf, len);
	ts->tx[0] &= 0x7f;
	xfer.tx_buf = ts->tx;
	xfer.rx_buf = ts->rx;
	xfer.len = len + 1;
	ret = spi_sync_transfer(ts->spi, &xfer, 1);
	if (!ret)
		memcpy(buf + 1, ts->rx + 2, len - 1);
	return ret;
}

static int nvt_set_page(struct nt36532e *ts, u32 addr)
{
	u8 b[3] = { 0xff, (addr >> 15) & 0xff, (addr >> 7) & 0xff };

	return nvt_spi_write(ts, b, sizeof(b));
}

static int nvt_write_addr(struct nt36532e *ts, u32 addr, u8 val)
{
	u8 b[2] = { addr & 0x7f, val };
	int ret = nvt_set_page(ts, addr);

	return ret ? ret : nvt_spi_write(ts, b, sizeof(b));
}

static int nvt_read_addr(struct nt36532e *ts, u32 addr, u8 *val)
{
	u8 b[2] = { addr & 0x7f, 0 };
	int ret = nvt_set_page(ts, addr);

	if (!ret)
		ret = nvt_spi_read(ts, b, sizeof(b));
	if (!ret)
		*val = b[1];
	return ret;
}

static int nvt_detect(struct nt36532e *ts)
{
	u8 id[7] = {}, casc;
	int try, ret;

	for (try = 0; try < 5; try++) {
		ret = nvt_write_addr(ts, NVT_SWRST_SIF_ADDR, 0x69);
		if (ret)
			continue;
		usleep_range(5000, 6000);
		ret = nvt_set_page(ts, NVT_CHIP_VER_TRIM_ADDR);
		if (ret)
			continue;
		id[0] = NVT_CHIP_VER_TRIM_ADDR & 0x7f;
		ret = nvt_spi_write(ts, id, sizeof(id));
		if (ret)
			continue;
		memset(id, 0, sizeof(id));
		id[0] = NVT_CHIP_VER_TRIM_ADDR & 0x7f;
		ret = nvt_spi_read(ts, id, sizeof(id));
		if (!ret && id[4] == 0x32 && id[5] == 0x65 && id[6] == 0x03)
			break;
		usleep_range(10000, 11000);
	}
	if (try == 5)
		return dev_err_probe(&ts->spi->dev, -ENODEV,
				     "NT36532E trim ID not found\n");
	ret = nvt_read_addr(ts, NVT_ENB_CASC_ADDR, &casc);
	if (ret)
		return ret;
	ts->cascade = !(casc & BIT(0));
	dev_info(&ts->spi->dev, "NT36532E %s detected\n",
		 ts->cascade ? "cascade" : "single");
	return 0;
}

static int nvt_fw_needed_size(const struct firmware *fw, size_t *needed)
{
	int s;

	for (s = fw->size / NVT_SECTOR_SIZE; s > 0; s--) {
		size_t off = s * NVT_SECTOR_SIZE - 3;

		if (!memcmp(fw->data + off, "NVT", 3) ||
		    !memcmp(fw->data + off, "MOD", 3)) {
			*needed = s * NVT_SECTOR_SIZE;
			return 0;
		}
	}
	return -EINVAL;
}

static int nvt_parse_fw(const struct firmware *fw, struct nvt_partition **out,
			unsigned int *out_count, bool *second_header)
{
	struct nvt_partition *p;
	u32 end, pos;
	unsigned int info = 0, overlay = 0, count, i;
	bool second, found_header = false;

	if (fw->size < 0x40)
		return -EINVAL;
	end = nvt_le32(fw->data);
	if (end < 0x30 || end > fw->size)
		return -EINVAL;
	second = !!(fw->data[0x20] & BIT(1));
	*second_header = second;
	if (second) {
		for (pos = 0x30; pos < end / 2; pos += 0x10)
			info++;
		info++;
	} else {
		for (pos = 0x30; pos < end; pos += 0x10)
			info++;
	}
	if (fw->data[0x28] & BIT(4))
		overlay = fw->data[0x28] & 0x0f;
	count = 2 + info + overlay;
	if (count > NVT_MAX_PARTITIONS)
		return -EINVAL;
	p = kcalloc(count, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	for (i = 0; i < 2; i++) {
		p[i].bin = nvt_le32(fw->data + i * 12);
		p[i].sram = nvt_le32(fw->data + i * 12 + 4);
		p[i].size = nvt_le32(fw->data + i * 12 + 8);
		p[i].crc = nvt_le32(fw->data + 0x18 + i * 4);
	}
	for (i = 0; i < info; i++) {
		unsigned int n = i + 2;
		u64 off = found_header && second ? (u64)end - 0x10 : 0x30 + (u64)i * 0x10;

		if (off + 0x10 > fw->size)
			goto bad;
		p[n].sram = nvt_le32(fw->data + off);
		p[n].size = nvt_le32(fw->data + off + 4);
		p[n].bin = nvt_le32(fw->data + off + 8);
		p[n].crc = nvt_le32(fw->data + off + 12);
		if (p[n].bin < end && p[n].size)
			found_header = true;
	}
	for (i = 0; i < overlay; i++) {
		unsigned int n = 2 + info + i;
		u64 off = (u64)p[1].bin + (u64)i * 0x10;

		if (off + 0x10 > fw->size)
			goto bad;
		p[n].sram = nvt_le32(fw->data + off);
		p[n].size = nvt_le32(fw->data + off + 4);
		p[n].bin = nvt_le32(fw->data + off + 8);
		p[n].crc = nvt_le32(fw->data + off + 12);
	}
	for (i = 0; i < count; i++)
		if (p[i].size && (u64)p[i].bin + p[i].size >= fw->size)
			goto bad;
	*out = p;
	*out_count = count;
	return 0;
bad:
	kfree(p);
	return -EINVAL;
}

static int nvt_write_sram(struct nt36532e *ts, const u8 *fw, u32 sram,
			  u32 bytes, u32 bin)
{
	int ret;

	while (bytes) {
		u32 len = min_t(u32, bytes, NVT_XFER_LEN);

		ret = nvt_set_page(ts, sram);
		if (ret)
			return ret;
		ts->tx[0] = (sram & 0x7f) | 0x80;
		memcpy(ts->tx + 1, fw + bin, len);
		ret = spi_write(ts->spi, ts->tx, len + 1);
		if (ret)
			return ret;
		sram += len;
		bin += len;
		bytes -= len;
	}
	return 0;
}

static int nvt_crc_bank(struct nt36532e *ts, u32 des, u32 sram, u32 length,
			u32 size, u32 golden, u32 crc)
{
	u8 b[5];
	int ret = nvt_set_page(ts, des);

	if (ret)
		return ret;
	b[0] = des & 0x7f;
	b[1] = sram;
	b[2] = sram >> 8;
	b[3] = sram >> 16;
	ret = nvt_spi_write(ts, b, 4);
	if (ret)
		return ret;
	b[0] = length & 0x7f;
	b[1] = size;
	b[2] = size >> 8;
	b[3] = size >> 16;
	ret = nvt_spi_write(ts, b, 4);
	if (ret)
		return ret;
	b[0] = golden & 0x7f;
	b[1] = crc;
	b[2] = crc >> 8;
	b[3] = crc >> 16;
	b[4] = crc >> 24;
	return nvt_spi_write(ts, b, 5);
}

static int nvt_wait_auto_copy(struct nt36532e *ts)
{
	u8 v;
	int i, ret;

	for (i = 0; i < 200; i++) {
		ret = nvt_read_addr(ts, NVT_TX_AUTO_COPY_EN, &v);
		if (ret)
			return ret;
		if (!v)
			return 0;
		usleep_range(1000, 2000);
	}
	dev_warn(&ts->spi->dev, "cascade auto-copy timeout: status=%02x\n", v);
	return -ETIMEDOUT;
}

static int nvt_fw_crc_enable(struct nt36532e *ts)
{
	u8 b[2];
	int ret = nvt_set_page(ts, NVT_EVENT_BUF_ADDR);

	if (ret)
		return ret;
	b[0] = NVT_EVENT_RESET_COMPLETE;
	b[1] = 0;
	ret = nvt_spi_write(ts, b, 2);
	if (ret)
		return ret;
	b[0] = NVT_EVENT_HOST_CMD;
	b[1] = 0xae;
	return nvt_spi_write(ts, b, 2);
}

static int nvt_wait_reset(struct nt36532e *ts)
{
	u8 b[6];
	int i, ret = nvt_set_page(ts, NVT_EVENT_BUF_ADDR |
					      NVT_EVENT_RESET_COMPLETE);
	if (ret)
		return ret;
	for (i = 0; i <= 10; i++) {
		memset(b, 0, sizeof(b));
		b[0] = NVT_EVENT_RESET_COMPLETE;
		ret = nvt_spi_read(ts, b, sizeof(b));
		if (ret)
			return ret;
		if (b[1] >= NVT_RESET_STATE_INIT && b[1] <= NVT_RESET_STATE_MAX)
			return 0;
		usleep_range(10000, 11000);
	}
	dev_warn(&ts->spi->dev, "firmware reset timeout: status=%5ph\n", b + 1);
	return -ETIMEDOUT;
}

static int nvt_download_fw(struct nt36532e *ts)
{
	const struct firmware *fw = ts->fw;
	struct nvt_partition *p = NULL;
	unsigned int count = 0, i;
	size_t need;
	bool second;
	int ret, attempt;

	ret = nvt_fw_needed_size(fw, &need);
	if (ret)
		goto out;
	if (need < NVT_SECTOR_SIZE ||
	    fw->data[need - NVT_SECTOR_SIZE] +
			    fw->data[need - NVT_SECTOR_SIZE + 1] !=
		    0xff) {
		ret = -ENOEXEC;
		goto out;
	}
	ret = nvt_parse_fw(fw, &p, &count, &second);
	if (ret)
		goto out;
	for (attempt = 0; attempt < 3; attempt++) {
		ret = nvt_write_addr(ts, NVT_SWRST_SIF_ADDR, 0x69);
		if (ret)
			continue;
		usleep_range(5000, 6000);
		ret = nvt_crc_bank(ts, NVT_ILM_DES_ADDR, p[0].sram,
				   NVT_ILM_LENGTH_ADDR, p[0].size,
				   NVT_G_ILM_CSUM_ADDR, p[0].crc);
		if (ret)
			continue;
		ret = nvt_crc_bank(ts, NVT_DLM_DES_ADDR, p[1].sram,
				   NVT_DLM_LENGTH_ADDR, p[1].size,
				   NVT_G_DLM_CSUM_ADDR, p[1].crc);
		if (ret)
			continue;
		if (second) {
			ret = nvt_write_addr(ts, NVT_TX_AUTO_COPY_EN, 0x56);
			if (ret)
				continue;
		}
		for (i = 0; i < count; i++) {
			if (!p[i].size)
				continue;
			ret = nvt_write_sram(ts, fw->data, p[i].sram,
					     p[i].size + 1, p[i].bin);
			if (ret)
				break;
		}
		if (ret)
			continue;
		if (second) {
			ret = nvt_wait_auto_copy(ts);
			if (ret)
				continue;
		}
		ret = nvt_fw_crc_enable(ts);
		if (ret)
			continue;
		ret = nvt_write_addr(ts, NVT_BOOT_RDY_ADDR, 1);
		if (ret)
			continue;
		usleep_range(5000, 6000);
		ret = nvt_wait_reset(ts);
		if (!ret)
			break;
	}
	if (!ret)
		dev_info(&ts->spi->dev, "loaded %s (%u partitions)\n",
			 ts->fw_name, count);
	else
		dev_err(&ts->spi->dev, "firmware download failed: %d\n", ret);
	kfree(p);
out:
	return ret;
}

static bool nvt_point_checksum(const u8 *d)
{
	u8 sum = 0, want;
	int i;

	for (i = 0; i < NVT_POINT_CSUM_INDEX - 1; i++)
		sum += d[i + 1];
	want = ~sum + 1;
	return want == d[NVT_POINT_CSUM_INDEX];
}

static bool nvt_pen_checksum(const u8 *d)
{
	u8 sum = 0, want;
	int i;

	for (i = 0; i < NVT_PEN_DATA_LEN - 1; i++)
		sum += d[NVT_PEN_DATA_OFFSET + i];
	want = ~sum + 1;
	return want == d[NVT_PEN_DATA_OFFSET + NVT_PEN_DATA_LEN - 1];
}

/* The vendor driver selects the packet layout from FWINFO byte 13, not
 * from the coordinate range in DT. Reading an event after download also
 * acknowledges a boot notification that may already have asserted IRQ.
 */
static int nvt_read_event(struct nt36532e *ts)
{
	int ret;

	memset(ts->last_event, 0, sizeof(ts->last_event));
	ret = nvt_set_page(ts, NVT_EVENT_BUF_ADDR);
	if (!ret)
		ret = nvt_spi_read(ts, ts->last_event, sizeof(ts->last_event));
	ts->last_error = ret;
	if (ret) {
		ts->spi_errors++;
		if (ts->spi_errors <= 3)
			dev_warn(&ts->spi->dev, "event read failed: %d\n", ret);
		return ret;
	}

	ts->event_reads++;
	return 0;
}

static int nvt_prepare_events(struct nt36532e *ts)
{
	u8 info[39];
	int ret, attempt;

	ret = nvt_read_event(ts);
	if (ret)
		return ret;

	for (attempt = 0; attempt < 4; attempt++) {
		ret = nvt_set_page(ts, NVT_EVENT_BUF_ADDR | NVT_EVENT_FWINFO);
		if (ret)
			return ret;
		memset(info, 0, sizeof(info));
		info[0] = NVT_EVENT_FWINFO;
		ret = nvt_spi_read(ts, info, sizeof(info));
		if (ret)
			return ret;
		if (info[1] + info[2] == 0xff)
			break;
		usleep_range(10000, 11000);
	}
	if (attempt == 4)
		return dev_err_probe(&ts->spi->dev, -EIO,
				     "invalid firmware info: %02x %02x\n",
				     info[1], info[2]);

	ts->fw_version = info[1];
	ts->event_protocol = info[13];
	ts->high_res = info[13] == NVT_EVENTBUF_PROT_HIGH_RESO;
	dev_info(&ts->spi->dev,
		 "FW %02x protocol=%02x (%s coordinates) PID=%02x%02x\n",
		 ts->fw_version, ts->event_protocol,
		 ts->high_res ? "16-bit" : "12-bit", info[36], info[35]);
	return 0;
}

static void nvt_pen_release(struct nt36532e *ts)
{
	if (!ts->pen)
		return;
	ts->pen_in_range = false;
	ts->pen_contact = false;
	ts->pen_pressure = 0;
	ts->pen_distance = 0;
	ts->pen_buttons = 0;
	input_report_abs(ts->pen, ABS_PRESSURE, 0);
	input_report_abs(ts->pen, ABS_DISTANCE, 0);
	input_report_abs(ts->pen, ABS_TILT_X, 0);
	input_report_abs(ts->pen, ABS_TILT_Y, 0);
	input_report_key(ts->pen, BTN_TOUCH, 0);
	input_report_key(ts->pen, BTN_TOOL_PEN, 0);
	input_report_key(ts->pen, BTN_STYLUS, 0);
	input_report_key(ts->pen, BTN_STYLUS2, 0);
	input_sync(ts->pen);
}

static void nvt_report_pen(struct nt36532e *ts, const u8 *d)
{
	u16 x, y, pressure, distance;
	int tilt_x, tilt_y;

	if (!ts->pen)
		return;
	ts->pen_packets++;
	ts->pen_format = d[66];
	if (!nvt_pen_checksum(d)) {
		ts->pen_checksum_errors++;
		return;
	}
	if (d[66] != 0xff ||
	    memchr_inv(d + 67, 0xff, NVT_PEN_DATA_LEN - 2)) {
		memcpy(ts->pen_hit, d, sizeof(ts->pen_hit));
		ts->pen_hit_valid = true;
	}
	if (d[66] == 0xf1) {
		/* Pen ID packet. Coordinates are not in this frame. */
		memcpy(ts->pen_id, d + 67, sizeof(ts->pen_id));
		ts->pen_id_valid = true;
		nvt_pen_release(ts);
		return;
	}
	if (d[66] == 0xff || d[66] == 0xf0) {
		/* No pen, or a MAC packet without coordinates. */
		nvt_pen_release(ts);
		return;
	}
	if (d[66] != 0x01) {
		ts->pen_unknown_formats++;
		return;
	}
	x = ((u16)d[67] << 8) | d[68];
	y = ((u16)d[69] << 8) | d[70];
	pressure = ((u16)d[71] << 8) | d[72];
	distance = ((u16)d[75] << 8) | d[76];
	if (x >= ts->max_x || y >= ts->max_y) {
		ts->pen_out_of_range++;
		return;
	}
	tilt_x = clamp_t(int, (s8)d[73], -(int)ts->pen_max_tilt,
			 ts->pen_max_tilt);
	tilt_y = clamp_t(int, (s8)d[74], -(int)ts->pen_max_tilt,
			 ts->pen_max_tilt);
	if (ts->pen_prop.invert_x)
		tilt_x = -tilt_x;
	if (ts->pen_prop.invert_y)
		tilt_y = -tilt_y;
	if (ts->pen_prop.swap_x_y)
		swap(tilt_x, tilt_y);
	ts->pen_reports++;
	/* Coordinates mean the DETECT was real. Do not time it out as a leave. */
	ts->pen_detect_pending = false;
	cancel_delayed_work(&ts->pen_detect_work);
	ts->pen_x = x;
	ts->pen_y = y;
	ts->pen_pressure = min_t(u32, pressure, ts->pen_max_pressure);
	ts->pen_distance = distance;
	ts->pen_buttons = d[77] & 3;
	ts->pen_in_range = pressure || distance;
	ts->pen_contact = pressure != 0;
	touchscreen_report_pos(ts->pen, &ts->pen_prop, x, y, false);
	input_report_abs(ts->pen, ABS_PRESSURE, ts->pen_pressure);
	input_report_abs(ts->pen, ABS_TILT_X, tilt_x);
	input_report_abs(ts->pen, ABS_TILT_Y, tilt_y);
	input_report_abs(ts->pen, ABS_DISTANCE, distance);
	input_report_key(ts->pen, BTN_TOOL_PEN, ts->pen_in_range);
	input_report_key(ts->pen, BTN_TOUCH, ts->pen_contact);
	input_report_key(ts->pen, BTN_STYLUS, !!(d[77] & BIT(0)));
	input_report_key(ts->pen, BTN_STYLUS2, !!(d[77] & BIT(1)));
	input_sync(ts->pen);
}

/* Called with the device mutex held so IRQ reads cannot change the page.
 * Lenovo's NT36XXX driver enables the Tab Pen with host command 0x7B.
 * Status 0 disables it, 1 reports the pen, 2 starts BLE pairing, 3 stops it.
 */
static int nvt_host_payload(struct nt36532e *ts, const u8 *payload, size_t len)
{
	u8 buf[10] = { 0 };
	int ret, attempt;

	if (!len || len > 9)
		return -EINVAL;
	ret = nvt_set_page(ts, NVT_EVENT_BUF_ADDR);
	if (ret)
		return ret;
	for (attempt = 0; attempt < 5; attempt++) {
		buf[0] = NVT_EVENT_HOST_CMD;
		memcpy(buf + 1, payload, len);
		ret = nvt_spi_write(ts, buf, len + 1);
		if (ret)
			return ret;
		msleep(20);
		buf[0] = NVT_EVENT_HOST_CMD;
		buf[1] = 0xff;
		ret = nvt_spi_read(ts, buf, 3);
		if (ret)
			return ret;
		if (!buf[1])
			return 0;
	}
	return -ETIMEDOUT;
}

static int nvt_host_command(struct nt36532e *ts, u8 command, u8 argument)
{
	u8 payload[2] = { command, argument };

	return nvt_host_payload(ts, payload, sizeof(payload));
}

static int nvt_host_command_only(struct nt36532e *ts, u8 command)
{
	return nvt_host_payload(ts, &command, 1);
}

static int nvt_send_pen_command(struct nt36532e *ts, u8 command)
{
	return nvt_host_command(ts, NVT_EXT_CMD, command);
}

static int nvt_set_pen_support(struct nt36532e *ts, unsigned int status)
{
	if (status > 3)
		return -EINVAL;
	return nvt_host_command(ts, NVT_CMD_SUPPORT_PEN, status);
}

static void nvt_sync_touch(struct nt36532e *ts)
{
	struct input_mt *mt = ts->input->mt;
	int i;

	/* Clear the contact axes before DROP_UNUSED retires lifted slots. */
	for (i = 0; i < mt->num_slots; i++) {
		if (!input_mt_is_active(&mt->slots[i]) ||
		    input_mt_is_used(mt, &mt->slots[i]))
			continue;
		input_mt_slot(ts->input, i);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, 0);
		input_report_abs(ts->input, ABS_MT_PRESSURE, 0);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void nvt_report_touch(struct nt36532e *ts, const u8 *d)
{
	int i;

	ts->touch_frames++;
	for (i = 0; i < NVT_MAX_TOUCHES; i++) {
		int pos = 1 + 6 * i;
		int id = (d[pos] >> 3) - 1;
		u8 state = d[pos] & 0x07;
		u32 x, y;
		u8 width;

		if (id < 0 || id >= NVT_MAX_TOUCHES ||
		    (state != 0x01 && state != 0x02))
			continue;
		if (ts->high_res) {
			x = ((u32)d[pos + 1] << 8) | d[pos + 2];
			y = ((u32)d[pos + 3] << 8) | d[pos + 4];
			width = d[pos + 5];
		} else {
			x = ((u32)d[pos + 1] << 4) | (d[pos + 3] >> 4);
			y = ((u32)d[pos + 2] << 4) | (d[pos + 3] & 0x0f);
			width = d[pos + 4];
		}
		if (x > ts->max_x || y > ts->max_y) {
			ts->out_of_range++;
			continue;
		}
		/* Firmware includes the endpoint. Linux size properties count
		 * positions, so clamp before applying axis inversion.
		 */
		x = min(x, ts->max_x - 1);
		y = min(y, ts->max_y - 1);
		ts->touch_contacts++;
		input_mt_slot(ts->input, id);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
		/* Lenovo reports contact size separately from binary pressure. */
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, width ?: 1);
		input_report_abs(ts->input, ABS_MT_PRESSURE, ts->max_pressure);
	}
	nvt_sync_touch(ts);
}

static void nvt_pen_detect_timeout(struct work_struct *work)
{
	struct nt36532e *ts = container_of(work, struct nt36532e,
					   pen_detect_work.work);
	bool notify = false;

	mutex_lock(&ts->lock);
	if (ts->pen_detect_pending) {
		ts->pen_detect_pending = false;
		ts->pen_wants_rate = false;
		ts->fw_pen_state = 0;
		notify = !ts->suspended && ts->panel_ready;
	}
	mutex_unlock(&ts->lock);
	if (notify)
		schedule_work(&ts->pen_rate_work);
}

static void nvt_pen_rate_work(struct work_struct *work)
{
	struct nt36532e *ts = container_of(work, struct nt36532e, pen_rate_work);
	struct drm_panel *panel;
	bool present;

	mutex_lock(&ts->lock);
	if (ts->suspended || !ts->panel_ready) {
		mutex_unlock(&ts->lock);
		return;
	}
	present = ts->pen_wants_rate;
	panel = ts->panel_follower.panel;
	mutex_unlock(&ts->lock);

	if (panel)
		nt36532_pen_set_present(panel, present);
}

/*
 * The firmware announces a nearby stylus (DETECT) and later confirms that pen
 * scanning runs (ENTER). Android leaves the refresh rate alone; the 144 Hz
 * page arms the pen with its own gate. Userspace still gets the detect uevent.
 */
static bool nvt_stylus_state(struct nt36532e *ts, const u8 *d)
{
	char *envp[] = { "NT36532E_PEN=detect", NULL };
	bool wants;

	if ((d[1] >> 3) != NVT_DATA_PROTOCOL || d[2] != NVT_FUNCPAGE_STYLUS)
		return false;
	switch (d[3]) {
	case NVT_STYLUS_DETECT:
		ts->stylus_detects++;
		kobject_uevent_env(&ts->spi->dev.kobj, KOBJ_CHANGE, envp);
		/*
		 * DETECT with no later ENTER or coordinates used to pin 120 Hz.
		 * A 2.5 s timeout is treated as a leave.
		 */
		ts->pen_detect_pending = true;
		mod_delayed_work(system_wq, &ts->pen_detect_work,
				 msecs_to_jiffies(2500));
		break;
	case NVT_STYLUS_ENTER:
		ts->stylus_enters++;
		ts->fw_pen_state = 1;
		ts->pen_detect_pending = false;
		cancel_delayed_work(&ts->pen_detect_work);
		break;
	case NVT_STYLUS_LEAVE:
		ts->stylus_leaves++;
		ts->fw_pen_state = 0;
		ts->pen_detect_pending = false;
		cancel_delayed_work(&ts->pen_detect_work);
		break;
	default:
		return true;
	}

	wants = d[3] != NVT_STYLUS_LEAVE;
	if (wants != ts->pen_wants_rate) {
		ts->pen_wants_rate = wants;
		schedule_work(&ts->pen_rate_work);
	}
	return true;
}

static bool nvt_pause_events(struct nt36532e *ts)
{
	ts->watchdog_reports = 0;
	ts->pen_wants_rate = false;
	ts->pen_detect_pending = false;
	cancel_delayed_work(&ts->pen_detect_work);
	if (!ts->irq_enabled)
		return false;
	/* A pending IRQ thread takes the mutex and sees irq_enabled=false. */
	disable_irq_nosync(ts->spi->irq);
	ts->irq_enabled = false;
	ts->pen_vibrator = -1;
	ts->stops++;
	return true;
}

/* Lenovo's NT36xxx watchdog reports six bytes, each either FD or FE. */
static bool nvt_watchdog_report(const u8 *d)
{
	int i;

	for (i = 1; i <= 6; i++)
		if (d[i] != 0xfd && d[i] != 0xfe)
			return false;
	return true;
}

static void nvt_process_event(struct nt36532e *ts)
{
	const u8 *d = ts->last_event;

	if (nvt_read_event(ts)) {
		ts->watchdog_reports = 0;
		return;
	}
	if (nvt_watchdog_report(d)) {
		/* Match the vendor threshold. Never decode fault data as pen input. */
		if (++ts->watchdog_reports <= 10)
			return;
		ts->watchdog_resets++;
		nt36532_touch_watchdog(ts->panel_follower.panel);
		dev_warn_ratelimited(&ts->spi->dev,
				     "touch watchdog (%02x), reloading firmware\n", d[1]);
		nvt_pause_events(ts);
		nvt_sync_touch(ts);
		nvt_pen_release(ts);
		/* Reuse the panel/suspend checks and restore all scan settings. */
		schedule_work(&ts->resume_work);
		schedule_work(&ts->pen_rate_work);
		return;
	}
	ts->watchdog_reports = 0;
	if (d[1] == 0x77 && d[2] == 0x77 && d[3] == 0x77 && d[4] == 0x77 &&
	    d[5] == 0x77 && d[6] == 0x77) {
		ts->boot_events++;
		return;
	}
	if (memchr_inv(d + 1, 0xff, 16))
		memcpy(ts->active_hdr, d + 1, sizeof(ts->active_hdr));
	if (nvt_point_checksum(d)) {
		/* A status packet carries no contacts and no pen coordinates. */
		if (nvt_stylus_state(ts, d))
			return;
		nvt_report_touch(ts, d);
	} else {
		ts->checksum_errors++;
		if (ts->checksum_errors <= 3)
			dev_warn(&ts->spi->dev,
				 "lapis-sw: touch checksum mismatch n=%llu %8ph ... %02x\n",
				 ts->checksum_errors, d + 1,
				 d[NVT_POINT_CSUM_INDEX]);
	}
	/* The touch and pen packets have independent checksums in the vendor path. */
	if (ts->pen_support)
		nvt_report_pen(ts, d);
}

static bool nvt_is_double_tap(const u8 *d)
{
	u8 id = d[1] >> 3;

	if (!nvt_point_checksum(d))
		return false;
	/* Extended reports carry the gesture on function page 1. */
	if (id == 30 && d[2] == 1)
		id = d[3];
	return id == NVT_DOUBLE_TAP;
}

static void nvt_gesture_event(struct nt36532e *ts)
{
	if (nvt_read_event(ts))
		return;
	ts->gesture_id = ts->last_event[1] >> 3;
	if (!nvt_is_double_tap(ts->last_event))
		return;

	ts->double_taps++;
	sysfs_notify(&ts->spi->dev.kobj, NULL, "gesture_stats");
	pm_wakeup_event(&ts->spi->dev, 500);
	input_report_key(ts->input, KEY_WAKEUP, 1);
	input_sync(ts->input);
	input_report_key(ts->input, KEY_WAKEUP, 0);
	input_sync(ts->input);
}

static irqreturn_t nvt_irq(int irq, void *data)
{
	struct nt36532e *ts = data;

	mutex_lock(&ts->lock);
	ts->irq_count++;
	if (ts->irq_enabled) {
		nvt_process_event(ts);
	} else if (ts->gesture_armed) {
		struct drm_panel *panel = ts->panel_follower.panel;

		ts->gesture_irqs++;
		/* Never access SPI while suspended or during panel reset. */
		if (ts->suspended) {
			ts->gesture_pending = true;
			pm_wakeup_event(&ts->spi->dev, 500);
		} else if (mutex_trylock(&panel->follower_lock)) {
			nvt_gesture_event(ts);
			mutex_unlock(&panel->follower_lock);
		}
	}
	mutex_unlock(&ts->lock);
	return IRQ_HANDLED;
}

static void nvt_start_events(struct nt36532e *ts)
{
	/* Caller holds the mutex. Arm first, then read once: this acknowledges an
	 * already-low IRQ without losing a falling edge between drain and enable.
	 * Any concurrent IRQ thread waits until this initial read is complete.
	 */
	enable_irq(ts->spi->irq);
	ts->irq_enabled = true;
	nvt_process_event(ts);
	dev_dbg(&ts->spi->dev, "lapis-sw: touch first event %16ph\n",
		ts->last_event);
}

static ssize_t touch_stats_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&ts->lock);
	len = sysfs_emit(
		buf,
		"irq=%llu reads=%llu frames=%llu contacts=%llu spi_errors=%llu "
		"checksum_errors=%llu out_of_range=%llu boot_events=%llu "
		"last_error=%d enabled=%u fw=%02x protocol=%02x high_res=%u "
		"panel_ready=%u suspended=%u starts=%llu start_failures=%llu "
		"stops=%llu start_error=%d sleep_error=%d watchdog_resets=%llu\n",
		ts->irq_count, ts->event_reads, ts->touch_frames,
		ts->touch_contacts, ts->spi_errors, ts->checksum_errors,
		ts->out_of_range, ts->boot_events, ts->last_error,
		ts->irq_enabled, ts->fw_version, ts->event_protocol,
		ts->high_res, ts->panel_ready, ts->suspended, ts->starts,
		ts->start_failures, ts->stops, ts->start_error,
		ts->sleep_error, ts->watchdog_resets);
	mutex_unlock(&ts->lock);
	return len;
}
static DEVICE_ATTR_RO(touch_stats);

static ssize_t gesture_stats_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&ts->lock);
	len = sysfs_emit(buf, "armed=%u double_taps=%llu irqs=%llu reply=%02x id=%u\n",
			 ts->gesture_armed, ts->double_taps, ts->gesture_irqs,
			 ts->gesture_reply, ts->gesture_id);
	mutex_unlock(&ts->lock);
	return len;
}
static DEVICE_ATTR_RO(gesture_stats);

static ssize_t pen_scan_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&ts->lock);
	len = sysfs_emit(buf, "%d\n", ts->pen_scan_type);
	mutex_unlock(&ts->lock);
	return len;
}

static ssize_t pen_scan_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	unsigned int type;
	int ret;

	ret = kstrtouint(buf, 0, &type);
	if (ret)
		return ret;
	if (type > 3)
		return -EINVAL;
	mutex_lock(&ts->lock);
	if (!ts->pen_support)
		ret = -EOPNOTSUPP;
	else if (!ts->irq_enabled)
		ret = -EBUSY;
	else {
		ret = nvt_set_pen_support(ts, type);
		ts->pen_command_error = ret;
		ts->pen_vibrator = -1;
		/* An absent ACK leaves the applied controller state uncertain. */
		ts->pen_scan_type = ret ? -1 : (int)type;
		nvt_pen_release(ts);
	}
	mutex_unlock(&ts->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(pen_scan);

static ssize_t pen_vibrator_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&ts->lock);
	len = sysfs_emit(buf, "%d\n", ts->pen_vibrator);
	mutex_unlock(&ts->lock);
	return len;
}

static ssize_t pen_vibrator_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	bool enabled;
	int ret;

	ret = kstrtobool(buf, &enabled);
	if (ret)
		return ret;
	mutex_lock(&ts->lock);
	if (!ts->pen_support)
		ret = -EOPNOTSUPP;
	else if (!ts->irq_enabled)
		ret = -EBUSY;
	else {
		ret = nvt_send_pen_command(ts, enabled ? NVT_PEN_VIBRATOR_ON :
					   NVT_PEN_VIBRATOR_OFF);
		ts->pen_vibrator_error = ret;
		ts->pen_vibrator = ret ? -1 : (int)enabled;
	}
	mutex_unlock(&ts->lock);
	if (ret)
		return ret;
	return count;
}
static DEVICE_ATTR_RW(pen_vibrator);

static int nvt_pen_ready(struct nt36532e *ts)
{
	if (!ts->pen_support)
		return -EOPNOTSUPP;
	if (!ts->irq_enabled)
		return -EBUSY;
	return 0;
}

static void nvt_pen_uplink_pressure(struct nt36532e *ts, u8 uplink)
{
	if (!ts->pen || !ts->pen->absinfo)
		return;
	/* Reports are clamped to pen_max_pressure. Advertise that range. */
	ts->pen->absinfo[ABS_PRESSURE].maximum = ts->pen_max_pressure;
	(void)uplink;
}

static ssize_t pen_uplink_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&ts->lock);
	len = sysfs_emit(buf, "%u\n", ts->pen_uplink);
	mutex_unlock(&ts->lock);
	return len;
}

static ssize_t pen_uplink_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	unsigned int uplink;
	int ret;

	ret = kstrtouint(buf, 0, &uplink);
	if (ret)
		return ret;
	if (uplink > 1)
		return -EINVAL;
	mutex_lock(&ts->lock);
	ret = nvt_pen_ready(ts);
	if (!ret)
		ret = nvt_host_command(ts, NVT_CMD_PEN_UPLINK, uplink);
	if (!ret) {
		ts->pen_uplink = uplink;
		nvt_pen_uplink_pressure(ts, uplink);
	}
	mutex_unlock(&ts->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(pen_uplink);

static ssize_t game_mode_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&ts->lock);
	len = sysfs_emit(buf, "%u\n", ts->game_mode);
	mutex_unlock(&ts->lock);
	return len;
}

static u8 nvt_game_mode_sub(u8 mode)
{
	static const u8 sub[] = { 0x00, 0x02, 0x01 };

	return mode < ARRAY_SIZE(sub) ? sub[mode] : sub[0];
}

static ssize_t game_mode_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 0, &mode);
	if (ret)
		return ret;
	if (mode > 2)
		return -EINVAL;
	mutex_lock(&ts->lock);
	ret = nvt_pen_ready(ts);
	if (!ret)
		ret = nvt_host_command(ts, NVT_CMD_GAME_MODE,
				       nvt_game_mode_sub(mode));
	if (!ret)
		ts->game_mode = mode;
	mutex_unlock(&ts->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(game_mode);

static ssize_t panel_direction_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&ts->lock);
	len = sysfs_emit(buf, "%u\n", ts->panel_direction);
	mutex_unlock(&ts->lock);
	return len;
}

static const u8 nvt_panel_dir_cmds[] = { 0xba, 0xbb, 0xbd, 0xbc };

static int nvt_apply_edge_grid(struct nt36532e *ts, u8 deg, u8 dir,
			       u16 y1, u16 y2)
{
	u8 payload[8] = {
		NVT_EXT_CMD, NVT_EXT_EDGE_GRID,
		deg, dir,
		y1, y1 >> 8,
		y2, y2 >> 8,
	};

	return nvt_host_payload(ts, payload, sizeof(payload));
}

static ssize_t panel_direction_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	unsigned int direction;
	int ret;

	ret = kstrtouint(buf, 0, &direction);
	if (ret)
		return ret;
	if (direction >= ARRAY_SIZE(nvt_panel_dir_cmds))
		return -EINVAL;
	mutex_lock(&ts->lock);
	ret = nvt_pen_ready(ts);
	if (!ret)
		ret = nvt_host_command_only(ts, nvt_panel_dir_cmds[direction]);
	if (!ret)
		ts->panel_direction = direction;
	mutex_unlock(&ts->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(panel_direction);

static ssize_t edge_grid_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&ts->lock);
	len = sysfs_emit(buf, "%u,%u,%u,%u\n", ts->edge_deg, ts->edge_dir,
			 ts->edge_y1, ts->edge_y2);
	mutex_unlock(&ts->lock);
	return len;
}

static ssize_t edge_grid_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	unsigned int deg, dir, y1, y2;
	int ret;

	if (sscanf(buf, "%u,%u,%u,%u", &deg, &dir, &y1, &y2) != 4)
		return -EINVAL;
	if (deg > 255 || dir > 255 || y1 > 65535 || y2 > 65535)
		return -EINVAL;
	mutex_lock(&ts->lock);
	ret = nvt_pen_ready(ts);
	if (!ret)
		ret = nvt_apply_edge_grid(ts, deg, dir, y1, y2);
	if (!ret) {
		ts->edge_deg = deg;
		ts->edge_dir = dir;
		ts->edge_y1 = y1;
		ts->edge_y2 = y2;
	}
	mutex_unlock(&ts->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(edge_grid);

static ssize_t pen_id_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	ssize_t len;
	u32 sn;
	u16 vid, pid;

	mutex_lock(&ts->lock);
	if (!ts->pen_id_valid) {
		len = sysfs_emit(buf, "none\n");
		goto out;
	}
	sn = (u32)ts->pen_id[0] | ((u32)ts->pen_id[1] << 8) |
	     ((u32)(ts->pen_id[2] & 0x3f) << 16);
	vid = (u16)((ts->pen_id[2] >> 6) | ((ts->pen_id[3] & 0x3f) << 2)) |
	      ((u16)((ts->pen_id[3] >> 6) | ((ts->pen_id[4] & 0x3f) << 2)) << 8);
	pid = (u16)((ts->pen_id[4] >> 6) | ((ts->pen_id[5] & 0x3f) << 2)) |
	      ((u16)((ts->pen_id[5] >> 6) | ((ts->pen_id[6] & 0x3f) << 2)) << 8);
	len = sysfs_emit(buf, "type=%u pid=%03x vid=%03x sn=%05x\n",
			 ts->pen_id[8], pid, vid, sn);
out:
	mutex_unlock(&ts->lock);
	return len;
}

static ssize_t pen_id_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	unsigned int enable;
	int ret;

	ret = kstrtouint(buf, 0, &enable);
	if (ret)
		return ret;
	if (enable > 1)
		return -EINVAL;
	mutex_lock(&ts->lock);
	ret = nvt_pen_ready(ts);
	if (!ret)
		ret = nvt_host_command(ts, NVT_CMD_PEN_ID, enable);
	if (!ret && enable)
		ts->pen_id_valid = false;
	mutex_unlock(&ts->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(pen_id);

static ssize_t pen_stats_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&ts->lock);
	len = sysfs_emit(
		buf,
		"scan_type=%d command_error=%d packets=%llu reports=%llu "
		"checksum_errors=%llu out_of_range=%llu unknown_formats=%llu "
		"format=%02x in_range=%u contact=%u raw_x=%u raw_y=%u "
		"pressure=%u distance=%u buttons=%u max_pressure=%u "
		"vibrator=%d vibrator_error=%d fw_pen_state=%d "
		"stylus_detects=%llu stylus_enters=%llu stylus_leaves=%llu "
		"active=%*ph\n",
		ts->pen_scan_type, ts->pen_command_error, ts->pen_packets,
		ts->pen_reports, ts->pen_checksum_errors, ts->pen_out_of_range,
		ts->pen_unknown_formats, ts->pen_format, ts->pen_in_range,
		ts->pen_contact, ts->pen_x, ts->pen_y, ts->pen_pressure,
		ts->pen_distance, ts->pen_buttons, ts->pen_max_pressure,
		ts->pen_vibrator, ts->pen_vibrator_error, ts->fw_pen_state,
		ts->stylus_detects, ts->stylus_enters, ts->stylus_leaves,
		(int)sizeof(ts->active_hdr), ts->active_hdr);
	mutex_unlock(&ts->lock);
	return len;
}
static DEVICE_ATTR(pen_stats, 0400, pen_stats_show, NULL);

static ssize_t pen_frame_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct nt36532e *ts = dev_get_drvdata(dev);
	ssize_t len = 0;
	int i;

	mutex_lock(&ts->lock);
	len += sysfs_emit_at(buf, len, "hit=%u\n", ts->pen_hit_valid);
	for (i = 0; i < 108 && len < PAGE_SIZE - 4; i++)
		len += sysfs_emit_at(buf, len, "%02x%s", ts->pen_hit[i],
				     (i % 16) == 15 ? "\n" : " ");
	if (len && buf[len - 1] != '\n')
		len += sysfs_emit_at(buf, len, "\n");
	mutex_unlock(&ts->lock);
	return len;
}
static DEVICE_ATTR(pen_frame, 0400, pen_frame_show, NULL);

static struct attribute *nvt_attrs[] = {
	&dev_attr_touch_stats.attr,
	&dev_attr_gesture_stats.attr,
	&dev_attr_pen_scan.attr,
	&dev_attr_pen_uplink.attr,
	&dev_attr_game_mode.attr,
	&dev_attr_panel_direction.attr,
	&dev_attr_edge_grid.attr,
	&dev_attr_pen_id.attr,
	&dev_attr_pen_vibrator.attr,
	&dev_attr_pen_stats.attr,
	&dev_attr_pen_frame.attr,
	NULL,
};
ATTRIBUTE_GROUPS(nvt);

static int nvt_input_init(struct nt36532e *ts)
{
	struct device *dev = &ts->spi->dev;
	int ret;

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;
	ts->input->name = "Novatek NT36532E Touchscreen";
	ts->input->id.bustype = BUS_SPI;
	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, ts->max_x, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, ts->max_y, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0, ts->max_pressure,
			     0, 0);
	input_set_capability(ts->input, EV_KEY, BTN_TOUCH);
	if (drm_is_panel_follower(dev))
		input_set_capability(ts->input, EV_KEY, KEY_WAKEUP);
	__set_bit(INPUT_PROP_DIRECT, ts->input->propbit);
	touchscreen_parse_properties(ts->input, true, &ts->prop);
	ret = input_mt_init_slots(ts->input, NVT_MAX_TOUCHES,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;
	ret = input_register_device(ts->input);
	if (ret || !ts->pen_support)
		return ret;
	ts->pen = devm_input_allocate_device(dev);
	if (!ts->pen)
		return -ENOMEM;
	ts->pen->name = "Novatek NT36532E Pen";
	/*
	 * libwacom matches this pen as i2c:0001:0006. BUS_SPI makes the
	 * desktop treat the stylus as a mouse. The panel itself stays SPI.
	 */
	ts->pen->id.bustype = BUS_I2C;
	ts->pen->id.vendor = 0x0001;
	ts->pen->id.product = 0x0006;
	input_set_abs_params(ts->pen, ABS_X, 0, ts->max_x - 1, 0, 0);
	input_set_abs_params(ts->pen, ABS_Y, 0, ts->max_y - 1, 0, 0);
	input_set_abs_params(ts->pen, ABS_PRESSURE, 0, ts->pen_max_pressure, 0,
			     0);
	if (ts->pen_x_mm)
		input_abs_set_res(ts->pen, ABS_X,
				  DIV_ROUND_CLOSEST(ts->max_x, ts->pen_x_mm));
	if (ts->pen_y_mm)
		input_abs_set_res(ts->pen, ABS_Y,
				  DIV_ROUND_CLOSEST(ts->max_y, ts->pen_y_mm));
	/* Apply axis swap to both the advertised range/resolution and positions. */
	touchscreen_parse_properties(ts->pen, false, &ts->pen_prop);
	/* The shared touchscreen-max-pressure is for fingers, not the stylus. */
	input_set_abs_params(ts->pen, ABS_PRESSURE, 0, ts->pen_max_pressure, 0,
			     0);
	input_set_abs_params(ts->pen, ABS_TILT_X, -(int)ts->pen_max_tilt,
			     ts->pen_max_tilt, 0, 0);
	input_set_abs_params(ts->pen, ABS_TILT_Y, -(int)ts->pen_max_tilt,
			     ts->pen_max_tilt, 0, 0);
	input_abs_set_res(ts->pen, ABS_TILT_X, 1);
	input_abs_set_res(ts->pen, ABS_TILT_Y, 1);
	input_set_abs_params(ts->pen, ABS_DISTANCE, 0, 65535, 0, 0);
	input_set_capability(ts->pen, EV_KEY, BTN_TOUCH);
	input_set_capability(ts->pen, EV_KEY, BTN_TOOL_PEN);
	input_set_capability(ts->pen, EV_KEY, BTN_STYLUS);
	input_set_capability(ts->pen, EV_KEY, BTN_STYLUS2);
	__set_bit(INPUT_PROP_DIRECT, ts->pen->propbit);
	return input_register_device(ts->pen);
}

/* All state and SPI access below is serialized with the IRQ by ts->lock. */
static void nvt_restore_touch_irq(struct nt36532e *ts)
{
	disable_irq_wake(ts->spi->irq);
	if (irq_set_irq_type(ts->spi->irq, IRQ_TYPE_EDGE_FALLING))
		dev_warn(&ts->spi->dev, "failed to restore touch IRQ trigger\n");
}

static void nvt_disarm_gesture(struct nt36532e *ts)
{
	if (!ts->gesture_armed)
		return;
	disable_irq_nosync(ts->spi->irq);
	nvt_restore_touch_irq(ts);
	ts->gesture_armed = false;
	ts->gesture_pending = false;
}

static void nvt_stop_events(struct nt36532e *ts, bool allow_wake)
{
	const u32 host_cmd = NVT_EVENT_BUF_ADDR | NVT_EVENT_HOST_CMD;

	if (!nvt_pause_events(ts))
		return;
	if (allow_wake && ts->panel_follower.panel && device_may_wakeup(&ts->spi->dev) &&
	    !irq_set_irq_type(ts->spi->irq, IRQ_TYPE_EDGE_RISING)) {
		if (enable_irq_wake(ts->spi->irq)) {
			irq_set_irq_type(ts->spi->irq, IRQ_TYPE_EDGE_FALLING);
			goto sleep;
		}
		ts->sleep_error = nvt_write_addr(ts, host_cmd, NVT_CMD_GESTURE);
		if (!ts->sleep_error) {
			msleep(50);
			if (nvt_read_addr(ts, host_cmd, &ts->gesture_reply))
				ts->gesture_reply = 0xff;
			ts->gesture_armed = true;
			enable_irq(ts->spi->irq);
			goto release;
		}
		nvt_restore_touch_irq(ts);
		dev_warn(&ts->spi->dev, "gesture command failed: %d\n",
			 ts->sleep_error);
	}
sleep:
	ts->sleep_error = nvt_write_addr(ts, host_cmd, NVT_CMD_SLEEP);
	if (ts->sleep_error)
		dev_warn(&ts->spi->dev, "sleep command failed: %d\n",
			 ts->sleep_error);
release:
	nvt_sync_touch(ts);
	nvt_pen_release(ts);
}

static void nvt_resume_work(struct work_struct *work)
{
	struct nt36532e *ts = container_of(work, struct nt36532e, resume_work);
	struct device *dev = &ts->spi->dev;
	int ret = 0;

	mutex_lock(&ts->lock);
	/* Panel and SPI-parent resume may run in either order. Both must finish. */
	if (ts->suspended || !ts->panel_ready || ts->irq_enabled)
		goto out;

	/*
	 * The 144 Hz page leaves the firmware that was loaded for 120 Hz
	 * returning 0xfd. Re-arming the IRQ is not enough: the controller
	 * has to load firmware again after that page change.
	 */
	ts->checksum_errors = 0;
	ts->starts++;
	ts->pen_vibrator = -1;
	ts->fw_pen_state = 0;
	nvt_hw_reset(ts);
	if (!ts->detected) {
		ret = nvt_detect(ts);
		if (!ret)
			ts->detected = true;
	}
	if (!ret)
		ret = nvt_download_fw(ts);
	if (!ret)
		ret = nvt_prepare_events(ts);
	ts->start_error = ret;
	if (ret) {
		ts->start_failures++;
		dev_err(dev, "touch start %llu failed: %d (IRQ disabled)\n",
			ts->starts, ret);
		goto out;
	}
	nvt_start_events(ts);
	/*
	 * The controller only keeps the pen mode across a live scan. Lenovo
	 * sends 0x7B/1 after the firmware is already running, not before the
	 * first interrupt is armed.
	 */
	if (ts->pen_support) {
		unsigned int pen_status = ts->pen_scan_type < 0 ?
						  1 : ts->pen_scan_type;

		ts->pen_command_error = nvt_set_pen_support(ts, pen_status);
		if (ts->pen_command_error) {
			dev_warn(dev, "pen support command failed: %d\n",
				 ts->pen_command_error);
			ts->pen_scan_type = -1;
		} else {
			int uplink;

			ts->pen_scan_type = pen_status;
			/*
			 * Android reapplies the pen uplink after the firmware
			 * is running. 0 is 372 us, 1 is 483 us. The boot value
			 * is 372 us.
			 */
			uplink = nvt_host_command(ts, NVT_CMD_PEN_UPLINK,
						  ts->pen_uplink);
			if (uplink)
				dev_warn(dev, "pen uplink %u failed: %d\n",
					 ts->pen_uplink, uplink);
			else
				nvt_pen_uplink_pressure(ts, ts->pen_uplink);
		}
	}

	/* Firmware reload loses edge and palm settings. Restore Lenovo's
	 * zero defaults too, even if userspace has never written sysfs.
	 */
	ret = nvt_host_command_only(ts, nvt_panel_dir_cmds[ts->panel_direction]);
	if (ret)
		dev_warn(dev, "panel direction %u restore failed: %d\n",
			 ts->panel_direction, ret);
	ret = nvt_apply_edge_grid(ts, ts->edge_deg, ts->edge_dir,
				  ts->edge_y1, ts->edge_y2);
	if (ret)
		dev_warn(dev, "edge grid restore failed: %d\n", ret);
	ret = nvt_host_command(ts, NVT_CMD_GAME_MODE,
			       nvt_game_mode_sub(ts->game_mode));
	if (ret)
		dev_warn(dev, "game mode restore failed: %d\n", ret);
	dev_info(dev,
		 "touch start %llu complete: firmware ready, IRQ %d armed\n",
		 ts->starts, ts->spi->irq);
out:
	mutex_unlock(&ts->lock);
}

static int nvt_panel_prepared(struct drm_panel_follower *follower)
{
	struct nt36532e *ts =
		container_of(follower, struct nt36532e, panel_follower);

	mutex_lock(&ts->lock);
	ts->panel_ready = true;
	nvt_disarm_gesture(ts);
	if (!ts->suspended)
		schedule_work(&ts->resume_work);
	mutex_unlock(&ts->lock);
	return 0;
}

/* Lenovo enters gesture mode at the early blank notification. Once the
 * DDIC is asleep the SPI transfer can succeed without starting scanning.
 */
static int nvt_panel_disabling(struct drm_panel_follower *follower)
{
	struct nt36532e *ts =
		container_of(follower, struct nt36532e, panel_follower);

	mutex_lock(&ts->lock);
	if (device_may_wakeup(&ts->spi->dev)) {
		ts->panel_ready = false;
		nvt_stop_events(ts, true);
	}
	mutex_unlock(&ts->lock);
	return 0;
}

static int nvt_panel_enabled(struct drm_panel_follower *follower)
{
	struct nt36532e *ts =
		container_of(follower, struct nt36532e, panel_follower);

	/* A disable/enable pair need not unprepare the panel. */
	mutex_lock(&ts->lock);
	if (!ts->panel_ready) {
		ts->panel_ready = true;
		nvt_disarm_gesture(ts);
		if (!ts->suspended)
			schedule_work(&ts->resume_work);
	}
	mutex_unlock(&ts->lock);
	return 0;
}

static int nvt_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct nt36532e *ts =
		container_of(follower, struct nt36532e, panel_follower);

	mutex_lock(&ts->lock);
	ts->panel_ready = false;
	if (!device_may_wakeup(&ts->spi->dev))
		nvt_disarm_gesture(ts);
	nvt_stop_events(ts, true);
	if (ts->gesture_armed && !nt36532_touch_wake_power(follower->panel, true))
		nvt_disarm_gesture(ts);
	mutex_unlock(&ts->lock);
	cancel_delayed_work_sync(&ts->pen_detect_work);
	cancel_work_sync(&ts->resume_work);
	cancel_work_sync(&ts->pen_rate_work);
	return 0;
}

static const struct drm_panel_follower_funcs nvt_panel_funcs = {
	.panel_prepared = nvt_panel_prepared,
	.panel_disabling = nvt_panel_disabling,
	.panel_enabled = nvt_panel_enabled,
	.panel_unpreparing = nvt_panel_unpreparing,
};

static void nvt_quiesce(struct nt36532e *ts, bool allow_wake)
{
	struct drm_panel *panel = ts->panel_follower.panel;
	bool release_wake_power = false;

	mutex_lock(&ts->lock);
	ts->suspended = true;
	if (!allow_wake || !device_may_wakeup(&ts->spi->dev)) {
		if (ts->gesture_armed)
			release_wake_power = true;
		nvt_disarm_gesture(ts);
	}
	nvt_stop_events(ts, allow_wake);
	mutex_unlock(&ts->lock);
	if (release_wake_power && panel) {
		mutex_lock(&panel->follower_lock);
		mutex_lock(&ts->lock);
		if (!ts->gesture_armed)
			nt36532_touch_wake_power(panel, false);
		mutex_unlock(&ts->lock);
		mutex_unlock(&panel->follower_lock);
	}
	cancel_delayed_work_sync(&ts->pen_detect_work);
	cancel_work_sync(&ts->resume_work);
	cancel_work_sync(&ts->pen_rate_work);
}

static void nvt_shutdown_events(void *data)
{
	struct nt36532e *ts = data;
	struct drm_panel *panel = ts->panel_follower.panel;

	/* Run before devm detaches the follower, including when already blank. */
	if (panel) {
		device_init_wakeup(&ts->spi->dev, false);
		mutex_lock(&panel->follower_lock);
		mutex_lock(&ts->lock);
		nvt_disarm_gesture(ts);
		nt36532_touch_wake_power(panel, false);
		mutex_unlock(&ts->lock);
		mutex_unlock(&panel->follower_lock);
	}
	nvt_quiesce(ts, false);
}

static void nvt_release_firmware(void *data)
{
	release_firmware(data);
}

static int nt36532e_probe(struct spi_device *spi)
{
	struct nt36532e *ts;
	int ret;

	ts = devm_kzalloc(&spi->dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->spi = spi;
	ts->pen_scan_type = -1;
	ts->pen_vibrator = -1;
	mutex_init(&ts->lock);
	INIT_WORK(&ts->resume_work, nvt_resume_work);
	INIT_WORK(&ts->pen_rate_work, nvt_pen_rate_work);
	INIT_DELAYED_WORK(&ts->pen_detect_work, nvt_pen_detect_timeout);
	spi_set_drvdata(spi, ts);
	ts->xfer_size = NVT_XFER_LEN + 2;
	ts->tx = devm_kmalloc(&spi->dev, ts->xfer_size, GFP_KERNEL);
	ts->rx = devm_kmalloc(&spi->dev, ts->xfer_size, GFP_KERNEL);
	if (!ts->tx || !ts->rx)
		return -ENOMEM;
	ts->reset_gpio =
		devm_gpiod_get_optional(&spi->dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(&spi->dev, PTR_ERR(ts->reset_gpio),
				     "reset GPIO\n");
	if (device_property_read_u32(&spi->dev, "touchscreen-size-x",
				     &ts->max_x))
		ts->max_x = 21200;
	if (device_property_read_u32(&spi->dev, "touchscreen-size-y",
				     &ts->max_y))
		ts->max_y = 30000;
	if (device_property_read_u32(&spi->dev, "touchscreen-max-pressure",
				     &ts->max_pressure) || !ts->max_pressure)
		ts->max_pressure = 1000;
	if (device_property_read_u32(&spi->dev, "novatek,pen-max-pressure",
				     &ts->pen_max_pressure))
		ts->pen_max_pressure = 16383;
	if (device_property_read_u32(&spi->dev, "novatek,pen-max-tilt",
				     &ts->pen_max_tilt))
		ts->pen_max_tilt = 60;
	if (!ts->max_x || !ts->max_y || !ts->pen_max_pressure ||
	    ts->pen_max_pressure > 65535 || !ts->pen_max_tilt ||
	    ts->pen_max_tilt > 127)
		return -EINVAL;
	device_property_read_u32(&spi->dev, "touchscreen-x-mm", &ts->pen_x_mm);
	device_property_read_u32(&spi->dev, "touchscreen-y-mm", &ts->pen_y_mm);
	ts->pen_support =
		device_property_read_bool(&spi->dev, "novatek,pen-support");
	{
		const char *names[2];
		int n, id = 1, ret_fw;
		struct gpio_desc *disp_id;

		n = device_property_string_array_count(&spi->dev,
						       "firmware-name");
		if (n <= 0) {
			ts->fw_name = "novatek/DT-novatek-nt36532.bin";
		} else if (n == 1) {
			if (device_property_read_string(&spi->dev,
							"firmware-name",
							&ts->fw_name))
				ts->fw_name = "novatek/DT-novatek-nt36532.bin";
		} else {
			ret_fw = device_property_read_string_array(&spi->dev,
					"firmware-name", names, 2);
			if (ret_fw < 0)
				return ret_fw;
			disp_id = gpiod_get_optional(&spi->dev, "id", GPIOD_IN);
			if (IS_ERR(disp_id)) {
				if (PTR_ERR(disp_id) == -EBUSY)
					return -EPROBE_DEFER;
				return PTR_ERR(disp_id);
			}
			if (disp_id) {
				id = gpiod_get_value_cansleep(disp_id);
				gpiod_put(disp_id);
				if (id < 0)
					return id;
			}
			/* Same DISP_ID_DET as the panel: high Tianma, low BOE. */
			ts->fw_name = (id == 0) ? names[1] : names[0];
			dev_info(&spi->dev, "firmware %s (DISP_ID_DET=%d)\n",
				 ts->fw_name, id);
		}
	}
	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;
	/* Keep the no-flash image for the device lifetime. Resume must not rely
	 * on a mounted rootfs or the temporary firmware-loader suspend cache.
	 */
	ret = request_firmware(&ts->fw, ts->fw_name, &spi->dev);
	if (ret)
		return dev_err_probe(&spi->dev, ret, "cannot load %s\n",
				     ts->fw_name);
	ret = devm_add_action_or_reset(&spi->dev, nvt_release_firmware,
				       (void *)ts->fw);
	if (ret)
		return ret;
	ret = nvt_input_init(ts);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(&spi->dev, spi->irq, NULL, nvt_irq,
					IRQF_ONESHOT | IRQF_TRIGGER_FALLING |
						IRQF_NO_AUTOEN,
					dev_name(&spi->dev), ts);
	if (ret)
		return dev_err_probe(&spi->dev, ret, "request touch IRQ\n");
	if (drm_is_panel_follower(&spi->dev)) {
		ts->panel_follower.funcs = &nvt_panel_funcs;
		ret = devm_drm_panel_add_follower(&spi->dev,
						  &ts->panel_follower);
		if (ret)
			return dev_err_probe(&spi->dev, ret,
					     "register panel follower\n");
		/* Expose power/wakeup but keep normal rail-off sleep by default. */
		device_set_wakeup_capable(&spi->dev, true);
		dev_info(&spi->dev, "touch power follows panel preparation\n");
	} else {
		ts->panel_ready = true;
		schedule_work(&ts->resume_work);
	}
	return devm_add_action_or_reset(&spi->dev, nvt_shutdown_events, ts);
}

static int nt36532e_suspend(struct device *dev)
{
	nvt_quiesce(dev_get_drvdata(dev), true);
	return 0;
}
static int nt36532e_resume(struct device *dev)
{
	struct nt36532e *ts = dev_get_drvdata(dev);

	mutex_lock(&ts->lock);
	ts->suspended = false;
	if (ts->panel_ready) {
		nvt_disarm_gesture(ts);
		schedule_work(&ts->resume_work);
	} else if (ts->gesture_pending) {
		ts->gesture_pending = false;
		if (mutex_trylock(&ts->panel_follower.panel->follower_lock)) {
			nvt_gesture_event(ts);
			mutex_unlock(&ts->panel_follower.panel->follower_lock);
		}
	}
	mutex_unlock(&ts->lock);
	return 0;
}
static DEFINE_SIMPLE_DEV_PM_OPS(nt36532e_pm, nt36532e_suspend, nt36532e_resume);
static const struct of_device_id nt36532e_of_match[] = {
	{ .compatible = "novatek,nt36532e" },
	{}
};
MODULE_DEVICE_TABLE(of, nt36532e_of_match);
static const struct spi_device_id nt36532e_spi_ids[] = {
	{ "nt36532e" },
	{}
};
MODULE_DEVICE_TABLE(spi, nt36532e_spi_ids);
static struct spi_driver nt36532e_driver = {
	.driver = { .name = "nt36532e",
		    .of_match_table = nt36532e_of_match,
		    .pm = pm_sleep_ptr(&nt36532e_pm),
		    .dev_groups = nvt_groups },
	.id_table = nt36532e_spi_ids,
	.probe = nt36532e_probe
};
module_spi_driver(nt36532e_driver);
MODULE_DESCRIPTION("Novatek NT36532E no-flash SPI touchscreen and pen");
MODULE_LICENSE("GPL");
