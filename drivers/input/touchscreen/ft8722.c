// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech FT8722 SPI touchscreen and volatile firmware loader.
 * Protocol based on the Xiaomi camellian-t-oss FocalTech driver.
 * Copyright (c) 2012-2020, FocalTech Systems, Ltd.
 */
#include <linux/crc-ccitt.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <drm/drm_panel.h>

#define FT8722_CONTACTS		10
#define FT8722_FRAME_LEN	(2 + 6 * FT8722_CONTACTS)
#define FT8722_SPI_HEADER	4
#define FT8722_DATA_OFFSET	7
#define FT8722_PACKET_SIZE	(SZ_32K - 16)
#define FT8722_APP_INFO		0x100
#define FT8722_DRAM_BASE	0xd00000
/* The firmware file holds three images: normal, factory test and gesture */
#define FT8722_GESTURE_IMAGE	(2 * 88 * SZ_1K)

#define FT8722_REG_GESTURE_EN	0xd0
#define FT8722_GESTURE_DATA_LEN	4	/* enabled, reserved, gesture, points */
#define FT8722_GESTURE_DOUBLE_TAP	0x24

/* Which gestures to report, one bit each */
static const u8 ft8722_gesture_mask_regs[] = {
	0xd1, 0xd2, 0xd5, 0xd6, 0xd7, 0xd8
};

/* The panel's supplies, which the chip needs to sense touches */
static const struct regulator_bulk_data ft8722_supplies[] = {
	{ .supply = "vddpos" },
	{ .supply = "vddneg" },
};

struct ft8722 {
	struct spi_device *spi;
	struct gpio_desc *reset;
	struct input_dev *input;
	struct touchscreen_properties props;
	struct drm_panel_follower follower;
	struct regulator_bulk_data *supplies;
	const struct firmware *fw;
	struct work_struct resume_work;
	bool gesture_mode;
	u8 *tx;
	u8 *rx;
};

static int ft8722_transfer(struct ft8722 *ts, u8 command, const u8 *out,
			   u8 *in, size_t count)
{
	struct spi_transfer transfer = {
		.tx_buf = ts->tx,
		.rx_buf = ts->rx,
		.len = count ? FT8722_DATA_OFFSET + count : FT8722_SPI_HEADER,
	};
	int attempt, ret;
	const u8 *payload = ts->rx + FT8722_DATA_OFFSET;

	if (count > FT8722_PACKET_SIZE)
		return -EMSGSIZE;
	if (in)
		transfer.len += sizeof(u16);
	memset(ts->tx, 0, transfer.len);
	ts->tx[0] = command;
	ts->tx[1] = in ? 0xa0 : 0;
	put_unaligned_be16(count, ts->tx + 2);
	if (out)
		memcpy(ts->tx + FT8722_DATA_OFFSET, out, count);

	for (attempt = 0; attempt < 3; attempt++) {
		ret = spi_sync_transfer(ts->spi, &transfer, 1);
		usleep_range(150, 220);
		if (ret)
			continue;
		if (ts->rx[3] & 0xa0) {
			ret = -EIO;
			continue;
		}
		if (in && crc_ccitt(0xffff, payload, count) !=
		    get_unaligned_le16(payload + count)) {
			ret = -EBADMSG;
			continue;
		}
		if (in)
			memcpy(in, payload, count);
		return 0;
	}

	return ret;
}

static int ft8722_enter_rom(struct ft8722 *ts)
{
	u8 id[2] = {};
	int attempt, retry, ret = 0;

	for (attempt = 0; attempt < 3; attempt++) {
		gpiod_set_value_cansleep(ts->reset, 1);
		usleep_range(2000, 2500);
		gpiod_set_value_cansleep(ts->reset, 0);
		usleep_range(8000, 9000);
		for (retry = 0; retry < 3; retry++) {
			u8 key = 0xaa;

			/* The vendor probe sends 55 aa before reading the ROM ID. */
			ret = ft8722_transfer(ts, 0x55,
					      retry == 0 ? &key : NULL, NULL,
					      retry == 0 ? sizeof(key) : 0);
			if (ret)
				continue;
			usleep_range(8000, 9000);
			ret = ft8722_transfer(ts, 0x90, NULL, id, sizeof(id));
			if (!ret && id[0] == 0x87 && id[1] == 0x22)
				return 0;
		}
	}

	dev_err(&ts->spi->dev, "ROM ID read failed: %d (response %*ph)\n",
		ret, 11, ts->rx);
	return -ENODEV;
}

static int ft8722_check_ecc(struct ft8722 *ts, const u8 *data, size_t size)
{
	u8 range[6], result[2];
	u16 ecc = 0;
	int ret, attempt;
	size_t i;

	put_unaligned_be24(0, range);
	put_unaligned_be24(size, range + 3);
	ret = ft8722_transfer(ts, 0xcc, range, NULL, sizeof(range));
	if (ret)
		return ret;

	usleep_range(2000, 2500);
	for (attempt = 0; attempt < 100; attempt++) {
		ret = ft8722_transfer(ts, 0xce, NULL, result, 1);
		if (ret)
			return ret;
		if (result[0] == 0xa5)
			break;
		usleep_range(1000, 1500);
	}
	if (attempt == 100)
		return -ETIMEDOUT;

	ret = ft8722_transfer(ts, 0xcd, NULL, result, sizeof(result));
	if (ret)
		return ret;

	/* The ROM feeds the low byte of each big-endian word first. */
	for (i = 0; i < size; i += 2) {
		ecc = crc_ccitt_byte(ecc, data[i + 1]);
		ecc = crc_ccitt_byte(ecc, data[i]);
	}

	return ecc == get_unaligned_be16(result) ? 0 : -EBADMSG;
}

static int ft8722_load_ram(struct ft8722 *ts, u32 address, const u8 *data,
			   size_t size)
{
	u8 offset[3];
	size_t pos, count;
	int ret;

	for (pos = 0; pos < size; pos += count) {
		count = min_t(size_t, size - pos, FT8722_PACKET_SIZE);
		put_unaligned_be24(address + pos, offset);
		ret = ft8722_transfer(ts, 0xad, offset, NULL, sizeof(offset));
		if (ret)
			return ret;
		ret = ft8722_transfer(ts, 0xae, data + pos, NULL, count);
		if (ret)
			return ret;
		msleep(3);
	}

	return ft8722_check_ecc(ts, data, size);
}

static int ft8722_load_image(struct ft8722 *ts, size_t image)
{
	const u8 *data = ts->fw->data + image;
	size_t size = ts->fw->size - image;
	const u8 *info;
	size_t pram, dram;
	int ret, attempt;
	u8 model, version;

	if (ts->fw->size < image + FT8722_APP_INFO + 12)
		return -EINVAL;
	info = data + FT8722_APP_INFO;
	pram = get_unaligned_be16(info) * 2;
	dram = get_unaligned_be16(info + 8) * 2;
	if (!pram || !dram || pram + dram > size ||
	    pram / 2 + get_unaligned_be16(info + 2) != U16_MAX ||
	    dram / 2 + get_unaligned_be16(info + 10) != U16_MAX)
		return -EINVAL;

	ret = ft8722_enter_rom(ts);
	if (ret)
		return ret;
	ret = ft8722_load_ram(ts, 0, data, pram);
	if (ret) {
		dev_err(&ts->spi->dev, "PRAM upload failed: %d\n", ret);
		return ret;
	}
	ret = ft8722_load_ram(ts, FT8722_DRAM_BASE, data + pram, dram);
	if (ret) {
		dev_err(&ts->spi->dev, "DRAM upload failed: %d\n", ret);
		return ret;
	}
	ret = ft8722_transfer(ts, 0x08, NULL, NULL, 0);
	if (ret)
		return ret;

	for (attempt = 0; attempt < 10; attempt++) {
		msleep(20);
		ret = ft8722_transfer(ts, 0xa3, NULL, &model, 1);
		if (!ret && model == 0x87) {
			ret = ft8722_transfer(ts, 0xa6, NULL, &version, 1);
			if (!ret)
				dev_dbg(&ts->spi->dev, "FT8722 firmware v%02x running\n",
					version);
			return 0;
		}
	}

	return -ETIMEDOUT;
}

static int ft8722_start(struct ft8722 *ts, size_t image)
{
	int attempt, ret;

	for (attempt = 0; attempt < 3; attempt++) {
		ret = ft8722_load_image(ts, image);
		if (!ret || ret == -EINVAL)
			break;
	}

	return ret;
}

static int ft8722_start_gesture(struct ft8722 *ts)
{
	u8 mask = 0xff, enable = 1, state;
	int attempt, ret, i;

	ret = ft8722_start(ts, FT8722_GESTURE_IMAGE);
	if (ret)
		return ret;

	for (attempt = 0; attempt < 5; attempt++) {
		for (i = 0; i < ARRAY_SIZE(ft8722_gesture_mask_regs); i++)
			ft8722_transfer(ts, ft8722_gesture_mask_regs[i], &mask,
					NULL, 1);
		ft8722_transfer(ts, FT8722_REG_GESTURE_EN, &enable, NULL, 1);
		usleep_range(1000, 1500);
		ret = ft8722_transfer(ts, FT8722_REG_GESTURE_EN, NULL, &state, 1);
		if (!ret && state == enable)
			return 0;
	}

	return ret ?: -EIO;
}

/* The gesture follows the touch frame. */
static void ft8722_report_gesture(struct ft8722 *ts)
{
	u8 frame[FT8722_FRAME_LEN + FT8722_GESTURE_DATA_LEN];
	const u8 *gesture = frame + FT8722_FRAME_LEN;
	int ret;

	ret = ft8722_transfer(ts, 0x01, NULL, frame, sizeof(frame));
	if (ret) {
		dev_warn_ratelimited(&ts->spi->dev, "gesture failed: %d\n", ret);
		return;
	}

	if (gesture[0] != 1 || gesture[2] != FT8722_GESTURE_DOUBLE_TAP)
		return;

	input_report_key(ts->input, KEY_WAKEUP, 1);
	input_sync(ts->input);
	input_report_key(ts->input, KEY_WAKEUP, 0);
	input_sync(ts->input);
}

static irqreturn_t ft8722_irq(int irq, void *data)
{
	struct ft8722 *ts = data;
	u8 frame[FT8722_FRAME_LEN];
	unsigned int i, x, y, id, event;
	const u8 *point;
	int ret;

	if (ts->gesture_mode) {
		ft8722_report_gesture(ts);
		return IRQ_HANDLED;
	}

	ret = ft8722_transfer(ts, 0x01, NULL, frame, sizeof(frame));
	if (ret) {
		dev_warn_ratelimited(&ts->spi->dev, "touch frame failed: %d\n", ret);
		return IRQ_HANDLED;
	}

	if ((frame[1] & 0x0f) > FT8722_CONTACTS)
		return IRQ_HANDLED;

	for (i = 0; i < FT8722_CONTACTS; i++) {
		point = &frame[2 + i * 6];
		id = point[2] >> 4;
		if (id >= FT8722_CONTACTS)
			break;
		event = point[0] >> 6;
		if (event != 0 && event != 2)
			continue;
		x = get_unaligned_be16(point) & 0x0fff;
		y = get_unaligned_be16(point + 2) & 0x0fff;
		if (x > ts->props.max_x || y > ts->props.max_y)
			continue;
		input_mt_slot(ts->input, id);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->props, x, y, true);
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	return IRQ_HANDLED;
}

static void ft8722_leave_gesture_mode(struct ft8722 *ts)
{
	ts->gesture_mode = false;
	regulator_bulk_disable(ARRAY_SIZE(ft8722_supplies), ts->supplies);
}

/* Loading the firmware is slow, so don't hold up the display for it. */
static void ft8722_resume_work(struct work_struct *work)
{
	struct ft8722 *ts = container_of(work, struct ft8722, resume_work);
	int ret;

	disable_irq(ts->spi->irq);

	ret = ft8722_start(ts, 0);
	if (ret)
		dev_err(&ts->spi->dev, "controller restart failed: %d\n", ret);
	ft8722_leave_gesture_mode(ts);

	enable_irq(ts->spi->irq);
}

static int ft8722_panel_enabled(struct drm_panel_follower *follower)
{
	struct ft8722 *ts = container_of(follower, struct ft8722, follower);

	if (ts->gesture_mode)
		schedule_work(&ts->resume_work);
	else
		enable_irq(ts->spi->irq);

	return 0;
}

/* The normal firmware reports phantom touches while the panel is off. */
static int ft8722_panel_disabling(struct drm_panel_follower *follower)
{
	struct ft8722 *ts = container_of(follower, struct ft8722, follower);

	flush_work(&ts->resume_work);
	disable_irq(ts->spi->irq);

	/* Lift any fingers that are still down. */
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return 0;
}

/* The screen is dark by now, so loading the firmware doesn't delay that. */
static int ft8722_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct ft8722 *ts = container_of(follower, struct ft8722, follower);
	int ret;

	if (!device_may_wakeup(&ts->spi->dev))
		return 0;

	ret = regulator_bulk_enable(ARRAY_SIZE(ft8722_supplies), ts->supplies);
	if (ret)
		return ret;

	/* Even if this fails, the normal firmware has to be loaded again. */
	ts->gesture_mode = true;
	ret = ft8722_start_gesture(ts);
	if (ret)
		dev_err(&ts->spi->dev, "cannot start gesture mode: %d\n", ret);
	enable_irq(ts->spi->irq);

	return 0;
}

static void ft8722_stop(void *data)
{
	struct ft8722 *ts = data;

	flush_work(&ts->resume_work);
	if (ts->gesture_mode) {
		disable_irq(ts->spi->irq);
		ft8722_leave_gesture_mode(ts);
	}
}

static void ft8722_release_firmware(void *data)
{
	release_firmware(data);
}

static const struct drm_panel_follower_funcs ft8722_follower_funcs = {
	.panel_enabled = ft8722_panel_enabled,
	.panel_disabling = ft8722_panel_disabling,
	.panel_unpreparing = ft8722_panel_unpreparing,
};

static int ft8722_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	const char *filename;
	struct ft8722 *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->spi = spi;
	spi_set_drvdata(spi, ts);
	ts->tx = devm_kmalloc(dev, FT8722_DATA_OFFSET + FT8722_PACKET_SIZE + 2,
			      GFP_KERNEL);
	ts->rx = devm_kmalloc(dev, FT8722_DATA_OFFSET + FT8722_PACKET_SIZE + 2,
			      GFP_KERNEL);
	if (!ts->tx || !ts->rx)
		return -ENOMEM;

	ts->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset))
		return dev_err_probe(dev, PTR_ERR(ts->reset), "reset GPIO missing\n");

	ret = device_property_read_string(dev, "firmware-name", &filename);
	if (ret)
		return dev_err_probe(dev, ret, "firmware-name missing\n");
	ret = request_firmware_direct(&ts->fw, filename, dev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot load %s\n", filename);
	ret = devm_add_action_or_reset(dev, ft8722_release_firmware,
				       (void *)ts->fw);
	if (ret)
		return ret;
	ret = ft8722_start(ts, 0);
	if (ret)
		return dev_err_probe(dev, ret, "controller startup failed\n");

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;
	ts->input->name = "FocalTech FT8722 Touchscreen";
	ts->input->id.bustype = BUS_SPI;
	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, 0, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, 0, 0, 0);
	input_set_capability(ts->input, EV_KEY, KEY_WAKEUP);
	touchscreen_parse_properties(ts->input, true, &ts->props);
	ret = input_mt_init_slots(ts->input, FT8722_CONTACTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;
	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, ft8722_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), ts);
	if (ret)
		return ret;

	if (!drm_is_panel_follower(dev)) {
		enable_irq(ts->spi->irq);
		return 0;
	}

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(ft8722_supplies),
					    ft8722_supplies, &ts->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get the supplies\n");

	device_init_wakeup(dev, device_property_read_bool(dev, "wakeup-source"));

	INIT_WORK(&ts->resume_work, ft8722_resume_work);
	ret = devm_add_action_or_reset(dev, ft8722_stop, ts);
	if (ret)
		return ret;

	ts->follower.funcs = &ft8722_follower_funcs;
	ret = devm_drm_panel_add_follower(dev, &ts->follower);
	if (ret)
		return dev_err_probe(dev, ret, "cannot follow the panel\n");

	return 0;
}

/*
 * A gesture can only be read once the SPI controller has resumed, so leave its
 * interrupt pending until then.
 */
static int ft8722_suspend(struct device *dev)
{
	struct ft8722 *ts = dev_get_drvdata(dev);

	if (ts->gesture_mode) {
		disable_irq(ts->spi->irq);
		enable_irq_wake(ts->spi->irq);
	}

	return 0;
}

static int ft8722_resume(struct device *dev)
{
	struct ft8722 *ts = dev_get_drvdata(dev);

	if (ts->gesture_mode) {
		disable_irq_wake(ts->spi->irq);
		enable_irq(ts->spi->irq);
	}

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ft8722_pm_ops, ft8722_suspend, ft8722_resume);

static const struct of_device_id ft8722_of_match[] = {
	{ .compatible = "focaltech,ft8722" },
	{}
};
MODULE_DEVICE_TABLE(of, ft8722_of_match);

static const struct spi_device_id ft8722_spi_ids[] = {
	{ .name = "ft8722" },
	{}
};
MODULE_DEVICE_TABLE(spi, ft8722_spi_ids);

static struct spi_driver ft8722_driver = {
	.driver = {
		.name = "ft8722",
		.of_match_table = ft8722_of_match,
		.pm = pm_sleep_ptr(&ft8722_pm_ops),
	},
	.probe = ft8722_probe,
	.id_table = ft8722_spi_ids,
};
module_spi_driver(ft8722_driver);

MODULE_DESCRIPTION("FocalTech FT8722 SPI touchscreen");
MODULE_LICENSE("GPL");
