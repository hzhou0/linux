// SPDX-License-Identifier: GPL-2.0
/*
 * V4L2 driver for the OmniVision OV48B image sensor
 *
 * Copyright (C) 2019 MediaTek Inc.
 */

#include <linux/array_size.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#include <media/mipi-csi2.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>

/*
 * The module's calibration of the pixels for phase detection and of the
 * crosstalk. The first bytes of the former belong to registers of their own.
 */
#define OV48B_REG_PHASE_HEAD		0x5c0a
#define OV48B_PHASE_HEAD_SKIP		4
#define OV48B_PHASE_HEAD_SIZE		12
#define OV48B_REG_PHASE			0x5900
#define OV48B_PHASE_SIZE		732
#define OV48B_REG_CROSSTALK		0x53c0
#define OV48B_CROSSTALK_SIZE		288

#define OV48B_XVCLK_FREQ		(26 * HZ_PER_MHZ)
#define OV48B_DATA_LANES		4

#define OV48B_REG_MODE_SELECT		CCI_REG8(0x0100)
#define OV48B_MODE_STANDBY		0x00
#define OV48B_MODE_STREAMING		0x01

#define OV48B_REG_SOFT_RESET		CCI_REG8(0x0103)
#define OV48B_SOFT_RESET		0x01

#define OV48B_REG_CHIP_ID		CCI_REG16(0x300b)
#define OV48B_CHIP_ID			0x4842

#define OV48B_REG_EXPOSURE		CCI_REG24(0x3500)
#define OV48B_EXPOSURE_MIN		8
#define OV48B_EXPOSURE_MARGIN		22

#define OV48B_REG_ANALOG_GAIN		CCI_REG16(0x3508)
#define OV48B_ANALOG_GAIN_MIN		0x100
#define OV48B_ANALOG_GAIN_MAX		0xf80

#define OV48B_REG_VTS			CCI_REG16(0x380e)
#define OV48B_VTS_MAX			0xffff

#define OV48B_REG_TEST_PATTERN		CCI_REG8(0x5081)
#define OV48B_TEST_PATTERN_ENABLE	BIT(0)

/*
 * The sensor counts a line in 117 MHz clocks, four pixels each. HTS and the
 * pixel rate are in pixels.
 */
#define OV48B_PIXELS_PER_CLOCK		4
#define OV48B_PIXEL_RATE		(117 * HZ_PER_MHZ * OV48B_PIXELS_PER_CLOCK)

#define OV48B_LINK_FREQ_595MHZ		(595 * HZ_PER_MHZ)

#define OV48B_NATIVE_WIDTH		8000
#define OV48B_NATIVE_HEIGHT		6000

static const char * const ov48b_supply_names[] = {
	"dovdd",	/* Digital I/O power */
	"avdd",		/* Analog power */
	"dvdd",		/* Digital core power */
};

static const s64 ov48b_link_freqs[] = {
	OV48B_LINK_FREQ_595MHZ,
};

struct ov48b_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	u32 exposure;
	struct v4l2_rect crop;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct ov48b {
	struct device *dev;
	struct regmap *cci;
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct clk *xvclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ov48b_supply_names)];

	struct v4l2_ctrl_handler handler;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	/* From the module's memory chip, NULL if there is none */
	u8 *phase;
	u8 *crosstalk;
};

static const struct cci_reg_sequence ov48b_init_regs[] = {
	{ CCI_REG8(0x0102), 0x01 },
	{ CCI_REG8(0x0301), 0xc8 },
	{ CCI_REG8(0x0302), 0x31 },
	{ CCI_REG8(0x0303), 0x05 },
	{ CCI_REG8(0x0304), 0x01 },
	{ CCI_REG8(0x0305), 0x6e },
	{ CCI_REG8(0x0306), 0x04 },
	{ CCI_REG8(0x0309), 0x52 },
	{ CCI_REG8(0x0320), 0x12 },
	{ CCI_REG8(0x0323), 0x05 },
	{ CCI_REG8(0x0324), 0x02 },
	{ CCI_REG8(0x0325), 0xd0 },
	{ CCI_REG8(0x0326), 0xd9 },
	{ CCI_REG8(0x0327), 0x0a },
	{ CCI_REG8(0x0329), 0x01 },
	{ CCI_REG8(0x032a), 0x07 },
	{ CCI_REG8(0x032b), 0x02 },
	{ CCI_REG8(0x032f), 0x0c },
	{ CCI_REG8(0x0343), 0x05 },
	{ CCI_REG8(0x0344), 0x01 },
	{ CCI_REG8(0x0345), 0x80 },
	{ CCI_REG8(0x0346), 0xc0 },
	{ CCI_REG8(0x0349), 0x01 },
	{ CCI_REG8(0x0350), 0x01 },
	{ CCI_REG8(0x034b), 0x00 },
	{ CCI_REG8(0x034a), 0x05 },
	{ CCI_REG8(0x0361), 0x00 },
	{ CCI_REG8(0x3010), 0x01 },
	{ CCI_REG8(0x3012), 0x41 },
	{ CCI_REG8(0x3016), 0xf0 },
	{ CCI_REG8(0x3018), 0xf0 },
	{ CCI_REG8(0x3019), 0xd2 },
	{ CCI_REG8(0x301b), 0x16 },
	{ CCI_REG8(0x3022), 0xd0 },
	{ CCI_REG8(0x3025), 0x03 },
	{ CCI_REG8(0x3026), 0x00 },
	{ CCI_REG8(0x3027), 0x00 },
	{ CCI_REG8(0x3028), 0xc3 },
	{ CCI_REG8(0x3107), 0x0a },
	{ CCI_REG8(0x3200), 0x00 },
	{ CCI_REG8(0x3201), 0x16 },
	{ CCI_REG8(0x3202), 0x2c },
	{ CCI_REG8(0x3203), 0x42 },
	{ CCI_REG8(0x3204), 0x58 },
	{ CCI_REG8(0x3205), 0x5a },
	{ CCI_REG8(0x3223), 0x5b },
	{ CCI_REG8(0x3224), 0x5c },
	{ CCI_REG8(0x3225), 0x5d },
	{ CCI_REG8(0x3226), 0x5e },
	{ CCI_REG8(0x3216), 0x00 },
	{ CCI_REG8(0x3218), 0x00 },
	{ CCI_REG8(0x3400), 0x04 },
	{ CCI_REG8(0x3406), 0x20 },
	{ CCI_REG8(0x340c), 0xff },
	{ CCI_REG8(0x340e), 0xff },
	{ CCI_REG8(0x3421), 0x08 },
	{ CCI_REG8(0x3423), 0x15 },
	{ CCI_REG8(0x3424), 0x40 },
	{ CCI_REG8(0x3425), 0x10 },
	{ CCI_REG8(0x3426), 0x11 },
	{ CCI_REG8(0x3501), 0x0b },
	{ CCI_REG8(0x3502), 0x00 },
	{ CCI_REG8(0x3504), 0x08 },
	{ CCI_REG8(0x3508), 0x03 },
	{ CCI_REG8(0x3509), 0x00 },
	{ CCI_REG8(0x350a), 0x01 },
	{ CCI_REG8(0x350b), 0x00 },
	{ CCI_REG8(0x350c), 0x00 },
	{ CCI_REG8(0x3602), 0x00 },
	{ CCI_REG8(0x3603), 0x00 },
	{ CCI_REG8(0x3607), 0x01 },
	{ CCI_REG8(0x3608), 0x35 },
	{ CCI_REG8(0x3609), 0x80 },
	{ CCI_REG8(0x360a), 0x00 },
	{ CCI_REG8(0x360b), 0x7f },
	{ CCI_REG8(0x3618), 0x2a },
	{ CCI_REG8(0x3619), 0x90 },
	{ CCI_REG8(0x361b), 0x2a },
	{ CCI_REG8(0x361c), 0x90 },
	{ CCI_REG8(0x361d), 0x98 },
	{ CCI_REG8(0x361e), 0x07 },
	{ CCI_REG8(0x3621), 0x08 },
	{ CCI_REG8(0x3622), 0x11 },
	{ CCI_REG8(0x3623), 0x08 },
	{ CCI_REG8(0x3624), 0x18 },
	{ CCI_REG8(0x3626), 0xf9 },
	{ CCI_REG8(0x3627), 0x11 },
	{ CCI_REG8(0x3628), 0x88 },
	{ CCI_REG8(0x3629), 0x0d },
	{ CCI_REG8(0x362c), 0x77 },
	{ CCI_REG8(0x362e), 0x00 },
	{ CCI_REG8(0x3631), 0xf2 },
	{ CCI_REG8(0x3632), 0xf2 },
	{ CCI_REG8(0x3633), 0x08 },
	{ CCI_REG8(0x3634), 0x08 },
	{ CCI_REG8(0x3635), 0x28 },
	{ CCI_REG8(0x3636), 0x28 },
	{ CCI_REG8(0x3637), 0xcc },
	{ CCI_REG8(0x3638), 0xcc },
	{ CCI_REG8(0x3639), 0xc0 },
	{ CCI_REG8(0x363a), 0x52 },
	{ CCI_REG8(0x363b), 0x0b },
	{ CCI_REG8(0x363c), 0x13 },
	{ CCI_REG8(0x363e), 0x47 },
	{ CCI_REG8(0x363d), 0x25 },
	{ CCI_REG8(0x363f), 0x08 },
	{ CCI_REG8(0x3643), 0x00 },
	{ CCI_REG8(0x3644), 0x40 },
	{ CCI_REG8(0x3680), 0x00 },
	{ CCI_REG8(0x3683), 0x00 },
	{ CCI_REG8(0x3684), 0x07 },
	{ CCI_REG8(0x3685), 0x12 },
	{ CCI_REG8(0x3688), 0x00 },
	{ CCI_REG8(0x3689), 0x27 },
	{ CCI_REG8(0x368a), 0x3a },
	{ CCI_REG8(0x368b), 0x04 },
	{ CCI_REG8(0x368e), 0x0f },
	{ CCI_REG8(0x3700), 0x2e },
	{ CCI_REG8(0x3701), 0x08 },
	{ CCI_REG8(0x3702), 0x46 },
	{ CCI_REG8(0x3703), 0x35 },
	{ CCI_REG8(0x3704), 0x06 },
	{ CCI_REG8(0x3705), 0x00 },
	{ CCI_REG8(0x3706), 0x2a },
	{ CCI_REG8(0x3707), 0x08 },
	{ CCI_REG8(0x3708), 0x3a },
	{ CCI_REG8(0x3709), 0x7a },
	{ CCI_REG8(0x370a), 0x00 },
	{ CCI_REG8(0x370b), 0x62 },
	{ CCI_REG8(0x370c), 0x0b },
	{ CCI_REG8(0x3711), 0x00 },
	{ CCI_REG8(0x3712), 0x50 },
	{ CCI_REG8(0x3713), 0x00 },
	{ CCI_REG8(0x3714), 0x63 },
	{ CCI_REG8(0x3716), 0x44 },
	{ CCI_REG8(0x3717), 0x02 },
	{ CCI_REG8(0x3718), 0x14 },
	{ CCI_REG8(0x3719), 0x11 },
	{ CCI_REG8(0x371a), 0x1c },
	{ CCI_REG8(0x371b), 0xd0 },
	{ CCI_REG8(0x371c), 0x04 },
	{ CCI_REG8(0x371d), 0x22 },
	{ CCI_REG8(0x371e), 0x13 },
	{ CCI_REG8(0x371f), 0x0b },
	{ CCI_REG8(0x3720), 0x08 },
	{ CCI_REG8(0x3721), 0x15 },
	{ CCI_REG8(0x3722), 0x05 },
	{ CCI_REG8(0x3723), 0x00 },
	{ CCI_REG8(0x3724), 0x08 },
	{ CCI_REG8(0x3725), 0x32 },
	{ CCI_REG8(0x3727), 0x22 },
	{ CCI_REG8(0x3728), 0x11 },
	{ CCI_REG8(0x372a), 0x00 },
	{ CCI_REG8(0x372b), 0x8a },
	{ CCI_REG8(0x3730), 0x00 },
	{ CCI_REG8(0x3731), 0x00 },
	{ CCI_REG8(0x3732), 0x06 },
	{ CCI_REG8(0x3733), 0x06 },
	{ CCI_REG8(0x3734), 0x06 },
	{ CCI_REG8(0x3735), 0x06 },
	{ CCI_REG8(0x3736), 0x0a },
	{ CCI_REG8(0x3737), 0x02 },
	{ CCI_REG8(0x3738), 0x0a },
	{ CCI_REG8(0x3739), 0x02 },
	{ CCI_REG8(0x373a), 0x0a },
	{ CCI_REG8(0x373b), 0x20 },
	{ CCI_REG8(0x373c), 0x0a },
	{ CCI_REG8(0x373d), 0x26 },
	{ CCI_REG8(0x373e), 0x0a },
	{ CCI_REG8(0x373f), 0x28 },
	{ CCI_REG8(0x3740), 0x06 },
	{ CCI_REG8(0x3741), 0x04 },
	{ CCI_REG8(0x3742), 0x06 },
	{ CCI_REG8(0x3743), 0x0a },
	{ CCI_REG8(0x3744), 0x16 },
	{ CCI_REG8(0x3745), 0x0a },
	{ CCI_REG8(0x3746), 0x16 },
	{ CCI_REG8(0x3747), 0x50 },
	{ CCI_REG8(0x3748), 0x00 },
	{ CCI_REG8(0x3749), 0xf0 },
	{ CCI_REG8(0x374a), 0x02 },
	{ CCI_REG8(0x374b), 0x02 },
	{ CCI_REG8(0x374c), 0x08 },
	{ CCI_REG8(0x374d), 0x03 },
	{ CCI_REG8(0x374e), 0x05 },
	{ CCI_REG8(0x374f), 0x08 },
	{ CCI_REG8(0x3751), 0x07 },
	{ CCI_REG8(0x3752), 0x02 },
	{ CCI_REG8(0x3753), 0x01 },
	{ CCI_REG8(0x3754), 0x66 },
	{ CCI_REG8(0x3758), 0x03 },
	{ CCI_REG8(0x375b), 0x00 },
	{ CCI_REG8(0x375c), 0x00 },
	{ CCI_REG8(0x375d), 0x02 },
	{ CCI_REG8(0x375e), 0x02 },
	{ CCI_REG8(0x3760), 0x08 },
	{ CCI_REG8(0x3761), 0x10 },
	{ CCI_REG8(0x3762), 0x08 },
	{ CCI_REG8(0x3763), 0x08 },
	{ CCI_REG8(0x3764), 0x08 },
	{ CCI_REG8(0x3765), 0x10 },
	{ CCI_REG8(0x3766), 0x18 },
	{ CCI_REG8(0x3767), 0x28 },
	{ CCI_REG8(0x3768), 0x00 },
	{ CCI_REG8(0x3769), 0x08 },
	{ CCI_REG8(0x376a), 0x10 },
	{ CCI_REG8(0x376b), 0x00 },
	{ CCI_REG8(0x376d), 0x1b },
	{ CCI_REG8(0x3770), 0x30 },
	{ CCI_REG8(0x3773), 0x42 },
	{ CCI_REG8(0x3774), 0x10 },
	{ CCI_REG8(0x3775), 0x00 },
	{ CCI_REG8(0x3776), 0x12 },
	{ CCI_REG8(0x3777), 0x14 },
	{ CCI_REG8(0x3778), 0x0e },
	{ CCI_REG8(0x3779), 0x22 },
	{ CCI_REG8(0x377a), 0x24 },
	{ CCI_REG8(0x377b), 0x46 },
	{ CCI_REG8(0x377c), 0x14 },
	{ CCI_REG8(0x377d), 0x04 },
	{ CCI_REG8(0x377e), 0x16 },
	{ CCI_REG8(0x377f), 0x04 },
	{ CCI_REG8(0x379b), 0x10 },
	{ CCI_REG8(0x379c), 0x10 },
	{ CCI_REG8(0x379d), 0x10 },
	{ CCI_REG8(0x379e), 0x30 },
	{ CCI_REG8(0x379f), 0x30 },
	{ CCI_REG8(0x37a0), 0x0c },
	{ CCI_REG8(0x37a1), 0x0c },
	{ CCI_REG8(0x37a2), 0x04 },
	{ CCI_REG8(0x37a3), 0x0c },
	{ CCI_REG8(0x37a4), 0x04 },
	{ CCI_REG8(0x37a5), 0x00 },
	{ CCI_REG8(0x37a6), 0x00 },
	{ CCI_REG8(0x37a7), 0x18 },
	{ CCI_REG8(0x37a8), 0x0a },
	{ CCI_REG8(0x37a9), 0x08 },
	{ CCI_REG8(0x37aa), 0x08 },
	{ CCI_REG8(0x37ab), 0x0d },
	{ CCI_REG8(0x37ac), 0x14 },
	{ CCI_REG8(0x37ad), 0x14 },
	{ CCI_REG8(0x37ae), 0x14 },
	{ CCI_REG8(0x37b0), 0x40 },
	{ CCI_REG8(0x37b1), 0x40 },
	{ CCI_REG8(0x37b2), 0x30 },
	{ CCI_REG8(0x37b3), 0x46 },
	{ CCI_REG8(0x37b4), 0x46 },
	{ CCI_REG8(0x37b5), 0x36 },
	{ CCI_REG8(0x37b6), 0x00 },
	{ CCI_REG8(0x37b7), 0x00 },
	{ CCI_REG8(0x37b8), 0x00 },
	{ CCI_REG8(0x37b9), 0x00 },
	{ CCI_REG8(0x37ba), 0x00 },
	{ CCI_REG8(0x37bc), 0x00 },
	{ CCI_REG8(0x37bd), 0x00 },
	{ CCI_REG8(0x37be), 0x00 },
	{ CCI_REG8(0x37bf), 0x00 },
	{ CCI_REG8(0x37c0), 0x03 },
	{ CCI_REG8(0x37c1), 0x02 },
	{ CCI_REG8(0x37c2), 0x06 },
	{ CCI_REG8(0x37c3), 0x04 },
	{ CCI_REG8(0x37c4), 0x01 },
	{ CCI_REG8(0x37c5), 0x06 },
	{ CCI_REG8(0x37c8), 0x04 },
	{ CCI_REG8(0x37c9), 0x04 },
	{ CCI_REG8(0x37ca), 0xf9 },
	{ CCI_REG8(0x37cb), 0x10 },
	{ CCI_REG8(0x37cc), 0xf0 },
	{ CCI_REG8(0x37cd), 0x02 },
	{ CCI_REG8(0x37ce), 0x0a },
	{ CCI_REG8(0x37cf), 0x02 },
	{ CCI_REG8(0x37d0), 0x0a },
	{ CCI_REG8(0x37d1), 0x02 },
	{ CCI_REG8(0x37d2), 0x0a },
	{ CCI_REG8(0x37d3), 0x02 },
	{ CCI_REG8(0x37d4), 0x00 },
	{ CCI_REG8(0x37d5), 0x10 },
	{ CCI_REG8(0x37d6), 0x01 },
	{ CCI_REG8(0x37d7), 0x44 },
	{ CCI_REG8(0x37d8), 0x06 },
	{ CCI_REG8(0x37d9), 0x00 },
	{ CCI_REG8(0x37da), 0x10 },
	{ CCI_REG8(0x37dc), 0x06 },
	{ CCI_REG8(0x37de), 0x02 },
	{ CCI_REG8(0x37df), 0x80 },
	{ CCI_REG8(0x37e0), 0x03 },
	{ CCI_REG8(0x37e1), 0x04 },
	{ CCI_REG8(0x37e2), 0x06 },
	{ CCI_REG8(0x37e3), 0x18 },
	{ CCI_REG8(0x37e4), 0x0a },
	{ CCI_REG8(0x37e5), 0x16 },
	{ CCI_REG8(0x37e6), 0x0a },
	{ CCI_REG8(0x37e7), 0x16 },
	{ CCI_REG8(0x37e8), 0x0a },
	{ CCI_REG8(0x37e9), 0x1c },
	{ CCI_REG8(0x37eb), 0x06 },
	{ CCI_REG8(0x37ec), 0x06 },
	{ CCI_REG8(0x37ed), 0x0a },
	{ CCI_REG8(0x37ee), 0x02 },
	{ CCI_REG8(0x37f0), 0x0a },
	{ CCI_REG8(0x37f1), 0x02 },
	{ CCI_REG8(0x37f2), 0x0a },
	{ CCI_REG8(0x37f3), 0x02 },
	{ CCI_REG8(0x37f6), 0x03 },
	{ CCI_REG8(0x37f7), 0x02 },
	{ CCI_REG8(0x37f8), 0x3c },
	{ CCI_REG8(0x37f9), 0x02 },
	{ CCI_REG8(0x37fa), 0x02 },
	{ CCI_REG8(0x37fb), 0x02 },
	{ CCI_REG8(0x37fc), 0x00 },
	{ CCI_REG8(0x37fd), 0x00 },
	{ CCI_REG8(0x37fe), 0x00 },
	{ CCI_REG8(0x37ff), 0x00 },
	{ CCI_REG8(0x3800), 0x00 },
	{ CCI_REG8(0x3801), 0x00 },
	{ CCI_REG8(0x3802), 0x00 },
	{ CCI_REG8(0x3803), 0x00 },
	{ CCI_REG8(0x3804), 0x1f },
	{ CCI_REG8(0x3805), 0x5f },
	{ CCI_REG8(0x3806), 0x17 },
	{ CCI_REG8(0x3807), 0x8f },
	{ CCI_REG8(0x3808), 0x0f },
	{ CCI_REG8(0x3809), 0xa0 },
	{ CCI_REG8(0x380a), 0x0b },
	{ CCI_REG8(0x380b), 0xb8 },
	{ CCI_REG8(0x380c), 0x04 },
	{ CCI_REG8(0x380d), 0xc8 },
	{ CCI_REG8(0x380e), 0x0c },
	{ CCI_REG8(0x380f), 0x72 },
	{ CCI_REG8(0x3810), 0x00 },
	{ CCI_REG8(0x3811), 0x09 },
	{ CCI_REG8(0x3812), 0x00 },
	{ CCI_REG8(0x3813), 0x08 },
	{ CCI_REG8(0x3814), 0x11 },
	{ CCI_REG8(0x3815), 0x11 },
	{ CCI_REG8(0x3816), 0x01 },
	{ CCI_REG8(0x3817), 0x10 },
	{ CCI_REG8(0x3818), 0x01 },
	{ CCI_REG8(0x3819), 0x00 },
	{ CCI_REG8(0x381a), 0x18 },
	{ CCI_REG8(0x381b), 0xd4 },
	{ CCI_REG8(0x381c), 0x01 },
	{ CCI_REG8(0x381d), 0x32 },
	{ CCI_REG8(0x381f), 0x02 },
	{ CCI_REG8(0x3820), 0x02 },
	{ CCI_REG8(0x3821), 0x06 },
	{ CCI_REG8(0x3822), 0x10 },
	{ CCI_REG8(0x3823), 0x04 },
	{ CCI_REG8(0x3824), 0x01 },
	{ CCI_REG8(0x3825), 0x32 },
	{ CCI_REG8(0x3826), 0x18 },
	{ CCI_REG8(0x3827), 0xd4 },
	{ CCI_REG8(0x3837), 0x18 },
	{ CCI_REG8(0x383a), 0x00 },
	{ CCI_REG8(0x383b), 0x00 },
	{ CCI_REG8(0x383c), 0x00 },
	{ CCI_REG8(0x383d), 0x09 },
	{ CCI_REG8(0x383e), 0x0c },
	{ CCI_REG8(0x383f), 0x33 },
	{ CCI_REG8(0x3840), 0x00 },
	{ CCI_REG8(0x3841), 0x00 },
	{ CCI_REG8(0x3848), 0x12 },
	{ CCI_REG8(0x3849), 0x40 },
	{ CCI_REG8(0x384a), 0x0d },
	{ CCI_REG8(0x384b), 0xb0 },
	{ CCI_REG8(0x3854), 0x11 },
	{ CCI_REG8(0x3855), 0x11 },
	{ CCI_REG8(0x3856), 0x20 },
	{ CCI_REG8(0x3857), 0x04 },
	{ CCI_REG8(0x3858), 0x40 },
	{ CCI_REG8(0x3859), 0x08 },
	{ CCI_REG8(0x3860), 0x20 },
	{ CCI_REG8(0x3a01), 0x7f },
	{ CCI_REG8(0x3d85), 0x8b },
	{ CCI_REG8(0x3d8c), 0x77 },
	{ CCI_REG8(0x3d8d), 0xa0 },
	{ CCI_REG8(0x3dab), 0x10 },
	{ CCI_REG8(0x3dac), 0x05 },
	{ CCI_REG8(0x3dad), 0x8b },
	{ CCI_REG8(0x3dae), 0x05 },
	{ CCI_REG8(0x3daf), 0x8f },
	{ CCI_REG8(0x3f01), 0x12 },
	{ CCI_REG8(0x4002), 0x13 },
	{ CCI_REG8(0x4009), 0x01 },
	{ CCI_REG8(0x400e), 0xc6 },
	{ CCI_REG8(0x4010), 0xe8 },
	{ CCI_REG8(0x4011), 0x01 },
	{ CCI_REG8(0x4012), 0x7d },
	{ CCI_REG8(0x4015), 0x00 },
	{ CCI_REG8(0x4016), 0x0f },
	{ CCI_REG8(0x4017), 0x00 },
	{ CCI_REG8(0x4018), 0x03 },
	{ CCI_REG8(0x401a), 0x40 },
	{ CCI_REG8(0x401b), 0x10 },
	{ CCI_REG8(0x401e), 0x01 },
	{ CCI_REG8(0x401f), 0xaa },
	{ CCI_REG8(0x4020), 0x04 },
	{ CCI_REG8(0x4021), 0x00 },
	{ CCI_REG8(0x4022), 0x04 },
	{ CCI_REG8(0x4023), 0x00 },
	{ CCI_REG8(0x4024), 0x04 },
	{ CCI_REG8(0x4025), 0x00 },
	{ CCI_REG8(0x4026), 0x04 },
	{ CCI_REG8(0x4027), 0x00 },
	{ CCI_REG8(0x4028), 0x01 },
	{ CCI_REG8(0x4030), 0x00 },
	{ CCI_REG8(0x4031), 0x04 },
	{ CCI_REG8(0x4032), 0x00 },
	{ CCI_REG8(0x4033), 0x04 },
	{ CCI_REG8(0x4034), 0x00 },
	{ CCI_REG8(0x4035), 0x04 },
	{ CCI_REG8(0x4036), 0x00 },
	{ CCI_REG8(0x4037), 0x04 },
	{ CCI_REG8(0x4040), 0x00 },
	{ CCI_REG8(0x4041), 0x00 },
	{ CCI_REG8(0x4042), 0x00 },
	{ CCI_REG8(0x4043), 0x00 },
	{ CCI_REG8(0x4044), 0x00 },
	{ CCI_REG8(0x4045), 0x00 },
	{ CCI_REG8(0x4046), 0x00 },
	{ CCI_REG8(0x4047), 0x00 },
	{ CCI_REG8(0x4056), 0x25 },
	{ CCI_REG8(0x4500), 0x04 },
	{ CCI_REG8(0x4502), 0x10 },
	{ CCI_REG8(0x4510), 0x00 },
	{ CCI_REG8(0x4512), 0x00 },
	{ CCI_REG8(0x4513), 0x00 },
	{ CCI_REG8(0x4514), 0x00 },
	{ CCI_REG8(0x4515), 0x00 },
	{ CCI_REG8(0x4516), 0x55 },
	{ CCI_REG8(0x4517), 0x55 },
	{ CCI_REG8(0x4518), 0x55 },
	{ CCI_REG8(0x4519), 0x55 },
	{ CCI_REG8(0x451a), 0x11 },
	{ CCI_REG8(0x451b), 0xbb },
	{ CCI_REG8(0x451c), 0x11 },
	{ CCI_REG8(0x451d), 0xbb },
	{ CCI_REG8(0x451e), 0x11 },
	{ CCI_REG8(0x451f), 0xbb },
	{ CCI_REG8(0x4520), 0x11 },
	{ CCI_REG8(0x4521), 0xbb },
	{ CCI_REG8(0x4522), 0x00 },
	{ CCI_REG8(0x4523), 0x00 },
	{ CCI_REG8(0x4524), 0x00 },
	{ CCI_REG8(0x4525), 0x00 },
	{ CCI_REG8(0x4526), 0x00 },
	{ CCI_REG8(0x4600), 0x00 },
	{ CCI_REG8(0x4601), 0xc8 },
	{ CCI_REG8(0x4603), 0x17 },
	{ CCI_REG8(0x4641), 0x3e },
	{ CCI_REG8(0x4643), 0x0c },
	{ CCI_REG8(0x4800), 0x64 },
	{ CCI_REG8(0x480e), 0x04 },
	{ CCI_REG8(0x4810), 0x00 },
	{ CCI_REG8(0x4811), 0x02 },
	{ CCI_REG8(0x4815), 0x2b },
	{ CCI_REG8(0x481f), 0x2e },
	{ CCI_REG8(0x4837), 0x0d },
	{ CCI_REG8(0x4853), 0x04 },
	{ CCI_REG8(0x484b), 0x27 },
	{ CCI_REG8(0x4850), 0x40 },
	{ CCI_REG8(0x4858), 0x05 },
	{ CCI_REG8(0x4860), 0x00 },
	{ CCI_REG8(0x4861), 0xec },
	{ CCI_REG8(0x4862), 0x04 },
	{ CCI_REG8(0x4883), 0x00 },
	{ CCI_REG8(0x4888), 0x90 },
	{ CCI_REG8(0x4889), 0x03 },
	{ CCI_REG8(0x4a00), 0x10 },
	{ CCI_REG8(0x4d00), 0x04 },
	{ CCI_REG8(0x4d01), 0x49 },
	{ CCI_REG8(0x4d02), 0xbf },
	{ CCI_REG8(0x4d03), 0xfb },
	{ CCI_REG8(0x4d04), 0x2a },
	{ CCI_REG8(0x4d05), 0x9b },
	{ CCI_REG8(0x5000), 0xcd },
	{ CCI_REG8(0x5001), 0x23 },
	{ CCI_REG8(0x5002), 0x9e },
	{ CCI_REG8(0x5003), 0x92 },
	{ CCI_REG8(0x5004), 0x51 },
	{ CCI_REG8(0x5006), 0x00 },
	{ CCI_REG8(0x5015), 0x02 },
	{ CCI_REG8(0x501d), 0x00 },
	{ CCI_REG8(0x5051), 0x14 },
	{ CCI_REG8(0x5080), 0x00 },
	{ CCI_REG8(0x5081), 0x00 },
	{ CCI_REG8(0x5180), 0x00 },
	{ CCI_REG8(0x5181), 0x10 },
	{ CCI_REG8(0x5182), 0x05 },
	{ CCI_REG8(0x5183), 0x8f },
	{ CCI_REG8(0x5184), 0x01 },
	{ CCI_REG8(0x5185), 0x0b },
	{ CCI_REG8(0x5187), 0x00 },
	{ CCI_REG8(0x5188), 0x08 },
	{ CCI_REG8(0x5198), 0x08 },
	{ CCI_REG8(0x518c), 0x02 },
	{ CCI_REG8(0x518d), 0x06 },
	{ CCI_REG8(0x518e), 0x02 },
	{ CCI_REG8(0x518f), 0x06 },
	{ CCI_REG8(0x5200), 0x6f },
	{ CCI_REG8(0x52a5), 0x08 },
	{ CCI_REG8(0x522a), 0x44 },
	{ CCI_REG8(0x522b), 0x44 },
	{ CCI_REG8(0x5300), 0x7a },
	{ CCI_REG8(0x5308), 0x44 },
	{ CCI_REG8(0x5310), 0x00 },
	{ CCI_REG8(0x5311), 0x01 },
	{ CCI_REG8(0x5312), 0x01 },
	{ CCI_REG8(0x5313), 0x02 },
	{ CCI_REG8(0x5314), 0x04 },
	{ CCI_REG8(0x5315), 0x06 },
	{ CCI_REG8(0x5316), 0x08 },
	{ CCI_REG8(0x5317), 0x0a },
	{ CCI_REG8(0x5318), 0x0c },
	{ CCI_REG8(0x5319), 0x0e },
	{ CCI_REG8(0x531a), 0x10 },
	{ CCI_REG8(0x531b), 0x12 },
	{ CCI_REG8(0x531c), 0x14 },
	{ CCI_REG8(0x531d), 0x16 },
	{ CCI_REG8(0x531e), 0x18 },
	{ CCI_REG8(0x533d), 0x00 },
	{ CCI_REG8(0x5380), 0x0f },
	{ CCI_REG8(0x5500), 0x7e },
	{ CCI_REG8(0x5501), 0x7c },
	{ CCI_REG8(0x5502), 0x75 },
	{ CCI_REG8(0x5503), 0x8a },
	{ CCI_REG8(0x5504), 0x82 },
	{ CCI_REG8(0x5505), 0x8e },
	{ CCI_REG8(0x5506), 0x75 },
	{ CCI_REG8(0x5507), 0x7e },
	{ CCI_REG8(0x5508), 0x71 },
	{ CCI_REG8(0x5509), 0x8a },
	{ CCI_REG8(0x550a), 0x87 },
	{ CCI_REG8(0x550b), 0x8e },
	{ CCI_REG8(0x550c), 0x83 },
	{ CCI_REG8(0x550d), 0x77 },
	{ CCI_REG8(0x550e), 0x89 },
	{ CCI_REG8(0x550f), 0x89 },
	{ CCI_REG8(0x5510), 0x87 },
	{ CCI_REG8(0x5511), 0x88 },
	{ CCI_REG8(0x5512), 0x83 },
	{ CCI_REG8(0x5513), 0x8a },
	{ CCI_REG8(0x5514), 0x8e },
	{ CCI_REG8(0x5515), 0x8e },
	{ CCI_REG8(0x5516), 0x8d },
	{ CCI_REG8(0x5517), 0x7d },
	{ CCI_REG8(0x5518), 0x8d },
	{ CCI_REG8(0x5519), 0x75 },
	{ CCI_REG8(0x551a), 0x8b },
	{ CCI_REG8(0x551b), 0x77 },
	{ CCI_REG8(0x551c), 0x8e },
	{ CCI_REG8(0x551d), 0x89 },
	{ CCI_REG8(0x551e), 0x8b },
	{ CCI_REG8(0x551f), 0x71 },
	{ CCI_REG8(0x5520), 0x7d },
	{ CCI_REG8(0x5521), 0x7a },
	{ CCI_REG8(0x5522), 0x75 },
	{ CCI_REG8(0x5523), 0x89 },
	{ CCI_REG8(0x5524), 0x80 },
	{ CCI_REG8(0x5525), 0x8b },
	{ CCI_REG8(0x5526), 0x7a },
	{ CCI_REG8(0x5527), 0x7a },
	{ CCI_REG8(0x5528), 0x66 },
	{ CCI_REG8(0x5529), 0x7f },
	{ CCI_REG8(0x552a), 0x8c },
	{ CCI_REG8(0x552b), 0x81 },
	{ CCI_REG8(0x552c), 0x76 },
	{ CCI_REG8(0x552d), 0x7d },
	{ CCI_REG8(0x552e), 0x65 },
	{ CCI_REG8(0x552f), 0x71 },
	{ CCI_REG8(0x5530), 0x8a },
	{ CCI_REG8(0x5531), 0x8d },
	{ CCI_REG8(0x5532), 0x71 },
	{ CCI_REG8(0x5533), 0x71 },
	{ CCI_REG8(0x5534), 0x7c },
	{ CCI_REG8(0x5535), 0x89 },
	{ CCI_REG8(0x5536), 0x75 },
	{ CCI_REG8(0x5537), 0x89 },
	{ CCI_REG8(0x5538), 0x70 },
	{ CCI_REG8(0x5539), 0x71 },
	{ CCI_REG8(0x553a), 0x76 },
	{ CCI_REG8(0x553b), 0x86 },
	{ CCI_REG8(0x553c), 0x75 },
	{ CCI_REG8(0x553d), 0x8e },
	{ CCI_REG8(0x553e), 0x71 },
	{ CCI_REG8(0x553f), 0x8a },
	{ CCI_REG8(0x5540), 0x74 },
	{ CCI_REG8(0x5541), 0x75 },
	{ CCI_REG8(0x5542), 0x89 },
	{ CCI_REG8(0x5543), 0x8d },
	{ CCI_REG8(0x5544), 0x8e },
	{ CCI_REG8(0x5545), 0x86 },
	{ CCI_REG8(0x5546), 0x88 },
	{ CCI_REG8(0x5547), 0x8a },
	{ CCI_REG8(0x5548), 0x7e },
	{ CCI_REG8(0x5549), 0x8b },
	{ CCI_REG8(0x554a), 0x9e },
	{ CCI_REG8(0x554b), 0x9e },
	{ CCI_REG8(0x554c), 0x9e },
	{ CCI_REG8(0x554d), 0x80 },
	{ CCI_REG8(0x554e), 0x7b },
	{ CCI_REG8(0x554f), 0x7f },
	{ CCI_REG8(0x5550), 0x8d },
	{ CCI_REG8(0x5551), 0x80 },
	{ CCI_REG8(0x5552), 0x87 },
	{ CCI_REG8(0x5553), 0x88 },
	{ CCI_REG8(0x5554), 0x78 },
	{ CCI_REG8(0x5555), 0x79 },
	{ CCI_REG8(0x5556), 0x8b },
	{ CCI_REG8(0x5557), 0x88 },
	{ CCI_REG8(0x5558), 0x89 },
	{ CCI_REG8(0x5559), 0x70 },
	{ CCI_REG8(0x555a), 0x79 },
	{ CCI_REG8(0x555b), 0x7d },
	{ CCI_REG8(0x555c), 0x89 },
	{ CCI_REG8(0x555d), 0x88 },
	{ CCI_REG8(0x555e), 0x75 },
	{ CCI_REG8(0x555f), 0x7f },
	{ CCI_REG8(0x5560), 0x7c },
	{ CCI_REG8(0x5561), 0x72 },
	{ CCI_REG8(0x5562), 0x8e },
	{ CCI_REG8(0x5563), 0x75 },
	{ CCI_REG8(0x5564), 0x75 },
	{ CCI_REG8(0x5565), 0x74 },
	{ CCI_REG8(0x5566), 0x7c },
	{ CCI_REG8(0x5567), 0x73 },
	{ CCI_REG8(0x5568), 0x8a },
	{ CCI_REG8(0x5569), 0x73 },
	{ CCI_REG8(0x556a), 0x74 },
	{ CCI_REG8(0x556b), 0x74 },
	{ CCI_REG8(0x556c), 0x8f },
	{ CCI_REG8(0x556d), 0x88 },
	{ CCI_REG8(0x556e), 0x8b },
	{ CCI_REG8(0x556f), 0x89 },
	{ CCI_REG8(0x5570), 0x76 },
	{ CCI_REG8(0x5571), 0x8b },
	{ CCI_REG8(0x5572), 0x81 },
	{ CCI_REG8(0x5573), 0x80 },
	{ CCI_REG8(0x5574), 0x8a },
	{ CCI_REG8(0x5575), 0x77 },
	{ CCI_REG8(0x5576), 0x73 },
	{ CCI_REG8(0x5577), 0x83 },
	{ CCI_REG8(0x5578), 0x87 },
	{ CCI_REG8(0x5579), 0x99 },
	{ CCI_REG8(0x557a), 0x8d },
	{ CCI_REG8(0x557b), 0x8c },
	{ CCI_REG8(0x557c), 0x8f },
	{ CCI_REG8(0x557d), 0x93 },
	{ CCI_REG8(0x557e), 0x8d },
	{ CCI_REG8(0x557f), 0x84 },
	{ CCI_REG8(0x5580), 0x8d },
	{ CCI_REG8(0x5581), 0x8c },
	{ CCI_REG8(0x5582), 0x8d },
	{ CCI_REG8(0x5583), 0x91 },
	{ CCI_REG8(0x5584), 0x86 },
	{ CCI_REG8(0x5585), 0x81 },
	{ CCI_REG8(0x5586), 0x89 },
	{ CCI_REG8(0x5587), 0x89 },
	{ CCI_REG8(0x5588), 0x75 },
	{ CCI_REG8(0x5589), 0x86 },
	{ CCI_REG8(0x558a), 0x83 },
	{ CCI_REG8(0x558b), 0x8d },
	{ CCI_REG8(0x558c), 0x72 },
	{ CCI_REG8(0x558d), 0x70 },
	{ CCI_REG8(0x558e), 0x70 },
	{ CCI_REG8(0x558f), 0x8b },
	{ CCI_REG8(0x5590), 0x7f },
	{ CCI_REG8(0x5591), 0x79 },
	{ CCI_REG8(0x5592), 0x7b },
	{ CCI_REG8(0x5593), 0x65 },
	{ CCI_REG8(0x5594), 0x75 },
	{ CCI_REG8(0x5595), 0x88 },
	{ CCI_REG8(0x5596), 0x7e },
	{ CCI_REG8(0x5597), 0x7b },
	{ CCI_REG8(0x5598), 0x7d },
	{ CCI_REG8(0x5599), 0x76 },
	{ CCI_REG8(0x559a), 0x83 },
	{ CCI_REG8(0x559b), 0x8a },
	{ CCI_REG8(0x559c), 0x72 },
	{ CCI_REG8(0x559d), 0x7a },
	{ CCI_REG8(0x559e), 0x72 },
	{ CCI_REG8(0x559f), 0x70 },
	{ CCI_REG8(0x55a0), 0x8e },
	{ CCI_REG8(0x55a1), 0x7f },
	{ CCI_REG8(0x55a2), 0x74 },
	{ CCI_REG8(0x55a3), 0x7c },
	{ CCI_REG8(0x55a4), 0x73 },
	{ CCI_REG8(0x55a5), 0x71 },
	{ CCI_REG8(0x55a6), 0x8a },
	{ CCI_REG8(0x55a7), 0x79 },
	{ CCI_REG8(0x55a8), 0x72 },
	{ CCI_REG8(0x55a9), 0x72 },
	{ CCI_REG8(0x55aa), 0x76 },
	{ CCI_REG8(0x55ab), 0x71 },
	{ CCI_REG8(0x55ac), 0x8c },
	{ CCI_REG8(0x55ad), 0x74 },
	{ CCI_REG8(0x55ae), 0x71 },
	{ CCI_REG8(0x55af), 0x76 },
	{ CCI_REG8(0x55b0), 0x8c },
	{ CCI_REG8(0x55b1), 0x8f },
	{ CCI_REG8(0x55b2), 0x86 },
	{ CCI_REG8(0x55b3), 0x83 },
	{ CCI_REG8(0x55b4), 0x83 },
	{ CCI_REG8(0x55b5), 0x85 },
	{ CCI_REG8(0x55b6), 0x98 },
	{ CCI_REG8(0x55b7), 0x98 },
	{ CCI_REG8(0x55b8), 0x74 },
	{ CCI_REG8(0x55b9), 0x79 },
	{ CCI_REG8(0x55ba), 0x8c },
	{ CCI_REG8(0x55bb), 0x80 },
	{ CCI_REG8(0x55bc), 0x80 },
	{ CCI_REG8(0x55bd), 0x8f },
	{ CCI_REG8(0x55be), 0x7b },
	{ CCI_REG8(0x55bf), 0x65 },
	{ CCI_REG8(0x55c0), 0x75 },
	{ CCI_REG8(0x55c1), 0x8f },
	{ CCI_REG8(0x55c2), 0x88 },
	{ CCI_REG8(0x55c3), 0x8a },
	{ CCI_REG8(0x55c4), 0x7b },
	{ CCI_REG8(0x55c5), 0x78 },
	{ CCI_REG8(0x55c6), 0x71 },
	{ CCI_REG8(0x55c7), 0x8a },
	{ CCI_REG8(0x55c8), 0x88 },
	{ CCI_REG8(0x55c9), 0x8a },
	{ CCI_REG8(0x55ca), 0x7e },
	{ CCI_REG8(0x55cb), 0x7f },
	{ CCI_REG8(0x55cc), 0x8a },
	{ CCI_REG8(0x55cd), 0x8b },
	{ CCI_REG8(0x55ce), 0x8b },
	{ CCI_REG8(0x55cf), 0x88 },
	{ CCI_REG8(0x55d0), 0x78 },
	{ CCI_REG8(0x55d1), 0x7b },
	{ CCI_REG8(0x55d2), 0x74 },
	{ CCI_REG8(0x55d3), 0x8a },
	{ CCI_REG8(0x55d4), 0x76 },
	{ CCI_REG8(0x55d5), 0x74 },
	{ CCI_REG8(0x55d6), 0x7b },
	{ CCI_REG8(0x55d7), 0x67 },
	{ CCI_REG8(0x55d8), 0x75 },
	{ CCI_REG8(0x55d9), 0x8a },
	{ CCI_REG8(0x55da), 0x71 },
	{ CCI_REG8(0x55db), 0x65 },
	{ CCI_REG8(0x55dc), 0x74 },
	{ CCI_REG8(0x55dd), 0x89 },
	{ CCI_REG8(0x55de), 0x8f },
	{ CCI_REG8(0x55df), 0x75 },
	{ CCI_REG8(0x55e0), 0x88 },
	{ CCI_REG8(0x55e1), 0x76 },
	{ CCI_REG8(0x55e2), 0x89 },
	{ CCI_REG8(0x55e3), 0x88 },
	{ CCI_REG8(0x55e4), 0x83 },
	{ CCI_REG8(0x55e5), 0x8a },
	{ CCI_REG8(0x55e6), 0x8b },
	{ CCI_REG8(0x55e7), 0x8b },
	{ CCI_REG8(0x55e8), 0x8f },
	{ CCI_REG8(0x55e9), 0x7c },
	{ CCI_REG8(0x55ea), 0x81 },
	{ CCI_REG8(0x55eb), 0x75 },
	{ CCI_REG8(0x55ec), 0x8e },
	{ CCI_REG8(0x55ed), 0x88 },
	{ CCI_REG8(0x55ee), 0x83 },
	{ CCI_REG8(0x55ef), 0x76 },
	{ CCI_REG8(0x55f0), 0x8f },
	{ CCI_REG8(0x55f1), 0x72 },
	{ CCI_REG8(0x55f2), 0x71 },
	{ CCI_REG8(0x55f3), 0x8b },
	{ CCI_REG8(0x55f4), 0x9a },
	{ CCI_REG8(0x55f5), 0x8f },
	{ CCI_REG8(0x55f6), 0x71 },
	{ CCI_REG8(0x55f7), 0x70 },
	{ CCI_REG8(0x55f8), 0x75 },
	{ CCI_REG8(0x55f9), 0x88 },
	{ CCI_REG8(0x55fa), 0x86 },
	{ CCI_REG8(0x55fb), 0x82 },
	{ CCI_REG8(0x55fc), 0x8c },
	{ CCI_REG8(0x55fd), 0x88 },
	{ CCI_REG8(0x55fe), 0x8b },
	{ CCI_REG8(0x55ff), 0x84 },
	{ CCI_REG8(0x5600), 0x89 },
	{ CCI_REG8(0x5601), 0x75 },
	{ CCI_REG8(0x5602), 0x8a },
	{ CCI_REG8(0x5603), 0x88 },
	{ CCI_REG8(0x5604), 0x70 },
	{ CCI_REG8(0x5605), 0x8a },
	{ CCI_REG8(0x5606), 0x75 },
	{ CCI_REG8(0x5607), 0x8b },
	{ CCI_REG8(0x5608), 0x74 },
	{ CCI_REG8(0x5609), 0x8e },
	{ CCI_REG8(0x560a), 0x76 },
	{ CCI_REG8(0x560b), 0x77 },
	{ CCI_REG8(0x560c), 0x77 },
	{ CCI_REG8(0x560d), 0x87 },
	{ CCI_REG8(0x560e), 0x74 },
	{ CCI_REG8(0x560f), 0x8d },
	{ CCI_REG8(0x5610), 0x71 },
	{ CCI_REG8(0x5611), 0x77 },
	{ CCI_REG8(0x5612), 0x71 },
	{ CCI_REG8(0x5613), 0x83 },
	{ CCI_REG8(0x5614), 0x8b },
	{ CCI_REG8(0x5615), 0x83 },
	{ CCI_REG8(0x5616), 0x74 },
	{ CCI_REG8(0x5617), 0x7d },
	{ CCI_REG8(0x5618), 0x64 },
	{ CCI_REG8(0x5619), 0x71 },
	{ CCI_REG8(0x561a), 0x8f },
	{ CCI_REG8(0x561b), 0x75 },
	{ CCI_REG8(0x561c), 0x7e },
	{ CCI_REG8(0x561d), 0x7b },
	{ CCI_REG8(0x561e), 0x66 },
	{ CCI_REG8(0x561f), 0x7e },
	{ CCI_REG8(0x5620), 0x7e },
	{ CCI_REG8(0x5621), 0x76 },
	{ CCI_REG8(0x5622), 0x88 },
	{ CCI_REG8(0x5623), 0x73 },
	{ CCI_REG8(0x5624), 0x74 },
	{ CCI_REG8(0x5625), 0x75 },
	{ CCI_REG8(0x5626), 0x7c },
	{ CCI_REG8(0x5627), 0x73 },
	{ CCI_REG8(0x5628), 0x8f },
	{ CCI_REG8(0x5629), 0x8a },
	{ CCI_REG8(0x562a), 0x75 },
	{ CCI_REG8(0x562b), 0x77 },
	{ CCI_REG8(0x562c), 0x7e },
	{ CCI_REG8(0x562d), 0x7c },
	{ CCI_REG8(0x562e), 0x88 },
	{ CCI_REG8(0x562f), 0x8b },
	{ CCI_REG8(0x5630), 0x74 },
	{ CCI_REG8(0x5631), 0x7e },
	{ CCI_REG8(0x5632), 0x78 },
	{ CCI_REG8(0x5633), 0x79 },
	{ CCI_REG8(0x5634), 0x8a },
	{ CCI_REG8(0x5635), 0x75 },
	{ CCI_REG8(0x5636), 0x75 },
	{ CCI_REG8(0x5637), 0x7c },
	{ CCI_REG8(0x5638), 0x78 },
	{ CCI_REG8(0x5639), 0x7f },
	{ CCI_REG8(0x563a), 0x8f },
	{ CCI_REG8(0x563b), 0x83 },
	{ CCI_REG8(0x563c), 0x86 },
	{ CCI_REG8(0x563d), 0x8b },
	{ CCI_REG8(0x563e), 0x7c },
	{ CCI_REG8(0x563f), 0x8b },
	{ CCI_REG8(0x5640), 0x85 },
	{ CCI_REG8(0x5641), 0x9b },
	{ CCI_REG8(0x5642), 0x98 },
	{ CCI_REG8(0x5643), 0x82 },
	{ CCI_REG8(0x5644), 0x86 },
	{ CCI_REG8(0x5645), 0x8f },
	{ CCI_REG8(0x5646), 0x73 },
	{ CCI_REG8(0x5647), 0x77 },
	{ CCI_REG8(0x5648), 0x74 },
	{ CCI_REG8(0x5649), 0x88 },
	{ CCI_REG8(0x564a), 0x81 },
	{ CCI_REG8(0x564b), 0x86 },
	{ CCI_REG8(0x564c), 0x89 },
	{ CCI_REG8(0x564d), 0x8f },
	{ CCI_REG8(0x564e), 0x8b },
	{ CCI_REG8(0x564f), 0x84 },
	{ CCI_REG8(0x5650), 0x8f },
	{ CCI_REG8(0x5651), 0x87 },
	{ CCI_REG8(0x5652), 0x8c },
	{ CCI_REG8(0x5653), 0x8e },
	{ CCI_REG8(0x5654), 0x8d },
	{ CCI_REG8(0x5655), 0x93 },
	{ CCI_REG8(0x5656), 0x84 },
	{ CCI_REG8(0x5657), 0x98 },
	{ CCI_REG8(0x5658), 0x8f },
	{ CCI_REG8(0x5659), 0x8f },
	{ CCI_REG8(0x565a), 0x8c },
	{ CCI_REG8(0x565b), 0x94 },
	{ CCI_REG8(0x565c), 0x83 },
	{ CCI_REG8(0x565d), 0x81 },
	{ CCI_REG8(0x565e), 0x8a },
	{ CCI_REG8(0x565f), 0x71 },
	{ CCI_REG8(0x5660), 0x77 },
	{ CCI_REG8(0x5661), 0x84 },
	{ CCI_REG8(0x5662), 0x82 },
	{ CCI_REG8(0x5663), 0x8f },
	{ CCI_REG8(0x5664), 0x8a },
	{ CCI_REG8(0x5665), 0x88 },
	{ CCI_REG8(0x5666), 0x8b },
	{ CCI_REG8(0x5667), 0x8f },
	{ CCI_REG8(0x5668), 0x72 },
	{ CCI_REG8(0x5669), 0x77 },
	{ CCI_REG8(0x566a), 0x8f },
	{ CCI_REG8(0x566b), 0x8a },
	{ CCI_REG8(0x566c), 0x8d },
	{ CCI_REG8(0x566d), 0x8c },
	{ CCI_REG8(0x566e), 0x73 },
	{ CCI_REG8(0x566f), 0x7d },
	{ CCI_REG8(0x5670), 0x71 },
	{ CCI_REG8(0x5671), 0x72 },
	{ CCI_REG8(0x5672), 0x8e },
	{ CCI_REG8(0x5673), 0x77 },
	{ CCI_REG8(0x5674), 0x8a },
	{ CCI_REG8(0x5675), 0x7c },
	{ CCI_REG8(0x5676), 0x70 },
	{ CCI_REG8(0x5677), 0x71 },
	{ CCI_REG8(0x5678), 0x8a },
	{ CCI_REG8(0x5679), 0x7f },
	{ CCI_REG8(0x567a), 0x72 },
	{ CCI_REG8(0x567b), 0x79 },
	{ CCI_REG8(0x567c), 0x71 },
	{ CCI_REG8(0x567d), 0x71 },
	{ CCI_REG8(0x567e), 0x88 },
	{ CCI_REG8(0x567f), 0x7b },
	{ CCI_REG8(0x5680), 0x72 },
	{ CCI_REG8(0x5681), 0x78 },
	{ CCI_REG8(0x5682), 0x70 },
	{ CCI_REG8(0x5683), 0x8a },
	{ CCI_REG8(0x5684), 0x8d },
	{ CCI_REG8(0x5685), 0x76 },
	{ CCI_REG8(0x5686), 0x79 },
	{ CCI_REG8(0x5687), 0x78 },
	{ CCI_REG8(0x5688), 0x7e },
	{ CCI_REG8(0x5689), 0x7e },
	{ CCI_REG8(0x568a), 0x74 },
	{ CCI_REG8(0x568b), 0x75 },
	{ CCI_REG8(0x568c), 0x8a },
	{ CCI_REG8(0x568d), 0x8a },
	{ CCI_REG8(0x568e), 0x74 },
	{ CCI_REG8(0x568f), 0x8b },
	{ CCI_REG8(0x5690), 0x7e },
	{ CCI_REG8(0x5691), 0x65 },
	{ CCI_REG8(0x5692), 0x8a },
	{ CCI_REG8(0x5693), 0x88 },
	{ CCI_REG8(0x5694), 0x88 },
	{ CCI_REG8(0x5695), 0x8e },
	{ CCI_REG8(0x5696), 0x79 },
	{ CCI_REG8(0x5697), 0x7b },
	{ CCI_REG8(0x5698), 0x70 },
	{ CCI_REG8(0x5699), 0x75 },
	{ CCI_REG8(0x569a), 0x8b },
	{ CCI_REG8(0x569b), 0x8a },
	{ CCI_REG8(0x569c), 0x7e },
	{ CCI_REG8(0x569d), 0x79 },
	{ CCI_REG8(0x569e), 0x74 },
	{ CCI_REG8(0x569f), 0x88 },
	{ CCI_REG8(0x56a0), 0x8a },
	{ CCI_REG8(0x56a1), 0x74 },
	{ CCI_REG8(0x56a2), 0x7b },
	{ CCI_REG8(0x56a3), 0x7e },
	{ CCI_REG8(0x56a4), 0x8b },
	{ CCI_REG8(0x56a5), 0x82 },
	{ CCI_REG8(0x56a6), 0x8d },
	{ CCI_REG8(0x56a7), 0x88 },
	{ CCI_REG8(0x56a8), 0x7b },
	{ CCI_REG8(0x56a9), 0x7a },
	{ CCI_REG8(0x56aa), 0x83 },
	{ CCI_REG8(0x56ab), 0x84 },
	{ CCI_REG8(0x56ac), 0x9a },
	{ CCI_REG8(0x56ad), 0x84 },
	{ CCI_REG8(0x56ae), 0x76 },
	{ CCI_REG8(0x56af), 0x7e },
	{ CCI_REG8(0x56b0), 0x7c },
	{ CCI_REG8(0x56b1), 0x76 },
	{ CCI_REG8(0x56b2), 0x8f },
	{ CCI_REG8(0x56b3), 0x82 },
	{ CCI_REG8(0x56b4), 0x88 },
	{ CCI_REG8(0x56b5), 0x74 },
	{ CCI_REG8(0x56b6), 0x73 },
	{ CCI_REG8(0x56b7), 0x7d },
	{ CCI_REG8(0x56b8), 0x70 },
	{ CCI_REG8(0x56b9), 0x8b },
	{ CCI_REG8(0x56ba), 0x8e },
	{ CCI_REG8(0x56bb), 0x73 },
	{ CCI_REG8(0x56bc), 0x74 },
	{ CCI_REG8(0x56bd), 0x70 },
	{ CCI_REG8(0x56be), 0x8b },
	{ CCI_REG8(0x56bf), 0x89 },
	{ CCI_REG8(0x56c0), 0x75 },
	{ CCI_REG8(0x56c1), 0x7b },
	{ CCI_REG8(0x56c2), 0x70 },
	{ CCI_REG8(0x56c3), 0x72 },
	{ CCI_REG8(0x56c4), 0x73 },
	{ CCI_REG8(0x56c5), 0x76 },
	{ CCI_REG8(0x56c6), 0x7d },
	{ CCI_REG8(0x56c7), 0x6d },
	{ CCI_REG8(0x56c8), 0x76 },
	{ CCI_REG8(0x56c9), 0x8b },
	{ CCI_REG8(0x56ca), 0x82 },
	{ CCI_REG8(0x56cb), 0x8c },
	{ CCI_REG8(0x56cc), 0x75 },
	{ CCI_REG8(0x56cd), 0x78 },
	{ CCI_REG8(0x56ce), 0x89 },
	{ CCI_REG8(0x56cf), 0x8e },
	{ CCI_REG8(0x56d0), 0x83 },
	{ CCI_REG8(0x56d1), 0x8d },
	{ CCI_REG8(0x56d2), 0x8a },
	{ CCI_REG8(0x56d3), 0x8a },
	{ CCI_REG8(0x56d4), 0x8e },
	{ CCI_REG8(0x56d5), 0x8e },
	{ CCI_REG8(0x56d6), 0x8e },
	{ CCI_REG8(0x56d7), 0x8b },
	{ CCI_REG8(0x56d8), 0x8f },
	{ CCI_REG8(0x56d9), 0x82 },
	{ CCI_REG8(0x56da), 0x77 },
	{ CCI_REG8(0x56db), 0x8f },
	{ CCI_REG8(0x56dc), 0x80 },
	{ CCI_REG8(0x56dd), 0x8e },
	{ CCI_REG8(0x56de), 0x8a },
	{ CCI_REG8(0x56df), 0x82 },
	{ CCI_REG8(0x56e0), 0x78 },
	{ CCI_REG8(0x56e1), 0x76 },
	{ CCI_REG8(0x56e2), 0x74 },
	{ CCI_REG8(0x56e3), 0x74 },
	{ CCI_REG8(0x56e4), 0x74 },
	{ CCI_REG8(0x56e5), 0x81 },
	{ CCI_REG8(0x56e6), 0x7e },
	{ CCI_REG8(0x56e7), 0x76 },
	{ CCI_REG8(0x56e8), 0x8e },
	{ CCI_REG8(0x56e9), 0x88 },
	{ CCI_REG8(0x56ea), 0x8c },
	{ CCI_REG8(0x56eb), 0x99 },
	{ CCI_REG8(0x56ec), 0x7e },
	{ CCI_REG8(0x56ed), 0x7f },
	{ CCI_REG8(0x56ee), 0x73 },
	{ CCI_REG8(0x56ef), 0x71 },
	{ CCI_REG8(0x56f0), 0x8a },
	{ CCI_REG8(0x56f1), 0x86 },
	{ CCI_REG8(0x56f2), 0x7a },
	{ CCI_REG8(0x56f3), 0x7f },
	{ CCI_REG8(0x56f4), 0x73 },
	{ CCI_REG8(0x56f5), 0x76 },
	{ CCI_REG8(0x56f6), 0x8b },
	{ CCI_REG8(0x56f7), 0x75 },
	{ CCI_REG8(0x56f8), 0x77 },
	{ CCI_REG8(0x56f9), 0x7f },
	{ CCI_REG8(0x56fa), 0x65 },
	{ CCI_REG8(0x56fb), 0x65 },
	{ CCI_REG8(0x56fc), 0x65 },
	{ CCI_REG8(0x56fd), 0x78 },
	{ CCI_REG8(0x56fe), 0x8c },
	{ CCI_REG8(0x56ff), 0x76 },
	{ CCI_REG8(0x5700), 0x7a },
	{ CCI_REG8(0x5701), 0x79 },
	{ CCI_REG8(0x5702), 0x73 },
	{ CCI_REG8(0x5703), 0x70 },
	{ CCI_REG8(0x5704), 0x98 },
	{ CCI_REG8(0x5705), 0x82 },
	{ CCI_REG8(0x5706), 0x75 },
	{ CCI_REG8(0x5707), 0x77 },
	{ CCI_REG8(0x5708), 0x8b },
	{ CCI_REG8(0x5709), 0x77 },
	{ CCI_REG8(0x570a), 0x99 },
	{ CCI_REG8(0x570b), 0x81 },
	{ CCI_REG8(0x570c), 0x74 },
	{ CCI_REG8(0x570d), 0x77 },
	{ CCI_REG8(0x570e), 0x77 },
	{ CCI_REG8(0x570f), 0x73 },
	{ CCI_REG8(0x5710), 0x99 },
	{ CCI_REG8(0x5711), 0x85 },
	{ CCI_REG8(0x5712), 0x8e },
	{ CCI_REG8(0x5713), 0x8a },
	{ CCI_REG8(0x5714), 0x8a },
	{ CCI_REG8(0x5715), 0x77 },
	{ CCI_REG8(0x5716), 0x9e },
	{ CCI_REG8(0x5717), 0x86 },
	{ CCI_REG8(0x5718), 0x8b },
	{ CCI_REG8(0x5719), 0x74 },
	{ CCI_REG8(0x571a), 0x8a },
	{ CCI_REG8(0x571b), 0x89 },
	{ CCI_REG8(0x571c), 0x71 },
	{ CCI_REG8(0x571d), 0x77 },
	{ CCI_REG8(0x571e), 0x89 },
	{ CCI_REG8(0x571f), 0x88 },
	{ CCI_REG8(0x5720), 0x72 },
	{ CCI_REG8(0x5721), 0x7c },
	{ CCI_REG8(0x5722), 0x7c },
	{ CCI_REG8(0x5723), 0x76 },
	{ CCI_REG8(0x5724), 0x73 },
	{ CCI_REG8(0x5725), 0x7e },
	{ CCI_REG8(0x5726), 0x7b },
	{ CCI_REG8(0x5727), 0x70 },
	{ CCI_REG8(0x5728), 0x7b },
	{ CCI_REG8(0x5729), 0x72 },
	{ CCI_REG8(0x572a), 0x73 },
	{ CCI_REG8(0x572b), 0x70 },
	{ CCI_REG8(0x572c), 0x7c },
	{ CCI_REG8(0x572d), 0x75 },
	{ CCI_REG8(0x572e), 0x62 },
	{ CCI_REG8(0x572f), 0x64 },
	{ CCI_REG8(0x5730), 0x78 },
	{ CCI_REG8(0x5731), 0x79 },
	{ CCI_REG8(0x5732), 0x79 },
	{ CCI_REG8(0x5733), 0x77 },
	{ CCI_REG8(0x5734), 0x66 },
	{ CCI_REG8(0x5735), 0x7c },
	{ CCI_REG8(0x5736), 0x74 },
	{ CCI_REG8(0x5737), 0x8b },
	{ CCI_REG8(0x5738), 0x7d },
	{ CCI_REG8(0x5739), 0x72 },
	{ CCI_REG8(0x573a), 0x72 },
	{ CCI_REG8(0x573b), 0x70 },
	{ CCI_REG8(0x573c), 0x8b },
	{ CCI_REG8(0x573d), 0x88 },
	{ CCI_REG8(0x573e), 0x70 },
	{ CCI_REG8(0x573f), 0x73 },
	{ CCI_REG8(0x5740), 0x83 },
	{ CCI_REG8(0x5741), 0x83 },
	{ CCI_REG8(0x5742), 0x8f },
	{ CCI_REG8(0x5743), 0x8c },
	{ CCI_REG8(0x5744), 0x8f },
	{ CCI_REG8(0x5745), 0x8a },
	{ CCI_REG8(0x5746), 0x81 },
	{ CCI_REG8(0x5747), 0x8c },
	{ CCI_REG8(0x5748), 0x80 },
	{ CCI_REG8(0x5749), 0x84 },
	{ CCI_REG8(0x574a), 0x8d },
	{ CCI_REG8(0x574b), 0x72 },
	{ CCI_REG8(0x574c), 0x86 },
	{ CCI_REG8(0x574d), 0x8e },
	{ CCI_REG8(0x574e), 0x8f },
	{ CCI_REG8(0x574f), 0x88 },
	{ CCI_REG8(0x5750), 0x77 },
	{ CCI_REG8(0x5751), 0x64 },
	{ CCI_REG8(0x5752), 0x99 },
	{ CCI_REG8(0x5753), 0x86 },
	{ CCI_REG8(0x5754), 0x80 },
	{ CCI_REG8(0x5755), 0x8d },
	{ CCI_REG8(0x5756), 0x77 },
	{ CCI_REG8(0x5757), 0x64 },
	{ CCI_REG8(0x5758), 0x9b },
	{ CCI_REG8(0x5759), 0x82 },
	{ CCI_REG8(0x575a), 0x8b },
	{ CCI_REG8(0x575b), 0x77 },
	{ CCI_REG8(0x575c), 0x70 },
	{ CCI_REG8(0x575d), 0x7e },
	{ CCI_REG8(0x575e), 0x8d },
	{ CCI_REG8(0x575f), 0x8d },
	{ CCI_REG8(0x5760), 0x8b },
	{ CCI_REG8(0x5761), 0x74 },
	{ CCI_REG8(0x5762), 0x70 },
	{ CCI_REG8(0x5763), 0x7f },
	{ CCI_REG8(0x5764), 0x78 },
	{ CCI_REG8(0x5765), 0x64 },
	{ CCI_REG8(0x5766), 0x65 },
	{ CCI_REG8(0x5767), 0x7a },
	{ CCI_REG8(0x5768), 0x72 },
	{ CCI_REG8(0x5769), 0x88 },
	{ CCI_REG8(0x576a), 0x7d },
	{ CCI_REG8(0x576b), 0x7f },
	{ CCI_REG8(0x576c), 0x7b },
	{ CCI_REG8(0x576d), 0x7a },
	{ CCI_REG8(0x576e), 0x77 },
	{ CCI_REG8(0x576f), 0x81 },
	{ CCI_REG8(0x5770), 0x71 },
	{ CCI_REG8(0x5771), 0x77 },
	{ CCI_REG8(0x5772), 0x70 },
	{ CCI_REG8(0x5773), 0x74 },
	{ CCI_REG8(0x5774), 0x80 },
	{ CCI_REG8(0x5775), 0x9c },
	{ CCI_REG8(0x5776), 0x7d },
	{ CCI_REG8(0x5777), 0x73 },
	{ CCI_REG8(0x5778), 0x73 },
	{ CCI_REG8(0x5779), 0x74 },
	{ CCI_REG8(0x577a), 0x87 },
	{ CCI_REG8(0x577b), 0x93 },
	{ CCI_REG8(0x577c), 0x72 },
	{ CCI_REG8(0x577d), 0x71 },
	{ CCI_REG8(0x577e), 0x76 },
	{ CCI_REG8(0x577f), 0x89 },
	{ CCI_REG8(0x5780), 0x85 },
	{ CCI_REG8(0x5781), 0x9d },
	{ CCI_REG8(0x5782), 0x76 },
	{ CCI_REG8(0x5783), 0x70 },
	{ CCI_REG8(0x5784), 0x70 },
	{ CCI_REG8(0x5785), 0x8a },
	{ CCI_REG8(0x5786), 0x87 },
	{ CCI_REG8(0x5787), 0x9f },
	{ CCI_REG8(0x5788), 0x89 },
	{ CCI_REG8(0x5789), 0x8f },
	{ CCI_REG8(0x578a), 0x8b },
	{ CCI_REG8(0x578b), 0x8b },
	{ CCI_REG8(0x578c), 0x88 },
	{ CCI_REG8(0x578d), 0x8a },
	{ CCI_REG8(0x578e), 0x70 },
	{ CCI_REG8(0x578f), 0x88 },
	{ CCI_REG8(0x5790), 0x8c },
	{ CCI_REG8(0x5791), 0x8c },
	{ CCI_REG8(0x5792), 0x74 },
	{ CCI_REG8(0x5793), 0x78 },
	{ CCI_REG8(0x5794), 0x73 },
	{ CCI_REG8(0x5795), 0x72 },
	{ CCI_REG8(0x5796), 0x73 },
	{ CCI_REG8(0x5797), 0x76 },
	{ CCI_REG8(0x5798), 0x7f },
	{ CCI_REG8(0x5799), 0x6d },
	{ CCI_REG8(0x579a), 0x76 },
	{ CCI_REG8(0x579b), 0x71 },
	{ CCI_REG8(0x579c), 0x8a },
	{ CCI_REG8(0x579d), 0x8b },
	{ CCI_REG8(0x579e), 0x71 },
	{ CCI_REG8(0x579f), 0x61 },
	{ CCI_REG8(0x57a0), 0x74 },
	{ CCI_REG8(0x57a1), 0x72 },
	{ CCI_REG8(0x57a2), 0x70 },
	{ CCI_REG8(0x57a3), 0x8b },
	{ CCI_REG8(0x57a4), 0x88 },
	{ CCI_REG8(0x57a5), 0x79 },
	{ CCI_REG8(0x57a6), 0x70 },
	{ CCI_REG8(0x57a7), 0x77 },
	{ CCI_REG8(0x57a8), 0x8b },
	{ CCI_REG8(0x57a9), 0x8e },
	{ CCI_REG8(0x57aa), 0x88 },
	{ CCI_REG8(0x57ab), 0x76 },
	{ CCI_REG8(0x57ac), 0x65 },
	{ CCI_REG8(0x57ad), 0x7f },
	{ CCI_REG8(0x57ae), 0x88 },
	{ CCI_REG8(0x57af), 0x88 },
	{ CCI_REG8(0x57b0), 0x75 },
	{ CCI_REG8(0x57b1), 0x75 },
	{ CCI_REG8(0x57b2), 0x7f },
	{ CCI_REG8(0x57b3), 0x7f },
	{ CCI_REG8(0x57b4), 0x70 },
	{ CCI_REG8(0x57b5), 0x76 },
	{ CCI_REG8(0x57b6), 0x8a },
	{ CCI_REG8(0x57b7), 0x81 },
	{ CCI_REG8(0x57b8), 0x7f },
	{ CCI_REG8(0x57b9), 0x77 },
	{ CCI_REG8(0x57ba), 0x89 },
	{ CCI_REG8(0x57bb), 0x88 },
	{ CCI_REG8(0x57bc), 0x8d },
	{ CCI_REG8(0x57bd), 0x99 },
	{ CCI_REG8(0x57be), 0x79 },
	{ CCI_REG8(0x57bf), 0x71 },
	{ CCI_REG8(0x57c0), 0x77 },
	{ CCI_REG8(0x57c1), 0x74 },
	{ CCI_REG8(0x57c2), 0x8b },
	{ CCI_REG8(0x57c3), 0x9a },
	{ CCI_REG8(0x57c4), 0x7c },
	{ CCI_REG8(0x57c5), 0x88 },
	{ CCI_REG8(0x57c6), 0x82 },
	{ CCI_REG8(0x57c7), 0x8b },
	{ CCI_REG8(0x57c8), 0x75 },
	{ CCI_REG8(0x57c9), 0x86 },
	{ CCI_REG8(0x57ca), 0x74 },
	{ CCI_REG8(0x57cb), 0x8b },
	{ CCI_REG8(0x57cc), 0x8f },
	{ CCI_REG8(0x57cd), 0x88 },
	{ CCI_REG8(0x57ce), 0x8b },
	{ CCI_REG8(0x57cf), 0x8f },
	{ CCI_REG8(0x57d0), 0x9c },
	{ CCI_REG8(0x57d1), 0x86 },
	{ CCI_REG8(0x57d2), 0x76 },
	{ CCI_REG8(0x57d3), 0x71 },
	{ CCI_REG8(0x57d4), 0x8a },
	{ CCI_REG8(0x57d5), 0x89 },
	{ CCI_REG8(0x57d6), 0x98 },
	{ CCI_REG8(0x57d7), 0x85 },
	{ CCI_REG8(0x57d8), 0x89 },
	{ CCI_REG8(0x57d9), 0x8a },
	{ CCI_REG8(0x57da), 0x8a },
	{ CCI_REG8(0x57db), 0x77 },
	{ CCI_REG8(0x57dc), 0x99 },
	{ CCI_REG8(0x57dd), 0x80 },
	{ CCI_REG8(0x57de), 0x74 },
	{ CCI_REG8(0x57df), 0x77 },
	{ CCI_REG8(0x57e0), 0x76 },
	{ CCI_REG8(0x57e1), 0x73 },
	{ CCI_REG8(0x57e2), 0x98 },
	{ CCI_REG8(0x57e3), 0x83 },
	{ CCI_REG8(0x57e4), 0x8a },
	{ CCI_REG8(0x57e5), 0x75 },
	{ CCI_REG8(0x57e6), 0x8a },
	{ CCI_REG8(0x57e7), 0x71 },
	{ CCI_REG8(0x57e8), 0x86 },
	{ CCI_REG8(0x57e9), 0x75 },
	{ CCI_REG8(0x57ea), 0x7e },
	{ CCI_REG8(0x57eb), 0x7d },
	{ CCI_REG8(0x57ec), 0x76 },
	{ CCI_REG8(0x57ed), 0x73 },
	{ CCI_REG8(0x57ee), 0x88 },
	{ CCI_REG8(0x57ef), 0x70 },
	{ CCI_REG8(0x57f0), 0x7b },
	{ CCI_REG8(0x57f1), 0x79 },
	{ CCI_REG8(0x57f2), 0x7f },
	{ CCI_REG8(0x57f3), 0x7d },
	{ CCI_REG8(0x57f4), 0x8a },
	{ CCI_REG8(0x57f5), 0x77 },
	{ CCI_REG8(0x57f6), 0x71 },
	{ CCI_REG8(0x57f7), 0x74 },
	{ CCI_REG8(0x57f8), 0x71 },
	{ CCI_REG8(0x57f9), 0x70 },
	{ CCI_REG8(0x57fa), 0x7f },
	{ CCI_REG8(0x57fb), 0x71 },
	{ CCI_REG8(0x57fc), 0x75 },
	{ CCI_REG8(0x57fd), 0x75 },
	{ CCI_REG8(0x57fe), 0x71 },
	{ CCI_REG8(0x57ff), 0x7c },
	{ CCI_REG8(0x5800), 0x66 },
	{ CCI_REG8(0x5801), 0x7b },
	{ CCI_REG8(0x5802), 0x79 },
	{ CCI_REG8(0x5803), 0x7b },
	{ CCI_REG8(0x5804), 0x7b },
	{ CCI_REG8(0x5805), 0x72 },
	{ CCI_REG8(0x5806), 0x7b },
	{ CCI_REG8(0x5807), 0x72 },
	{ CCI_REG8(0x5808), 0x72 },
	{ CCI_REG8(0x5809), 0x72 },
	{ CCI_REG8(0x580a), 0x7c },
	{ CCI_REG8(0x580b), 0x74 },
	{ CCI_REG8(0x580c), 0x7b },
	{ CCI_REG8(0x580d), 0x71 },
	{ CCI_REG8(0x580e), 0x70 },
	{ CCI_REG8(0x580f), 0x79 },
	{ CCI_REG8(0x5810), 0x7a },
	{ CCI_REG8(0x5811), 0x72 },
	{ CCI_REG8(0x5812), 0x7c },
	{ CCI_REG8(0x5813), 0x77 },
	{ CCI_REG8(0x5814), 0x8a },
	{ CCI_REG8(0x5815), 0x74 },
	{ CCI_REG8(0x5816), 0x7c },
	{ CCI_REG8(0x5817), 0x78 },
	{ CCI_REG8(0x5818), 0x8a },
	{ CCI_REG8(0x5819), 0x8e },
	{ CCI_REG8(0x581a), 0x8d },
	{ CCI_REG8(0x581b), 0x88 },
	{ CCI_REG8(0x581c), 0x70 },
	{ CCI_REG8(0x581d), 0x7e },
	{ CCI_REG8(0x581e), 0x82 },
	{ CCI_REG8(0x581f), 0x89 },
	{ CCI_REG8(0x5820), 0x8b },
	{ CCI_REG8(0x5821), 0x74 },
	{ CCI_REG8(0x5822), 0x7c },
	{ CCI_REG8(0x5823), 0x7f },
	{ CCI_REG8(0x5824), 0x9a },
	{ CCI_REG8(0x5825), 0x80 },
	{ CCI_REG8(0x5826), 0x83 },
	{ CCI_REG8(0x5827), 0x83 },
	{ CCI_REG8(0x5828), 0x75 },
	{ CCI_REG8(0x5829), 0x7b },
	{ CCI_REG8(0x582a), 0x81 },
	{ CCI_REG8(0x582b), 0x88 },
	{ CCI_REG8(0x582c), 0x8f },
	{ CCI_REG8(0x582d), 0x89 },
	{ CCI_REG8(0x582e), 0x76 },
	{ CCI_REG8(0x582f), 0x64 },
	{ CCI_REG8(0x5830), 0x84 },
	{ CCI_REG8(0x5831), 0x8e },
	{ CCI_REG8(0x5832), 0x8d },
	{ CCI_REG8(0x5833), 0x87 },
	{ CCI_REG8(0x5834), 0x8d },
	{ CCI_REG8(0x5835), 0x72 },
	{ CCI_REG8(0x5836), 0x86 },
	{ CCI_REG8(0x5837), 0x8c },
	{ CCI_REG8(0x5838), 0x8c },
	{ CCI_REG8(0x5839), 0x8c },
	{ CCI_REG8(0x583a), 0x8e },
	{ CCI_REG8(0x583b), 0x89 },
	{ CCI_REG8(0x583c), 0x8b },
	{ CCI_REG8(0x583d), 0x77 },
	{ CCI_REG8(0x583e), 0x72 },
	{ CCI_REG8(0x583f), 0x74 },
	{ CCI_REG8(0x5840), 0x87 },
	{ CCI_REG8(0x5841), 0x9c },
	{ CCI_REG8(0x5842), 0x77 },
	{ CCI_REG8(0x5843), 0x74 },
	{ CCI_REG8(0x5844), 0x77 },
	{ CCI_REG8(0x5845), 0x88 },
	{ CCI_REG8(0x5846), 0x98 },
	{ CCI_REG8(0x5847), 0x9c },
	{ CCI_REG8(0x5848), 0x73 },
	{ CCI_REG8(0x5849), 0x71 },
	{ CCI_REG8(0x584a), 0x70 },
	{ CCI_REG8(0x584b), 0x74 },
	{ CCI_REG8(0x584c), 0x86 },
	{ CCI_REG8(0x584d), 0x92 },
	{ CCI_REG8(0x584e), 0x77 },
	{ CCI_REG8(0x584f), 0x75 },
	{ CCI_REG8(0x5850), 0x76 },
	{ CCI_REG8(0x5851), 0x74 },
	{ CCI_REG8(0x5852), 0x81 },
	{ CCI_REG8(0x5853), 0x9d },
	{ CCI_REG8(0x5854), 0x7d },
	{ CCI_REG8(0x5855), 0x72 },
	{ CCI_REG8(0x5856), 0x7e },
	{ CCI_REG8(0x5857), 0x79 },
	{ CCI_REG8(0x5858), 0x75 },
	{ CCI_REG8(0x5859), 0x86 },
	{ CCI_REG8(0x585a), 0x79 },
	{ CCI_REG8(0x585b), 0x78 },
	{ CCI_REG8(0x585c), 0x7b },
	{ CCI_REG8(0x585d), 0x78 },
	{ CCI_REG8(0x585e), 0x71 },
	{ CCI_REG8(0x585f), 0x8b },
	{ CCI_REG8(0x5860), 0x00 },
	{ CCI_REG8(0x5880), 0x81 },
	{ CCI_REG8(0x5881), 0x10 },
	{ CCI_REG8(0x5882), 0x10 },
	{ CCI_REG8(0x5883), 0x10 },
	{ CCI_REG8(0x5884), 0x10 },
	{ CCI_REG8(0x5885), 0x10 },
	{ CCI_REG8(0x5886), 0x10 },
	{ CCI_REG8(0x5887), 0x10 },
	{ CCI_REG8(0x588a), 0x02 },
	{ CCI_REG8(0x58cb), 0x03 },
	{ CCI_REG8(0x5c00), 0x41 },
	{ CCI_REG8(0x5c01), 0x04 },
	{ CCI_REG8(0x5c02), 0x00 },
	{ CCI_REG8(0x5c03), 0x41 },
	{ CCI_REG8(0x5c16), 0x00 },
	{ CCI_REG8(0x5c17), 0x50 },
	{ CCI_REG8(0x5c18), 0x00 },
	{ CCI_REG8(0x5c19), 0x50 },
	{ CCI_REG8(0x5c1a), 0x00 },
	{ CCI_REG8(0x5c1b), 0x50 },
	{ CCI_REG8(0x5c1c), 0x00 },
	{ CCI_REG8(0x5c1d), 0x50 },
	{ CCI_REG8(0x5c1e), 0x00 },
	{ CCI_REG8(0x5c1f), 0x50 },
	{ CCI_REG8(0x5c20), 0x00 },
	{ CCI_REG8(0x5c21), 0x50 },
	{ CCI_REG8(0x5c22), 0x00 },
	{ CCI_REG8(0x5c23), 0x50 },
	{ CCI_REG8(0x5c24), 0x00 },
	{ CCI_REG8(0x5c25), 0x50 },
	{ CCI_REG8(0x5c26), 0x00 },
	{ CCI_REG8(0x5c27), 0x50 },
	{ CCI_REG8(0x5c28), 0x00 },
	{ CCI_REG8(0x5c29), 0x50 },
	{ CCI_REG8(0x5c2a), 0x00 },
	{ CCI_REG8(0x5c2b), 0x50 },
	{ CCI_REG8(0x5c2c), 0x00 },
	{ CCI_REG8(0x5c2d), 0x50 },
	{ CCI_REG8(0x5c2e), 0x02 },
	{ CCI_REG8(0x5c2f), 0x03 },
	{ CCI_REG8(0x5c36), 0x0a },
	{ CCI_REG8(0x5c37), 0x0b },
	{ CCI_REG8(0x5c44), 0x08 },
	{ CCI_REG8(0x5c45), 0x07 },
	{ CCI_REG8(0x5c46), 0x06 },
	{ CCI_REG8(0x5c47), 0x05 },
	{ CCI_REG8(0x5c48), 0x0a },
	{ CCI_REG8(0x5c49), 0x02 },
	{ CCI_REG8(0x5c4a), 0x01 },
	{ CCI_REG8(0x5c4b), 0x09 },
	{ CCI_REG8(0x5c4c), 0x0c },
	{ CCI_REG8(0x5c4d), 0x04 },
	{ CCI_REG8(0x5c4e), 0x03 },
	{ CCI_REG8(0x5c4f), 0x0b },
	{ CCI_REG8(0x5c50), 0x10 },
	{ CCI_REG8(0x5c51), 0x0f },
	{ CCI_REG8(0x5c52), 0x0e },
	{ CCI_REG8(0x5c53), 0x0d },
	{ CCI_REG8(0x5c54), 0x10 },
	{ CCI_REG8(0x5c55), 0x10 },
	{ CCI_REG8(0x5c56), 0x04 },
	{ CCI_REG8(0x5c57), 0x0c },
	{ CCI_REG8(0x5c58), 0x04 },
	{ CCI_REG8(0x5c59), 0x0c },
	{ CCI_REG8(0x5c5a), 0x04 },
	{ CCI_REG8(0x5c5b), 0x0c },
	{ CCI_REG8(0x5c5c), 0x04 },
	{ CCI_REG8(0x5c5d), 0x0c },
	{ CCI_REG8(0x5c5e), 0x01 },
	{ CCI_REG8(0x5c5f), 0x01 },
	{ CCI_REG8(0x5c68), 0x02 },
	{ CCI_REG8(0x5c69), 0x03 },
	{ CCI_REG8(0x5c6a), 0x03 },
	{ CCI_REG8(0x5c6b), 0x02 },
	{ CCI_REG8(0x5c6c), 0x40 },
	{ CCI_REG8(0x5c6d), 0x02 },
	{ CCI_REG8(0x5c7a), 0x42 },
	{ CCI_REG8(0x5c7b), 0x24 },
	{ CCI_REG8(0x5d00), 0x66 },
	{ CCI_REG8(0x5d01), 0x08 },
	{ CCI_REG8(0x5d02), 0x84 },
	{ CCI_REG8(0x5d03), 0x04 },
	{ CCI_REG8(0x5d05), 0x02 },
	{ CCI_REG8(0x5d08), 0x08 },
	{ CCI_REG8(0x5d09), 0x08 },
	{ CCI_REG8(0x5d0a), 0x02 },
	{ CCI_REG8(0x5d0b), 0x06 },
	{ CCI_REG8(0x5d0c), 0x02 },
	{ CCI_REG8(0x5d0d), 0x06 },
	{ CCI_REG8(0x5d0e), 0x02 },
	{ CCI_REG8(0x5d0f), 0x06 },
	{ CCI_REG8(0x5d10), 0x02 },
	{ CCI_REG8(0x5d11), 0x06 },
	{ CCI_REG8(0x5d12), 0x00 },
	{ CCI_REG8(0x5d13), 0x00 },
	{ CCI_REG8(0x5d14), 0xff },
	{ CCI_REG8(0x5d15), 0x10 },
	{ CCI_REG8(0x5d16), 0x10 },
	{ CCI_REG8(0x5d17), 0x10 },
	{ CCI_REG8(0x5d18), 0x10 },
	{ CCI_REG8(0x5d19), 0xff },
	{ CCI_REG8(0x5d1a), 0x10 },
	{ CCI_REG8(0x5d1b), 0x10 },
	{ CCI_REG8(0x5d1c), 0x10 },
	{ CCI_REG8(0x5d1d), 0x10 },
	{ CCI_REG8(0x5d1e), 0x04 },
	{ CCI_REG8(0x5d1f), 0x04 },
	{ CCI_REG8(0x5d20), 0x04 },
	{ CCI_REG8(0x5d21), 0xff },
	{ CCI_REG8(0x5d27), 0x64 },
	{ CCI_REG8(0x5d28), 0xc8 },
	{ CCI_REG8(0x5d29), 0x96 },
	{ CCI_REG8(0x5d2a), 0xff },
	{ CCI_REG8(0x5d2b), 0xc8 },
	{ CCI_REG8(0x5d2c), 0xff },
	{ CCI_REG8(0x5d2d), 0x04 },
	{ CCI_REG8(0x5d37), 0x08 },
	{ CCI_REG8(0x5d38), 0x1f },
	{ CCI_REG8(0x5d39), 0x60 },
	{ CCI_REG8(0x5d3a), 0x17 },
	{ CCI_REG8(0x5d3b), 0x80 },
	{ CCI_REG8(0x5d80), 0x21 },
	{ CCI_REG8(0x5d85), 0x19 },
	{ CCI_REG8(0x5d88), 0x04 },
	{ CCI_REG8(0x5d89), 0x0c },
	{ CCI_REG8(0x5d8a), 0x04 },
	{ CCI_REG8(0x5d8b), 0x0c },
	{ CCI_REG8(0x5d8c), 0x04 },
	{ CCI_REG8(0x5d8d), 0x0c },
	{ CCI_REG8(0x5d8e), 0x04 },
	{ CCI_REG8(0x5d8f), 0x0c },
	{ CCI_REG8(0x5d90), 0x01 },
	{ CCI_REG8(0x5d91), 0x01 },
	{ CCI_REG8(0x5db0), 0x0f },
	{ CCI_REG8(0x5ec1), 0x08 },
	{ CCI_REG8(0x5ec2), 0x04 },
	{ CCI_REG8(0x5ec3), 0x0c },
	{ CCI_REG8(0x5ec4), 0x04 },
	{ CCI_REG8(0x5ec5), 0x0c },
	{ CCI_REG8(0x5ec6), 0x02 },
	{ CCI_REG8(0x5ec7), 0x06 },
	{ CCI_REG8(0x5ec8), 0x02 },
	{ CCI_REG8(0x5ec9), 0x06 },
	{ CCI_REG8(0x5eca), 0x01 },
	{ CCI_REG8(0x5ecb), 0x00 },
	{ CCI_REG8(0x5ece), 0x00 },
	{ CCI_REG8(0x5ecf), 0x04 },
	{ CCI_REG8(0x5e40), 0x03 },
	{ CCI_REG8(0x5ea0), 0x11 },
	{ CCI_REG8(0x382a), 0x81 },
};

/* 2x2 binned, 30 fps */
static const struct cci_reg_sequence ov48b_4000x3000_regs[] = {
	{ CCI_REG8(0x0344), 0x01 },
	{ CCI_REG8(0x0345), 0x80 },
	{ CCI_REG8(0x0350), 0x01 },
	{ CCI_REG8(0x3501), 0x0b },
	{ CCI_REG8(0x3502), 0x68 },
	{ CCI_REG8(0x3608), 0x35 },
	{ CCI_REG8(0x3619), 0xd0 },
	{ CCI_REG8(0x361c), 0xc0 },
	{ CCI_REG8(0x3622), 0x11 },
	{ CCI_REG8(0x3623), 0x10 },
	{ CCI_REG8(0x3624), 0x18 },
	{ CCI_REG8(0x3639), 0xc0 },
	{ CCI_REG8(0x363b), 0x0b },
	{ CCI_REG8(0x363d), 0x25 },
	{ CCI_REG8(0x363e), 0x47 },
	{ CCI_REG8(0x3684), 0x07 },
	{ CCI_REG8(0x3689), 0x27 },
	{ CCI_REG8(0x368e), 0x0f },
	{ CCI_REG8(0x3703), 0x35 },
	{ CCI_REG8(0x3706), 0x2a },
	{ CCI_REG8(0x3709), 0xb6 },
	{ CCI_REG8(0x370b), 0x62 },
	{ CCI_REG8(0x3712), 0x50 },
	{ CCI_REG8(0x3714), 0x63 },
	{ CCI_REG8(0x3729), 0x01 },
	{ CCI_REG8(0x372b), 0x8a },
	{ CCI_REG8(0x373b), 0x20 },
	{ CCI_REG8(0x373d), 0x26 },
	{ CCI_REG8(0x375d), 0x02 },
	{ CCI_REG8(0x375e), 0x02 },
	{ CCI_REG8(0x37b2), 0x30 },
	{ CCI_REG8(0x37b5), 0x36 },
	{ CCI_REG8(0x37b7), 0x00 },
	{ CCI_REG8(0x37b8), 0x00 },
	{ CCI_REG8(0x37ba), 0x00 },
	{ CCI_REG8(0x37bc), 0x00 },
	{ CCI_REG8(0x3800), 0x00 },
	{ CCI_REG8(0x3801), 0x00 },
	{ CCI_REG8(0x3802), 0x00 },
	{ CCI_REG8(0x3803), 0x00 },
	{ CCI_REG8(0x3804), 0x1f },
	{ CCI_REG8(0x3805), 0x5f },
	{ CCI_REG8(0x3806), 0x17 },
	{ CCI_REG8(0x3807), 0x8f },
	{ CCI_REG8(0x3808), 0x0f },
	{ CCI_REG8(0x3809), 0xa0 },
	{ CCI_REG8(0x380a), 0x0b },
	{ CCI_REG8(0x380b), 0xb8 },
	{ CCI_REG8(0x380c), 0x04 },
	{ CCI_REG8(0x380d), 0xc8 },
	{ CCI_REG8(0x380e), 0x0c },
	{ CCI_REG8(0x380f), 0x72 },
	{ CCI_REG8(0x3811), 0x09 },
	{ CCI_REG8(0x3813), 0x08 },
	{ CCI_REG8(0x3814), 0x11 },
	{ CCI_REG8(0x3815), 0x11 },
	{ CCI_REG8(0x381a), 0x18 },
	{ CCI_REG8(0x381b), 0xd4 },
	{ CCI_REG8(0x381c), 0x01 },
	{ CCI_REG8(0x381d), 0x32 },
	{ CCI_REG8(0x3820), 0x02 },
	{ CCI_REG8(0x3821), 0x06 },
	{ CCI_REG8(0x3822), 0x10 },
	{ CCI_REG8(0x3824), 0x01 },
	{ CCI_REG8(0x3825), 0x32 },
	{ CCI_REG8(0x3826), 0x18 },
	{ CCI_REG8(0x3827), 0xd4 },
	{ CCI_REG8(0x3837), 0x18 },
	{ CCI_REG8(0x383d), 0x09 },
	{ CCI_REG8(0x3856), 0x20 },
	{ CCI_REG8(0x3857), 0x04 },
	{ CCI_REG8(0x3858), 0x40 },
	{ CCI_REG8(0x3859), 0x08 },
	{ CCI_REG8(0x4002), 0x13 },
	{ CCI_REG8(0x4010), 0xe8 },
	{ CCI_REG8(0x4016), 0x0f },
	{ CCI_REG8(0x4018), 0x07 },
	{ CCI_REG8(0x4510), 0x00 },
	{ CCI_REG8(0x4600), 0x00 },
	{ CCI_REG8(0x4601), 0xc8 },
	{ CCI_REG8(0x4641), 0x3e },
	{ CCI_REG8(0x4643), 0x0c },
	{ CCI_REG8(0x480e), 0x04 },
	{ CCI_REG8(0x484b), 0x27 },
	{ CCI_REG8(0x5000), 0xcd },
	{ CCI_REG8(0x5001), 0x23 },
	{ CCI_REG8(0x5002), 0x9e },
	{ CCI_REG8(0x5185), 0x0b },
	{ CCI_REG8(0x5187), 0x00 },
	{ CCI_REG8(0x5188), 0x08 },
	{ CCI_REG8(0x5198), 0x08 },
	{ CCI_REG8(0x533d), 0x00 },
	{ CCI_REG8(0x5880), 0x81 },
	{ CCI_REG8(0x5c00), 0x41 },
	{ CCI_REG8(0x5c6d), 0x02 },
	{ CCI_REG8(0x5c7a), 0x42 },
	{ CCI_REG8(0x5c7b), 0x24 },
	{ CCI_REG8(0x5d0e), 0x02 },
	{ CCI_REG8(0x5d0f), 0x06 },
	{ CCI_REG8(0x5d10), 0x02 },
	{ CCI_REG8(0x0304), 0x01 },
	{ CCI_REG8(0x0305), 0x6e },
	{ CCI_REG8(0x4837), 0x0d },
	{ CCI_REG8(0x3046), 0x01 },
	{ CCI_REG8(0x3500), 0x00 },
	{ CCI_REG8(0x3840), 0x00 },
	{ CCI_REG8(0x350a), 0x01 },
	{ CCI_REG8(0x350b), 0x00 },
	{ CCI_REG8(0x350c), 0x00 },
};

static const struct ov48b_mode ov48b_modes[] = {
	{
		.width = 4000,
		.height = 3000,
		.hts = 1224 * OV48B_PIXELS_PER_CLOCK,
		.vts = 3186,
		.exposure = 2920,
		.crop = {
			.width = OV48B_NATIVE_WIDTH,
			.height = OV48B_NATIVE_HEIGHT,
		},
		.regs = ov48b_4000x3000_regs,
		.num_regs = ARRAY_SIZE(ov48b_4000x3000_regs),
	},
};

static const char * const ov48b_test_pattern_menu[] = {
	"Disabled",
	"Color Bars",
};

static inline struct ov48b *to_ov48b(struct v4l2_subdev *sd)
{
	return container_of_const(sd, struct ov48b, sd);
}

static const struct ov48b_mode *ov48b_find_mode(u32 width, u32 height)
{
	return v4l2_find_nearest_size(ov48b_modes, ARRAY_SIZE(ov48b_modes),
				      width, height, width, height);
}

static int ov48b_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov48b *ov48b = container_of_const(ctrl->handler, struct ov48b,
						 handler);
	const struct v4l2_mbus_framefmt *fmt;
	struct v4l2_subdev_state *state;
	int ret = 0;

	state = v4l2_subdev_get_locked_active_state(&ov48b->sd);
	fmt = v4l2_subdev_state_get_format(state, 0);

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = fmt->height + ctrl->val - OV48B_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(ov48b->exposure,
					       ov48b->exposure->minimum, max,
					       ov48b->exposure->step,
					       ov48b->exposure->default_value);
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_in_use(ov48b->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		cci_write(ov48b->cci, OV48B_REG_VTS, fmt->height + ctrl->val,
			  &ret);
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(ov48b->cci, OV48B_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(ov48b->cci, OV48B_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(ov48b->cci, OV48B_REG_TEST_PATTERN,
			  ctrl->val ? OV48B_TEST_PATTERN_ENABLE : 0, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(ov48b->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ov48b_ctrl_ops = {
	.s_ctrl = ov48b_set_ctrl,
};

static int ov48b_init_controls(struct ov48b *ov48b)
{
	const struct ov48b_mode *mode = &ov48b_modes[0];
	struct v4l2_ctrl_handler *hdl = &ov48b->handler;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	ret = v4l2_fwnode_device_parse(ov48b->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 9);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
					   ARRAY_SIZE(ov48b_link_freqs) - 1, 0,
					   ov48b_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, OV48B_PIXEL_RATE,
			  OV48B_PIXEL_RATE, 1, OV48B_PIXEL_RATE);

	ov48b->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
					  mode->hts - mode->width,
					  mode->hts - mode->width, 1,
					  mode->hts - mode->width);
	if (ov48b->hblank)
		ov48b->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov48b->vblank = v4l2_ctrl_new_std(hdl, &ov48b_ctrl_ops,
					  V4L2_CID_VBLANK,
					  mode->vts - mode->height,
					  OV48B_VTS_MAX - mode->height, 1,
					  mode->vts - mode->height);

	ov48b->exposure = v4l2_ctrl_new_std(hdl, &ov48b_ctrl_ops,
					    V4L2_CID_EXPOSURE,
					    OV48B_EXPOSURE_MIN,
					    mode->vts - OV48B_EXPOSURE_MARGIN,
					    1, mode->exposure);

	v4l2_ctrl_new_std(hdl, &ov48b_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OV48B_ANALOG_GAIN_MIN, OV48B_ANALOG_GAIN_MAX, 1,
			  OV48B_ANALOG_GAIN_MIN);

	v4l2_ctrl_new_std_menu_items(hdl, &ov48b_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(ov48b_test_pattern_menu) - 1,
				     0, 0, ov48b_test_pattern_menu);

	v4l2_ctrl_new_fwnode_properties(hdl, &ov48b_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	ov48b->sd.ctrl_handler = hdl;

	return 0;
}

static int ov48b_write_calibration(struct ov48b *ov48b)
{
	int ret = 0;

	if (ov48b->phase) {
		ret = regmap_bulk_write(ov48b->cci,
					OV48B_REG_PHASE_HEAD + OV48B_PHASE_HEAD_SKIP,
					ov48b->phase + OV48B_PHASE_HEAD_SKIP,
					OV48B_PHASE_HEAD_SIZE - OV48B_PHASE_HEAD_SKIP);
		if (!ret)
			ret = regmap_bulk_write(ov48b->cci, OV48B_REG_PHASE,
						ov48b->phase + OV48B_PHASE_HEAD_SIZE,
						OV48B_PHASE_SIZE - OV48B_PHASE_HEAD_SIZE);
	}
	if (!ret && ov48b->crosstalk)
		ret = regmap_bulk_write(ov48b->cci, OV48B_REG_CROSSTALK,
					ov48b->crosstalk, OV48B_CROSSTALK_SIZE);

	return ret;
}

static int ov48b_enable_streams(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state, u32 pad,
				u64 streams_mask)
{
	const struct v4l2_mbus_framefmt *fmt;
	struct ov48b *ov48b = to_ov48b(sd);
	const struct ov48b_mode *mode;
	int ret;

	fmt = v4l2_subdev_state_get_format(state, 0);
	mode = ov48b_find_mode(fmt->width, fmt->height);

	ret = pm_runtime_resume_and_get(ov48b->dev);
	if (ret)
		return ret;

	cci_write(ov48b->cci, OV48B_REG_SOFT_RESET, OV48B_SOFT_RESET, &ret);
	if (ret)
		goto err_rpm_put;
	fsleep(10 * USEC_PER_MSEC);

	cci_multi_reg_write(ov48b->cci, ov48b_init_regs,
			    ARRAY_SIZE(ov48b_init_regs), &ret);
	cci_multi_reg_write(ov48b->cci, mode->regs, mode->num_regs, &ret);
	if (ret)
		goto err_rpm_put;

	ret = ov48b_write_calibration(ov48b);
	if (ret)
		goto err_rpm_put;

	ret = __v4l2_ctrl_handler_setup(&ov48b->handler);
	if (ret)
		goto err_rpm_put;

	fsleep(5 * USEC_PER_MSEC);
	cci_write(ov48b->cci, OV48B_REG_MODE_SELECT, OV48B_MODE_STREAMING,
		  &ret);
	if (ret)
		goto err_rpm_put;

	return 0;

err_rpm_put:
	pm_runtime_put(ov48b->dev);
	return ret;
}

static int ov48b_disable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct ov48b *ov48b = to_ov48b(sd);
	int ret;

	ret = cci_write(ov48b->cci, OV48B_REG_MODE_SELECT, OV48B_MODE_STANDBY,
			NULL);
	if (ret)
		dev_err(ov48b->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put(ov48b->dev);

	return ret;
}

static int ov48b_enum_mbus_code(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;

	return 0;
}

static int ov48b_enum_frame_size(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(ov48b_modes) ||
	    fse->code != MEDIA_BUS_FMT_SBGGR10_1X10)
		return -EINVAL;

	fse->min_width = ov48b_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = ov48b_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int ov48b_set_fmt(struct v4l2_subdev *sd,
			 const struct v4l2_subdev_client_info *ci,
			 struct v4l2_subdev_state *state,
			 struct v4l2_subdev_format *fmt)
{
	struct ov48b *ov48b = to_ov48b(sd);
	const struct ov48b_mode *mode;
	int ret;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = ov48b_find_mode(fmt->format.width, fmt->format.height);

	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->format.xfer_func = V4L2_XFER_FUNC_NONE;

	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	ret = __v4l2_ctrl_modify_range(ov48b->hblank, mode->hts - mode->width,
				       mode->hts - mode->width, 1,
				       mode->hts - mode->width);
	if (ret)
		return ret;

	return __v4l2_ctrl_modify_range(ov48b->vblank, mode->vts - mode->height,
					OV48B_VTS_MAX - mode->height, 1,
					mode->vts - mode->height);
}

static int ov48b_get_selection(struct v4l2_subdev *sd,
			       const struct v4l2_subdev_client_info *ci,
			       struct v4l2_subdev_state *state,
			       struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = OV48B_NATIVE_WIDTH;
		sel->r.height = OV48B_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

/* The pixels for phase detection come in a stream of their own */
static int ov48b_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				struct v4l2_mbus_frame_desc *fd)
{
	*fd = (struct v4l2_mbus_frame_desc) {
		.type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2,
		.entry = {
			{
				.stream = 0,
				.pixelcode = MEDIA_BUS_FMT_SBGGR10_1X10,
				.bus.csi2 = { .vc = 0, .dt = MIPI_CSI2_DT_RAW10 },
			}, {
				.stream = 1,
				.pixelcode = MEDIA_BUS_FMT_Y10_1X10,
				.bus.csi2 = { .vc = 1, .dt = MIPI_CSI2_DT_RAW10 },
			},
		},
		.num_entries = 2,
	};

	return 0;
}

static int ov48b_init_state(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = ov48b_modes[0].width,
			.height = ov48b_modes[0].height,
		},
	};

	return ov48b_set_fmt(sd, NULL, state, &fmt);
}

static const struct v4l2_subdev_video_ops ov48b_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov48b_pad_ops = {
	.enum_mbus_code = ov48b_enum_mbus_code,
	.enum_frame_size = ov48b_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ov48b_set_fmt,
	.get_selection = ov48b_get_selection,
	.get_frame_desc = ov48b_get_frame_desc,
	.enable_streams = ov48b_enable_streams,
	.disable_streams = ov48b_disable_streams,
};

static const struct v4l2_subdev_ops ov48b_subdev_ops = {
	.video = &ov48b_video_ops,
	.pad = &ov48b_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov48b_internal_ops = {
	.init_state = ov48b_init_state,
};

static int ov48b_power_on(struct device *dev)
{
	struct ov48b *ov48b = to_ov48b(dev_get_drvdata(dev));
	int ret;

	ret = clk_prepare_enable(ov48b->xvclk);
	if (ret) {
		dev_err(dev, "failed to enable the clock: %d\n", ret);
		return ret;
	}

	ret = regulator_bulk_enable(ARRAY_SIZE(ov48b->supplies),
				    ov48b->supplies);
	if (ret) {
		dev_err(dev, "failed to enable the supplies: %d\n", ret);
		clk_disable_unprepare(ov48b->xvclk);
		return ret;
	}

	fsleep(3 * USEC_PER_MSEC);
	gpiod_set_value_cansleep(ov48b->reset_gpio, 0);
	fsleep(5 * USEC_PER_MSEC);

	return 0;
}

static int ov48b_power_off(struct device *dev)
{
	struct ov48b *ov48b = to_ov48b(dev_get_drvdata(dev));

	gpiod_set_value_cansleep(ov48b->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(ov48b->supplies), ov48b->supplies);
	clk_disable_unprepare(ov48b->xvclk);

	return 0;
}

static int ov48b_identify(struct ov48b *ov48b)
{
	u64 id;
	int ret;

	ret = cci_read(ov48b->cci, OV48B_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(ov48b->dev, ret,
				     "failed to read the chip id\n");

	if (id != OV48B_CHIP_ID)
		return dev_err_probe(ov48b->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int ov48b_read_cell(struct ov48b *ov48b, const char *name, size_t size,
			   u8 **data)
{
	struct nvmem_cell *cell;
	size_t len;
	void *buf;

	cell = nvmem_cell_get(ov48b->dev, name);
	if (IS_ERR(cell)) {
		if (PTR_ERR(cell) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		return 0;
	}

	buf = nvmem_cell_read(cell, &len);
	nvmem_cell_put(cell);
	if (IS_ERR(buf) || len != size) {
		dev_warn(ov48b->dev, "no usable %s calibration\n", name);
		if (!IS_ERR(buf))
			kfree(buf);
		return 0;
	}

	*data = devm_kmemdup(ov48b->dev, buf, len, GFP_KERNEL);
	kfree(buf);

	return *data ? 0 : -ENOMEM;
}

/* The sensor works without */
static int ov48b_read_calibration(struct ov48b *ov48b)
{
	int ret;

	ret = ov48b_read_cell(ov48b, "phase", OV48B_PHASE_SIZE, &ov48b->phase);
	if (ret)
		return ret;

	return ov48b_read_cell(ov48b, "crosstalk", OV48B_CROSSTALK_SIZE,
			       &ov48b->crosstalk);
}

static int ov48b_parse_endpoint(struct ov48b *ov48b)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *ep;
	unsigned long bitmap;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(ov48b->dev), NULL);
	if (!ep)
		return dev_err_probe(ov48b->dev, -ENXIO, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(ov48b->dev, ret,
				     "failed to parse the endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != OV48B_DATA_LANES) {
		ret = dev_err_probe(ov48b->dev, -EINVAL,
				    "only %u data lanes are supported\n",
				    OV48B_DATA_LANES);
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(ov48b->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       ov48b_link_freqs,
				       ARRAY_SIZE(ov48b_link_freqs), &bitmap);

out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int ov48b_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ov48b *ov48b;
	unsigned long rate;
	int ret;

	ov48b = devm_kzalloc_obj(dev, *ov48b);
	if (!ov48b)
		return -ENOMEM;

	ov48b->dev = dev;
	v4l2_i2c_subdev_init(&ov48b->sd, client, &ov48b_subdev_ops);
	ov48b->sd.internal_ops = &ov48b_internal_ops;

	ov48b->cci = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(ov48b->cci))
		return dev_err_probe(dev, PTR_ERR(ov48b->cci),
				     "failed to initialize CCI\n");

	ov48b->xvclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(ov48b->xvclk))
		return dev_err_probe(dev, PTR_ERR(ov48b->xvclk),
				     "failed to get the clock\n");

	rate = clk_get_rate(ov48b->xvclk);
	if (rate != OV48B_XVCLK_FREQ)
		return dev_err_probe(dev, -EINVAL,
				     "clock rate %lu Hz is not supported\n",
				     rate);

	for (unsigned int i = 0; i < ARRAY_SIZE(ov48b_supply_names); i++)
		ov48b->supplies[i].supply = ov48b_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ov48b->supplies),
				      ov48b->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the supplies\n");

	ov48b->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ov48b->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ov48b->reset_gpio),
				     "failed to get the reset GPIO\n");

	ret = ov48b_parse_endpoint(ov48b);
	if (ret)
		return ret;

	ret = ov48b_read_calibration(ov48b);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the calibration\n");

	ret = ov48b_power_on(dev);
	if (ret)
		return ret;

	ret = ov48b_identify(ov48b);
	if (ret)
		goto err_power_off;

	ret = ov48b_init_controls(ov48b);
	if (ret) {
		dev_err_probe(dev, ret, "failed to create the controls\n");
		goto err_power_off;
	}

	ov48b->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ov48b->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov48b->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&ov48b->sd.entity, 1, &ov48b->pad);
	if (ret)
		goto err_handler_free;

	ov48b->sd.state_lock = ov48b->handler.lock;
	ret = v4l2_subdev_init_finalize(&ov48b->sd);
	if (ret)
		goto err_entity_cleanup;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&ov48b->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the subdev\n");
		goto err_pm_disable;
	}

	pm_runtime_idle(dev);

	return 0;

err_pm_disable:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&ov48b->sd);
err_entity_cleanup:
	media_entity_cleanup(&ov48b->sd.entity);
err_handler_free:
	v4l2_ctrl_handler_free(&ov48b->handler);
err_power_off:
	ov48b_power_off(dev);
	return ret;
}

static void ov48b_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov48b *ov48b = to_ov48b(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ov48b->handler);

	pm_runtime_disable(ov48b->dev);
	if (!pm_runtime_status_suspended(ov48b->dev)) {
		ov48b_power_off(ov48b->dev);
		pm_runtime_set_suspended(ov48b->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(ov48b_pm_ops, ov48b_power_off, ov48b_power_on,
				 NULL);

static const struct of_device_id ov48b_of_match[] = {
	{ .compatible = "ovti,ov48b" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ov48b_of_match);

static struct i2c_driver ov48b_driver = {
	.driver = {
		.name = "ov48b",
		.pm = pm_ptr(&ov48b_pm_ops),
		.of_match_table = ov48b_of_match,
	},
	.probe = ov48b_probe,
	.remove = ov48b_remove,
};
module_i2c_driver(ov48b_driver);

MODULE_DESCRIPTION("OmniVision OV48B sensor driver");
MODULE_LICENSE("GPL");
