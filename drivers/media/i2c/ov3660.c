// SPDX-License-Identifier: GPL-2.0
/*
 * OmniVision OV3660 image sensor, parallel output
 *
 * Copyright (C) 2026 Benetti Engineering sas
 *
 * Author: Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The sensor has a 2048x1536 array and an image signal processor, which
 * scales the frames and gives them as YUV 4:2:2, RGB565 or 8 bit grey on the
 * 8 upper lines of the parallel bus. Only sizes up to VGA are supported, all
 * of them from the array binned 2x2. The JPEG encoder is not used.
 *
 * The registers are lost whenever the sensor is set up again, which is done
 * each time the stream is started: the controls are written then.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/container_of.h>
#include <linux/delay.h>
#include <linux/gcd.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/time.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>
#include <media/v4l2-subdev.h>

#define OV3660_REG_SYS_CTRL0		CCI_REG8(0x3008)
#define OV3660_SYS_CTRL0_RESET		0x82
#define OV3660_SYS_CTRL0_STANDBY	0x42
#define OV3660_SYS_CTRL0_RUN		0x02

#define OV3660_REG_CHIP_ID		CCI_REG16(0x300a)
#define OV3660_CHIP_ID			0x3660

#define OV3660_REG_PLL_CTRL0		CCI_REG8(0x303a)
#define OV3660_REG_PLL_CTRL1		CCI_REG8(0x303b)
#define OV3660_REG_PLL_CTRL2		CCI_REG8(0x303c)
#define OV3660_PLL_CTRL2_CHARGE_PUMP	0x10
#define OV3660_REG_PLL_CTRL3		CCI_REG8(0x303d)
#define OV3660_PLL_CTRL3_PREDIV_2	0x20

#define OV3660_REG_X_ADDR_ST		CCI_REG16(0x3800)
#define OV3660_REG_Y_ADDR_ST		CCI_REG16(0x3802)
#define OV3660_REG_X_ADDR_END		CCI_REG16(0x3804)
#define OV3660_REG_Y_ADDR_END		CCI_REG16(0x3806)
#define OV3660_REG_X_OUTPUT_SIZE	CCI_REG16(0x3808)
#define OV3660_REG_Y_OUTPUT_SIZE	CCI_REG16(0x380a)
#define OV3660_REG_HTS			CCI_REG16(0x380c)
#define OV3660_REG_VTS			CCI_REG16(0x380e)
#define OV3660_REG_X_OFFSET		CCI_REG16(0x3810)
#define OV3660_REG_Y_OFFSET		CCI_REG16(0x3812)
#define OV3660_REG_X_INC		CCI_REG8(0x3814)
#define OV3660_REG_Y_INC		CCI_REG8(0x3815)
#define OV3660_INC_BINNING		0x31

#define OV3660_REG_TIMING_TC20		CCI_REG8(0x3820)
#define OV3660_REG_TIMING_TC21		CCI_REG8(0x3821)
#define OV3660_TIMING_TC_FLIP		GENMASK(2, 1)
#define OV3660_TIMING_TC_BINNING	BIT(0)

#define OV3660_REG_PCLK_RATIO		CCI_REG8(0x3824)

#define OV3660_REG_FORMAT_CTRL00	CCI_REG8(0x4300)

/* Undocumented, but for the values that go with the flips and the binning. */
#define OV3660_REG_4514			CCI_REG8(0x4514)
#define OV3660_REG_4520			CCI_REG8(0x4520)

#define OV3660_REG_VFIFO_CTRL0C		CCI_REG8(0x460c)
#define OV3660_VFIFO_CTRL0C_PCLK_MANUAL	0x22

#define OV3660_REG_POLARITY_CTRL00	CCI_REG8(0x4740)
#define OV3660_POLARITY_PCLK		BIT(5)
#define OV3660_POLARITY_HREF		BIT(1)
#define OV3660_POLARITY_VSYNC		BIT(0)

#define OV3660_REG_ISP_CTRL01		CCI_REG8(0x5001)
/* Special effects, scaling, colour matrix and white balance. */
#define OV3660_ISP_CTRL01_SCALED	0xa3

#define OV3660_REG_FORMAT_MUX		CCI_REG8(0x501f)
#define OV3660_FORMAT_MUX_YUV		0
#define OV3660_FORMAT_MUX_RGB		1

#define OV3660_REG_PRE_ISP_TEST		CCI_REG8(0x503d)

#define OV3660_REG_CMX(n)		CCI_REG8(0x5384 + (n))

#define OV3660_REG_SDE_CTRL6		CCI_REG8(0x5586)
#define OV3660_REG_SDE_CTRL7		CCI_REG8(0x5587)
#define OV3660_REG_SDE_CTRL8		CCI_REG8(0x5588)
#define OV3660_SDE_CTRL8_BRIGHT_NEG	BIT(3)

/*
 * The clocks, from the input clock XVCLK:
 *
 *   REFIN = XVCLK / predivider			4 MHz to 13.5 MHz
 *   VCO = REFIN * multiplier			150 MHz to 500 MHz
 *   PLL_CLK = VCO / system divider / seld5	up to 216 MHz
 *   SYS_CLK = PLL_CLK / 4
 *   PCLK = PLL_CLK / 2 / PCLK ratio
 *
 * SYS_CLK is the rate of the pixels the lengths of a line and of a frame are
 * counted in. A predivider of 2, a multiplier of 16 and a system divider of 1
 * are used whatever the mode is, which keeps REFIN and the VCO in their ranges
 * with an input clock of 18.75 MHz to 27 MHz: PLL_CLK is 8 times XVCLK, or 4
 * times with seld5 dividing by 2.
 */
#define OV3660_XVCLK_MIN		18750000
#define OV3660_XVCLK_MAX		27000000
#define OV3660_PLL_MULT			16
#define OV3660_PLL_SYS_DIV		1
#define OV3660_VCO_PER_XVCLK		8

/*
 * What the sensor reads of its array, the same for all the modes but for the
 * columns, and the frame that takes.
 */
#define OV3660_Y_ADDR_ST		0
#define OV3660_Y_ADDR_END		1547
#define OV3660_X_OFFSET			8
#define OV3660_Y_OFFSET			2
#define OV3660_VTS			783

struct ov3660_mode {
	u32 width;
	u32 height;
	u16 x_addr_st;
	u16 x_addr_end;
	u16 hts;
	/* The register field and what it divides by. */
	u8 seld5;
	u8 seld5_div;
	u8 pclk_ratio;
};

/*
 * With an input clock of 20 MHz: 640x480 and 320x240 at 11.1 frames per
 * second, with a pixel clock of 20 MHz and 10 MHz, and 240x240 at 25 frames
 * per second with a pixel clock of 10 MHz.
 */
static const struct ov3660_mode ov3660_modes[] = {
	{
		.width = 640,
		.height = 480,
		.x_addr_st = 0,
		.x_addr_end = 2079,
		.hts = 2300,
		.seld5 = 2,
		.seld5_div = 2,
		.pclk_ratio = 2,
	}, {
		.width = 320,
		.height = 240,
		.x_addr_st = 0,
		.x_addr_end = 2079,
		.hts = 2300,
		.seld5 = 2,
		.seld5_div = 2,
		.pclk_ratio = 4,
	}, {
		.width = 240,
		.height = 240,
		.x_addr_st = 256,
		.x_addr_end = 1823,
		.hts = 2044,
		.seld5 = 0,
		.seld5_div = 1,
		.pclk_ratio = 8,
	},
};

struct ov3660_format {
	u32 code;
	u8 mux;
	u8 ctrl00;
};

static const struct ov3660_format ov3660_formats[] = {
	{ MEDIA_BUS_FMT_YUYV8_2X8, OV3660_FORMAT_MUX_YUV, 0x30 },
	{ MEDIA_BUS_FMT_UYVY8_2X8, OV3660_FORMAT_MUX_YUV, 0x32 },
	{ MEDIA_BUS_FMT_YVYU8_2X8, OV3660_FORMAT_MUX_YUV, 0x31 },
	{ MEDIA_BUS_FMT_VYUY8_2X8, OV3660_FORMAT_MUX_YUV, 0x33 },
	{ MEDIA_BUS_FMT_RGB565_2X8_BE, OV3660_FORMAT_MUX_RGB, 0x61 },
	{ MEDIA_BUS_FMT_RGB565_2X8_LE, OV3660_FORMAT_MUX_RGB, 0x6f },
	{ MEDIA_BUS_FMT_Y8_1X8, OV3660_FORMAT_MUX_YUV, 0x10 },
};

/* In the order they are turned on. */
static const char * const ov3660_supplies[] = { "dovdd", "avdd", "dvdd" };

struct ov3660 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *xvclk;
	unsigned long xvclk_rate;
	struct regulator *supplies[ARRAY_SIZE(ov3660_supplies)];
	struct gpio_desc *reset;
	struct gpio_desc *powerdown;
	unsigned int bus_flags;

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

/*
 * The setup of the analog part, of the exposure and gain control, of the white
 * balance, of the colour matrix and of the lens correction, as the sensor
 * drivers of Espressif write it after a reset. It leaves the sensor in
 * software standby.
 */
static const struct cci_reg_sequence ov3660_init_regs[] = {
	{ CCI_REG8(0x3103), 0x13 },
	{ CCI_REG8(0x3008), 0x42 },
	{ CCI_REG8(0x3017), 0xff },
	{ CCI_REG8(0x3018), 0xff },
	{ CCI_REG8(0x302c), 0xc3 },
	{ CCI_REG8(0x3611), 0x01 },
	{ CCI_REG8(0x3612), 0x2d },
	{ CCI_REG8(0x3032), 0x00 },
	{ CCI_REG8(0x3614), 0x80 },
	{ CCI_REG8(0x3618), 0x00 },
	{ CCI_REG8(0x3619), 0x75 },
	{ CCI_REG8(0x3622), 0x80 },
	{ CCI_REG8(0x3623), 0x00 },
	{ CCI_REG8(0x3624), 0x03 },
	{ CCI_REG8(0x3630), 0x52 },
	{ CCI_REG8(0x3632), 0x07 },
	{ CCI_REG8(0x3633), 0xd2 },
	{ CCI_REG8(0x3704), 0x80 },
	{ CCI_REG8(0x3708), 0x66 },
	{ CCI_REG8(0x3709), 0x12 },
	{ CCI_REG8(0x370b), 0x12 },
	{ CCI_REG8(0x3717), 0x00 },
	{ CCI_REG8(0x371b), 0x60 },
	{ CCI_REG8(0x371c), 0x00 },
	{ CCI_REG8(0x3901), 0x13 },
	{ CCI_REG8(0x3600), 0x08 },
	{ CCI_REG8(0x3620), 0x43 },
	{ CCI_REG8(0x3702), 0x20 },
	{ CCI_REG8(0x3739), 0x48 },
	{ CCI_REG8(0x3730), 0x20 },
	{ CCI_REG8(0x370c), 0x0c },
	{ CCI_REG8(0x3a18), 0x00 },
	{ CCI_REG8(0x3a19), 0xf8 },
	{ CCI_REG8(0x3000), 0x10 },
	{ CCI_REG8(0x3004), 0xef },
	{ CCI_REG8(0x6700), 0x05 },
	{ CCI_REG8(0x6701), 0x19 },
	{ CCI_REG8(0x6702), 0xfd },
	{ CCI_REG8(0x6703), 0xd1 },
	{ CCI_REG8(0x6704), 0xff },
	{ CCI_REG8(0x6705), 0xff },
	{ CCI_REG8(0x3c01), 0x80 },
	{ CCI_REG8(0x3c00), 0x04 },
	{ CCI_REG8(0x3a08), 0x00 },
	{ CCI_REG8(0x3a09), 0x62 },
	{ CCI_REG8(0x3a0e), 0x08 },
	{ CCI_REG8(0x3a0a), 0x00 },
	{ CCI_REG8(0x3a0b), 0x52 },
	{ CCI_REG8(0x3a0d), 0x09 },
	{ CCI_REG8(0x3a00), 0x3a },
	{ CCI_REG8(0x3a14), 0x09 },
	{ CCI_REG8(0x3a15), 0x30 },
	{ CCI_REG8(0x3a02), 0x09 },
	{ CCI_REG8(0x3a03), 0x30 },
	{ CCI_REG8(0x440e), 0x08 },
	{ CCI_REG8(0x4520), 0x0b },
	{ CCI_REG8(0x460b), 0x37 },
	{ CCI_REG8(0x4713), 0x02 },
	{ CCI_REG8(0x471c), 0xd0 },
	{ CCI_REG8(0x5086), 0x00 },
	{ CCI_REG8(0x5002), 0x00 },
	{ CCI_REG8(0x501f), 0x00 },
	{ CCI_REG8(0x5180), 0xff },
	{ CCI_REG8(0x5181), 0xf2 },
	{ CCI_REG8(0x5182), 0x00 },
	{ CCI_REG8(0x5183), 0x14 },
	{ CCI_REG8(0x5184), 0x25 },
	{ CCI_REG8(0x5185), 0x24 },
	{ CCI_REG8(0x5186), 0x16 },
	{ CCI_REG8(0x5187), 0x16 },
	{ CCI_REG8(0x5188), 0x16 },
	{ CCI_REG8(0x5189), 0x68 },
	{ CCI_REG8(0x518a), 0x60 },
	{ CCI_REG8(0x518b), 0xe0 },
	{ CCI_REG8(0x518c), 0xb2 },
	{ CCI_REG8(0x518d), 0x42 },
	{ CCI_REG8(0x518e), 0x35 },
	{ CCI_REG8(0x518f), 0x56 },
	{ CCI_REG8(0x5190), 0x56 },
	{ CCI_REG8(0x5191), 0xf8 },
	{ CCI_REG8(0x5192), 0x04 },
	{ CCI_REG8(0x5193), 0x70 },
	{ CCI_REG8(0x5194), 0xf0 },
	{ CCI_REG8(0x5195), 0xf0 },
	{ CCI_REG8(0x5196), 0x03 },
	{ CCI_REG8(0x5197), 0x01 },
	{ CCI_REG8(0x5198), 0x04 },
	{ CCI_REG8(0x5199), 0x12 },
	{ CCI_REG8(0x519a), 0x04 },
	{ CCI_REG8(0x519b), 0x00 },
	{ CCI_REG8(0x519c), 0x06 },
	{ CCI_REG8(0x519d), 0x82 },
	{ CCI_REG8(0x519e), 0x38 },
	{ CCI_REG8(0x5381), 0x1d },
	{ CCI_REG8(0x5382), 0x60 },
	{ CCI_REG8(0x5383), 0x03 },
	{ CCI_REG8(0x5384), 0x0c },
	{ CCI_REG8(0x5385), 0x78 },
	{ CCI_REG8(0x5386), 0x84 },
	{ CCI_REG8(0x5387), 0x7d },
	{ CCI_REG8(0x5388), 0x6b },
	{ CCI_REG8(0x5389), 0x12 },
	{ CCI_REG8(0x538a), 0x01 },
	{ CCI_REG8(0x538b), 0x98 },
	{ CCI_REG8(0x5480), 0x01 },
	{ CCI_REG8(0x5000), 0xa7 },
	{ CCI_REG8(0x5800), 0x0c },
	{ CCI_REG8(0x5801), 0x09 },
	{ CCI_REG8(0x5802), 0x0c },
	{ CCI_REG8(0x5803), 0x0c },
	{ CCI_REG8(0x5804), 0x0d },
	{ CCI_REG8(0x5805), 0x17 },
	{ CCI_REG8(0x5806), 0x06 },
	{ CCI_REG8(0x5807), 0x05 },
	{ CCI_REG8(0x5808), 0x04 },
	{ CCI_REG8(0x5809), 0x06 },
	{ CCI_REG8(0x580a), 0x09 },
	{ CCI_REG8(0x580b), 0x0e },
	{ CCI_REG8(0x580c), 0x05 },
	{ CCI_REG8(0x580d), 0x01 },
	{ CCI_REG8(0x580e), 0x01 },
	{ CCI_REG8(0x580f), 0x01 },
	{ CCI_REG8(0x5810), 0x05 },
	{ CCI_REG8(0x5811), 0x0d },
	{ CCI_REG8(0x5812), 0x05 },
	{ CCI_REG8(0x5813), 0x01 },
	{ CCI_REG8(0x5814), 0x01 },
	{ CCI_REG8(0x5815), 0x01 },
	{ CCI_REG8(0x5816), 0x05 },
	{ CCI_REG8(0x5817), 0x0d },
	{ CCI_REG8(0x5818), 0x08 },
	{ CCI_REG8(0x5819), 0x06 },
	{ CCI_REG8(0x581a), 0x05 },
	{ CCI_REG8(0x581b), 0x07 },
	{ CCI_REG8(0x581c), 0x0b },
	{ CCI_REG8(0x581d), 0x0d },
	{ CCI_REG8(0x581e), 0x12 },
	{ CCI_REG8(0x581f), 0x0d },
	{ CCI_REG8(0x5820), 0x0e },
	{ CCI_REG8(0x5821), 0x10 },
	{ CCI_REG8(0x5822), 0x10 },
	{ CCI_REG8(0x5823), 0x1e },
	{ CCI_REG8(0x5824), 0x53 },
	{ CCI_REG8(0x5825), 0x15 },
	{ CCI_REG8(0x5826), 0x05 },
	{ CCI_REG8(0x5827), 0x14 },
	{ CCI_REG8(0x5828), 0x54 },
	{ CCI_REG8(0x5829), 0x25 },
	{ CCI_REG8(0x582a), 0x33 },
	{ CCI_REG8(0x582b), 0x33 },
	{ CCI_REG8(0x582c), 0x34 },
	{ CCI_REG8(0x582d), 0x16 },
	{ CCI_REG8(0x582e), 0x24 },
	{ CCI_REG8(0x582f), 0x41 },
	{ CCI_REG8(0x5830), 0x50 },
	{ CCI_REG8(0x5831), 0x42 },
	{ CCI_REG8(0x5832), 0x15 },
	{ CCI_REG8(0x5833), 0x25 },
	{ CCI_REG8(0x5834), 0x34 },
	{ CCI_REG8(0x5835), 0x33 },
	{ CCI_REG8(0x5836), 0x24 },
	{ CCI_REG8(0x5837), 0x26 },
	{ CCI_REG8(0x5838), 0x54 },
	{ CCI_REG8(0x5839), 0x25 },
	{ CCI_REG8(0x583a), 0x15 },
	{ CCI_REG8(0x583b), 0x25 },
	{ CCI_REG8(0x583c), 0x53 },
	{ CCI_REG8(0x583d), 0xcf },
	{ CCI_REG8(0x3a0f), 0x25 },
	{ CCI_REG8(0x3a10), 0x20 },
	{ CCI_REG8(0x3a1b), 0x25 },
	{ CCI_REG8(0x3a1e), 0x20 },
	{ CCI_REG8(0x3a11), 0x4a },
	{ CCI_REG8(0x3a1f), 0x10 },
	{ CCI_REG8(0x5302), 0x28 },
	{ CCI_REG8(0x5303), 0x20 },
	{ CCI_REG8(0x5306), 0x1c },
	{ CCI_REG8(0x5307), 0x28 },
	{ CCI_REG8(0x4002), 0xc5 },
	{ CCI_REG8(0x4003), 0x81 },
	{ CCI_REG8(0x4005), 0x12 },
	{ CCI_REG8(0x5688), 0x11 },
	{ CCI_REG8(0x5689), 0x11 },
	{ CCI_REG8(0x568a), 0x11 },
	{ CCI_REG8(0x568b), 0x11 },
	{ CCI_REG8(0x568c), 0x11 },
	{ CCI_REG8(0x568d), 0x11 },
	{ CCI_REG8(0x568e), 0x11 },
	{ CCI_REG8(0x568f), 0x11 },
	{ CCI_REG8(0x5580), 0x06 },
	{ CCI_REG8(0x5588), 0x00 },
	{ CCI_REG8(0x5583), 0x40 },
	{ CCI_REG8(0x5584), 0x2c },
	{ CCI_REG8(0x5001), 0x83 },
};

/* The colour matrix for each saturation, from -4 to 4. */
static const u8 ov3660_saturation[][6] = {
	{ 0x07, 0x48, 0x4f, 0x4b, 0x40, 0x0b },
	{ 0x08, 0x54, 0x5c, 0x58, 0x4b, 0x0d },
	{ 0x0a, 0x60, 0x6a, 0x64, 0x56, 0x0e },
	{ 0x0b, 0x6c, 0x77, 0x70, 0x60, 0x10 },
	{ 0x0c, 0x78, 0x84, 0x7d, 0x6b, 0x12 },
	{ 0x0d, 0x84, 0x91, 0x8a, 0x76, 0x14 },
	{ 0x0e, 0x90, 0x9e, 0x96, 0x80, 0x16 },
	{ 0x10, 0x9c, 0xac, 0xa2, 0x8b, 0x17 },
	{ 0x11, 0xa8, 0xb9, 0xaf, 0x96, 0x19 },
};

static const char * const ov3660_test_pattern_menu[] = {
	"Disabled",
	"Color bars",
	"Rolling color bars",
	"Random data",
	"Squares",
	"Black",
};

static const u8 ov3660_test_pattern_val[] = {
	0x00, 0x80, 0xc0, 0x81, 0x82, 0x83,
};

static inline struct ov3660 *to_ov3660(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ov3660, sd);
}

static unsigned long ov3660_pll_clk(struct ov3660 *sensor,
				    const struct ov3660_mode *mode)
{
	return sensor->xvclk_rate * OV3660_VCO_PER_XVCLK / OV3660_PLL_SYS_DIV /
	       mode->seld5_div;
}

static unsigned long ov3660_sys_clk(struct ov3660 *sensor,
				    const struct ov3660_mode *mode)
{
	return ov3660_pll_clk(sensor, mode) / 4;
}

static const struct ov3660_format *ov3660_find_format(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ov3660_formats); i++)
		if (ov3660_formats[i].code == code)
			return &ov3660_formats[i];

	return NULL;
}

static const struct ov3660_mode *ov3660_find_mode(u32 width, u32 height)
{
	return v4l2_find_nearest_size(ov3660_modes, ARRAY_SIZE(ov3660_modes),
				      width, height, width, height);
}

/* A frame takes HTS * VTS periods of SYS_CLK. */
static void ov3660_fill_interval(struct ov3660 *sensor,
				 const struct ov3660_mode *mode,
				 struct v4l2_fract *interval)
{
	unsigned long sys_clk = ov3660_sys_clk(sensor, mode);
	unsigned long frame = mode->hts * OV3660_VTS;
	unsigned long div = gcd(frame, sys_clk);

	interval->numerator = frame / div;
	interval->denominator = sys_clk / div;
}

static int ov3660_set_flip(struct ov3660 *sensor)
{
	bool hflip = sensor->hflip->val;
	bool vflip = sensor->vflip->val;
	int ret = 0;

	cci_write(sensor->regmap, OV3660_REG_TIMING_TC20,
		  OV3660_TIMING_TC_BINNING |
		  (vflip ? OV3660_TIMING_TC_FLIP : 0), &ret);
	cci_write(sensor->regmap, OV3660_REG_TIMING_TC21,
		  OV3660_TIMING_TC_BINNING |
		  (hflip ? OV3660_TIMING_TC_FLIP : 0), &ret);
	cci_write(sensor->regmap, OV3660_REG_4514,
		  hflip != vflip ? 0xbb : 0xaa, &ret);

	return ret;
}

static int ov3660_set_saturation(struct ov3660 *sensor, int val)
{
	const u8 *cmx = ov3660_saturation[val + 4];
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(ov3660_saturation[0]); i++)
		cci_write(sensor->regmap, OV3660_REG_CMX(i), cmx[i], &ret);

	return ret;
}

static int ov3660_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov3660 *sensor = container_of(ctrl->handler, struct ov3660,
					     ctrls);
	int ret = 0;

	/* The controls are written when the stream is started. */
	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		ret = ov3660_set_flip(sensor);
		break;
	case V4L2_CID_BRIGHTNESS:
		cci_write(sensor->regmap, OV3660_REG_SDE_CTRL7,
			  abs(ctrl->val) << 4, &ret);
		cci_update_bits(sensor->regmap, OV3660_REG_SDE_CTRL8,
				OV3660_SDE_CTRL8_BRIGHT_NEG,
				ctrl->val < 0 ? OV3660_SDE_CTRL8_BRIGHT_NEG : 0,
				&ret);
		break;
	case V4L2_CID_CONTRAST:
		ret = cci_write(sensor->regmap, OV3660_REG_SDE_CTRL6,
				(ctrl->val + 4) << 3, NULL);
		break;
	case V4L2_CID_SATURATION:
		ret = ov3660_set_saturation(sensor, ctrl->val);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(sensor->regmap, OV3660_REG_PRE_ISP_TEST,
				ov3660_test_pattern_val[ctrl->val], NULL);
		break;
	default:
		/* Nothing to write for the others. */
		break;
	}

	pm_runtime_put_autosuspend(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ov3660_ctrl_ops = {
	.s_ctrl = ov3660_s_ctrl,
};

/* Called with the lock of the controls held, which the state shares. */
static int ov3660_update_ctrls(struct ov3660 *sensor,
			       const struct ov3660_mode *mode)
{
	unsigned int hblank = mode->hts - mode->width;
	unsigned int vblank = OV3660_VTS - mode->height;
	int ret;

	ret = __v4l2_ctrl_s_ctrl_int64(sensor->pixel_rate,
				       ov3660_sys_clk(sensor, mode));
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(sensor->hblank, hblank, hblank, 1,
				       hblank);
	if (ret)
		return ret;

	return __v4l2_ctrl_modify_range(sensor->vblank, vblank, vblank, 1,
					vblank);
}

static int ov3660_init_ctrls(struct ov3660 *sensor)
{
	const struct ov3660_mode *mode = &ov3660_modes[0];
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	struct v4l2_fwnode_device_properties props;
	unsigned int hblank = mode->hts - mode->width;
	unsigned int vblank = OV3660_VTS - mode->height;
	int ret;

	v4l2_ctrl_handler_init(hdl, 11);

	/* SYS_CLK is XVCLK or twice as much. */
	sensor->pixel_rate = v4l2_ctrl_new_std(hdl, &ov3660_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       sensor->xvclk_rate,
					       2 * sensor->xvclk_rate, 1,
					       ov3660_sys_clk(sensor, mode));
	sensor->hblank = v4l2_ctrl_new_std(hdl, &ov3660_ctrl_ops,
					   V4L2_CID_HBLANK, hblank, hblank, 1,
					   hblank);
	sensor->vblank = v4l2_ctrl_new_std(hdl, &ov3660_ctrl_ops,
					   V4L2_CID_VBLANK, vblank, vblank, 1,
					   vblank);
	sensor->hflip = v4l2_ctrl_new_std(hdl, &ov3660_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	sensor->vflip = v4l2_ctrl_new_std(hdl, &ov3660_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	v4l2_ctrl_new_std(hdl, &ov3660_ctrl_ops, V4L2_CID_BRIGHTNESS,
			  -3, 3, 1, 0);
	v4l2_ctrl_new_std(hdl, &ov3660_ctrl_ops, V4L2_CID_CONTRAST,
			  -3, 3, 1, 0);
	v4l2_ctrl_new_std(hdl, &ov3660_ctrl_ops, V4L2_CID_SATURATION,
			  -4, 4, 1, 0);
	v4l2_ctrl_new_std_menu_items(hdl, &ov3660_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(ov3660_test_pattern_menu) - 1,
				     0, 0, ov3660_test_pattern_menu);

	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	if (sensor->vblank)
		sensor->vblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (!ret)
		v4l2_ctrl_new_fwnode_properties(hdl, &ov3660_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	sensor->sd.ctrl_handler = hdl;

	return 0;
}

static int ov3660_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index >= ARRAY_SIZE(ov3660_formats))
		return -EINVAL;

	code->code = ov3660_formats[code->index].code;

	return 0;
}

static int ov3660_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(ov3660_modes) ||
	    !ov3660_find_format(fse->code))
		return -EINVAL;

	fse->min_width = ov3660_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = ov3660_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

/* Each mode has one frame rate. */
static int ov3660_enum_frame_interval(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_interval_enum *fie)
{
	struct ov3660 *sensor = to_ov3660(sd);
	const struct ov3660_mode *mode;

	if (fie->index || !ov3660_find_format(fie->code))
		return -EINVAL;

	mode = ov3660_find_mode(fie->width, fie->height);
	if (mode->width != fie->width || mode->height != fie->height)
		return -EINVAL;

	ov3660_fill_interval(sensor, mode, &fie->interval);

	return 0;
}

static void ov3660_fill_state(struct ov3660 *sensor,
			      struct v4l2_subdev_state *state,
			      const struct ov3660_mode *mode,
			      const struct ov3660_format *format)
{
	struct v4l2_mbus_framefmt *fmt = v4l2_subdev_state_get_format(state, 0);

	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = format->code;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_SRGB;
	fmt->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(fmt->colorspace);
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_MAP_XFER_FUNC_DEFAULT(fmt->colorspace);

	ov3660_fill_interval(sensor, mode,
			     v4l2_subdev_state_get_interval(state, 0));
}

static int ov3660_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct ov3660 *sensor = to_ov3660(sd);
	const struct ov3660_format *format;
	const struct ov3660_mode *mode;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	format = ov3660_find_format(fmt->format.code);
	if (!format)
		format = &ov3660_formats[0];

	mode = ov3660_find_mode(fmt->format.width, fmt->format.height);

	ov3660_fill_state(sensor, state, mode, format);
	fmt->format = *v4l2_subdev_state_get_format(state, 0);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE)
		return ov3660_update_ctrls(sensor, mode);

	return 0;
}

static int ov3660_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	ov3660_fill_state(to_ov3660(sd), state, &ov3660_modes[0],
			  &ov3660_formats[0]);

	return 0;
}

/*
 * HREF is high while the data is valid with its bit clear, as the settings of
 * Espressif have it for a controller that takes the data while it is high.
 * The other two bits are as the datasheet says, which for the vertical sync is
 * the opposite of what the driver of the OV5640 found on that sensor, whose
 * register is the same: it was not checked on an OV3660.
 */
static int ov3660_set_polarities(struct ov3660 *sensor)
{
	u8 val = 0;

	if (!(sensor->bus_flags & V4L2_MBUS_PCLK_SAMPLE_FALLING))
		val |= OV3660_POLARITY_PCLK;
	if (sensor->bus_flags & V4L2_MBUS_HSYNC_ACTIVE_LOW)
		val |= OV3660_POLARITY_HREF;
	if (sensor->bus_flags & V4L2_MBUS_VSYNC_ACTIVE_HIGH)
		val |= OV3660_POLARITY_VSYNC;

	return cci_write(sensor->regmap, OV3660_REG_POLARITY_CTRL00, val, NULL);
}

static int ov3660_set_mode(struct ov3660 *sensor,
			   const struct ov3660_mode *mode,
			   const struct ov3660_format *format)
{
	struct regmap *map = sensor->regmap;
	int ret = 0;

	cci_write(map, OV3660_REG_X_ADDR_ST, mode->x_addr_st, &ret);
	cci_write(map, OV3660_REG_Y_ADDR_ST, OV3660_Y_ADDR_ST, &ret);
	cci_write(map, OV3660_REG_X_ADDR_END, mode->x_addr_end, &ret);
	cci_write(map, OV3660_REG_Y_ADDR_END, OV3660_Y_ADDR_END, &ret);
	cci_write(map, OV3660_REG_X_OUTPUT_SIZE, mode->width, &ret);
	cci_write(map, OV3660_REG_Y_OUTPUT_SIZE, mode->height, &ret);
	cci_write(map, OV3660_REG_HTS, mode->hts, &ret);
	cci_write(map, OV3660_REG_VTS, OV3660_VTS, &ret);
	cci_write(map, OV3660_REG_X_OFFSET, OV3660_X_OFFSET, &ret);
	cci_write(map, OV3660_REG_Y_OFFSET, OV3660_Y_OFFSET, &ret);
	cci_write(map, OV3660_REG_ISP_CTRL01, OV3660_ISP_CTRL01_SCALED, &ret);
	cci_write(map, OV3660_REG_4520, 0x0b, &ret);
	cci_write(map, OV3660_REG_X_INC, OV3660_INC_BINNING, &ret);
	cci_write(map, OV3660_REG_Y_INC, OV3660_INC_BINNING, &ret);

	cci_write(map, OV3660_REG_PLL_CTRL0, 0, &ret);
	cci_write(map, OV3660_REG_PLL_CTRL1, OV3660_PLL_MULT, &ret);
	cci_write(map, OV3660_REG_PLL_CTRL2,
		  OV3660_PLL_CTRL2_CHARGE_PUMP | OV3660_PLL_SYS_DIV, &ret);
	cci_write(map, OV3660_REG_PLL_CTRL3,
		  OV3660_PLL_CTRL3_PREDIV_2 | mode->seld5, &ret);
	cci_write(map, OV3660_REG_PCLK_RATIO, mode->pclk_ratio, &ret);
	cci_write(map, OV3660_REG_VFIFO_CTRL0C,
		  OV3660_VFIFO_CTRL0C_PCLK_MANUAL, &ret);

	cci_write(map, OV3660_REG_FORMAT_MUX, format->mux, &ret);
	cci_write(map, OV3660_REG_FORMAT_CTRL00, format->ctrl00, &ret);

	return ret;
}

static int ov3660_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct ov3660 *sensor = to_ov3660(sd);
	const struct v4l2_mbus_framefmt *fmt;
	int ret;

	fmt = v4l2_subdev_state_get_format(state, 0);

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret)
		return ret;

	/* There may be no reset line: start from the reset values. */
	ret = cci_write(sensor->regmap, OV3660_REG_SYS_CTRL0,
			OV3660_SYS_CTRL0_RESET, NULL);
	if (ret)
		goto err_put;

	/* The reset takes about 2 ms. */
	fsleep(10 * USEC_PER_MSEC);

	ret = cci_multi_reg_write(sensor->regmap, ov3660_init_regs,
				  ARRAY_SIZE(ov3660_init_regs), NULL);
	if (ret)
		goto err_put;

	ret = ov3660_set_polarities(sensor);
	if (ret)
		goto err_put;

	ret = ov3660_set_mode(sensor,
			      ov3660_find_mode(fmt->width, fmt->height),
			      ov3660_find_format(fmt->code));
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sensor->regmap, OV3660_REG_SYS_CTRL0,
			OV3660_SYS_CTRL0_RUN, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sensor->dev);

	return ret;
}

static int ov3660_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct ov3660 *sensor = to_ov3660(sd);
	int ret;

	ret = cci_write(sensor->regmap, OV3660_REG_SYS_CTRL0,
			OV3660_SYS_CTRL0_STANDBY, NULL);

	pm_runtime_put_autosuspend(sensor->dev);

	return ret;
}

static const struct v4l2_subdev_video_ops ov3660_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov3660_pad_ops = {
	.enum_mbus_code = ov3660_enum_mbus_code,
	.enum_frame_size = ov3660_enum_frame_size,
	.enum_frame_interval = ov3660_enum_frame_interval,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ov3660_set_fmt,
	.get_frame_interval = v4l2_subdev_get_frame_interval,
	.set_frame_interval = v4l2_subdev_get_frame_interval,
	.enable_streams = ov3660_enable_streams,
	.disable_streams = ov3660_disable_streams,
};

static const struct v4l2_subdev_ops ov3660_subdev_ops = {
	.video = &ov3660_video_ops,
	.pad = &ov3660_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov3660_internal_ops = {
	.init_state = ov3660_init_state,
};

static int ov3660_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov3660 *sensor = to_ov3660(sd);
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(sensor->supplies); i++) {
		ret = regulator_enable(sensor->supplies[i]);
		if (ret)
			goto err_supplies;
	}

	/* 5 ms from the supplies to the end of the power down. */
	fsleep(5 * USEC_PER_MSEC);
	gpiod_set_value_cansleep(sensor->powerdown, 0);

	ret = clk_prepare_enable(sensor->xvclk);
	if (ret)
		goto err_powerdown;

	/* 1 ms from there to the end of the reset. */
	fsleep(1 * USEC_PER_MSEC);
	gpiod_set_value_cansleep(sensor->reset, 0);

	/* 20 ms from there to the first access to the registers. */
	fsleep(20 * USEC_PER_MSEC);

	return 0;

err_powerdown:
	gpiod_set_value_cansleep(sensor->powerdown, 1);
err_supplies:
	while (i--)
		regulator_disable(sensor->supplies[i]);

	return ret;
}

static int ov3660_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov3660 *sensor = to_ov3660(sd);
	unsigned int i = ARRAY_SIZE(sensor->supplies);

	gpiod_set_value_cansleep(sensor->reset, 1);
	clk_disable_unprepare(sensor->xvclk);
	gpiod_set_value_cansleep(sensor->powerdown, 1);

	while (i--)
		regulator_disable(sensor->supplies[i]);

	return 0;
}

static int ov3660_parse_endpoint(struct ov3660 *sensor)
{
	struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_PARALLEL };
	struct fwnode_handle *ep;
	int ret;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(sensor->dev), 0, 0, 0);
	if (!ep)
		return dev_err_probe(sensor->dev, -ENODEV, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(sensor->dev, ret,
				     "failed to parse the endpoint\n");

	if (vep.bus.parallel.bus_width != 8)
		return dev_err_probe(sensor->dev, -EINVAL,
				     "only an 8 bit bus is supported\n");

	sensor->bus_flags = vep.bus.parallel.flags;

	return 0;
}

static int ov3660_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ov3660 *sensor;
	unsigned int i;
	u64 id;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;

	ret = ov3660_parse_endpoint(sensor);
	if (ret)
		return ret;

	sensor->xvclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->xvclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xvclk),
				     "failed to get the input clock\n");

	sensor->xvclk_rate = clk_get_rate(sensor->xvclk);
	if (sensor->xvclk_rate < OV3660_XVCLK_MIN ||
	    sensor->xvclk_rate > OV3660_XVCLK_MAX)
		return dev_err_probe(dev, -EINVAL,
				     "input clock of %lu Hz not supported\n",
				     sensor->xvclk_rate);

	for (i = 0; i < ARRAY_SIZE(sensor->supplies); i++) {
		sensor->supplies[i] = devm_regulator_get(dev,
							 ov3660_supplies[i]);
		if (IS_ERR(sensor->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(sensor->supplies[i]),
					     "failed to get the %s supply\n",
					     ov3660_supplies[i]);
	}

	sensor->powerdown = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->powerdown))
		return dev_err_probe(dev, PTR_ERR(sensor->powerdown),
				     "failed to get the power down GPIO\n");

	sensor->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset),
				     "failed to get the reset GPIO\n");

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap),
				     "failed to set up the register map\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &ov3660_subdev_ops);
	sensor->sd.internal_ops = &ov3660_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = ov3660_init_ctrls(sensor);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to set up the controls\n");

	sensor->sd.state_lock = sensor->ctrls.lock;

	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto err_ctrls;

	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto err_entity;

	ret = ov3660_power_on(dev);
	if (ret) {
		dev_err_probe(dev, ret, "failed to power on\n");
		goto err_subdev;
	}

	ret = cci_read(sensor->regmap, OV3660_REG_CHIP_ID, &id, NULL);
	if (ret) {
		dev_err_probe(dev, ret, "failed to read the chip ID\n");
		goto err_power;
	}

	if (id != OV3660_CHIP_ID) {
		ret = dev_err_probe(dev, -ENODEV, "unknown chip ID 0x%04llx\n",
				    id);
		goto err_power;
	}

	/* Powered on by hand: tell runtime PM and let it power off later. */
	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev(&sensor->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the sub-device\n");
		goto err_pm;
	}

	pm_runtime_put_autosuspend(dev);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_set_suspended(dev);
err_power:
	ov3660_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sensor->sd);
err_entity:
	media_entity_cleanup(&sensor->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);

	return ret;
}

static void ov3660_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov3660 *sensor = to_ov3660(sd);
	struct device *dev = &client->dev;

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);

	pm_runtime_disable(dev);
	pm_runtime_dont_use_autosuspend(dev);
	if (!pm_runtime_status_suspended(dev))
		ov3660_power_off(dev);
	pm_runtime_set_suspended(dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(ov3660_pm_ops, ov3660_power_off,
				 ov3660_power_on, NULL);

static const struct of_device_id ov3660_of_match[] = {
	{ .compatible = "ovti,ov3660" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ov3660_of_match);

static struct i2c_driver ov3660_driver = {
	.driver = {
		.name = "ov3660",
		.of_match_table = ov3660_of_match,
		.pm = pm_ptr(&ov3660_pm_ops),
	},
	.probe = ov3660_probe,
	.remove = ov3660_remove,
};
module_i2c_driver(ov3660_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("OmniVision OV3660 image sensor driver");
MODULE_LICENSE("GPL");
