// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX906 (marketed as LYT-700) - 50MP sensor driver.
 *
 * The register tables were captured at runtime from stock Android through the
 * OPLUS camera kernel's CAM_CCI debug (see camera-android-capture/):
 *   - imx906_init_regs   : the full 422-write initialisation (incl. a ~287
 *                          write firmware/OTP blob through register 0x1000)
 *   - imx906_start_regs  : remaining mode setup; controls precede stream-on
 *   - exposure/gain      : 16-bit pairs at 0x0202/0x0204
 *
 * Wiring on giulia (downstream qcom,cam-sensor0): CCI0 master 1, CSI PHY1,
 * MCLK1 (gpio101, 19.2 MHz), reset gpio82, rails
 *   avdd=pm8010m_l6 (1.8V), dvdd=pm8010m_l1 (1.1V), dovdd=pm8010m_l5 (1.8V),
 *   vaf=pm8010m_l7, v_custom1=pm8010m_l3, v_custom2=pm8010m_l7.
 * Chip id 0x0906 at I2C address 0x1a (16-bit regs, 8-bit data for writes).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/media-bus-format.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/videodev2.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#include "imx906_tables.h"

#define IMX906_REG_CHIP_ID	0x0016
#define IMX906_CHIP_ID_MSB	0x09
#define IMX906_CHIP_ID_LSB	0x06

#define IMX906_REG_STREAM	0x0100
/* The old first-register-only CCI trace is lossy, not an 8-bit AE map. */
#define IMX906_REG_EXPOSURE	0x0202
#define IMX906_REG_GAIN		0x0204
#define IMX906_REG_GROUP_HOLD	0x0104
#define IMX906_REG_FLL		0x0340	/* frame length */

#define IMX906_MODE_WIDTH	4096
#define IMX906_MODE_HEIGHT	3072
#define IMX906_MODE_FLL_DEF	0x1d68
#define IMX906_MODE_FLL_MIN	0x1d68
#define IMX906_MODE_LLP		0x25d0
#define IMX906_LINK_FREQ_DEF	2490000000
#define IMX906_NUM_DATA_LANES	4

#define IMX906_EXPOSURE_DEF	0x0400
/* Keep the previously exposed ceiling until mode-specific margins are verified. */
#define IMX906_EXPOSURE_MAX	0x0cff
/* Vendor CalculateExposure: gain = 16384 / (16384 - register).
 * Keep the raw register ABI, but constrain it to the verified 1x..16x range.
 */
#define IMX906_GAIN_DEF		0
#define IMX906_GAIN_MAX		0x3c00

/* giulia rails, in the downstream cam-sensor0 order */
static const char * const imx906_supply_names[] = {
	"avdd", "dvdd", "dovdd", "vaf", "v_custom1", "v_custom2",
};

struct imx906_mode {
	u32 width;
	u32 height;
	u32 fll_def;
	u32 fll_min;
	u32 llp;
	u32 link_freq_idx;
};

struct imx906 {
	struct device *dev;
	struct i2c_client *client;
	struct clk *clk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(imx906_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_mbus_framefmt fmt;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
	struct mutex mutex;
	bool streaming;

	const struct imx906_mode *cur_mode;
};

/*
 * The MIPI link frequency is not in the downstream DT (it lives in the
 * closed sensor .ko), so make it overridable at load time:
 *   modprobe imx906 link_freq=<Hz>
 * With the CSIPHY debug the vendor kernel prints it as "datarate:" in bps;
 * mainline's link frequency is datarate / 2 (DDR clock lane).
 */
static s64 imx906_link_freq_menu[1] = { IMX906_LINK_FREQ_DEF };
static unsigned long long imx906_link_freq = IMX906_LINK_FREQ_DEF;
module_param_named(link_freq, imx906_link_freq, ullong, 0644);
MODULE_PARM_DESC(link_freq, "MIPI link frequency in Hz (default 2490 MHz)");

static const struct imx906_mode imx906_modes[] = {
	{
		.width = IMX906_MODE_WIDTH,
		.height = IMX906_MODE_HEIGHT,
		.fll_def = IMX906_MODE_FLL_DEF,
		.fll_min = IMX906_MODE_FLL_MIN,
		.llp = IMX906_MODE_LLP,
		.link_freq_idx = 0,
	},
};

/*
 * Readout crop, 0 = full frame.
 *
 * The part has a single register table (4096x3072, one mode), and the VFE
 * cannot crop an RDI stream (`vfe_set_selection()` rejects anything that is
 * not VFE_LINE_PIX), so a preview had no way of asking for less than 12.6 MP
 * and stayed at the full-frame frame rate.
 *
 * Cropping on the sensor side is the only lever the driver has: the window is
 * programmed through 0x0344..0x034b, and everything downstream just receives a
 * smaller frame.  Set it before opening the video node, e.g.
 *
 *	modprobe imx906 preview_crop=1024x768
 */
static char *imx906_preview_crop = "";
module_param_named(preview_crop, imx906_preview_crop, charp, 0644);
MODULE_PARM_DESC(preview_crop, "Readout crop as WxH (e.g. 1024x768); empty = full frame");


static inline struct imx906 *to_imx906(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx906, sd);
}

static const struct of_device_id imx906_of_match[] = {
	{ .compatible = "sony,imx906" },
	{ }
};
MODULE_DEVICE_TABLE(of, imx906_of_match);

/* ---- i2c helpers: 16-bit register address, 8-bit data ---- */

static int imx906_write_reg(struct imx906 *s, u16 reg, u8 val)
{
	u8 buf[3] = { reg >> 8, reg & 0xff, val };
	struct i2c_msg msg = {
		.addr = s->client->addr, .flags = 0, .len = 3, .buf = buf,
	};

	return i2c_transfer(s->client->adapter, &msg, 1) == 1 ? 0 : -EIO;
}

static int imx906_write_table(struct imx906 *s, const struct imx906_reg *t,
			      unsigned int n)
{
	unsigned int i;
	int ret;

	for (i = 0; i < n; i++) {
		ret = imx906_write_reg(s, t[i].addr, t[i].val);
		if (ret)
			return dev_err_probe(s->dev, ret,
					     "write 0x%04x failed\n", t[i].addr);
		usleep_range(100, 200);
	}
	return 0;
}

static int imx906_apply_crop(struct imx906 *s)
{
	unsigned int w = 0, h = 0, x0, y0, x1, y1;
	int ret;

	if (!imx906_preview_crop || !*imx906_preview_crop ||
	    sscanf(imx906_preview_crop, "%ux%u", &w, &h) != 2)
		return 0;

	if (!w || !h || w > IMX906_MODE_WIDTH || h > IMX906_MODE_HEIGHT)
		return -EINVAL;

	/* Centre the window on the full frame. */
	x0 = ((IMX906_MODE_WIDTH - w) / 2) & ~1u;
	y0 = ((IMX906_MODE_HEIGHT - h) / 2) & ~1u;
	x1 = x0 + w - 1;
	y1 = y0 + h - 1;

	ret = imx906_write_reg(s, 0x0344, x0 >> 8);
	if (!ret) ret = imx906_write_reg(s, 0x0345, x0 & 0xff);
	if (!ret) ret = imx906_write_reg(s, 0x0346, y0 >> 8);
	if (!ret) ret = imx906_write_reg(s, 0x0347, y0 & 0xff);
	if (!ret) ret = imx906_write_reg(s, 0x0348, x1 >> 8);
	if (!ret) ret = imx906_write_reg(s, 0x0349, x1 & 0xff);
	if (!ret) ret = imx906_write_reg(s, 0x034a, y1 >> 8);
	if (!ret) ret = imx906_write_reg(s, 0x034b, y1 & 0xff);

	dev_info(s->dev, "readout crop %ux%u at (%u,%u)\n", w, h, x0, y0);

	return ret;
}

static int imx906_read_reg16(struct imx906 *s, u16 reg, u16 *val)
{
	u8 addr[2] = { reg >> 8, reg & 0xff };
	u8 data[2];
	struct i2c_msg msgs[2] = {
		{ .addr = s->client->addr, .flags = 0, .len = 2, .buf = addr },
		{ .addr = s->client->addr, .flags = I2C_M_RD, .len = 2, .buf = data },
	};

	if (i2c_transfer(s->client->adapter, msgs, 2) != 2)
		return -EIO;
	*val = (data[0] << 8) | data[1];
	return 0;
}

/* Exposure, gain and frame length are 16 bit registers, big endian. */
static int imx906_write_reg16(struct imx906 *s, u16 reg, u16 val)
{
	u8 buf[4] = { reg >> 8, reg & 0xff, val >> 8, val & 0xff };
	struct i2c_msg msg = {
		.addr = s->client->addr, .flags = 0, .len = 4, .buf = buf,
	};

	return i2c_transfer(s->client->adapter, &msg, 1) == 1 ? 0 : -EIO;
}

/* ---- power ---- */

static int imx906_power_on(struct imx906 *s)
{
	int ret;

	/* The sensor PLL is specified for a 19.2 MHz input clock. */
	ret = clk_set_rate(s->clk, 19200000);
	if (ret)
		dev_warn(s->dev, "clk_set_rate(19.2M) failed: %d\n", ret);
	dev_info(s->dev, "MCLK = %lu Hz\n", clk_get_rate(s->clk));

	ret = clk_prepare_enable(s->clk);
	if (ret)
		return dev_err_probe(s->dev, ret, "failed to enable MCLK\n");

	ret = regulator_bulk_enable(ARRAY_SIZE(imx906_supply_names),
				    s->supplies);
	if (ret) {
		dev_err_probe(s->dev, ret, "failed to enable regulators\n");
		clk_disable_unprepare(s->clk);
		return ret;
	}

	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(s->reset_gpio, 0); /* GPIO_ACTIVE_LOW: release */
	usleep_range(20000, 21000);

	return 0;
}

static void imx906_power_off(struct imx906 *s)
{
	gpiod_set_value_cansleep(s->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(imx906_supply_names), s->supplies);
	clk_disable_unprepare(s->clk);
}

static int imx906_identify(struct imx906 *s)
{
	u16 id = 0;

	if (imx906_read_reg16(s, IMX906_REG_CHIP_ID, &id))
		return -ENODEV;
	if (id != ((IMX906_CHIP_ID_MSB << 8) | IMX906_CHIP_ID_LSB))
		return dev_err_probe(s->dev, -EIO,
				     "chip id mismatch: 0x%04x\n", id);
	return 0;
}

/*
 * The module EEPROM carries 3072 bytes of per-unit QSC (lens shading)
 * calibration at offset 0x2210.  The vendor writes it to sensor register
 * 0x1000 before streaming.  Do the same, but in 8-byte chunks because the
 * CCI adapter rejects longer transfers.
 */
#define IMX906_QSC_REG		0x1000
#define IMX906_QSC_SIZE		3072
#define IMX906_QSC_EEPROM	0x2210
#define IMX906_EEPROM_ADDR	0x50
#define IMX906_QSC_CHUNK	8

static int imx906_read_eeprom(struct imx906 *s, u16 addr, u8 *buf, size_t len)
{
	size_t off;

	for (off = 0; off < len; off += IMX906_QSC_CHUNK) {
		size_t n = min_t(size_t, IMX906_QSC_CHUNK, len - off);
		u16 a = addr + off;
		u8 ab[2] = { a >> 8, a & 0xff };
		struct i2c_msg msgs[2] = {
			{ .addr = IMX906_EEPROM_ADDR, .flags = 0,
			  .len = 2, .buf = ab },
			{ .addr = IMX906_EEPROM_ADDR, .flags = I2C_M_RD,
			  .len = n, .buf = buf + off },
		};

		if (i2c_transfer(s->client->adapter, msgs, 2) != 2)
			return -EIO;
	}

	return 0;
}

static int imx906_write_qsc(struct imx906 *s)
{
	u8 *buf;
	int ret = 0;
	size_t off;

	buf = kmalloc(IMX906_QSC_SIZE, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	ret = imx906_read_eeprom(s, IMX906_QSC_EEPROM, buf, IMX906_QSC_SIZE);
	if (ret)
		goto out;

	for (off = 0; off < IMX906_QSC_SIZE; off += IMX906_QSC_CHUNK) {
		u16 a = IMX906_QSC_REG + off;
		u8 msg[2 + IMX906_QSC_CHUNK] = { a >> 8, a & 0xff };
		struct i2c_msg m = {
			.addr = s->client->addr, .flags = 0,
			.len = 2 + IMX906_QSC_CHUNK, .buf = msg,
		};

		memcpy(msg + 2, buf + off, IMX906_QSC_CHUNK);
		if (i2c_transfer(s->client->adapter, &m, 1) != 1) {
			ret = -EIO;
			goto out;
		}
	}

out:
	kfree(buf);
	return ret;
}

/* ---- V4L2 subdev ---- */

/*
 * Program both AE controls under one group hold. Do not rely on
 * __v4l2_ctrl_handler_setup() here: the control handler uses the same mutex
 * as s_stream(), and the values must be replayed explicitly after the mode
 * table and before the stream-on trigger.
 */
static int imx906_apply_ae(struct imx906 *s, u32 exposure, u32 gain)
{
	int ret, release_ret;

	ret = imx906_write_reg(s, IMX906_REG_GROUP_HOLD, 0x01);
	if (ret)
		return ret;

	ret = imx906_write_reg16(s, IMX906_REG_EXPOSURE, exposure);
	if (!ret)
		ret = imx906_write_reg16(s, IMX906_REG_GAIN, gain);

	release_ret = imx906_write_reg(s, IMX906_REG_GROUP_HOLD, 0x00);
	if (!ret)
		ret = release_ret;

	return ret;
}

static int imx906_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx906 *s = to_imx906(sd);
	int ret = 0;

	mutex_lock(&s->mutex);
	if (s->streaming == !!enable)
		goto unlock;

	if (enable) {
		ret = pm_runtime_resume_and_get(s->dev);
		if (ret)
			goto unlock;

		ret = imx906_write_table(s, imx906_init_regs,
					 ARRAY_SIZE(imx906_init_regs));
		if (ret)
			goto err;

		ret = imx906_write_qsc(s);
		if (ret)
			dev_warn(s->dev, "QSC calibration unavailable: %d\n", ret);

		/*
		 * The vendor has per-register delays that the CCI capture does not
		 * record; give the PLL/mode writes time to settle before the
		 * stream-on trigger.
		 */
		usleep_range(5000, 6000);

		ret = imx906_write_table(s, imx906_start_regs,
					 ARRAY_SIZE(imx906_start_regs));
		if (ret)
			goto err;
		/*
		 * The init table programs its own exposure and gain, so the
		 * values the userspace AE settled on have to be written again
		 * after it, but BEFORE stream-on, to avoid saturated startup frames.
		 */
		ret = imx906_apply_ae(s, s->exposure->val, s->gain->val);
		if (ret)
			goto err;

		/* Crop after the tables, which program the full frame. */
		ret = imx906_apply_crop(s);
		if (ret)
			goto err;

		ret = imx906_write_reg(s, IMX906_REG_STREAM, 0x01);
		if (!ret)
			ret = imx906_write_reg(s, 0x3010, 0x03);
		if (ret)
			goto err;
		s->streaming = true;
	} else {
		ret = imx906_write_reg(s, IMX906_REG_STREAM, 0x00);
		pm_runtime_put(s->dev);
		s->streaming = false;
	}

	goto unlock;

err:
	imx906_write_reg(s, IMX906_REG_STREAM, 0x00);
	pm_runtime_put(s->dev);
unlock:
	mutex_unlock(&s->mutex);
	return ret;
}

static int imx906_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	return 0;
}

static int imx906_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(imx906_modes))
		return -EINVAL;
	fse->min_width = imx906_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = imx906_modes[fse->index].height;
	fse->max_height = fse->min_height;
	return 0;
}

static void imx906_fill_fmt(const struct imx906_mode *mode,
			    struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;

	/* Report the cropped size when preview_crop is set. */
	if (imx906_preview_crop && *imx906_preview_crop) {
		unsigned int w = 0, h = 0;

		if (sscanf(imx906_preview_crop, "%ux%u", &w, &h) == 2 &&
		    w && h && w <= mode->width && h <= mode->height) {
			fmt->width = w;
			fmt->height = h;
		}
	}
}

static int imx906_get_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct imx906 *s = to_imx906(sd);

	fmt->format = s->fmt;
	return 0;
}

static int imx906_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct imx906 *s = to_imx906(sd);

	s->cur_mode = &imx906_modes[0];
	imx906_fill_fmt(s->cur_mode, &fmt->format);
	s->fmt = fmt->format;
	return 0;
}

static int imx906_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx906 *s = container_of(ctrl->handler, struct imx906,
					ctrl_handler);
	u32 exposure = s->exposure ? s->exposure->val : IMX906_EXPOSURE_DEF;
	u32 gain = s->gain ? s->gain->val : IMX906_GAIN_DEF;
	int ret;

	/*
	 * The controls are only meaningful once the sensor is powered, and the
	 * init table rewrites them on every stream-on, so they are applied here
	 * and explicitly re-applied from imx906_set_stream(). Cache controls
	 * while powered down rather than waking an uninitialised sensor.
	 */
	ret = pm_runtime_get_if_in_use(s->dev);
	if (ret <= 0)
		return ret;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		exposure = ctrl->val;
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		gain = ctrl->val;
		break;
	default:
		ret = -EINVAL;
		goto out;
	}

	ret = imx906_apply_ae(s, exposure, gain);
out:
	pm_runtime_put(s->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx906_ctrl_ops = {
	.s_ctrl = imx906_s_ctrl,
};

static const struct v4l2_subdev_video_ops imx906_video_ops = {
	.s_stream = imx906_set_stream,
};

static const struct v4l2_subdev_pad_ops imx906_pad_ops = {
	.enum_mbus_code = imx906_enum_mbus_code,
	.enum_frame_size = imx906_enum_frame_size,
	.get_fmt = imx906_get_fmt,
	.set_fmt = imx906_set_fmt,
};

static const struct v4l2_subdev_ops imx906_subdev_ops = {
	.video = &imx906_video_ops,
	.pad = &imx906_pad_ops,
};

static int imx906_init_controls(struct imx906 *s)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &s->ctrl_handler;
	s64 pixel_rate;
	u8 max;
	int ret;

	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 4);
	if (ret)
		return ret;
	ctrl_hdlr->lock = &s->mutex;

	imx906_link_freq_menu[0] = imx906_link_freq;
	max = ARRAY_SIZE(imx906_link_freq_menu) - 1;
	s->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, NULL,
					      V4L2_CID_LINK_FREQ, max, 0,
					      imx906_link_freq_menu);
	if (s->link_freq)
		s->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* pixel_rate = link_freq * 2 * nr_of_lanes / bits_per_sample */
	pixel_rate = imx906_link_freq * 2 * IMX906_NUM_DATA_LANES;
	do_div(pixel_rate, 10);
	s->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, NULL, V4L2_CID_PIXEL_RATE,
					  pixel_rate, pixel_rate, 1, pixel_rate);

	/*
	 * Real AE controls.  Without them the sensor ran on whatever exposure
	 * the init table happened to contain, which is why a bright room
	 * clipped to white: nothing could ever bring the exposure down.
	 *
	 * Analogue gain is a Sony reciprocal register code, not Q8 gain.
	 */
	s->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &imx906_ctrl_ops,
					V4L2_CID_EXPOSURE, 1,
					IMX906_EXPOSURE_MAX, 1,
					IMX906_EXPOSURE_DEF);
	s->gain = v4l2_ctrl_new_std(ctrl_hdlr, &imx906_ctrl_ops,
				    V4L2_CID_ANALOGUE_GAIN, 0, IMX906_GAIN_MAX, 1,
				    IMX906_GAIN_DEF);

	if (ctrl_hdlr->error) {
		v4l2_ctrl_handler_free(ctrl_hdlr);
		return ctrl_hdlr->error;
	}
	s->sd.ctrl_handler = ctrl_hdlr;
	return 0;
}

/* ---- probe ---- */

static int imx906_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx906 *s;
	unsigned int i;
	int ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->dev = dev;
	s->client = client;
	mutex_init(&s->mutex);

	s->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(s->clk))
		return dev_err_probe(dev, PTR_ERR(s->clk), "no clock\n");

	s->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(s->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(imx906_supply_names); i++)
		s->supplies[i].supply = imx906_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(imx906_supply_names),
				      s->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	ret = imx906_power_on(s);
	if (ret)
		return ret;
	ret = imx906_identify(s);
	if (ret) {
		imx906_power_off(s);
		return ret;
	}

	v4l2_i2c_subdev_init(&s->sd, client, &imx906_subdev_ops);
	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	s->cur_mode = &imx906_modes[0];
	imx906_fill_fmt(s->cur_mode, &s->fmt);

	ret = imx906_init_controls(s);
	if (ret) {
		v4l2_device_unregister_subdev(&s->sd);
		return ret;
	}

	s->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret)
		goto err_ctrl;

	ret = v4l2_async_register_subdev_sensor(&s->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_idle(dev);

	dev_info(dev, "IMX906 (LYT-700) probed, chip id ok\n");
	return 0;

err_entity:
	media_entity_cleanup(&s->sd.entity);
err_ctrl:
	v4l2_ctrl_handler_free(&s->ctrl_handler);
	v4l2_device_unregister_subdev(&s->sd);
	return ret;
}

static void imx906_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx906 *s = to_imx906(sd);

	pm_runtime_disable(s->dev);
	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s->ctrl_handler);
}

static int imx906_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx906 *s = to_imx906(sd);

	imx906_power_off(s);
	return 0;
}

static int imx906_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx906 *s = to_imx906(sd);

	return imx906_power_on(s);
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx906_pm_ops, imx906_runtime_suspend,
				 imx906_runtime_resume, NULL);

static struct i2c_driver imx906_driver = {
	.driver = {
		.name = "imx906",
		.of_match_table = imx906_of_match,
		.pm = pm_ptr(&imx906_pm_ops),
	},
	.probe = imx906_probe,
	.remove = imx906_remove,
};
module_i2c_driver(imx906_driver);

MODULE_DESCRIPTION("Sony IMX906 (LYT-700) sensor driver");
MODULE_LICENSE("GPL");
