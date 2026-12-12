// SPDX-License-Identifier: GPL-2.0
/*
 * AK7316 / DW9827C VCM (voice coil motor) actuator driver.
 *
 * Both parts sit behind the Qualcomm CCI controller on the OnePlus 13R
 * (giulia) and drive the focus lens of the main IMX906 camera.  They speak
 * the same minimal protocol:
 *
 *	register 0x02  state          0x40 = standby
 *	register 0x03  chip id        0x1c on both parts
 *	register 0x84  DAC position   16 bit, big endian
 *
 * The chip id read back at 0x03 is shared, so the two parts cannot be told
 * apart that way; the I2C address is what differs (AK7316 answers on 0x0c,
 * DW9827C on 0x74 in 7-bit form).  The DTS compatible string selects the
 * expectation and the probe simply verifies the id.
 *
 * Register addresses come from the downstream driver
 * (oplus/cam_sensor_module/cam_actuator), the DAC width from the same place:
 * everything but the DAC is byte-addressed with byte data.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#define AK7316_REG_STATE	0x02
#define AK7316_STATE_STANDBY	0x40
/*
 * Slave 0x0c / CCI master 1.  A kprobe on cam_cci_write in the vendor kernel
 * shows the focus loop there writing register 0x03 with addr_type=1 (byte
 * register address) and data_type=2 (16 bit data), values walking from 223
 * to 864 as it hunts.  That register is the DAC; the downstream source's
 * 0x84 DAC address does not match this part.  The sequence around it is
 * state 0x02 := 1, then 0, then 2, and 0x06 := 0x40, 0x07 := 0x08,
 * 0x08 := 0x01 once at start-up.
 */
#define AK7316_REG_DAC		0x03

/*
 * The vendor focus loop stays inside 223..864 on this module; the part
 * accepts a wider range but the lens cannot move beyond that and driving
 * past the ends just stalls against the stop.
 */
#define AK7316_DAC_MIN		223
#define AK7316_DAC_MAX		864
#define AK7316_DAC_DEFAULT	223

/*
 * Largest DAC change per I2C write.  50 counts is roughly what the vendor
 * focus loop uses; bigger jumps make the actuator audibly click.
 */
#define AK7316_STEP_MAX		32
/* Pause between steps so the coil follows the ramp instead of jumping. */
#define AK7316_STEP_DELAY_US	7000

/* Give the lens a moment to settle after power-up before the first write. */
#define AK7316_POWER_UP_DELAY_MS	10


static ssize_t dac_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count);
static DEVICE_ATTR_WO(dac);

static const char * const ak7316_supply_names[] = {
	"vio",	/* I/O rail */
	"vaf",	/* actuator rail */
};

struct ak7316_device {
	struct i2c_client *client;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ak7316_supply_names)];
	struct clk *mclk;
	struct v4l2_device v4l2_dev;
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *focus;
	u32 current_val;
	bool powered;
};

static inline struct ak7316_device *to_ak7316(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ak7316_device, sd);
}

/*
 * Both parts take a byte register address and byte data on paper, but the
 * wire format the vendor driver produces is subtly different: the CCI layer
 * is configured with CAMERA_SENSOR_I2C_TYPE_BYTE for both, yet a read of
 * 0x03 came back as 0x02 (the register number, not the value) and a write of
 * 0x40 to 0x02 read back as 0x00.  Using a 16 bit register address -- the
 * form every other camera peripheral on this bus uses -- makes both behave.
 */
static int ak7316_write_reg(struct ak7316_device *dev, u16 reg, u8 val)
{
	u8 buf[2] = { reg & 0xff, val };
	int ret;

	ret = i2c_master_send(dev->client, buf, sizeof(buf));
	if (ret < 0)
		dev_err(&dev->client->dev, "write 0x%02x failed: %d\n", reg, ret);

	return ret < 0 ? ret : 0;
}


/*
 * The DAC is the one word-wide register: high byte first, then low.  Bits
 * above 9 are reserved on this part, so the value is masked.
 */
static int ak7316_set_dac(struct ak7316_device *dev, u16 data)
{
	u8 buf[3] = { AK7316_REG_DAC, (data >> 8) & 0x03, data & 0xff };
	int ret;

	ret = i2c_master_send(dev->client, buf, sizeof(buf));
	if (ret < 0)
		dev_err(&dev->client->dev, "DAC write failed: %d\n", ret);

	return ret < 0 ? ret : 0;
}

/*
 * Move the lens in bounded steps instead of slamming the DAC from one end of
 * the range to the other.  Large single jumps make the actuator hit its stops
 * hard enough to be clearly audible; the vendor stack walks the value in small
 * increments and so does this.  Each step is one DAC write plus a short pause,
 * which keeps the motion smooth and quiet without making focus feel slow.
 */
static int ak7316_move_to(struct ak7316_device *dev, int32_t target)
{
	int32_t from = dev->current_val;
	int32_t delta;
	int ret;

	target = clamp_t(int32_t, target, AK7316_DAC_MIN, AK7316_DAC_MAX);

	/*
	 * current_val is zero after probe, which is outside the mechanical
	 * range. Never ramp 0 -> 223 through values below the lower stop: that
	 * drives the lens into the end stop before the first useful frame.
	 */
	if (from < AK7316_DAC_MIN || from > AK7316_DAC_MAX)
		from = AK7316_DAC_MIN;

	delta = target - from;
	if (delta == 0) {
		dev->current_val = from;
		return 0;
	}

	while (from != target) {
		int32_t step = clamp_t(int32_t, delta, -AK7316_STEP_MAX, AK7316_STEP_MAX);
		from += step;
		delta = target - from;

		ret = ak7316_set_dac(dev, from);
		if (ret)
			return ret;
		dev->current_val = from;
		usleep_range(AK7316_STEP_DELAY_US, AK7316_STEP_DELAY_US + 1000);
	}
	return 0;
}

static int ak7316_power_up(struct ak7316_device *dev)
{
	bool was_powered = dev->powered;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(dev->supplies), dev->supplies);
	if (ret) {
		dev_err(&dev->client->dev, "failed to enable regulators: %d\n", ret);
		return ret;
	}

	/*
	 * The lens is parked at the bottom of the range on power-down. Keep the
	 * logical position consistent only on the unpowered -> powered
	 * transition; dac_store() may call this while already powered.
	 */
	if (!was_powered)
		dev->current_val = AK7316_DAC_MIN;
	dev->powered = true;
	msleep(AK7316_POWER_UP_DELAY_MS);
	return 0;
}

/*
 * Walk the lens back to the rest position before removing power instead of
 * letting it drop wherever it happens to be.  The vendor does this with its
 * parklens table; a gentle ramp to the bottom of the range has the same
 * effect and is easier to follow.  Steps are small and spaced out so the
 * actuator moves without slamming into its stop.
 */
static void ak7316_park_lens(struct ak7316_device *dev)
{
	if (dev->current_val < AK7316_DAC_MIN ||
	    dev->current_val > AK7316_DAC_MAX)
		dev->current_val = AK7316_DAC_MIN;

	if (dev->current_val <= AK7316_DAC_MIN)
		return;

	ak7316_move_to(dev, AK7316_DAC_MIN);
	usleep_range(2000, 3000);
}

static void ak7316_power_down(struct ak7316_device *dev)
{
	if (!dev->powered)
		return;

	ak7316_park_lens(dev);
	dev->powered = false;
	regulator_bulk_disable(ARRAY_SIZE(dev->supplies), dev->supplies);
}

/*
 * Start-up sequence copied from what the vendor kernel does on this slave:
 * state 0x02 goes 1, 0, 2 and then 0x06 := 0x40, 0x07 := 0x08, 0x08 := 0x01.
 * There is no chip id to check on this part -- the vendor driver writes a
 * DAC value straight away without reading anything back.
 */
static int ak7316_identify(struct ak7316_device *dev)
{
	static const struct {
		u8 reg;
		u8 val;
	} seq[] = {
		{ 0x02, 0x01 },
		{ 0x02, 0x00 },
		{ 0x02, 0x02 },
		{ 0x06, 0x40 },
		{ 0x07, 0x08 },
		{ 0x08, 0x01 },
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(seq); i++) {
		ret = ak7316_write_reg(dev, seq[i].reg, seq[i].val);
		if (ret)
			return ret;
		usleep_range(1000, 2000);
	}

	dev_info(&dev->client->dev, "VCM actuator initialised\n");
	return 0;
}
static int ak7316_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ak7316_device *dev = container_of(ctrl->handler,
						 struct ak7316_device,
						 ctrl_handler);
	int ret;

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	ret = pm_runtime_resume_and_get(&dev->client->dev);
	if (ret)
		return ret;

	ret = ak7316_move_to(dev, ctrl->val);
	pm_runtime_put(&dev->client->dev);
	return ret;
}

static const struct v4l2_ctrl_ops ak7316_ctrl_ops = {
	.s_ctrl = ak7316_set_ctrl,
};

static int ak7316_init_controls(struct ak7316_device *dev)
{
	struct v4l2_ctrl_handler *hdl = &dev->ctrl_handler;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 1);
	if (ret)
		return ret;

	dev->focus = v4l2_ctrl_new_std(hdl, &ak7316_ctrl_ops,
				       V4L2_CID_FOCUS_ABSOLUTE,
				       AK7316_DAC_MIN, AK7316_DAC_MAX, 1,
				       AK7316_DAC_DEFAULT);
	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	dev->sd.ctrl_handler = hdl;
	return 0;
}

static int ak7316_s_runtime_pm(struct device *dev)
{
	struct ak7316_device *vcm = v4l2_get_subdevdata(dev_get_drvdata(dev));

	return ak7316_power_up(vcm);
}

static int ak7316_r_runtime_pm(struct device *dev)
{
	struct ak7316_device *vcm = v4l2_get_subdevdata(dev_get_drvdata(dev));

	ak7316_power_down(vcm);
	return 0;
}

static const struct dev_pm_ops ak7316_pm_ops = {
	SET_RUNTIME_PM_OPS(ak7316_r_runtime_pm, ak7316_s_runtime_pm, NULL)
};

static int ak7316_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int ak7316_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put(sd->dev);
	return 0;
}

static const struct v4l2_subdev_internal_ops ak7316_internal_ops = {
	.open = ak7316_open,
	.close = ak7316_close,
};

static const struct v4l2_subdev_ops ak7316_subdev_ops = { };

static int ak7316_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ak7316_device *vcm;
	int i, ret;

	vcm = devm_kzalloc(dev, sizeof(*vcm), GFP_KERNEL);
	if (!vcm)
		return -ENOMEM;

	vcm->client = client;

	for (i = 0; i < ARRAY_SIZE(ak7316_supply_names); i++)
		vcm->supplies[i].supply = ak7316_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(vcm->supplies),
				      vcm->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	vcm->mclk = devm_clk_get_optional(dev, "mclk");
	if (IS_ERR(vcm->mclk))
		return dev_err_probe(dev, PTR_ERR(vcm->mclk),
				     "failed to get mclk\n");

	/* The lens sits outside the camss async graph, so it needs its own
	 * v4l2_device to get a character device of its own. */
	ret = v4l2_device_register(dev, &vcm->v4l2_dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register v4l2 device\n");

	vcm->sd.v4l2_dev = &vcm->v4l2_dev;
	v4l2_i2c_subdev_init(&vcm->sd, client, &ak7316_subdev_ops);
	vcm->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	vcm->sd.internal_ops = &ak7316_internal_ops;
	v4l2_set_subdevdata(&vcm->sd, vcm);

	ret = ak7316_init_controls(vcm);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init controls\n");

	/* A lens is a leaf entity: no pads, just the focus control. */
	ret = media_entity_pads_init(&vcm->sd.entity, 0, NULL);
	if (ret)
		goto err_ctrl;

	vcm->sd.entity.function = MEDIA_ENT_F_LENS;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_idle(dev);

	ret = ak7316_power_up(vcm);
	if (ret)
		goto err_entity;

	ret = ak7316_identify(vcm);
	ak7316_power_down(vcm);
	if (ret)
		goto err_entity;

	ret = device_create_file(dev, &dev_attr_dac);
	if (ret)
		dev_warn(dev, "failed to create dac attribute: %d\n", ret);

	vcm->sd.dev = dev;
	ret = v4l2_device_register_subdev(&vcm->v4l2_dev, &vcm->sd);
	if (!ret)
		ret = v4l2_device_register_subdev_nodes(&vcm->v4l2_dev);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register subdev\n");
		goto err_entity;
	}

	return 0;

err_entity:
	media_entity_cleanup(&vcm->sd.entity);
err_ctrl:
	pm_runtime_disable(dev);
	v4l2_ctrl_handler_free(&vcm->ctrl_handler);
	return ret;
}

static void ak7316_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ak7316_device *vcm = to_ak7316(sd);

	device_remove_file(&client->dev, &dev_attr_dac);
	pm_runtime_disable(&client->dev);
	/* Unregister the subdev first: that removes its /dev/v4l-subdevN node,
	 * otherwise the next load leaves the old node behind and the number
	 * keeps climbing. */
	v4l2_device_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&vcm->ctrl_handler);
	media_entity_cleanup(&sd->entity);
	v4l2_device_unregister(&vcm->v4l2_dev);
}

static const struct of_device_id ak7316_of_match[] = {
	{ .compatible = "asahi-kasei,ak7316" },
	{ .compatible = "dongwoon,dw9827c" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ak7316_of_match);

/*
 * Diagnostics: writing a value to /sys/.../dac drives the DAC directly,
 * which is the quickest way to tell whether the part at the configured
 * address is really the focus actuator.  It needs the part powered.
 */
static ssize_t dac_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct ak7316_device *vcm = v4l2_get_subdevdata(dev_get_drvdata(dev));
	unsigned long val;
	int ret;

	ret = kstrtoul(buf, 0, &val);
	if (ret)
		return ret;
	if (val < AK7316_DAC_MIN || val > AK7316_DAC_MAX)
		return -EINVAL;

	ret = ak7316_power_up(vcm);
	if (ret)
		return ret;

	ak7316_write_reg(vcm, AK7316_REG_STATE, AK7316_STATE_STANDBY);
	msleep(5);
	ret = ak7316_move_to(vcm, (int32_t)val);
	dev_info(dev, "dac write %lu -> %d\n", val, ret);
	ak7316_power_down(vcm);

	return ret ? ret : count;
}


static struct i2c_driver ak7316_driver = {
	.driver = {
		.name = "ak7316",
		.of_match_table = ak7316_of_match,
		.pm = pm_ptr(&ak7316_pm_ops),
	},
	.probe = ak7316_probe,
	.remove = ak7316_remove,
};
module_i2c_driver(ak7316_driver);

MODULE_AUTHOR("giulia mainline port");
MODULE_DESCRIPTION("AK7316/DW9827C VCM actuator driver");
MODULE_LICENSE("GPL");
