// SPDX-License-Identifier: GPL-2.0
/*
 * DW9827C closed-loop VCM driver
 *
 * The DW9827C is the auto-focus actuator of the OnePlus Nord 4's main camera
 * (IMX882). It sits on CCI0 master 0 at 7-bit address 0x0c. The stock
 * userspace actuator writes the lens position as one 16-bit big-endian word
 * at 8-bit register 0x00: byte 0 = pos >> 2, byte 1 = (pos & 3) << 6 (F0818).
 * Register 0x02 is a power-down bit: 0x40 standby, 0x00 active (F0817).
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

#define DW9827C_MAX_FOCUS_POS	1023
#define DW9827C_DEFAULT_POS	45

#define DW9827C_MOVE_ADDR	0x00
#define DW9827C_CTRL_ADDR	0x02
#define DW9827C_STANDBY		0x40
#define DW9827C_ACTIVE		0x00

/* Stock power-up and settle delays (F0807, F0817). */
#define DW9827C_VDD_DELAY_US	2000	/* VIO 1.8 V */
#define DW9827C_VAF_DELAY_US	10000	/* VAF 2.8 V */
#define DW9827C_INIT_DELAY_US	4000	/* 0x02 <- 0x40 */
#define DW9827C_INIT2_DELAY_US	10	/* 0x02 <- 0x00 */
#define DW9827C_ACTIVATE_DELAY_US 50
#define DW9827C_STANDBY_DELAY_US 200

#define DW9827C_AUTOSUSPEND_MS	1000

struct dw9827c {
	struct v4l2_ctrl_handler ctrls_vcm;
	struct v4l2_subdev sd;
	struct regulator *vdd;
	struct regulator *vaf;
	u16 current_val;
};

static inline struct dw9827c *sd_to_dw9827c(struct v4l2_subdev *subdev)
{
	return container_of(subdev, struct dw9827c, sd);
}

static int dw9827c_write_reg(struct i2c_client *client, u8 reg, u8 val)
{
	int ret = i2c_smbus_write_byte_data(client, reg, val);

	if (ret < 0)
		dev_err(&client->dev, "I2C write 0x%02x = 0x%02x failed: %d\n",
			reg, val, ret);

	return ret;
}

/*
 * One 16-byte record on the wire: register 0x00 followed by the 16-bit
 * position, MSB first, so pos << 6 is left-justified in the word.
 */
static int dw9827c_set_position(struct dw9827c *priv, u16 pos)
{
	struct i2c_client *client = v4l2_get_subdevdata(&priv->sd);
	u8 tx_data[3] = {
		DW9827C_MOVE_ADDR,
		(pos >> 2) & 0xff,
		(pos & 0x03) << 6,
	};
	int ret;

	ret = i2c_master_send(client, tx_data, sizeof(tx_data));
	if (ret < 0) {
		dev_err(&client->dev, "I2C write position %u failed: %d\n",
			pos, ret);
		return ret;
	}
	if (ret != sizeof(tx_data)) {
		dev_err(&client->dev, "I2C short position write: %d\n", ret);
		return -EIO;
	}

	return 0;
}

static int dw9827c_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct dw9827c *priv = container_of(ctrl->handler,
					    struct dw9827c, ctrls_vcm);
	struct i2c_client *client = v4l2_get_subdevdata(&priv->sd);
	int ret;

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	priv->current_val = ctrl->val;

	ret = pm_runtime_resume_and_get(&client->dev);
	if (ret)
		return ret;

	/* runtime_resume restores current_val; rewrite it in case it changed. */
	ret = dw9827c_set_position(priv, ctrl->val);

	pm_runtime_mark_last_busy(&client->dev);
	pm_runtime_put_autosuspend(&client->dev);

	return ret;
}

static const struct v4l2_ctrl_ops dw9827c_vcm_ctrl_ops = {
	.s_ctrl = dw9827c_set_ctrl,
};

static const struct v4l2_subdev_ops dw9827c_ops = { };

static int dw9827c_power_on(struct dw9827c *priv)
{
	struct i2c_client *client = v4l2_get_subdevdata(&priv->sd);
	int ret;

	ret = regulator_enable(priv->vdd);
	if (ret) {
		dev_err(&client->dev, "cannot enable vdd: %d\n", ret);
		return ret;
	}
	usleep_range(DW9827C_VDD_DELAY_US, DW9827C_VDD_DELAY_US + 100);

	ret = regulator_enable(priv->vaf);
	if (ret) {
		dev_err(&client->dev, "cannot enable vaf: %d\n", ret);
		goto err_vdd;
	}
	usleep_range(DW9827C_VAF_DELAY_US, DW9827C_VAF_DELAY_US + 100);

	ret = dw9827c_write_reg(client, DW9827C_CTRL_ADDR, DW9827C_STANDBY);
	if (ret)
		goto err_vaf;
	usleep_range(DW9827C_INIT_DELAY_US, DW9827C_INIT_DELAY_US + 100);

	ret = dw9827c_write_reg(client, DW9827C_CTRL_ADDR, DW9827C_ACTIVE);
	if (ret)
		goto err_vaf;
	usleep_range(DW9827C_INIT2_DELAY_US, DW9827C_INIT2_DELAY_US + 10);

	/* activateSettings: 0x02 <- 0x00, 50 us */
	ret = dw9827c_write_reg(client, DW9827C_CTRL_ADDR, DW9827C_ACTIVE);
	if (ret)
		goto err_vaf;
	usleep_range(DW9827C_ACTIVATE_DELAY_US,
		     DW9827C_ACTIVATE_DELAY_US + 10);

	return 0;

err_vaf:
	regulator_disable(priv->vaf);
err_vdd:
	regulator_disable(priv->vdd);
	return ret;
}

static void dw9827c_power_off(struct dw9827c *priv)
{
	/* standbySettings: 0x02 <- 0x40, 200 us, then VAF and VIO. */
	dw9827c_write_reg(v4l2_get_subdevdata(&priv->sd), DW9827C_CTRL_ADDR,
			  DW9827C_STANDBY);
	usleep_range(DW9827C_STANDBY_DELAY_US, DW9827C_STANDBY_DELAY_US + 100);
	regulator_disable(priv->vaf);
	regulator_disable(priv->vdd);
}

static int __maybe_unused dw9827c_runtime_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct dw9827c *priv = sd_to_dw9827c(sd);
	int ret;

	ret = dw9827c_power_on(priv);
	if (ret)
		return ret;

	return dw9827c_set_position(priv, priv->current_val);
}

static int __maybe_unused dw9827c_runtime_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct dw9827c *priv = sd_to_dw9827c(sd);

	dw9827c_power_off(priv);

	return 0;
}

static int dw9827c_init_controls(struct dw9827c *priv)
{
	struct v4l2_ctrl_handler *hdl = &priv->ctrls_vcm;
	struct i2c_client *client = v4l2_get_subdevdata(&priv->sd);

	v4l2_ctrl_handler_init(hdl, 1);
	v4l2_ctrl_new_std(hdl, &dw9827c_vcm_ctrl_ops,
			  V4L2_CID_FOCUS_ABSOLUTE, 0, DW9827C_MAX_FOCUS_POS,
			  1, DW9827C_DEFAULT_POS);

	priv->sd.ctrl_handler = hdl;
	if (hdl->error) {
		dev_err(&client->dev, "%s fail error: 0x%x\n", __func__,
			hdl->error);
		return hdl->error;
	}

	return 0;
}

static int dw9827c_probe(struct i2c_client *client)
{
	struct dw9827c *priv;
	int ret;

	priv = devm_kzalloc(&client->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->vdd = devm_regulator_get(&client->dev, "vdd");
	if (IS_ERR(priv->vdd))
		return dev_err_probe(&client->dev, PTR_ERR(priv->vdd),
				     "cannot get vdd supply\n");

	priv->vaf = devm_regulator_get(&client->dev, "vaf");
	if (IS_ERR(priv->vaf))
		return dev_err_probe(&client->dev, PTR_ERR(priv->vaf),
				     "cannot get vaf supply\n");

	priv->current_val = DW9827C_DEFAULT_POS;

	v4l2_i2c_subdev_init(&priv->sd, client, &dw9827c_ops);
	priv->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;

	ret = dw9827c_init_controls(priv);
	if (ret)
		goto err_cleanup;

	ret = media_entity_pads_init(&priv->sd.entity, 0, NULL);
	if (ret < 0)
		goto err_cleanup;

	priv->sd.entity.function = MEDIA_ENT_F_LENS;

	ret = v4l2_async_register_subdev(&priv->sd);
	if (ret < 0)
		goto err_cleanup;

	pm_runtime_set_suspended(&client->dev);
	pm_runtime_enable(&client->dev);
	pm_runtime_use_autosuspend(&client->dev);
	pm_runtime_set_autosuspend_delay(&client->dev,
					 DW9827C_AUTOSUSPEND_MS);

	/* Power the part once, so a wrong address or a missing rail fails here. */
	ret = pm_runtime_resume_and_get(&client->dev);
	if (ret)
		goto err_pm;

	dev_info(&client->dev,
		 "DW9827C VCM at 7-bit 0x%02x, parked at %u\n",
		 client->addr, priv->current_val);

	pm_runtime_mark_last_busy(&client->dev);
	pm_runtime_put_autosuspend(&client->dev);

	return 0;

err_pm:
	pm_runtime_disable(&client->dev);
err_cleanup:
	v4l2_ctrl_handler_free(&priv->ctrls_vcm);
	media_entity_cleanup(&priv->sd.entity);

	return ret;
}

static void dw9827c_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct dw9827c *priv = sd_to_dw9827c(sd);

	pm_runtime_disable(&client->dev);
	v4l2_async_unregister_subdev(&priv->sd);
	v4l2_ctrl_handler_free(&priv->ctrls_vcm);
	media_entity_cleanup(&priv->sd.entity);
}

static const struct of_device_id dw9827c_of_table[] = {
	{ .compatible = "dongwoon,dw9827c" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, dw9827c_of_table);

static const struct dev_pm_ops dw9827c_pm_ops = {
	SET_RUNTIME_PM_OPS(dw9827c_runtime_suspend, dw9827c_runtime_resume,
			   NULL)
};

static struct i2c_driver dw9827c_i2c_driver = {
	.driver = {
		.name = "dw9827c",
		.pm = &dw9827c_pm_ops,
		.of_match_table = dw9827c_of_table,
	},
	.probe = dw9827c_probe,
	.remove = dw9827c_remove,
};

module_i2c_driver(dw9827c_i2c_driver);

MODULE_DESCRIPTION("DW9827C VCM driver");
MODULE_LICENSE("GPL v2");
