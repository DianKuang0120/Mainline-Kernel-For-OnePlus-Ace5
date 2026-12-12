// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm MSM Camera Subsystem - SFE880 bring-up skeleton
 *
 * The Sparse Front End sits between CSID and the IFE pixel path on SM8650.
 *
 * Bring-up rule learned the hard way: probe must be completely inert.  A bad
 * clock or a stray register read can lock the CAMNOC bus and freeze the boot
 * before anything is logged, so the risky steps (power on, clock enable, reset
 * release, MMIO reads) only run when userspace asks for them through the
 * debug_read parameter:
 *
 *   echo 0x0 > /sys/module/qcom_camss_sfe/parameters/debug_read
 *
 * That enables the block once and then reads one 32-bit register, logging the
 * offset and value.  If a specific offset freezes the machine, the last line in
 * dmesg names it.
 *
 * Copyright (c) 2026 The Linux Foundation.  All rights reserved.
 */

#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>

#define CAMSS_SFE_NCLOCKS	6
#define CAMSS_SFE_NAME		"qcom-sfe"

/* SFE880 core block, from the vendor register description. */
#define CAMSS_SFE_HW_VERSION	0x0000
#define CAMSS_SFE_HW_CAPABILITY	0x0004
#define CAMSS_SFE_CORE_CGC_CTRL	0x0010
#define CAMSS_SFE_CORE_CFG	0x00cc
#define CAMSS_SFE_WINDOW_SIZE	0x8000

struct camss_sfe {
	struct device *dev;
	void __iomem *base;
	struct clk *clocks[CAMSS_SFE_NCLOCKS];
	struct reset_control *reset;
	int irq;
	unsigned int irq_count;
	bool powered;
	bool cap_ahb_on;
};

static const char * const camss_sfe_clock_names[CAMSS_SFE_NCLOCKS] = {
	"fast_ahb", "clk_src", "clk", "cpas_sfe", "cpas_ahb", "shift",
};

static struct camss_sfe *camss_sfe_instance;
static int camss_sfe_debug_read;

static irqreturn_t camss_sfe_isr(int irq, void *data)
{
	struct camss_sfe *sfe = data;

	sfe->irq_count++;
	dev_info_ratelimited(sfe->dev, "SFE irq #%u\n", sfe->irq_count);

	return IRQ_HANDLED;
}

/* Power the block on.  Runs only when userspace asks for it. */
static int camss_sfe_power_on(struct camss_sfe *sfe)
{
	int ret;
	int i;
	int nclocks = CAMSS_SFE_NCLOCKS;

	if (sfe->powered)
		return 0;

	ret = pm_runtime_resume_and_get(sfe->dev);
	if (ret < 0) {
		dev_err(sfe->dev, "cannot resume: %d\n", ret);
		return ret;
	}

	ret = clk_set_rate(sfe->clocks[1], 465000000);
	if (ret < 0)
		dev_warn(sfe->dev, "cannot set clk_src rate: %d\n", ret);

	ret = reset_control_deassert(sfe->reset);
	if (ret < 0) {
		dev_err(sfe->dev, "cannot deassert bcr: %d\n", ret);
		goto err_resume;
	}

	for (i = 0; i < nclocks; i++) {
		ret = clk_prepare_enable(sfe->clocks[i]);
		if (ret < 0) {
			dev_err(sfe->dev, "cannot enable %s: %d\n",
				camss_sfe_clock_names[i], ret);
			while (i--)
				clk_disable_unprepare(sfe->clocks[i]);
			goto err_resume;
		}
	}

	sfe->powered = true;
	dev_info(sfe->dev,
		 "powered on: clk_src %lu Hz, clk %lu Hz, fast_ahb %lu Hz, cpas_ahb %d\n",
		 clk_get_rate(sfe->clocks[1]), clk_get_rate(sfe->clocks[2]),
		 clk_get_rate(sfe->clocks[0]), sfe->cap_ahb_on);

	return 0;

err_resume:
	pm_runtime_put_sync(sfe->dev);
	return ret;
}

static int camss_sfe_debug_read_set(const char *val,
				    const struct kernel_param *kp)
{
	struct camss_sfe *sfe = camss_sfe_instance;
	unsigned int offset;
	int ret;

	ret = kstrtouint(val, 0, &offset);
	if (ret)
		return ret;

	if (!sfe)
		return -ENODEV;

	if (offset >= CAMSS_SFE_WINDOW_SIZE || offset % 4)
		return -EINVAL;

	ret = camss_sfe_power_on(sfe);
	if (ret)
		return ret;

	dev_info(sfe->dev, "sfe[0x%04x] = 0x%08x\n", offset,
		 readl_relaxed(sfe->base + offset));

	return 0;
}

static int camss_sfe_debug_cgc_set(const char *val,
				   const struct kernel_param *kp)
{
	struct camss_sfe *sfe = camss_sfe_instance;
	int ret;

	if (!sfe)
		return -ENODEV;

	ret = camss_sfe_power_on(sfe);
	if (ret)
		return ret;

	/* E3: the vendor drives this block with posted writes only. */
	if (!sfe->cap_ahb_on) {
		int ret2 = clk_prepare_enable(sfe->clocks[4]);

		if (ret2 < 0)
			return ret2;
		sfe->cap_ahb_on = true;
		dev_info(sfe->dev, "cpas_ahb enabled\n");
	}

	writel(1, sfe->base + CAMSS_SFE_CORE_CGC_CTRL);
	writel(1, sfe->base + CAMSS_SFE_CORE_CFG);

	dev_info(sfe->dev, "posted writes done (cgc=1, core_cfg=1), no read\n");

	return 0;
}

static const struct kernel_param_ops camss_sfe_debug_cgc_ops = {
	.set = camss_sfe_debug_cgc_set,
	.get = param_get_int,
};
static int camss_sfe_debug_cgc;
module_param_cb(debug_cgc, &camss_sfe_debug_cgc_ops, &camss_sfe_debug_cgc, 0644);
MODULE_PARM_DESC(debug_cgc, "power on, force core_cgc_ctrl and read the version");

static const struct kernel_param_ops camss_sfe_debug_read_ops = {
	.set = camss_sfe_debug_read_set,
	.get = param_get_int,
};
module_param_cb(debug_read, &camss_sfe_debug_read_ops, &camss_sfe_debug_read, 0644);
MODULE_PARM_DESC(debug_read,
		 "offset to a 32-bit SFE register to power the block on and read (0x0..0x7ffc, step 4)");

static int camss_sfe_probe(struct platform_device *pdev)
{
	struct camss_sfe *sfe;
	int ret;
	int i;

	sfe = devm_kzalloc(&pdev->dev, sizeof(*sfe), GFP_KERNEL);
	if (!sfe)
		return -ENOMEM;

	sfe->dev = &pdev->dev;

	sfe->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(sfe->base))
		return PTR_ERR(sfe->base);

	sfe->irq = platform_get_irq(pdev, 0);
	if (sfe->irq < 0)
		return sfe->irq;

	for (i = 0; i < CAMSS_SFE_NCLOCKS; i++) {
		sfe->clocks[i] = devm_clk_get(&pdev->dev, camss_sfe_clock_names[i]);
		if (IS_ERR(sfe->clocks[i])) {
			dev_err(&pdev->dev, "missing clock %s\n",
				camss_sfe_clock_names[i]);
			return PTR_ERR(sfe->clocks[i]);
		}
	}

	sfe->reset = devm_reset_control_get_exclusive(&pdev->dev, "bcr");
	if (IS_ERR(sfe->reset)) {
		dev_err(&pdev->dev, "missing bcr reset: %ld\n", PTR_ERR(sfe->reset));
		return PTR_ERR(sfe->reset);
	}

	ret = devm_request_threaded_irq(&pdev->dev, sfe->irq, NULL,
					camss_sfe_isr, IRQF_ONESHOT,
					CAMSS_SFE_NAME, sfe);
	if (ret < 0) {
		dev_err(&pdev->dev, "cannot request irq %d: %d\n", sfe->irq, ret);
		return ret;
	}

	platform_set_drvdata(pdev, sfe);
	camss_sfe_instance = sfe;
	pm_runtime_enable(&pdev->dev);

	/*
	 * No register access, no clock enable, no reset here: a bring-up boot
	 * must never risk the CAMNOC bus.  Everything else is triggered through
	 * debug_read.
	 */
	dev_info(&pdev->dev, "SFE880 probed (inert), irq %d\n", sfe->irq);

	return 0;
}

static void camss_sfe_remove(struct platform_device *pdev)
{
	struct camss_sfe *sfe = platform_get_drvdata(pdev);
	int i;

	if (sfe->powered) {
		for (i = 0; i < CAMSS_SFE_NCLOCKS; i++)
			clk_disable_unprepare(sfe->clocks[i]);
		reset_control_assert(sfe->reset);
		pm_runtime_put_sync(&pdev->dev);
	}

	pm_runtime_disable(&pdev->dev);
	camss_sfe_instance = NULL;
}

static const struct of_device_id camss_sfe_dt_match[] = {
	{ .compatible = "qcom,sm8650-sfe" },
	{ }
};
MODULE_DEVICE_TABLE(of, camss_sfe_dt_match);

static struct platform_driver camss_sfe_driver = {
	.probe = camss_sfe_probe,
	.remove = camss_sfe_remove,
	.driver = {
		.name = "qcom-camss-sfe",
		.of_match_table = camss_sfe_dt_match,
	},
};
module_platform_driver(camss_sfe_driver);

MODULE_DESCRIPTION("Qualcomm MSM Camera Subsystem - SFE880 bring-up");
MODULE_LICENSE("GPL v2");
