// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module gen3
 *
 * Copyright (c) 2024 Qualcomm Technologies, Inc.
 */

#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>

#include "camss.h"
#include "camss-vfe.h"

#define IS_VFE_690(vfe) \
	    ((vfe->camss->res->version == CAMSS_8775P) \
	    || (vfe->camss->res->version == CAMSS_8300))

#define BUS_REG_BASE_690 \
	    (vfe_is_lite(vfe) ? 0x480 : 0x400)
#define BUS_REG_BASE_780 \
	    (vfe_is_lite(vfe) ? 0x200 : 0xC00)
#define BUS_REG_BASE \
	    (IS_VFE_690(vfe) ? BUS_REG_BASE_690 : BUS_REG_BASE_780)

#define VFE_TOP_CORE_CFG (0x24)
#define VFE_TOP_CORE_CFG_1 (0x28)
#define VFE_TOP_PERIOD_CFG (0x8C)
#define VFE_TOP_EPOCH_HEIGHT_CFG (0x9C)

/*
 * IFE CAMIF block seen in the vendor CDM capture (offsets inside the VFE
 * window).  Only the fields that follow from the frame geometry are written
 * here; the remaining vendor values are read back for comparison.
 */
#define VFE_CAMIF_ENABLE (0x458)
#define VFE_CAMIF_FRAME (0x45C)
#define VFE_CAMIF_WIDTH_MINUS_1 (0x4C8)
#define VFE_CAMIF_EPOCH_LINE (0x4CC)
#define VFE_CAMIF_WIDTH_EPOCH (0x478)

/*
 * Bring-up diagnostic: the vendor command buffer also writes these IFE
 * registers for one 4096x3072 stream.  Their field layout is not documented in
 * the sources available here, so the values below are the vendor-observed ones
 * and are only written while camss.pix_enable is set.
 */
static const struct {
	u32 offset;
	u32 value;
} vfe880_pix_probe_writes[] = {
	{ 0x2c, 0x00000000 },
	{ 0x8c, 0x00000000 },
	{ 0x90, 0x00000001 },
	{ 0x460, 0x42041c01 },
	{ 0x468, 0x0c001f05 },
	{ 0x4c0, 0x04000400 },
	{ 0x4d0, 0x00000010 },
	{ 0x4f4, 0x00000020 },
	{ 0x4f8, 0x2ff30000 },
	{ 0x4fc, 0x17000000 },
	{ 0x504, 0x0080550b },
	{ 0x508, 0x0020040f },
	{ 0x544, 0x000003ba },
	{ 0x548, 0x0003f11a },
};

/* VFE880 top and bus IRQ registers (vendor register description). */
#define VFE_TOP_IRQ_GLOBAL_CMD (0x30)
#define VFE_TOP_IRQ_MASK (0x34)
#define VFE_TOP_IRQ_CLEAR (0x3C)
#define VFE_TOP_IRQ_STATUS (0x44)
#define VFE_BUS_IRQ_GLOBAL_CMD (BUS_REG_BASE + 0x30)
#define VFE_BUS_IRQ_MASK (BUS_REG_BASE + 0x18)
#define VFE_BUS_IRQ_CLEAR (BUS_REG_BASE + 0x20)
#define VFE_BUS_IRQ_STATUS (BUS_REG_BASE + 0x28)
#define VFE_BUS_COMP_DONE_FULL BIT(0)
#define VFE_DISABLE_DSCALING_DS4  BIT(21)
#define VFE_DISABLE_DSCALING_DS16 BIT(22)

#define VFE_BUS_WM_TEST_BUS_CTRL_690 (BUS_REG_BASE + 0xFC)
#define VFE_BUS_WM_TEST_BUS_CTRL_780 (BUS_REG_BASE + 0xDC)
#define VFE_BUS_WM_TEST_BUS_CTRL \
	    (IS_VFE_690(vfe) ? VFE_BUS_WM_TEST_BUS_CTRL_690 \
	     : VFE_BUS_WM_TEST_BUS_CTRL_780)
/*
 * Bus client mapping:
 *
 * Full VFE:
 * VFE_690: 16 = RDI0, 17 = RDI1, 18 = RDI2
 * VFE_780: 23 = RDI0, 24 = RDI1, 25 = RDI2
 *
 * VFE LITE:
 * VFE_690 : 0 = RDI0, 1 = RDI1, 2 = RDI2, 3 = RDI3, 4 = RDI4, 5 = RDI5
 * VFE_780 : 0 = RDI0, 1 = RDI1, 2 = RDI2, 3 = RDI3, 4 = RDI4
 */
#define RDI_WM_690(n)	((vfe_is_lite(vfe) ? 0x0 : 0x10) + (n))
#define RDI_WM_780(n)	((vfe_is_lite(vfe) ? 0x0 : 0x17) + (n))
#define RDI_WM(n)	(IS_VFE_690(vfe) ? RDI_WM_690(n) : RDI_WM_780(n))

#define VFE_BUS_WM_CGC_OVERRIDE		(BUS_REG_BASE + 0x08)
#define		WM_CGC_OVERRIDE_ALL		(0x7FFFFFF)

#define VFE_BUS_WM_CFG(n)		(BUS_REG_BASE + 0x200 + (n) * 0x100)
#define		WM_CFG_EN			BIT(0)
#define		WM_VIR_FRM_EN			BIT(1)
#define		WM_CFG_MODE			BIT(16)
#define VFE_BUS_WM_IMAGE_ADDR(n)	(BUS_REG_BASE + 0x204 + (n) * 0x100)
#define VFE_BUS_WM_FRAME_INCR(n)	(BUS_REG_BASE + 0x208 + (n) * 0x100)
#define VFE_BUS_WM_IMAGE_CFG_0(n)	(BUS_REG_BASE + 0x20c + (n) * 0x100)
#define		WM_IMAGE_CFG_0_DEFAULT_WIDTH	(0xFFFF)
#define VFE_BUS_WM_IMAGE_CFG_2(n)	(BUS_REG_BASE + 0x214 + (n) * 0x100)
#define		WM_IMAGE_CFG_2_DEFAULT_STRIDE	(0xFFFF)
#define VFE_BUS_WM_PACKER_CFG(n)	(BUS_REG_BASE + 0x218 + (n) * 0x100)

#define VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(n)	(BUS_REG_BASE + 0x230 + (n) * 0x100)
#define VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(n)	(BUS_REG_BASE + 0x234 + (n) * 0x100)
#define VFE_BUS_WM_FRAMEDROP_PERIOD(n)		(BUS_REG_BASE + 0x238 + (n) * 0x100)
#define VFE_BUS_WM_FRAMEDROP_PATTERN(n)		(BUS_REG_BASE + 0x23c + (n) * 0x100)

#define VFE_BUS_WM_MMU_PREFETCH_CFG(n)		(BUS_REG_BASE + 0x260 + (n) * 0x100)
#define VFE_BUS_WM_MMU_PREFETCH_MAX_OFFSET(n)	(BUS_REG_BASE + 0x264 + (n) * 0x100)

static void vfe_wm_start(struct vfe_device *vfe, u8 wm, struct vfe_line *line)
{
	struct v4l2_pix_format_mplane *pix =
		&line->video_out.active_fmt.fmt.pix_mp;
	bool pix_path = vfe_line_is_pix(line);
	u32 width = pix->width;
	u32 height = pix->height;
	u32 stride = pix->plane_fmt[0].bytesperline;
	u32 packer = 0;

	/*
	 * RDI write masters are addressed by their RDI index. PIX uses
	 * absolute WM0/WM1; mapping it through RDI_WM would hit RDI0/1.
	 * PIX still needs a real hardware validation before being exposed.
	 */
	if (!pix_path)
		wm = RDI_WM(wm);

	/* no clock gating at bus input */
	writel(WM_CGC_OVERRIDE_ALL, vfe->base + VFE_BUS_WM_CGC_OVERRIDE);

	writel(0x0, vfe->base + VFE_BUS_WM_TEST_BUS_CTRL);

	if (pix_path) {
		/*
		 * WM0 carries Y and WM1 the interleaved C plane. Restrict the
		 * first bring-up to linear NV12/NV21; this follows the
		 * downstream VFE880 packer mapping, but is not yet validated
		 * on this mainline path.
		 */
		if (wm == 1)
			height = DIV_ROUND_UP(height, 2);

		if (pix->pixelformat == V4L2_PIX_FMT_NV12 ||
		    pix->pixelformat == V4L2_PIX_FMT_NV21)
			packer = 3; /* PACKER_FMT_VER3_PLAIN_8_LSB_MSB_10 */

		writel(ALIGN(stride, 16) * height >> 8,
		       vfe->base + VFE_BUS_WM_FRAME_INCR(wm));
		writel((height << 16) | width,
		       vfe->base + VFE_BUS_WM_IMAGE_CFG_0(wm));
		writel(stride, vfe->base + VFE_BUS_WM_IMAGE_CFG_2(wm));
		writel(packer, vfe->base + VFE_BUS_WM_PACKER_CFG(wm));
	} else {
		if (IS_VFE_690(vfe))
			writel(ALIGN(pix->plane_fmt[0].bytesperline, 16) * pix->height,
			       vfe->base + VFE_BUS_WM_FRAME_INCR(wm));
		else
			writel(ALIGN(pix->plane_fmt[0].bytesperline, 16) * pix->height >> 8,
			       vfe->base + VFE_BUS_WM_FRAME_INCR(wm));

		writel((WM_IMAGE_CFG_0_DEFAULT_WIDTH & 0xFFFF),
		       vfe->base + VFE_BUS_WM_IMAGE_CFG_0(wm));
		writel(WM_IMAGE_CFG_2_DEFAULT_STRIDE,
		       vfe->base + VFE_BUS_WM_IMAGE_CFG_2(wm));
		writel(0, vfe->base + VFE_BUS_WM_PACKER_CFG(wm));
	}

	/* TOP CORE CFG */
	if (IS_VFE_690(vfe))
		writel(VFE_DISABLE_DSCALING_DS4 | VFE_DISABLE_DSCALING_DS16,
			vfe->base + VFE_TOP_CORE_CFG);

	/* no dropped frames, one irq per frame */
	writel(0, vfe->base + VFE_BUS_WM_FRAMEDROP_PERIOD(wm));
	writel(1, vfe->base + VFE_BUS_WM_FRAMEDROP_PATTERN(wm));
	writel(0, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(wm));
	writel(1, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(wm));

	writel(1, vfe->base + VFE_BUS_WM_MMU_PREFETCH_CFG(wm));
	writel(0xFFFFFFFF, vfe->base + VFE_BUS_WM_MMU_PREFETCH_MAX_OFFSET(wm));

	writel(WM_CFG_EN | WM_CFG_MODE, vfe->base + VFE_BUS_WM_CFG(wm));
}

static void vfe_wm_stop(struct vfe_device *vfe, u8 wm)
{
	wm = RDI_WM(wm);
	writel(0, vfe->base + VFE_BUS_WM_CFG(wm));
}

static void vfe_wm_stop_pix(struct vfe_device *vfe, u8 wm)
{
	writel(0, vfe->base + VFE_BUS_WM_CFG(wm));
}

static void vfe_wm_update(struct vfe_device *vfe, u8 wm, u32 addr,
			  struct vfe_line *line)
{
	if (!vfe_line_is_pix(line))
		wm = RDI_WM(wm);

	if (IS_VFE_690(vfe))
		writel(addr, vfe->base + VFE_BUS_WM_IMAGE_ADDR(wm));
	else
		writel((addr >> 8), vfe->base + VFE_BUS_WM_IMAGE_ADDR(wm));

	dev_dbg(vfe->camss->dev, "wm:%d, image buf addr:0x%x\n",
		wm, addr);
}

static void vfe_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	int port_id = line_id;

	camss_reg_update(vfe->camss, vfe->id, port_id, false);
}

static inline void vfe_reg_update_clear(struct vfe_device *vfe,
					enum vfe_line_id line_id)
{
	int port_id = line_id;

	camss_reg_update(vfe->camss, vfe->id, port_id, true);
}

static const struct camss_video_ops vfe_video_ops_gen3 = {
	.queue_buffer = vfe_queue_buffer_v2,
	.flush_buffers = vfe_flush_buffers,
};

static void vfe_pix_done_gen3(struct vfe_device *vfe)
{
	vfe_buf_done_line(vfe, VFE_LINE_PIX);
}

static void vfe_subdev_init(struct device *dev, struct vfe_device *vfe)
{
	vfe->video_ops = vfe_video_ops_gen3;
}

static void vfe_global_reset(struct vfe_device *vfe)
{
	vfe_isr_reset_ack(vfe);
}

static irqreturn_t vfe_isr(int irq, void *dev)
{
	struct vfe_device *vfe = dev;
	u32 status;
	u32 top;

	status = readl(vfe->base + VFE_BUS_IRQ_STATUS);
	if (status & VFE_BUS_COMP_DONE_FULL) {
		writel(VFE_BUS_COMP_DONE_FULL, vfe->base + VFE_BUS_IRQ_CLEAR);
		dev_info_ratelimited(vfe->camss->dev,
				     "bringup vfe%d FULL composite done\n", vfe->id);
		camss_pix_done(vfe->camss, vfe->id);
	}

	top = readl(vfe->base + VFE_TOP_IRQ_STATUS);
	if (top) {
		writel(top, vfe->base + VFE_TOP_IRQ_CLEAR);
		dev_info_ratelimited(vfe->camss->dev,
				     "bringup vfe%d top irq 0x%08x\n", vfe->id, top);
	}

	return IRQ_HANDLED;
}

static int vfe_halt(struct vfe_device *vfe)
{
	/* rely on vfe_disable_output() to stop the VFE */
	return 0;
}

static int vfe_enable_gen3(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);

	/*
	 * Do not arm PIX DMA before the IPP/SFE route and IQ chain exist.  The
	 * path can be opened explicitly for a bring-up test through
	 * camss.pix_enable=1; the default state is unchanged.
	 */
	if (vfe_line_is_pix(line) && !camss_pix_enable) {
		dev_err(vfe->camss->dev,
			"PIX streaming needs IPP/SFE routing and IFE IQ setup "
			"(set qcom_camss.pix_enable=1 to test)\n");
		return -EOPNOTSUPP;
	}

	{
		int ret = vfe_enable_v2(line);

		if (!ret && vfe_line_is_pix(line)) {
			u8 wm0 = vfe->res->pix_wm_idx[0];
			u32 height = line->fmt[MSM_VFE_PAD_SRC].height;
			int i;

			/*
			 * Bring-up CAMIF: the IFE pixel input block is never
			 * configured by mainline, so mirror the values the vendor
			 * driver leaves behind on this SoC (core_cfg0 0x6010,
			 * core_cfg1 0x10) and give the frame a period/epoch.
			 */
			u32 width = line->fmt[MSM_VFE_PAD_SRC].width;
			u32 epoch = height / 4 - 1;
			u32 width_m1 = width - 1;

			/* bit0 is the CAMIF start strobe the vendor toggles. */
			writel(0x6011, vfe->base + VFE_TOP_CORE_CFG);
			writel(0x10, vfe->base + VFE_TOP_CORE_CFG_1);
			writel(width_m1, vfe->base + VFE_CAMIF_WIDTH_MINUS_1);
			writel(epoch, vfe->base + VFE_CAMIF_EPOCH_LINE);
			writel((width_m1 << 16) | epoch,
			       vfe->base + VFE_CAMIF_WIDTH_EPOCH);
			writel(1, vfe->base + VFE_CAMIF_ENABLE);
			writel(1, vfe->base + VFE_CAMIF_FRAME);
			/* CAMIF epoch line (vendor: 0x2ff for a 3072-line frame). */
			writel(height / 4 - 1, vfe->base + VFE_TOP_EPOCH_HEIGHT_CFG);

			for (i = 0; i < ARRAY_SIZE(vfe880_pix_probe_writes); i++)
				writel(vfe880_pix_probe_writes[i].value,
				       vfe->base + vfe880_pix_probe_writes[i].offset);
			vfe->res->hw_ops->reg_update(vfe, line->id);

			/* Unmask the FULL write-master composite-done interrupt. */
			writel(VFE_BUS_COMP_DONE_FULL,
			       vfe->base + VFE_BUS_IRQ_CLEAR);
			writel(readl(vfe->base + VFE_BUS_IRQ_MASK) &
				     ~VFE_BUS_COMP_DONE_FULL,
			       vfe->base + VFE_BUS_IRQ_MASK);
			writel(1, vfe->base + VFE_BUS_IRQ_GLOBAL_CMD);

			dev_info(vfe->camss->dev,
				 "bringup vfe%d PIX: core_cfg=0x%08x camif_w=0x%08x camif_epoch=0x%08x "
				 "camif_pack=0x%08x camif_en=0x%08x camif_frame=0x%08x "
				 "epoch_h=0x%08x f460=0x%08x f468=0x%08x wm%u_cfg=0x%08x wm%u_addr=0x%08x\n",
				 vfe->id, readl(vfe->base + VFE_TOP_CORE_CFG),
				 readl(vfe->base + VFE_CAMIF_WIDTH_MINUS_1),
				 readl(vfe->base + VFE_CAMIF_EPOCH_LINE),
				 readl(vfe->base + VFE_CAMIF_WIDTH_EPOCH),
				 readl(vfe->base + VFE_CAMIF_ENABLE),
				 readl(vfe->base + VFE_CAMIF_FRAME),
				 readl(vfe->base + VFE_TOP_EPOCH_HEIGHT_CFG),
				 readl(vfe->base + 0x460), readl(vfe->base + 0x468),
				 wm0, readl(vfe->base + VFE_BUS_WM_CFG(wm0)),
				 wm0, readl(vfe->base + VFE_BUS_WM_IMAGE_ADDR(wm0)));
		}
		return ret;
	}
}

const struct vfe_hw_ops vfe_ops_gen3 = {
	.global_reset = vfe_global_reset,
	.hw_version = vfe_hw_version,
	.isr = vfe_isr,
	.pm_domain_off = vfe_pm_domain_off,
	.pm_domain_on = vfe_pm_domain_on,
	.reg_update = vfe_reg_update,
	.reg_update_clear = vfe_reg_update_clear,
	.subdev_init = vfe_subdev_init,
	.vfe_disable = vfe_disable,
	.vfe_enable = vfe_enable_gen3,
	.vfe_halt = vfe_halt,
	.vfe_wm_start = vfe_wm_start,
	.vfe_wm_stop = vfe_wm_stop,
	.vfe_wm_stop_pix = vfe_wm_stop_pix,
	.vfe_buf_done = vfe_buf_done,
	.vfe_pix_done = vfe_pix_done_gen3,
	.vfe_wm_update = vfe_wm_update,
};
