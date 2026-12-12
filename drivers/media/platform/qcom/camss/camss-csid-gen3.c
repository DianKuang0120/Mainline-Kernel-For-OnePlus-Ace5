// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm MSM Camera Subsystem - CSID (CSI Decoder) Module
 *
 * Copyright (c) 2024 Qualcomm Technologies, Inc.
 */
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/of.h>

#include "camss.h"
#include "camss-csid.h"
#include "camss-csid-gen3.h"

#define CSID_IO_PATH_CFG0(csid)		(0x4 * (csid))
#define		OUTPUT_IFE_EN			0x100
#define		INTERNAL_CSID			1

#define CSID_RST_CFG			0xC
#define		RST_MODE			BIT(0)
#define		RST_LOCATION			BIT(4)

#define CSID_RST_CMD			0x10
#define		SELECT_HW_RST			BIT(0)
#define		SELECT_IRQ_RST			BIT(2)

#define CSID_IRQ_CMD			0x14
#define		IRQ_CMD_CLEAR			BIT(0)

#define CSID_RUP_AUP_CMD		0x18
#define		CSID_RUP_AUP_RDI(rdi)		((BIT(4) | BIT(20)) << (rdi))

#define CSID_TOP_IRQ_STATUS		0x7C
#define		 TOP_IRQ_STATUS_RESET_DONE	BIT(0)

#define CSID_TOP_IRQ_MASK		0x80
#define CSID_TOP_IRQ_CLEAR		0x84
#define CSID_TOP_IRQ_SET		0x88

#define CSID_CSI2_RX_IRQ_STATUS		0x9C
#define CSID_CSI2_RX_IRQ_MASK		0xA0
#define CSID_CSI2_RX_IRQ_CLEAR		0xA4
#define CSID_CSI2_RX_IRQ_SET		0xA8

#define IS_CSID_690(csid)	((csid->camss->res->version == CAMSS_8775P) \
				 || (csid->camss->res->version == CAMSS_8300))
#define CSID_BUF_DONE_IRQ_STATUS	0x8C
#define BUF_DONE_IRQ_STATUS_RDI_OFFSET  (csid_is_lite(csid) ? \
						((IS_CSID_690(csid) ? 0 : 1)) : \
						((IS_CSID_690(csid) ? 13 : 14)))
#define CSID_BUF_DONE_IRQ_MASK		0x90
#define CSID_BUF_DONE_IRQ_CLEAR		0x94
#define CSID_BUF_DONE_IRQ_SET		0x98

#define CSID_CSI2_RDIN_IRQ_STATUS(rdi)	(0xEC + 0x10 * (rdi))
#define		RUP_DONE_IRQ_STATUS		BIT(23)

#define CSID_CSI2_RDIN_IRQ_CLEAR(rdi)	(0xF4 + 0x10 * (rdi))
#define CSID_CSI2_RDIN_IRQ_MASK(rdi)	(0xF0 + 0x10 * (rdi))
#define CSID_CSI2_RDIN_IRQ_SET(rdi)	(0xF8 + 0x10 * (rdi))

/*
 * The vendor feeds the IFE from the CSID PPP (ping-pong pixel) path, not the
 * IPP path, so this bring-up drives PPP.  Offsets from the vendor CSID880
 * register description.
 */
#define CSID_PPP_CFG0			0x0B00
#define CSID_PPP_CTRL			0x0B04
#define CSID_PPP_MULTI_VCDT		0x0B0C
#define CSID_PPP_CFG1			0x0B10
#define CSID_PPP_FRAME_CFG		0x0B30
#define CSID_PPP_EPOCH_CFG		0x0B34
#define CSID_PPP_HCROP			0x0B5C
#define CSID_PPP_VCROP			0x0B60
#define CSID_PPP_MEASURE_CFG0		0x0B84
#define CSID_PPP_MEASURE_0		0x0B8C
#define CSID_PPP_IRQ_STATUS		0x0CC
#define CSID_PPP_IRQ_MASK		0x0D0
#define CSID_PPP_IRQ_CLEAR		0x0D4
#define CSID_PPP_IRQ_SET		0x0D8
#define CSID_PPP_MULTI_VCDT_VALUE	0x2381d	/* vendor mapping for this sensor */
#define CSID_IPP_EPOCH_CFG		0x334
#define		CSID_PPP_RUP_AUP		0x40004
#define		CSID_PPP_CFG0_EN		BIT(31)
#define		CSID_PPP_CFG1_PIX_STORE		BIT(14)
#define		CSID_IPP_IRQ_SOF		BIT(4)
#define		CSID_IPP_IRQ_EOF		BIT(3)
#define		CSID_IPP_IRQ_EPOCH0		BIT(21)
#define CSID_IPP_HCROP			0x35C
#define CSID_IPP_VCROP			0x360
#define CSID_IPP_MEASURE_CFG0		0x384
#define CSID_IPP_MEASURE_0		0x388
#define CSID_IPP_FRAME_ID		0x400
#define CSID_CSI2_RX_IRQ_STATUS		0x9C

#define CSID_CSI2_RX_CFG0		0x200
#define		CSI2_RX_CFG0_NUM_ACTIVE_LANES	0
#define		CSI2_RX_CFG0_VC_MODE		3
#define		CSI2_RX_CFG0_DL0_INPUT_SEL	4
#define		CSI2_RX_CFG0_PHY_NUM_SEL	20
/* 0 = D-PHY, 1 = C-PHY (OPLUS: phy_type_shift = 24) */
#define		CSI2_RX_CFG0_PHY_TYPE_SEL	BIT(24)
#define		CSI2_RX_CFG0_TPG_MUX_EN		BIT(27)
#define		CSI2_RX_CFG0_TPG_MUX_SEL	GENMASK(29, 28)

#define CSID_CSI2_RX_CFG1		0x204
#define		CSI2_RX_CFG1_ECC_CORRECTION_EN	BIT(0)
#define		CSI2_RX_CFG1_VC_MODE		BIT(2)

#define CSID_RDI_CFG0(rdi)	(csid_is_lite(csid) && IS_CSID_690(csid) ?\
					(0x300 + 0x100 * (rdi)) :\
					(0x500 + 0x100 * (rdi)))
#define		RDI_CFG0_TIMESTAMP_EN		BIT(6)
#define		RDI_CFG0_TIMESTAMP_STB_SEL	BIT(8)
#define		RDI_CFG0_DECODE_FORMAT		12
#define		RDI_CFG0_DT			16
#define		RDI_CFG0_VC			22
#define		RDI_CFG0_DT_ID			27
#define		RDI_CFG0_EN			BIT(31)

#define CSID_RDI_CTRL(rdi)	(csid_is_lite(csid) && IS_CSID_690(csid) ?\
					(0x304 + 0x100 * (rdi)) :\
					(0x504 + 0x100 * (rdi)))
#define		RDI_CTRL_START_CMD		BIT(0)

#define CSID_RDI_CFG1(rdi)	(csid_is_lite(csid) && IS_CSID_690(csid) ?\
					(0x310 + 0x100 * (rdi)) :\
					(0x510 + 0x100 * (rdi)))
#define		RDI_CFG1_DROP_H_EN		BIT(5)
#define		RDI_CFG1_DROP_V_EN		BIT(6)
#define		RDI_CFG1_CROP_H_EN		BIT(7)
#define		RDI_CFG1_CROP_V_EN		BIT(8)
#define		RDI_CFG1_PIX_STORE		BIT(10)
#define		RDI_CFG1_PACKING_FORMAT_MIPI	BIT(15)

#define CSID_RDI_IRQ_SUBSAMPLE_PATTERN(rdi)	(csid_is_lite(csid) && IS_CSID_690(csid) ?\
							(0x348 + 0x100 * (rdi)) :\
							(0x548 + 0x100 * (rdi)))
#define CSID_RDI_IRQ_SUBSAMPLE_PERIOD(rdi)	(csid_is_lite(csid) && IS_CSID_690(csid) ?\
							(0x34C + 0x100 * (rdi)) :\
							(0x54C + 0x100 * (rdi)))
#define CSI2_RX_CFG0_PHY_SEL_BASE_IDX	1

static void __csid_configure_rx(struct csid_device *csid,
				struct csid_phy_config *phy, int vc)
{
	int val;
	struct camss *camss;

	camss = csid->camss;
	val = (phy->lane_cnt - 1) << CSI2_RX_CFG0_NUM_ACTIVE_LANES;
	val |= phy->lane_assign << CSI2_RX_CFG0_DL0_INPUT_SEL;
	if (phy->is_cphy)
		val |= CSI2_RX_CFG0_PHY_TYPE_SEL;

	if (camss->tpg && csid->tpg_linked &&
	    camss->tpg[phy->csiphy_id].testgen.mode != TPG_PAYLOAD_MODE_DISABLED) {
		val |= FIELD_PREP(CSI2_RX_CFG0_TPG_MUX_SEL, phy->csiphy_id + 1);
		val |= CSI2_RX_CFG0_TPG_MUX_EN;
	} else {
		val |= (phy->csiphy_id + CSI2_RX_CFG0_PHY_SEL_BASE_IDX)
			<< CSI2_RX_CFG0_PHY_NUM_SEL;
	}

	writel(val, csid->base + CSID_CSI2_RX_CFG0);
	dev_dbg(csid->camss->dev,
		"csid%d rx_cfg0 wrote=0x%08x read=0x%08x (is_cphy=%d lanes=%u assign=0x%x csiphy=%u)\n",
		 csid->id, val, readl(csid->base + CSID_CSI2_RX_CFG0),
		 phy->is_cphy, phy->lane_cnt, phy->lane_assign, phy->csiphy_id);

	val = CSI2_RX_CFG1_ECC_CORRECTION_EN;
	if (vc > 3)
		val |= CSI2_RX_CFG1_VC_MODE;

	writel(val, csid->base + CSID_CSI2_RX_CFG1);
}

static void __csid_ctrl_rdi(struct csid_device *csid, int enable, u8 rdi)
{
	int val = 0;

	if (enable)
		val = RDI_CTRL_START_CMD;

	writel(val, csid->base + CSID_RDI_CTRL(rdi));
}

static void __csid_configure_wrapper(struct csid_device *csid)
{
	u32 val;

	/* csid lite doesn't need to configure top register */
	if (csid->res->is_lite)
		return;

	if (camss_csid_route >= 0)
		val = (u32)camss_csid_route;
	else
		val = OUTPUT_IFE_EN | INTERNAL_CSID;

	writel(val, csid->camss->csid_wrapper_base + CSID_IO_PATH_CFG0(csid->id));
}

static bool csid_pix_output_enabled(struct csid_device *csid)
{
	return camss_pix_enable && !csid->res->is_lite && csid->res->pix_done_mask &&
	       csid->id < csid->camss->res->vfe_num &&
	       csid->camss->vfe[csid->id].res->line_num > VFE_LINE_PIX;
}

static void __csid_configure_rdi_stream(struct csid_device *csid, u8 enable, u8 port, u8 vc)
{
	u32 val;
	u8 lane_cnt = csid->phy.lane_cnt;
	/* Source pads matching RDI channels on hardware. Pad 1 -> RDI0, Pad 2 -> RDI1, etc. */
	struct v4l2_mbus_framefmt *input_format = &csid->fmt[MSM_CSID_PAD_FIRST_SRC + port];
	const struct csid_format_info *format = csid_get_fmt_entry(csid->res->formats->formats,
								   csid->res->formats->nformats,
								   input_format->code);

	if (!lane_cnt)
		lane_cnt = 4;

	/*
	 * DT_ID is a two bit bitfield that is concatenated with
	 * the four least significant bits of the five bit VC
	 * bitfield to generate an internal CID value.
	 *
	 * CSID_RDI_CFG0(port)
	 * DT_ID : 28:27
	 * VC    : 26:22
	 * DT    : 21:16
	 *
	 * CID   : VC 3:0 << 2 | DT_ID 1:0
	 */
	u8 dt_id = port & 0x03;

	val = RDI_CFG0_TIMESTAMP_EN;
	val |= RDI_CFG0_TIMESTAMP_STB_SEL;
	/* note: for non-RDI path, this should be format->decode_format */
	val |= DECODE_FORMAT_PAYLOAD_ONLY << RDI_CFG0_DECODE_FORMAT;
	val |= vc << RDI_CFG0_VC;
	val |= format->data_type << RDI_CFG0_DT;
	val |= dt_id << RDI_CFG0_DT_ID;

	writel(val, csid->base + CSID_RDI_CFG0(port));

	val = RDI_CFG1_PACKING_FORMAT_MIPI;
	val |= RDI_CFG1_PIX_STORE;
	val |= RDI_CFG1_DROP_H_EN;
	val |= RDI_CFG1_DROP_V_EN;
	val |= RDI_CFG1_CROP_H_EN;
	val |= RDI_CFG1_CROP_V_EN;

	writel(val, csid->base + CSID_RDI_CFG1(port));

	val = 0;
	writel(val, csid->base + CSID_RDI_IRQ_SUBSAMPLE_PERIOD(port));

	val = 1;
	writel(val, csid->base + CSID_RDI_IRQ_SUBSAMPLE_PATTERN(port));

	val = 0;
	writel(val, csid->base + CSID_RDI_CTRL(port));

	val = readl(csid->base + CSID_RDI_CFG0(port));

	if (enable)
		val |= RDI_CFG0_EN;
	writel(val, csid->base + CSID_RDI_CFG0(port));
}

static void __csid_configure_pix_stream(struct csid_device *csid, u8 enable)
{
	struct v4l2_mbus_framefmt *fmt = &csid->fmt[MSM_CSID_PAD_SINK];
	const struct csid_format_info *format;

	if (!enable) {
		writel(readl(csid->base + CSID_PPP_CFG0) & ~CSID_PPP_CFG0_EN,
		       csid->base + CSID_PPP_CFG0);
		writel(0, csid->base + CSID_PPP_CTRL);
		return;
	}

	format = csid_get_fmt_entry(csid->res->formats->formats,
				    csid->res->formats->nformats, fmt->code);

	/*
	 * The vendor feeds the IFE from the PPP path with cid 1 and a multi
	 * VC/DT mapping; both the path cfg0 and that mapping are needed before
	 * the path accepts packets.
	 */
	/*
	 * Vendor PPP cfg0 for this sensor is 0x09b02240 (the PPP path expects
	 * DT 0x30, not the RAW10 DT of the RDI paths), so mirror it exactly and
	 * add the path enable bit.
	 */
	(void)format;
	writel(0x09b02240 | CSID_PPP_CFG0_EN, csid->base + CSID_PPP_CFG0);

	writel(CSID_PPP_MULTI_VCDT_VALUE, csid->base + CSID_PPP_MULTI_VCDT);
	writel(CSID_PPP_CFG1_PIX_STORE, csid->base + CSID_PPP_CFG1);

	writel((fmt->width - 1) << 16, csid->base + CSID_PPP_HCROP);
	writel((fmt->height - 1) << 16, csid->base + CSID_PPP_VCROP);
	writel(0, csid->base + CSID_PPP_FRAME_CFG);
	writel(0x1f << 8, csid->base + CSID_PPP_MEASURE_CFG0);
	writel((fmt->height << 16) | fmt->width,
	       csid->base + CSID_PPP_MEASURE_0);
	/* The vendor programs no CAMIF epoch for PPP and leaves ctrl at 0. */
	writel(0, csid->base + CSID_PPP_EPOCH_CFG);
	writel(0, csid->base + CSID_PPP_CTRL);

	writel(0x7FFF, csid->base + CSID_PPP_IRQ_CLEAR);
	writel(CSID_IPP_IRQ_SOF | CSID_IPP_IRQ_EOF | CSID_IPP_IRQ_EPOCH0,
	       csid->base + CSID_PPP_IRQ_SET);

	dev_info(csid->camss->dev,
		 "bringup csid%d PPP: cfg0=0x%08x cfg1=0x%08x ctrl=0x%08x "
		 "vcdt=0x%08x ppp_status=0x%08x top_status=0x%08x\n",
		 csid->id, readl(csid->base + CSID_PPP_CFG0),
		 readl(csid->base + CSID_PPP_CFG1),
		 readl(csid->base + CSID_PPP_CTRL),
		 readl(csid->base + CSID_PPP_MULTI_VCDT),
		 readl(csid->base + CSID_PPP_IRQ_STATUS),
		 readl(csid->base + CSID_TOP_IRQ_STATUS));
}

static void csid_pix_probe_work(struct work_struct *work);

static DECLARE_DELAYED_WORK(csid_pix_probe, csid_pix_probe_work);
static struct csid_device *csid_pix_probe_dev;

static void csid_pix_probe_work(struct work_struct *work)
{
	struct csid_device *csid = csid_pix_probe_dev;

	if (!csid)
		return;

	dev_info(csid->camss->dev,
		 "bringup csid%d after 2s: ipp_status=0x%08x frame_id=0x%08x "
		 "ipp_mask=0x%08x rx_status=0x%08x top_status=0x%08x cfg0=0x%08x ctrl=0x%08x\n",
		 csid->id,
		 readl(csid->base + CSID_PPP_IRQ_STATUS),
		 readl(csid->base + CSID_IPP_FRAME_ID),
		 readl(csid->base + CSID_PPP_IRQ_MASK),
		 readl(csid->base + CSID_CSI2_RX_IRQ_STATUS),
		 readl(csid->base + CSID_TOP_IRQ_STATUS),
		 readl(csid->base + CSID_PPP_CFG0),
		 readl(csid->base + CSID_PPP_CTRL));
}

static void csid_configure_stream(struct csid_device *csid, u8 enable)
{
	u8 i;

	__csid_configure_wrapper(csid);

	if (!enable)
		dev_info(csid->camss->dev,
			 "bringup csid%d stop: rx_status=0x%08x ipp_status=0x%08x "
			 "frame_id=0x%08x top_status=0x%08x\n",
			 csid->id,
			 readl(csid->base + CSID_CSI2_RX_IRQ_STATUS),
			 readl(csid->base + CSID_PPP_IRQ_STATUS),
			 readl(csid->base + CSID_IPP_FRAME_ID),
			 readl(csid->base + CSID_TOP_IRQ_STATUS));

	/* Loop through all enabled ports and configure a stream for each */
	for (i = 0; i < MSM_CSID_MAX_SRC_STREAMS; i++)
		if (csid->phy.en_vc & BIT(i)) {
			__csid_configure_rdi_stream(csid, enable, i, 0);
			__csid_configure_rx(csid, &csid->phy, 0);
			__csid_ctrl_rdi(csid, enable, i);
		}

	if (camss_pix_enable && csid->phy.pix_enabled) {
		if (enable) {
			__csid_configure_rx(csid, &csid->phy, 0);
			__csid_configure_pix_stream(csid, 1);
			csid_pix_probe_dev = csid;
			schedule_delayed_work(&csid_pix_probe, 2 * HZ);
		} else {
			cancel_delayed_work_sync(&csid_pix_probe);
			csid_pix_probe_dev = NULL;
			__csid_configure_pix_stream(csid, 0);
		}
	}
}

static int csid_configure_testgen_pattern(struct csid_device *csid, s32 val)
{
	return 0;
}

static void csid_subdev_reg_update(struct csid_device *csid, int port_id, bool clear)
{
	u32 mask;

	/*
	 * The PIX line is not an RDI port: its shadow registers latch through
	 * the PPP RUP/AUP bits, and using the RDI3 bits here silently dropped
	 * every pixel-path update.
	 */
	if (port_id == VFE_LINE_PIX && csid->phy.pix_enabled)
		mask = CSID_PPP_RUP_AUP;
	else
		mask = CSID_RUP_AUP_RDI(port_id);

	if (clear)
		csid->reg_update &= ~mask;
	else {
		csid->reg_update |= mask;
		writel(csid->reg_update, csid->base + CSID_RUP_AUP_CMD);
	}
}

/*
 * csid_isr - CSID module interrupt service routine
 * @irq: Interrupt line
 * @dev: CSID device
 *
 * Return IRQ_HANDLED on success
 */
static irqreturn_t csid_isr(int irq, void *dev)
{
	struct csid_device *csid = dev;
	u32 ppp_status = readl(csid->base + CSID_PPP_IRQ_STATUS);

	if (ppp_status) {
		writel(ppp_status, csid->base + CSID_PPP_IRQ_CLEAR);
		dev_info_ratelimited(csid->camss->dev,
				     "bringup csid%d PPP IRQ 0x%08x\n",
				     csid->id, ppp_status);
	}

	u32 val, buf_done_val;
	u8 reset_done;
	int i;

	val = readl(csid->base + CSID_TOP_IRQ_STATUS);
	writel(val, csid->base + CSID_TOP_IRQ_CLEAR);
	reset_done = val & TOP_IRQ_STATUS_RESET_DONE;

	val = readl(csid->base + CSID_CSI2_RX_IRQ_STATUS);
	writel(val, csid->base + CSID_CSI2_RX_IRQ_CLEAR);
	if (val && csid->phy.is_cphy && csid->rx_irq_dbg < 20) {
		dev_dbg(csid->camss->dev, "csid%d RX_IRQ_STATUS=0x%08x\n",
			csid->id, val);
		csid->rx_irq_dbg++;
	}

	buf_done_val = readl(csid->base + CSID_BUF_DONE_IRQ_STATUS);
	writel(buf_done_val, csid->base + CSID_BUF_DONE_IRQ_CLEAR);

	/* Read and clear IRQ status for each enabled RDI channel */
	for (i = 0; i < MSM_CSID_MAX_SRC_STREAMS; i++)
		if (csid->phy.en_vc & BIT(i)) {
			val = readl(csid->base + CSID_CSI2_RDIN_IRQ_STATUS(i));
			writel(val, csid->base + CSID_CSI2_RDIN_IRQ_CLEAR(i));

			if (val & RUP_DONE_IRQ_STATUS)
				/* clear the reg update bit */
				csid_subdev_reg_update(csid, i, true);

			if (csid->phy.is_cphy && i == 0 && csid->rdi_irq_dbg < 20 && val) {
				dev_dbg(csid->camss->dev,
					"csid%d RDI0_IRQ_STATUS=0x%08x\n", csid->id, val);
				csid->rdi_irq_dbg++;
			}
			if (buf_done_val & BIT(BUF_DONE_IRQ_STATUS_RDI_OFFSET + i)) {
				/*
				 * For Titan Gen3, bus done and RUP IRQ have been moved to
				 * CSID from VFE. Once CSID received bus done, need notify
				 * VFE of this event. Trigger VFE to handle bus done process.
				 */
				camss_buf_done(csid->camss, csid->id, i);
			}
		}

	if (csid_pix_output_enabled(csid) &&
	    (buf_done_val & csid->res->pix_done_mask))
		camss_pix_done(csid->camss, csid->id);

	val = IRQ_CMD_CLEAR;
	writel(val, csid->base + CSID_IRQ_CMD);

	if (reset_done)
		complete(&csid->reset_complete);

	return IRQ_HANDLED;
}

/*
 * csid_reset - Trigger reset on CSID module and wait to complete
 * @csid: CSID device
 *
 * Return 0 on success or a negative error code otherwise
 */
static int csid_reset(struct csid_device *csid)
{
	unsigned long time;
	u32 buf_done_mask = 0;
	u32 val;
	int i;

	reinit_completion(&csid->reset_complete);

	writel(1, csid->base + CSID_TOP_IRQ_CLEAR);
	writel(1, csid->base + CSID_IRQ_CMD);
	writel(1, csid->base + CSID_TOP_IRQ_MASK);
	/*
	 * Diagnostic: unmask the CSI2 RX error interrupts and the RDI path
	 * interrupts so the ISR can log what the CSID actually sees.
	 */
	writel(0, csid->base + CSID_CSI2_RX_IRQ_MASK);
	for (i = 0; i < MSM_CSID_MAX_SRC_STREAMS; i++)
		if (csid->phy.en_vc & BIT(i))
			writel(0, csid->base + CSID_CSI2_RDIN_IRQ_MASK(i));

	for (i = 0; i < MSM_CSID_MAX_SRC_STREAMS; i++)
		if (csid->phy.en_vc & BIT(i))
			buf_done_mask |= BIT(BUF_DONE_IRQ_STATUS_RDI_OFFSET + i);

	if (csid_pix_output_enabled(csid))
		buf_done_mask |= csid->res->pix_done_mask;

	if (buf_done_mask) {
		writel(buf_done_mask, csid->base + CSID_BUF_DONE_IRQ_CLEAR);
		writel(IRQ_CMD_CLEAR, csid->base + CSID_IRQ_CMD);
		writel(buf_done_mask, csid->base + CSID_BUF_DONE_IRQ_MASK);
	}

	/* preserve registers */
	val = RST_LOCATION | RST_MODE;
	writel(val, csid->base + CSID_RST_CFG);

	val = SELECT_HW_RST | SELECT_IRQ_RST;
	writel(val, csid->base + CSID_RST_CMD);

	time = wait_for_completion_timeout(&csid->reset_complete,
					   msecs_to_jiffies(CSID_RESET_TIMEOUT_MS));
	if (!time) {
		dev_err(csid->camss->dev, "CSID reset timeout\n");
		return -EIO;
	}

	return 0;
}

static void csid_subdev_init(struct csid_device *csid)
{
	csid->testgen.nmodes = CSID_PAYLOAD_MODE_DISABLED;
}

const struct csid_hw_ops csid_ops_gen3 = {
	.configure_stream = csid_configure_stream,
	.configure_testgen_pattern = csid_configure_testgen_pattern,
	.hw_version = csid_hw_version,
	.isr = csid_isr,
	.reset = csid_reset,
	.src_pad_code = csid_src_pad_code,
	.subdev_init = csid_subdev_init,
	.reg_update = csid_subdev_reg_update,
};
