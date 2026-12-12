/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MSM_HDR_H__
#define __MSM_HDR_H__

/*
 * Compositors such as KWin hand the display a PQ (SMPTE ST 2084) encoded
 * signal when HDR output is enabled and expect the sink to apply the inverse
 * EOTF, because that is what a HDMI/DP sink does.  The DPU does not do that on
 * its own, so it converts PQ to the panel encoding with a LUT programmed into
 * the DSPP gamma correction block.
 */

/*
 * Peak luminance used to compress PQ content onto the panel, in cd/m^2.
 * With a value of 0 the luminance advertised by the panel through the
 * connector's luminance_range is used.
 *
 * KWin delivers PQ with a 203 nit (BT.2408 diffuse white) reference white.
 * Advertising anything else as the peak shifts the whole tone curve and
 * washes the picture out; 203 makes SDR white land exactly on full panel
 * code, so it is the default when the panel does not advertise a value.
 */
extern int msm_hdr_peak_nits;

/*
 * Global brightness scale of the HDR output, in percent (100 = unchanged).
 * Unlike the peak luminance this only scales the result, so it changes the
 * brightness without altering the shape of the tone curve.
 */
extern int msm_hdr_scale_pct;

#endif /* __MSM_HDR_H__ */
