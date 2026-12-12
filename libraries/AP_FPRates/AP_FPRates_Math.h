/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

/*
  Full Pilot: pure rate-curve math, no ArduPilot dependencies so it can be
  tested on the host.

  fp_actual_rate_dps() is a faithful copy of Betaflight's
  applyActualRates() (src/main/fc/rc.c lines 226-236 at Betaflight
  commit c1c901d):

      expof        = |x| * (x^5 * e + x * (1 - e))
      stickMove    = max(0, max_rate - center)
      rate         = x * center + stickMove * expof

  Units: Betaflight stores center sensitivity (rcRates) and max rate
  (rates) in units of 10 deg/s and expo (rcExpo) in hundredths. Here all
  three are in natural units: center and max in deg/s, expo in 0..1.
  So BF "center 70, max 670, expo 0.54" is rcRates=7, rates=67, rcExpo=54.

  Input sanitising (parameters can hold anything a GCS writes):
  - stick input x: NaN gives 0, otherwise clamped to [-1, 1]
    (Betaflight's rcCommandf is already within that range)
  - center and max: clamped to [0, FP_RATE_PARAM_MAX_DPS]; NaN or +/-Inf
    falls back to the Betaflight defaults (70 / 670 deg/s) so a corrupt
    parameter never removes control of an axis
  - expo: clamped to [0, 1]; NaN or +/-Inf gives 0
  - output: clamped to +/-FP_RATE_LIMIT_DPS, like Betaflight's
    per-axis rate_limit (src/main/fc/rc.c processRcCommand(), default
    CONTROL_RATE_CONFIG_RATE_LIMIT_MAX = 1998 in rc_controls.h)
  NaN and Inf are checked explicitly rather than relying on
  constrain_float(), which reports a NaN as an internal error.
  The result is in deg/s and odd-symmetric in x.
 */

#define FP_RATE_PARAM_MAX_DPS 2000.0f
#define FP_RATE_LIMIT_DPS     1998.0f
#define FP_RATE_CENTER_FALLBACK_DPS 70.0f
#define FP_RATE_MAX_FALLBACK_DPS    670.0f

static inline float fp_rate_clampf(float v, float lo, float hi, float fallback)
{
    if (!__builtin_isfinite(v)) {
        return fallback;
    }
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static inline float fp_actual_rate_dps(float x, float center_dps, float max_dps, float expo)
{
    if (__builtin_isnan(x)) {
        // NaN input: command zero rate
        return 0.0f;
    }
    if (x > 1.0f) {
        x = 1.0f;
    } else if (x < -1.0f) {
        x = -1.0f;
    }
    center_dps = fp_rate_clampf(center_dps, 0.0f, FP_RATE_PARAM_MAX_DPS, FP_RATE_CENTER_FALLBACK_DPS);
    max_dps = fp_rate_clampf(max_dps, 0.0f, FP_RATE_PARAM_MAX_DPS, FP_RATE_MAX_FALLBACK_DPS);
    expo = fp_rate_clampf(expo, 0.0f, 1.0f, 0.0f);
    const float x_abs = (x < 0.0f) ? -x : x;
    const float x5 = x * x * x * x * x;
    const float expof = x_abs * (x5 * expo + x * (1.0f - expo));
    float stick_movement = max_dps - center_dps;
    if (stick_movement < 0.0f) {
        stick_movement = 0.0f;
    }
    const float rate = x * center_dps + stick_movement * expof;
    return fp_rate_clampf(rate, -FP_RATE_LIMIT_DPS, FP_RATE_LIMIT_DPS, 0.0f);
}
