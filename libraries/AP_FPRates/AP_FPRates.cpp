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
#include "AP_FPRates.h"

#include <AP_Math/AP_Math.h>

// Betaflight 4.x defaults for Actual rates (controlrate_profile.c):
// rcRates 7 (70 deg/s), rates 67 (670 deg/s), rcExpo 0.
#define AP_FPRATES_CENTER_DEFAULT 70.0f
#define AP_FPRATES_MAX_DEFAULT    670.0f
#define AP_FPRATES_EXPO_DEFAULT   0.0f

const AP_Param::GroupInfo AP_FPRates::var_info[] = {

    // @Param: RATE_TYPE
    // @DisplayName: Full Pilot rate curve type
    // @Description: Selects how Acro mode maps stick input to rotation rate. 0 uses the ArduPilot ACRO_RP_RATE, ACRO_Y_RATE and ACRO_*_EXPO parameters. 1 uses Betaflight "Actual" rates with the FP_RLL_*, FP_PIT_* and FP_YAW_* parameters (center sensitivity, max rate, expo), applied per axis without the circular roll/pitch stick limit. Center and max are limited to 0..2000 deg/s, expo to 0..1, and the resulting rate to +/-1998 deg/s. With ACRO_TRAINER=2 (Limited) the lean angle limiting still uses ACRO_RP_RATE to scale its correction, as with type 0.
    // @Values: 0:ArduPilot,1:Betaflight Actual
    // @User: Standard
    AP_GROUPINFO("RATE_TYPE", 1, AP_FPRates, type, 0),

    // @Param: RLL_CTR
    // @DisplayName: Roll center sensitivity
    // @Description: Betaflight Actual rates roll center sensitivity: the roll rate per unit of stick deflection around center. Betaflight's rc_rate value times 10.
    // @Units: deg/s
    // @Range: 10 2000
    // @Increment: 10
    // @User: Standard
    AP_GROUPINFO("RLL_CTR", 2, AP_FPRates, axes[0].center_dps, AP_FPRATES_CENTER_DEFAULT),

    // @Param: RLL_MAX
    // @DisplayName: Roll max rate
    // @Description: Betaflight Actual rates roll rate at full stick. Betaflight's rate value times 10. Values below FP_RLL_CTR give a linear curve with slope FP_RLL_CTR.
    // @Units: deg/s
    // @Range: 10 2000
    // @Increment: 10
    // @User: Standard
    AP_GROUPINFO("RLL_MAX", 3, AP_FPRates, axes[0].max_dps, AP_FPRATES_MAX_DEFAULT),

    // @Param: RLL_EXPO
    // @DisplayName: Roll expo
    // @Description: Betaflight Actual rates roll expo. Betaflight's expo value divided by 100. 0 gives the softest center for the given center sensitivity, higher values keep the center flat for longer and push the rate increase towards the end of the stick.
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Standard
    AP_GROUPINFO("RLL_EXPO", 4, AP_FPRates, axes[0].expo, AP_FPRATES_EXPO_DEFAULT),

    // @Param: PIT_CTR
    // @DisplayName: Pitch center sensitivity
    // @Description: Betaflight Actual rates pitch center sensitivity: the pitch rate per unit of stick deflection around center. Betaflight's rc_rate value times 10.
    // @Units: deg/s
    // @Range: 10 2000
    // @Increment: 10
    // @User: Standard
    AP_GROUPINFO("PIT_CTR", 5, AP_FPRates, axes[1].center_dps, AP_FPRATES_CENTER_DEFAULT),

    // @Param: PIT_MAX
    // @DisplayName: Pitch max rate
    // @Description: Betaflight Actual rates pitch rate at full stick. Betaflight's rate value times 10. Values below FP_PIT_CTR give a linear curve with slope FP_PIT_CTR.
    // @Units: deg/s
    // @Range: 10 2000
    // @Increment: 10
    // @User: Standard
    AP_GROUPINFO("PIT_MAX", 6, AP_FPRates, axes[1].max_dps, AP_FPRATES_MAX_DEFAULT),

    // @Param: PIT_EXPO
    // @DisplayName: Pitch expo
    // @Description: Betaflight Actual rates pitch expo. Betaflight's expo value divided by 100.
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Standard
    AP_GROUPINFO("PIT_EXPO", 7, AP_FPRates, axes[1].expo, AP_FPRATES_EXPO_DEFAULT),

    // @Param: YAW_CTR
    // @DisplayName: Yaw center sensitivity
    // @Description: Betaflight Actual rates yaw center sensitivity: the yaw rate per unit of stick deflection around center. Betaflight's rc_rate value times 10.
    // @Units: deg/s
    // @Range: 10 2000
    // @Increment: 10
    // @User: Standard
    AP_GROUPINFO("YAW_CTR", 8, AP_FPRates, axes[2].center_dps, AP_FPRATES_CENTER_DEFAULT),

    // @Param: YAW_MAX
    // @DisplayName: Yaw max rate
    // @Description: Betaflight Actual rates yaw rate at full stick. Betaflight's rate value times 10. Values below FP_YAW_CTR give a linear curve with slope FP_YAW_CTR.
    // @Units: deg/s
    // @Range: 10 2000
    // @Increment: 10
    // @User: Standard
    AP_GROUPINFO("YAW_MAX", 9, AP_FPRates, axes[2].max_dps, AP_FPRATES_MAX_DEFAULT),

    // @Param: YAW_EXPO
    // @DisplayName: Yaw expo
    // @Description: Betaflight Actual rates yaw expo. Betaflight's expo value divided by 100.
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Standard
    AP_GROUPINFO("YAW_EXPO", 10, AP_FPRates, axes[2].expo, AP_FPRATES_EXPO_DEFAULT),

    // @Param: BOOT_RPT
    // @DisplayName: Full Pilot boot time report
    // @Description: When enabled the vehicle sends one STATUSTEXT after it first passes its pre-arm checks, while disarmed, giving the milliseconds from firmware start (bootloader time not included) until ready to arm and until init finished. Used to measure boot speed on the bench.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("BOOT_RPT", 11, AP_FPRates, boot_report, 0),

    AP_GROUPEND
};

AP_FPRates::AP_FPRates()
{
    AP_Param::setup_object_defaults(this, var_info);
}

float AP_FPRates::rate_dps(Axis axis, float stick_norm) const
{
    const AxisParams &p = axes[uint8_t(axis)];
    return fp_actual_rate_dps(stick_norm, p.center_dps.get(), p.max_dps.get(), p.expo.get());
}

float AP_FPRates::rate_rads(Axis axis, float stick_norm) const
{
    return radians(rate_dps(axis, stick_norm));
}
