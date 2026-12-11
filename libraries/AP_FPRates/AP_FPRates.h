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
  Full Pilot rate parameters (FP_ group).

  FP_RATE_TYPE selects how Acro turns stick input into a body rate
  request: 0 keeps ArduPilot's ACRO_RP_* / ACRO_Y_* behaviour (default,
  upstream unchanged), 1 uses Betaflight "Actual" rates with the per-axis
  center sensitivity, max rate and expo below.

  FP_BOOT_RPT enables a one-shot boot time STATUSTEXT (handled by the
  vehicle).
 */

#include <AP_Param/AP_Param.h>
#include "AP_FPRates_Math.h"

class AP_FPRates {
public:
    AP_FPRates();

    CLASS_NO_COPY(AP_FPRates);

    static const struct AP_Param::GroupInfo var_info[];

    enum class Type : uint8_t {
        ARDUPILOT = 0,
        BETAFLIGHT_ACTUAL = 1,
    };

    enum class Axis : uint8_t {
        ROLL = 0,
        PITCH = 1,
        YAW = 2,
    };

    // true when Betaflight Actual rates are selected
    bool actual_enabled() const { return Type(type.get()) == Type::BETAFLIGHT_ACTUAL; }

    // rate request in deg/s for a normalised stick input in [-1, 1]
    float rate_dps(Axis axis, float stick_norm) const;

    // same, in rad/s
    float rate_rads(Axis axis, float stick_norm) const;

    // true when the one-shot boot time STATUSTEXT is enabled (FP_BOOT_RPT)
    bool boot_report_enabled() const { return boot_report.get() != 0; }

private:
    AP_Int8 type;
    AP_Int8 boot_report;

    struct AxisParams {
        AP_Float center_dps;
        AP_Float max_dps;
        AP_Float expo;
    } axes[3];
};
