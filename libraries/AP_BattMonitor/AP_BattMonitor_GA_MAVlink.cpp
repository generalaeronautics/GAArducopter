// Copyright (C) 2025 General Aeronautics Pvt. Ltd.
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.

#include <AP_HAL/AP_HAL.h>
#include <AP_Common/AP_Common.h>
#include <AP_Math/AP_Math.h>
#include "AP_BattMonitor.h"
#include "AP_BattMonitor_GA_MAVlink.h"
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL& hal;

/// Constructor
AP_BattMonitor_GA_MAVlink::AP_BattMonitor_GA_MAVlink(AP_BattMonitor &mon,
                                             AP_BattMonitor::BattMonitor_State &mon_state,
                                             AP_BattMonitor_Params &params) :
    AP_BattMonitor_Backend(mon, mon_state, params)
{
    // always healthy
    _state.healthy = true;
}

// read - read the voltage and current
void AP_BattMonitor_GA_MAVlink::read()
{
    // calculate time since last current read
    uint32_t tnow = AP_HAL::micros();
    float dt = tnow - _state.last_time_micros;

    // get voltage
    _state.voltage = batt_voltage;

    // read current
    if (has_current()) {
        // read current
        _state.current_amps = batt_current;
        _state.consumed_mah = batt_consumed_mah;

        // update total energy drawn since startup
        if (_state.last_time_micros != 0 && dt < 2000000.0f) {
            // .0002778 is 1/3600 (conversion to hours)
            float mah = _state.current_amps * dt * 0.0000002778f;
            _state.consumed_wh  += 0.001f * mah * _state.voltage;
        }

        // record time
        _state.last_time_micros = tnow;
    }

    static uint32_t last_warning_notified = 0;
    if ((tnow - batt_data_updated_time >= 10e6) && (tnow - last_warning_notified >= 30e6)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "No Battery state update from CC");
        gcs().send_error_code("0x1400", "No Battery state update from CC");
        last_warning_notified = tnow;
    }
}

/// return true if battery provides current info
bool AP_BattMonitor_GA_MAVlink::has_current() const
{
    return true;
}

void AP_BattMonitor_GA_MAVlink::handle_ga_mavlink_msg(int voltage, int current, int mah) 
{
    batt_voltage = voltage/10.;
    batt_current = current/10.;
    batt_consumed_mah = (int)mah;
    batt_data_updated_time = AP_HAL::micros();
}