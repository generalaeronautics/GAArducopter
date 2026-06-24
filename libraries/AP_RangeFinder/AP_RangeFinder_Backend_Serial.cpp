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
// Modified by General Aeronautics Pvt. Ltd.
// Date: 2025-11-29


#include <AP_HAL/AP_HAL.h>
#include "AP_RangeFinder_Backend_Serial.h"
#include <AP_SerialManager/AP_SerialManager.h>

#include <ctype.h>

extern const AP_HAL::HAL& hal;

/*
   The constructor also initialises the rangefinder. Note that this
   constructor is not called until detect() returns true, so we
   already know that we should setup the rangefinder
*/
AP_RangeFinder_Backend_Serial::AP_RangeFinder_Backend_Serial(
    RangeFinder::RangeFinder_State &_state,
    AP_RangeFinder_Params &_params) :
    AP_RangeFinder_Backend(_state, _params)
{

}

void AP_RangeFinder_Backend_Serial::init_serial(uint8_t serial_instance)
{
    uart = AP::serialmanager().find_serial(AP_SerialManager::SerialProtocol_Rangefinder, serial_instance);
    if (uart != nullptr) {
        uart->begin(initial_baudrate(serial_instance), rx_bufsize(), tx_bufsize());
    }
}

uint32_t AP_RangeFinder_Backend_Serial::initial_baudrate(const uint8_t serial_instance) const
{
    return AP::serialmanager().find_baudrate(AP_SerialManager::SerialProtocol_Rangefinder, serial_instance);
}

/*
   detect if a Serial rangefinder is connected. We'll detect by simply
   checking for SerialManager configuration
*/
bool AP_RangeFinder_Backend_Serial::detect(uint8_t serial_instance)
{
    return AP::serialmanager().find_serial(AP_SerialManager::SerialProtocol_Rangefinder, serial_instance) != nullptr;
}


/*
   update the state of the sensor
*/
void AP_RangeFinder_Backend_Serial::update(void)
{
    uint32_t tnow = AP_HAL::millis();

    if (get_reading(state.distance_cm)) {
        // update range_valid state based on distance measured
        state.last_reading_ms = tnow;
        update_status();
    } else if (tnow - state.last_reading_ms > read_timeout_ms()) {
        set_status(RangeFinder::Status::NoData);

        static uint32_t last_notified_time = 0;
        if ((tnow - state.last_reading_ms) >= 10000 && (tnow - last_notified_time) >= 300000 && 
            (hal.util->get_soft_armed() && (tnow - hal.util->get_last_armed_change()) > 30000)) {
            gcs().send_text(MAV_SEVERITY_WARNING, "RangeFinder: timeout %u sec", (uint16_t)((tnow - state.last_reading_ms)/1000));
            gcs().send_error_code("0x1205", "RangeFinder: timeout %u sec", (uint16_t)((tnow - state.last_reading_ms)/1000));
            last_notified_time = tnow;
        }
    }
}
