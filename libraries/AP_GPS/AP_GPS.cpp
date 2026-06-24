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
// Date: 2026-05-05

#include "AP_GPS.h"

#include <AP_Common/AP_Common.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_Notify/AP_Notify.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_RTC/AP_RTC.h>
#include <AP_Arming/AP_Arming.h>
#include <climits>

#include "AP_GPS_NOVA.h"
#include "AP_GPS_ERB.h"
#include "AP_GPS_GSOF.h"
#include "AP_GPS_MTK.h"
#include "AP_GPS_MTK19.h"
#include "AP_GPS_NMEA.h"
#include "AP_GPS_SBF.h"
#include "AP_GPS_SBP.h"
#include "AP_GPS_SBP2.h"
#include "AP_GPS_SIRF.h"
#include "AP_GPS_UBLOX.h"
#include "AP_GPS_MAV.h"
#include "AP_GPS_MSP.h"
#include "AP_GPS_ExternalAHRS.h"
#include "GPS_Backend.h"

#if HAL_ENABLE_LIBUAVCAN_DRIVERS
#include <AP_CANManager/AP_CANManager.h>
#include <AP_UAVCAN/AP_UAVCAN.h>
#include "AP_GPS_UAVCAN.h"
#endif

#include <AP_AHRS/AP_AHRS.h>
#include <AP_Logger/AP_Logger.h>

#define GPS_RTK_INJECT_TO_ALL 127
#ifndef GPS_MAX_RATE_MS
#define GPS_MAX_RATE_MS 200 // maximum value of rate_ms (i.e. slowest update rate) is 5hz or 200ms
#endif
#define GPS_BAUD_TIME_MS 1200
#define GPS_TIMEOUT_MS 4000u
#define GPS_NO_DRIVER_FALLBACK_TIMEOUT_MS 200000

// defines used to specify the mask position for use of different accuracy metrics in the blending algorithm
#define BLEND_MASK_USE_HPOS_ACC     1
#define BLEND_MASK_USE_VPOS_ACC     2
#define BLEND_MASK_USE_SPD_ACC      4
#define BLEND_COUNTER_FAILURE_INCREMENT 10

#ifndef HAL_GPS_COM_PORT_DEFAULT
#define HAL_GPS_COM_PORT_DEFAULT 1
#endif

extern const AP_HAL::HAL &hal;

// baudrates to try to detect GPSes with
const uint32_t AP_GPS::_baudrates[] = {9600U, 115200U, 4800U, 19200U, 38400U, 57600U, 230400U, 460800U};

// initialisation blobs to send to the GPS to try to get it into the
// right mode
const char AP_GPS::_initialisation_blob[] = UBLOX_SET_BINARY_230400 MTK_SET_BINARY SIRF_SET_BINARY;

AP_GPS *AP_GPS::_singleton;

// table of user settable parameters
const AP_Param::GroupInfo AP_GPS::var_info[] = {
    // @Param: _TYPE
    // @DisplayName: 1st GPS type
    // @Description: GPS type of 1st GPS
    // @Values: 0:None,1:AUTO,2:uBlox,3:MTK,4:MTK19,5:NMEA,6:SiRF,7:HIL,8:SwiftNav,9:UAVCAN,10:SBF,11:GSOF,13:ERB,14:MAV,15:NOVA,16:HemisphereNMEA,17:uBlox-MovingBaseline-Base,18:uBlox-MovingBaseline-Rover,19:MSP,20:AllyStar,21:ExternalAHRS
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("_TYPE",    0, AP_GPS, _type[0], HAL_GPS_TYPE_DEFAULT),

#if GPS_MAX_RECEIVERS > 1
    // @Param: _TYPE2
    // @DisplayName: 2nd GPS type
    // @Description: GPS type of 2nd GPS
    // @Values: 0:None,1:AUTO,2:uBlox,3:MTK,4:MTK19,5:NMEA,6:SiRF,7:HIL,8:SwiftNav,9:UAVCAN,10:SBF,11:GSOF,13:ERB,14:MAV,15:NOVA,16:HemisphereNMEA,17:uBlox-MovingBaseline-Base,18:uBlox-MovingBaseline-Rover,19:MSP,20:AllyStar,21:ExternalAHRS
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("_TYPE2",   1, AP_GPS, _type[1], 0),
#endif

    // @Param: _NAVFILTER
    // @DisplayName: Navigation filter setting
    // @Description: Navigation filter engine setting
    // @Values: 0:Portable,2:Stationary,3:Pedestrian,4:Automotive,5:Sea,6:Airborne1G,7:Airborne2G,8:Airborne4G
    // @User: Advanced
    AP_GROUPINFO("_NAVFILTER", 2, AP_GPS, _navfilter, GPS_ENGINE_AIRBORNE_4G),

#if GPS_MAX_RECEIVERS > 1
    // @Param: _AUTO_SWITCH
    // @DisplayName: Automatic Switchover Setting
    // @Description: Automatic switchover to GPS reporting best lock, 1:UseBest selects the GPS with highest status, if both are equal the GPS with highest satellite count is used 4:Use primary if 3D fix or better, will revert to 'UseBest' behaviour if 3D fix is lost on primary
    // @Values: 0:Use primary, 1:UseBest, 2:Blend, 4:Use primary if 3D fix or better
    // @User: Advanced
    AP_GROUPINFO("_AUTO_SWITCH", 3, AP_GPS, _auto_switch, (int8_t)GPSAutoSwitch::USE_BEST),
#endif

    // @Param: _MIN_DGPS
    // @DisplayName: Minimum Lock Type Accepted for DGPS
    // @Description: Sets the minimum type of differential GPS corrections required before allowing to switch into DGPS mode.
    // @Values: 0:Any,50:FloatRTK,100:IntegerRTK
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("_MIN_DGPS", 4, AP_GPS, _min_dgps, 100),

    // @Param: _SBAS_MODE
    // @DisplayName: SBAS Mode
    // @Description: This sets the SBAS (satellite based augmentation system) mode if available on this GPS. If set to 2 then the SBAS mode is not changed in the GPS. Otherwise the GPS will be reconfigured to enable/disable SBAS. Disabling SBAS may be worthwhile in some parts of the world where an SBAS signal is available but the baseline is too long to be useful.
    // @Values: 0:Disabled,1:Enabled,2:NoChange
    // @User: Advanced
    AP_GROUPINFO("_SBAS_MODE", 5, AP_GPS, _sbas_mode, 2),

    // @Param: _MIN_ELEV
    // @DisplayName: Minimum elevation
    // @Description: This sets the minimum elevation of satellites above the horizon for them to be used for navigation. Setting this to -100 leaves the minimum elevation set to the GPS modules default.
    // @Range: -100 90
    // @Units: deg
    // @User: Advanced
    AP_GROUPINFO("_MIN_ELEV", 6, AP_GPS, _min_elevation, -100),

    // @Param: _INJECT_TO
    // @DisplayName: Destination for GPS_INJECT_DATA MAVLink packets
    // @Description: The GGS can send raw serial packets to inject data to multiple GPSes.
    // @Values: 0:send to first GPS,1:send to 2nd GPS,127:send to all
    // @User: Advanced
    AP_GROUPINFO("_INJECT_TO",   7, AP_GPS, _inject_to, GPS_RTK_INJECT_TO_ALL),

    // @Param: _SBP_LOGMASK
    // @DisplayName: Swift Binary Protocol Logging Mask
    // @Description: Masked with the SBP msg_type field to determine whether SBR1/SBR2 data is logged
    // @Values: 0:None (0x0000),-1:All (0xFFFF),-256:External only (0xFF00)
    // @User: Advanced
    AP_GROUPINFO("_SBP_LOGMASK", 8, AP_GPS, _sbp_logmask, -256),

    // @Param: _RAW_DATA
    // @DisplayName: Raw data logging
    // @Description: Handles logging raw data; on uBlox chips that support raw data this will log RXM messages into logger; on Septentrio this will log on the equipment's SD card and when set to 2, the autopilot will try to stop logging after disarming and restart after arming
    // @Values: 0:Ignore,1:Always log,2:Stop logging when disarmed (SBF only),5:Only log every five samples (uBlox only)
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("_RAW_DATA", 9, AP_GPS, _raw_data, 0),

    // @Param: _GNSS_MODE
    // @DisplayName: GNSS system configuration
    // @Description: Bitmask for what GNSS system to use on the first GPS (all unchecked or zero to leave GPS as configured)
    // @Bitmask: 0:GPS,1:SBAS,2:Galileo,3:Beidou,4:IMES,5:QZSS,6:GLONASS
    // @User: Advanced
    AP_GROUPINFO("_GNSS_MODE", 10, AP_GPS, _gnss_mode[0], 0),

    // @Param: _SAVE_CFG
    // @DisplayName: Save GPS configuration
    // @Description: Determines whether the configuration for this GPS should be written to non-volatile memory on the GPS. Currently working for UBlox 6 series and above.
    // @Values: 0:Do not save config,1:Save config,2:Save only when needed
    // @User: Advanced
    AP_GROUPINFO("_SAVE_CFG", 11, AP_GPS, _save_config, 2),

#if GPS_MAX_RECEIVERS > 1
    // @Param: _GNSS_MODE2
    // @DisplayName: GNSS system configuration
    // @Description: Bitmask for what GNSS system to use on the second GPS (all unchecked or zero to leave GPS as configured)
    // @Bitmask: 0:GPS,1:SBAS,2:Galileo,3:Beidou,4:IMES,5:QZSS,6:GLONASS
    // @User: Advanced
    AP_GROUPINFO("_GNSS_MODE2", 12, AP_GPS, _gnss_mode[1], 0),
#endif

    // @Param: _AUTO_CONFIG
    // @DisplayName: Automatic GPS configuration
    // @Description: Controls if the autopilot should automatically configure the GPS based on the parameters and default settings
    // @Values: 0:Disables automatic configuration,1:Enable automatic configuration
    // @User: Advanced
    AP_GROUPINFO("_AUTO_CONFIG", 13, AP_GPS, _auto_config, 1),

    // @Param: _RATE_MS
    // @DisplayName: GPS update rate in milliseconds
    // @Description: Controls how often the GPS should provide a position update. Lowering below 5Hz(default) is not allowed. Raising the rate above 5Hz usually provides little benefit and for some GPS (eg Ublox M9N) can severely impact performance.
    // @Units: ms
    // @Values: 100:10Hz,125:8Hz,200:5Hz
    // @Range: 50 200
    // @User: Advanced
    AP_GROUPINFO("_RATE_MS", 14, AP_GPS, _rate_ms[0], 200),

#if GPS_MAX_RECEIVERS > 1
    // @Param: _RATE_MS2
    // @DisplayName: GPS 2 update rate in milliseconds
    // @Description: Controls how often the GPS should provide a position update. Lowering below 5Hz(default) is not allowed. Raising the rate above 5Hz usually provides little benefit and for some GPS (eg Ublox M9N) can severely impact performance.
    // @Units: ms
    // @Values: 100:10Hz,125:8Hz,200:5Hz
    // @Range: 50 200
    // @User: Advanced
    AP_GROUPINFO("_RATE_MS2", 15, AP_GPS, _rate_ms[1], 200),
#endif

    // @Param: _POS1_X
    // @DisplayName: Antenna X position offset
    // @Description: X position of the first GPS antenna in body frame. Positive X is forward of the origin. Use antenna phase centroid location if provided by the manufacturer.
    // @Units: m
    // @Range: -5 5
    // @Increment: 0.01
    // @User: Advanced

    // @Param: _POS1_Y
    // @DisplayName: Antenna Y position offset
    // @Description: Y position of the first GPS antenna in body frame. Positive Y is to the right of the origin. Use antenna phase centroid location if provided by the manufacturer.
    // @Units: m
    // @Range: -5 5
    // @Increment: 0.01
    // @User: Advanced

    // @Param: _POS1_Z
    // @DisplayName: Antenna Z position offset
    // @Description: Z position of the first GPS antenna in body frame. Positive Z is down from the origin. Use antenna phase centroid location if provided by the manufacturer.
    // @Units: m
    // @Range: -5 5
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("_POS1", 16, AP_GPS, _antenna_offset[0], 0.0f),

#if GPS_MAX_RECEIVERS > 1
    // @Param: _POS2_X
    // @DisplayName: Antenna X position offset
    // @Description: X position of the second GPS antenna in body frame. Positive X is forward of the origin. Use antenna phase centroid location if provided by the manufacturer.
    // @Units: m
    // @Range: -5 5
    // @Increment: 0.01
    // @User: Advanced

    // @Param: _POS2_Y
    // @DisplayName: Antenna Y position offset
    // @Description: Y position of the second GPS antenna in body frame. Positive Y is to the right of the origin. Use antenna phase centroid location if provided by the manufacturer.
    // @Units: m
    // @Range: -5 5
    // @Increment: 0.01
    // @User: Advanced

    // @Param: _POS2_Z
    // @DisplayName: Antenna Z position offset
    // @Description: Z position of the second GPS antenna in body frame. Positive Z is down from the origin. Use antenna phase centroid location if provided by the manufacturer.
    // @Units: m
    // @Range: -5 5
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("_POS2", 17, AP_GPS, _antenna_offset[1], 0.0f),
#endif

    // @Param: _DELAY_MS
    // @DisplayName: GPS delay in milliseconds
    // @Description: Controls the amount of GPS  measurement delay that the autopilot compensates for. Set to zero to use the default delay for the detected GPS type.
    // @Units: ms
    // @Range: 0 250
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("_DELAY_MS", 18, AP_GPS, _delay_ms[0], 0),

#if GPS_MAX_RECEIVERS > 1
    // @Param: _DELAY_MS2
    // @DisplayName: GPS 2 delay in milliseconds
    // @Description: Controls the amount of GPS  measurement delay that the autopilot compensates for. Set to zero to use the default delay for the detected GPS type.
    // @Units: ms
    // @Range: 0 250
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("_DELAY_MS2", 19, AP_GPS, _delay_ms[1], 0),
#endif

#if defined(GPS_BLENDED_INSTANCE)
    // @Param: _BLEND_MASK
    // @DisplayName: Multi GPS Blending Mask
    // @Description: Determines which of the accuracy measures Horizontal position, Vertical Position and Speed are used to calculate the weighting on each GPS receiver when soft switching has been selected by setting GPS_AUTO_SWITCH to 2(Blend)
    // @Bitmask: 0:Horiz Pos,1:Vert Pos,2:Speed
    // @User: Advanced
    AP_GROUPINFO("_BLEND_MASK", 20, AP_GPS, _blend_mask, 5),

    // @Param: _BLEND_TC
    // @DisplayName: Blending time constant
    // @Description: Controls the slowest time constant applied to the calculation of GPS position and height offsets used to adjust different GPS receivers for steady state position differences.
    // @Units: s
    // @Range: 5.0 30.0
    // @User: Advanced
    AP_GROUPINFO("_BLEND_TC", 21, AP_GPS, _blend_tc, 10.0f),
#endif

#if GPS_MOVING_BASELINE
    // @Param: _DRV_OPTIONS
    // @DisplayName: driver options
    // @Description: Additional backend specific options
    // @Bitmask: 0:Use UART2 for moving baseline on ublox,1:Use base station for GPS yaw on SBF,2:Use baudrate 115200
    // @User: Advanced
    AP_GROUPINFO("_DRV_OPTIONS", 22, AP_GPS, _driver_options, 0),
#endif

    // @Param: _COM_PORT
    // @DisplayName: GPS physical COM port
    // @Description: The physical COM port on the connected device, currently only applies to SBF GPS
    // @Range: 0 10
    // @Increment: 1
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("_COM_PORT", 23, AP_GPS, _com_port[0], HAL_GPS_COM_PORT_DEFAULT),

#if GPS_MAX_RECEIVERS > 1
    // @Param: _COM_PORT2
    // @DisplayName: GPS physical COM port
    // @Description: The physical COM port on the connected device, currently only applies to SBF GPS
    // @Range: 0 10
    // @Increment: 1
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("_COM_PORT2", 24, AP_GPS, _com_port[1], HAL_GPS_COM_PORT_DEFAULT),
#endif

#if GPS_MOVING_BASELINE

    // @Group: _MB1_
    // @Path: MovingBase.cpp
    AP_SUBGROUPINFO(mb_params[0], "_MB1_", 25, AP_GPS, MovingBase),

#if GPS_MAX_RECEIVERS > 1
    // @Group: _MB2_
    // @Path: MovingBase.cpp
    AP_SUBGROUPINFO(mb_params[1], "_MB2_", 26, AP_GPS, MovingBase),
#endif // GPS_MAX_RECEIVERS > 1

#endif // GPS_MOVING_BASELINE

#if GPS_MAX_RECEIVERS > 1
    // @Param: _PRIMARY
    // @DisplayName: Primary GPS
    // @Description: This GPS will be used when GPS_AUTO_SWITCH is 0 and used preferentially with GPS_AUTO_SWITCH = 4.
    // @Increment: 1
    // @Values: 0:FirstGPS, 1:SecondGPS
    // @User: Advanced
    AP_GROUPINFO("_PRIMARY", 27, AP_GPS, _primary, 0),
#endif

#if GPS_MAX_RECEIVERS > 1 && HAL_ENABLE_LIBUAVCAN_DRIVERS
    // @Param: _CAN_NODEID1
    // @DisplayName: GPS Node ID 1
    // @Description: GPS Node id for discovered first.
    // @ReadOnly: True
    // @User: Advanced
    AP_GROUPINFO("_CAN_NODEID1", 28, AP_GPS, _node_id[0], 0),

    // @Param: _CAN_NODEID2
    // @DisplayName: GPS Node ID 2
    // @Description: GPS Node id for discovered second.
    // @ReadOnly: True
    // @User: Advanced
    AP_GROUPINFO("_CAN_NODEID2", 29, AP_GPS, _node_id[1], 0),

    // @Param: 1_CAN_OVRIDE
    // @DisplayName: First UAVCAN GPS NODE ID
    // @Description: GPS Node id for first GPS. If 0 the gps will be automatically selected on first come basis.
    // @User: Advanced
    AP_GROUPINFO("1_CAN_OVRIDE", 30, AP_GPS, _override_node_id[0], 0),

    // @Param: 2_CAN_OVRIDE
    // @DisplayName: Second UAVCAN GPS NODE ID
    // @Description: GPS Node id for second GPS. If 0 the gps will be automatically selected on first come basis.
    // @User: Advanced
    AP_GROUPINFO("2_CAN_OVRIDE", 31, AP_GPS, _override_node_id[1], 0),
#endif

    // @Param: _MSG_TIMEOUT
    // @DisplayName: NMEA-GPS message timeout duration (seconds)
    // @Description: If the GPS messages come redundant for this duration, then a message timeout warning is sent. Does not affect any functionality.
    // @Increment: 0.1
    // @Values: 0.5 to 10 seconds
    // @User: Advanced
    AP_GROUPINFO("_MSG_TIMEOUT", 32, AP_GPS, _gps_msg_timeout_sec, 1),

    // @Param: _MSG_TMOUT_FS
    // @DisplayName: NMEA-GPS message timeout duration for failsafe (seconds)
    // @Description: If the GPS messages come redundant for this duration and not switched to AltHold, then triggers Land mode (NoGPS) after this duration since redundancy detection.
    // @Increment: 0.1
    // @Values: 5 to 20 seconds; 0 to disable
    // @User: Advanced
    AP_GROUPINFO("_MSG_TMOUT_FS", 33, AP_GPS, _fs_gps_msg_timeout_sec, 10),

    // @Param: _STAT_TMOUT_FS
    // @DisplayName: NMEA-GPS status timeout duration for failsafe (seconds)
    // @Description: If the GPS status decreases from 5 and stays less than 5 for this duration, then Failsafe (RTL) gets triggered.
    // @Increment: 0.1
    // @Values: 10 to 60 seconds; 0 to disable
    // @User: Advanced
    AP_GROUPINFO("_STA_TMOUT_FS", 34, AP_GPS, _fs_gps_status_timeout_sec, 30),

    // @Param: _RAW_LOGS_EN
    // @DisplayName: Enable logging GPS raw messages to file
    // @Description: When set, GPS raw messages are logged to a txt/log file
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("_RAW_LOGS_EN", 35, AP_GPS, _log_raw_gps_msg, 0),

    // @Param: _YAWE_EKF_ARM
    // @DisplayName: Heading bias allowed between the ATT & GPS heading during pre-arm
    // @Description: When set, i.e. _prearm_yaw_error >= 0, allows heading difference of set value between the ATT & GPS heading during pre-arm check
    // @Values: -1:Disabled, >= 0:Enabled, where range is [0, 15]
    // @User: Advanced
    AP_GROUPINFO("_YAWE_EKF_ARM", 36, AP_GPS, _prearm_yaw_error, 3),

    // @Param: _BD992_MSG_EN
    // @DisplayName: Enable BD992 GPS type messages
    // @Description: When set, i.e. _enable_bd992_messages > 0, allows RAWDATA request and other BD992-specific responses processing
    // @Values: 0:BD992 messages disabled (so uses only HDT); 1:BD992 messages enabled & only HDT is used; 2:BD992 messages enabled & GSOF-ATT until EKF initialization, after that only HDT; 3:BD992 messages enabled & only GSOF-ATT is used
    // @User: Advanced
    AP_GROUPINFO("_BD992_MSG_EN", 37, AP_GPS, _enable_bd992_messages, 0),

    // @Param: _YAW_OFFSET
    // @DisplayName: GPS Yaw offset with respect to Flight forward direction
    // @Description: This is the offset in the computed yaw by GNSS module with respect to flight forward direction. This offset is because of the flight forward vector's angle offset wrt two-antenna vector.
    // @Increment: 1
    // @Values: 0 to +/-180 deg; 0 to disable
    // @User: Advanced
    AP_GROUPINFO("_YAW_OFFSET", 38, AP_GPS, _gnss_heading_offset, 0),

    // @Param: _YAWE_CMP_ARM
    // @DisplayName: Heading bias allowed between the Compass & GNSS heading during pre-arm
    // @Description: When set, i.e. _prearm_comp_yaw_error >= 0, allows heading difference of set value between the Compass & GNSS heading during pre-arm check
    // @Values: -1:Disabled, >= 0:Enabled, where range is [0, 35]
    // @User: Advanced
    AP_GROUPINFO("_YAWE_CMP_ARM", 39, AP_GPS, _prearm_comp_yaw_error, 20),

    // @Param: _BFB_MODE
    // @DisplayName: GPS-Baro altitude fallback mode
    // @Description: Controls GPS altitude fallback behavior when GPS altitude glitches are detected. Mode 0=Disabled. Mode 1=Full recovery enabled (both altitude and position glitch recovery). Mode 2=Altitude recovery only (position glitch triggers permanent ALTHOLD).
    // @Values: 0:Disabled, 1:Full Recovery, 2:Altitude Recovery Only
    // @User: Advanced
    // @RebootRequired: False
    AP_GROUPINFO("_BFB_MODE", 40, AP_GPS, _baro_fallback_mode, 2),

    // @Param: _BFB_RAT_THR
    // @DisplayName: GPS altitude change rate threshold
    // @Description: Maximum allowed GPS altitude change rate in cm/s before triggering fallback mode
    // @Units: cm/s
    // @Range: 100 1000
    // @Increment: 50
    // @User: Advanced
    AP_GROUPINFO("_BFB_RAT_THR", 41, AP_GPS, _baro_fallback_threshold, 450),

    // @Param: _BFB_EXT_THR
    // @DisplayName: GPS altitude recovery threshold
    // @Description: GPS and barometer altitude difference threshold for exiting fallback mode
    // @Units: cm
    // @Range: 50 500
    // @Increment: 10
    // @User: Advanced
    AP_GROUPINFO("_BFB_EXT_THR", 42, AP_GPS, _baro_fallback_exit_threshold, 150),

    // @Param: _BFB_REC_WAIT
    // @DisplayName: Maximum altitude glitch recovery time
    // @Description: Maximum time allowed for altitude glitch recovery. If > 0, ALTHOLD mode is triggered after this timeout and recovery must complete within this period. If =0, then no timeout (fallback recovery possible anytime) and ALTHOLD mode is never-triggered at all.
    // @Units: s
    // @Range: 0 300
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("_BFB_REC_WAIT", 43, AP_GPS, _baro_fallback_recovery_max_wait, 10),

    // @Param: _BFB_GUI_WAIT
    // @DisplayName: GUIDED mode switch delay for altitude glitch
    // @Description: Delay before switching to GUIDED mode after altitude glitch fallback starts. If > 0, switches to GUIDED after this delay. If = 0, no GUIDED mode switch (silent fallback).
    // @Units: s
    // @Range: 0 5
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("_BFB_GUI_WAIT", 44, AP_GPS, _baro_fallback_guided_delay, 1.0f),

    // @Param: _BFB_EXT_PER
    // @DisplayName: Exit condition persistence time
    // @Description: Time GPS altitude must remain stable before exiting fallback mode
    // @Units: s
    // @Range: 1 15
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("_BFB_EXT_PER", 45, AP_GPS, _baro_fallback_persistence, 3.0f),

    // @Param: _BFB_DBCE
    // @DisplayName: Re-entry debounce time
    // @Description: Minimum time between fallback mode exit and re-entry
    // @Units: s
    // @Range: 1 10
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("_BFB_DBCE", 46, AP_GPS, _baro_fallback_debounce, 3.0f),

    // @Param: _BFB_PRAT_THR
    // @DisplayName: GPS position change rate threshold
    // @Description: Maximum allowed GPS position change rate in cm/s before triggering ALTHOLD mode
    // @Units: cm/s
    // @Range: 100 3000
    // @Increment: 50
    // @User: Advanced
    AP_GROUPINFO("_BFB_PRAT_THR", 47, AP_GPS, _baro_fallback_pos_rate_threshold, 1600),

    // @Param: _BFB_EXT_RTHR
    // @DisplayName: GPS altitude recovery rate threshold
    // @Description: GPS and barometer altitude rate difference threshold for exiting fallback mode, to check for alt-cycles/oscillation in GPS Alt
    // @Units: cm/s
    // @Range: 200 1500
    // @Increment: 10
    // @User: Advanced
    AP_GROUPINFO("_BFB_EXT_RTHR", 48, AP_GPS, _baro_fallback_exit_rate_threshold, 700),

    // @Param: _BFB_FILT_ALP
    // @DisplayName: Baro fallback filter alpha for baro data
    // @Description: Exponential smoothing filter alpha value for barometer altitude data (0=no filtering, 1=no smoothing)
    // @Units: 
    // @Range: 0 1
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("_BFB_FIL_ALP", 49, AP_GPS, _baro_alpha, 0.4f),

    // @Param: _BFB_PWR_TOUT
    // @DisplayName: GPS power failure timeout
    // @Description: Time in milliseconds with no GPS data before triggering a power-loss glitch and entering baro fallback. Lower values react faster but may cause false triggers on brief interruptions.
    // @Units: ms
    // @Range: 100 5000
    // @Increment: 100
    // @User: Advanced
    AP_GROUPINFO("_BFB_PWR_TOUT", 50, AP_GPS, _baro_fallback_pwr_timeout, 1500),

    AP_GROUPEND
};

// constructor
AP_GPS::AP_GPS()
{
    static_assert((sizeof(_initialisation_blob) * (CHAR_BIT + 2)) < (4800 * GPS_BAUD_TIME_MS * 1e-3),
                    "GPS initilisation blob is too large to be completely sent before the baud rate changes");

    AP_Param::setup_object_defaults(this, var_info);

    if (_singleton != nullptr) {
        AP_HAL::panic("AP_GPS must be singleton");
    }

    for (uint8_t i = 0; i < GPS_MAX_RECEIVERS; i++) {
        // Explicitly zero PreservedFallbackState instead of memset (avoids non-trivial type warning)
        preserved_fallback[i].instance_type = GPS_TYPE_NONE;
        preserved_fallback[i].was_in_fallback = false;
        preserved_fallback[i].baro_gps_offset = 0;
        preserved_fallback[i].fallback_alt = 0;
        preserved_fallback[i].glitch_type = 0;
        preserved_fallback[i].previous_flight_mode = 0;
        preserved_fallback[i].should_restore_mode = false;
        preserved_fallback[i].fallback_start_ms = 0;
        preserved_fallback[i].failsafe_triggered = false;
        preserved_fallback[i].preserved_at_ms = 0;
        _gps_fallback_enabled[i] = false;
    }

    _singleton = this;
}

// return true if a specific type of GPS uses a UART
bool AP_GPS::needs_uart(GPS_Type type) const
{
    switch (type) {
    case GPS_TYPE_NONE:
    case GPS_TYPE_HIL:
    case GPS_TYPE_UAVCAN:
    case GPS_TYPE_MAV:
    case GPS_TYPE_MSP:
    case GPS_TYPE_EXTERNAL_AHRS:
        return false;
    default:
        break;
    }
    return true;
}

/// Startup initialisation.
void AP_GPS::init(const AP_SerialManager& serial_manager)
{
    // Set new primary param based on old auto_switch use second option
    if ((_auto_switch.get() == 3) && !_primary.configured()) {
        _primary.set_and_save(1);
        _auto_switch.set_and_save(0);
    }

    // search for serial ports with gps protocol
    uint8_t uart_idx = 0;
    for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
        if (needs_uart((GPS_Type)_type[i].get())) {
            _port[i] = serial_manager.find_serial(AP_SerialManager::SerialProtocol_GPS, uart_idx);
            uart_idx++;
        }
    }
    _last_instance_swap_ms = 0;

    // Initialise class variables used to do GPS blending
    _omega_lpf = 1.0f / constrain_float(_blend_tc, 5.0f, 30.0f);

    // prep the state instance fields
    for (uint8_t i = 0; i < GPS_MAX_INSTANCES; i++) {
        state[i].instance = i;
    }

    // sanity check update rate
    for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
        if (_rate_ms[i] <= 0 || _rate_ms[i] > GPS_MAX_RATE_MS) {
            _rate_ms[i] = GPS_MAX_RATE_MS;
        }
    }
}

// return number of active GPS sensors. Note that if the first GPS
// is not present but the 2nd is then we return 2. Note that a blended
// GPS solution is treated as an additional sensor.
uint8_t AP_GPS::num_sensors(void) const
{
    if (!_output_is_blended) {
        return num_instances;
    } else {
        return num_instances+1;
    }
}

bool AP_GPS::speed_accuracy(uint8_t instance, float &sacc) const
{
    if (state[instance].have_speed_accuracy) {
        sacc = state[instance].speed_accuracy;
        return true;
    }
    return false;
}

bool AP_GPS::horizontal_accuracy(uint8_t instance, float &hacc) const
{
    if (state[instance].have_horizontal_accuracy) {
        hacc = state[instance].horizontal_accuracy;
        return true;
    }
    return false;
}

bool AP_GPS::vertical_accuracy(uint8_t instance, float &vacc) const
{
    if (state[instance].have_vertical_accuracy) {
        vacc = state[instance].vertical_accuracy;
        return true;
    }
    return false;
}


/**
   convert GPS week and milliseconds to unix epoch in milliseconds
 */
uint64_t AP_GPS::time_epoch_convert(uint16_t gps_week, uint32_t gps_ms)
{
    uint64_t fix_time_ms = UNIX_OFFSET_MSEC + gps_week * AP_MSEC_PER_WEEK + gps_ms;
    return fix_time_ms;
}

/**
   calculate current time since the unix epoch in microseconds
 */
uint64_t AP_GPS::time_epoch_usec(uint8_t instance) const
{
    const GPS_State &istate = state[instance];
    if (istate.last_gps_time_ms == 0 || istate.time_week == 0) {
        return 0;
    }
    uint64_t fix_time_ms = time_epoch_convert(istate.time_week, istate.time_week_ms);
    // add in the milliseconds since the last fix
    return (fix_time_ms + (AP_HAL::millis() - istate.last_gps_time_ms)) * 1000ULL;
}

/*
  send some more initialisation string bytes if there is room in the
  UART transmit buffer
 */
void AP_GPS::send_blob_start(uint8_t instance, const char *_blob, uint16_t size)
{
    initblob_state[instance].blob = _blob;
    initblob_state[instance].remaining = size;
}

/*
  send some more initialisation string bytes if there is room in the
  UART transmit buffer
 */
void AP_GPS::send_blob_update(uint8_t instance)
{
    // exit immediately if no uart for this instance
    if (_port[instance] == nullptr) {
        return;
    }

    // see if we can write some more of the initialisation blob
    if (initblob_state[instance].remaining > 0) {
        int16_t space = _port[instance]->txspace();
        if (space > (int16_t)initblob_state[instance].remaining) {
            space = initblob_state[instance].remaining;
        }
        while (space > 0) {
            _port[instance]->write(*initblob_state[instance].blob);
            initblob_state[instance].blob++;
            space--;
            initblob_state[instance].remaining--;
        }
    }
}

/*
  run detection step for one GPS instance. If this finds a GPS then it
  will fill in drivers[instance] and change state[instance].status
  from NO_GPS to NO_FIX.
 */
void AP_GPS::detect_instance(uint8_t instance)
{
    AP_GPS_Backend *new_gps = nullptr;
    struct detect_state *dstate = &detect_state[instance];
    const uint32_t now = AP_HAL::millis();

    state[instance].status = NO_GPS;
    state[instance].hdop = GPS_UNKNOWN_DOP;
    state[instance].vdop = GPS_UNKNOWN_DOP;

    switch (_type[instance]) {
    // user has to explicitly set the MAV type, do not use AUTO
    // do not try to detect the MAV type, assume it's there
    case GPS_TYPE_MAV:
#ifndef HAL_BUILD_AP_PERIPH
        dstate->auto_detected_baud = false; // specified, not detected
        new_gps = new AP_GPS_MAV(*this, state[instance], nullptr);
        goto found_gps;
#endif
        break;

    // user has to explicitly set the UAVCAN type, do not use AUTO
    case GPS_TYPE_UAVCAN:
#if HAL_ENABLE_LIBUAVCAN_DRIVERS
        dstate->auto_detected_baud = false; // specified, not detected
        new_gps = AP_GPS_UAVCAN::probe(*this, state[instance]);
        goto found_gps;
#endif
        return; // We don't do anything here if UAVCAN is not supported
#if HAL_MSP_GPS_ENABLED
    case GPS_TYPE_MSP:
        dstate->auto_detected_baud = false; // specified, not detected
        new_gps = new AP_GPS_MSP(*this, state[instance], nullptr);
        goto found_gps;
#endif
#if HAL_EXTERNAL_AHRS_ENABLED
    case GPS_TYPE_EXTERNAL_AHRS:
        dstate->auto_detected_baud = false; // specified, not detected
        new_gps = new AP_GPS_ExternalAHRS(*this, state[instance], nullptr);
        goto found_gps;
#endif
    default:
        break;
    }

    if (_port[instance] == nullptr) {
        // UART not available
        return;
    }

    // all remaining drivers automatically cycle through baud rates to detect
    // the correct baud rate, and should have the selected baud broadcast
    dstate->auto_detected_baud = true;

    // don't build the less common GPS drivers on F1 AP_Periph
#if !defined(HAL_BUILD_AP_PERIPH) || !defined(STM32F1)
    switch (_type[instance]) {
    // by default the sbf/trimble gps outputs no data on its port, until configured.
    case GPS_TYPE_SBF:
        new_gps = new AP_GPS_SBF(*this, state[instance], _port[instance]);
        break;

    case GPS_TYPE_GSOF:
        new_gps = new AP_GPS_GSOF(*this, state[instance], _port[instance]);
        break;

    case GPS_TYPE_NOVA:
        new_gps = new AP_GPS_NOVA(*this, state[instance], _port[instance]);
        break;

    default:
        break;
    }
#endif // HAL_BUILD_AP_PERIPH

    if (now - dstate->last_baud_change_ms > GPS_BAUD_TIME_MS) {
        // try the next baud rate
        // incrementing like this will skip the first element in array of bauds
        // this is okay, and relied upon
        dstate->current_baud++;
        if (dstate->current_baud == ARRAY_SIZE(_baudrates)) {
            dstate->current_baud = 0;
        }
        uint32_t baudrate = _baudrates[dstate->current_baud];
        _port[instance]->begin(baudrate);
        _port[instance]->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_DISABLE);
        dstate->last_baud_change_ms = now;

        if (_auto_config == GPS_AUTO_CONFIG_ENABLE && new_gps == nullptr) {
            if (_type[instance] == GPS_TYPE_HEMI) {
                send_blob_start(instance, AP_GPS_NMEA_HEMISPHERE_INIT_STRING, strlen(AP_GPS_NMEA_HEMISPHERE_INIT_STRING));
            } else if ((_type[instance] == GPS_TYPE_UBLOX_RTK_BASE ||
                        _type[instance] == GPS_TYPE_UBLOX_RTK_ROVER) &&
                       ((_driver_options.get() & AP_GPS_Backend::DriverOptions::UBX_MBUseUart2) == 0)) {
                // we use 460800 when doing moving baseline as we need
                // more bandwidth. We don't do this if using UART2, as
                // in that case the RTCMv3 data doesn't go over the
                // link to the flight controller
                static const char blob[] = UBLOX_SET_BINARY_460800;
                send_blob_start(instance, blob, sizeof(blob));
            } else if (_type[instance] == GPS_TYPE_UBLOX && (_driver_options & AP_GPS_Backend::DriverOptions::UBX_Use115200)) {
                static const char blob[] = UBLOX_SET_BINARY_115200;
                send_blob_start(instance, blob, sizeof(blob));
            } else {
                send_blob_start(instance, _initialisation_blob, sizeof(_initialisation_blob));
            }
        }
    }

    if (_auto_config == GPS_AUTO_CONFIG_ENABLE && new_gps == nullptr) {
        send_blob_update(instance);
    }

    while (initblob_state[instance].remaining == 0 && _port[instance]->available() > 0
           && new_gps == nullptr) {
        uint8_t data = _port[instance]->read();
        /*
          running a uBlox at less than 38400 will lead to packet
          corruption, as we can't receive the packets in the 200ms
          window for 5Hz fixes. The NMEA startup message should force
          the uBlox into 230400 no matter what rate it is configured
          for.
        */

        if ((_type[instance] == GPS_TYPE_AUTO ||
             _type[instance] == GPS_TYPE_UBLOX) &&
            ((!_auto_config && _baudrates[dstate->current_baud] >= 38400) ||
             (_baudrates[dstate->current_baud] >= 115200 && (_driver_options & AP_GPS_Backend::DriverOptions::UBX_Use115200)) ||
             _baudrates[dstate->current_baud] == 230400) &&
            AP_GPS_UBLOX::_detect(dstate->ublox_detect_state, data)) {
            new_gps = new AP_GPS_UBLOX(*this, state[instance], _port[instance], GPS_ROLE_NORMAL);
        }

        const uint32_t ublox_mb_required_baud = (_driver_options.get() & AP_GPS_Backend::DriverOptions::UBX_MBUseUart2)?230400:460800;
        if ((_type[instance] == GPS_TYPE_UBLOX_RTK_BASE ||
             _type[instance] == GPS_TYPE_UBLOX_RTK_ROVER) &&
            _baudrates[dstate->current_baud] == ublox_mb_required_baud &&
            AP_GPS_UBLOX::_detect(dstate->ublox_detect_state, data)) {
            GPS_Role role;
            if (_type[instance] == GPS_TYPE_UBLOX_RTK_BASE) {
                role = GPS_ROLE_MB_BASE;
            } else {
                role = GPS_ROLE_MB_ROVER;
            }
            new_gps = new AP_GPS_UBLOX(*this, state[instance], _port[instance], role);
        }
#ifndef HAL_BUILD_AP_PERIPH
#if !HAL_MINIMIZE_FEATURES
        // we drop the MTK drivers when building a small build as they are so rarely used
        // and are surprisingly large
        else if ((_type[instance] == GPS_TYPE_AUTO || _type[instance] == GPS_TYPE_MTK19) &&
                 AP_GPS_MTK19::_detect(dstate->mtk19_detect_state, data)) {
            new_gps = new AP_GPS_MTK19(*this, state[instance], _port[instance]);
        } else if ((_type[instance] == GPS_TYPE_AUTO || _type[instance] == GPS_TYPE_MTK) &&
                   AP_GPS_MTK::_detect(dstate->mtk_detect_state, data)) {
            new_gps = new AP_GPS_MTK(*this, state[instance], _port[instance]);
        }
#endif
        else if ((_type[instance] == GPS_TYPE_AUTO || _type[instance] == GPS_TYPE_SBP) &&
                 AP_GPS_SBP2::_detect(dstate->sbp2_detect_state, data)) {
            new_gps = new AP_GPS_SBP2(*this, state[instance], _port[instance]);
        }
        else if ((_type[instance] == GPS_TYPE_AUTO || _type[instance] == GPS_TYPE_SBP) &&
                 AP_GPS_SBP::_detect(dstate->sbp_detect_state, data)) {
            new_gps = new AP_GPS_SBP(*this, state[instance], _port[instance]);
        }
#if !HAL_MINIMIZE_FEATURES
        else if ((_type[instance] == GPS_TYPE_AUTO || _type[instance] == GPS_TYPE_SIRF) &&
                 AP_GPS_SIRF::_detect(dstate->sirf_detect_state, data)) {
            new_gps = new AP_GPS_SIRF(*this, state[instance], _port[instance]);
        }
#endif
        else if ((_type[instance] == GPS_TYPE_AUTO || _type[instance] == GPS_TYPE_ERB) &&
                 AP_GPS_ERB::_detect(dstate->erb_detect_state, data)) {
            new_gps = new AP_GPS_ERB(*this, state[instance], _port[instance]);
        } else if ((_type[instance] == GPS_TYPE_NMEA ||
                    _type[instance] == GPS_TYPE_HEMI ||
                    _type[instance] == GPS_TYPE_ALLYSTAR) &&
                   AP_GPS_NMEA::_detect(dstate->nmea_detect_state, data)) {
            new_gps = new AP_GPS_NMEA(*this, state[instance], _port[instance]);
        }
#endif // HAL_BUILD_AP_PERIPH
        if (new_gps) {
            goto found_gps;
        }
    }

found_gps:
    if (new_gps != nullptr) {
        state[instance].status = NO_FIX;
        drivers[instance] = new_gps;
        timing[instance].last_message_time_ms = now;
        timing[instance].delta_time_ms = GPS_TIMEOUT_MS;
        new_gps->broadcast_gps_type();
        
        // Restore preserved fallback, if within the restoring timeout and is a NMEA-type GNSS
        auto& pf = preserved_fallback[instance];
        if (pf.was_in_fallback && ((now - pf.preserved_at_ms) < GPS_NO_DRIVER_FALLBACK_TIMEOUT_MS) && (_type[instance] == pf.instance_type)) {
            auto& fb = new_gps->gps_baro_fallback;
            
            // Restore essentials only
            fb.allowed = true;
            fb.in_fallback = true;
            fb.offset_sample_count = 1;
            fb.baro_gps_offset = pf.baro_gps_offset;
            fb.fallback_alt = pf.fallback_alt;
            fb.glitch_type = static_cast<GlitchType>(pf.glitch_type);
            fb.previous_flight_mode = pf.previous_flight_mode;
            fb.should_restore_mode = pf.should_restore_mode;
            fb.fallback_start_ms = pf.fallback_start_ms;
            fb.failsafe_mode_triggered = pf.failsafe_triggered;
            fb.guided_mode_switched = true;  // Already switched during power loss
            
            // Reset degraded accuracy values from power-loss freeze
            // NMEA GPS doesn't provide accuracy, so these would persist forever otherwise
            // EKF will use default accuracy parameters (have_*_accuracy = false)
            state[instance].have_horizontal_accuracy = false;
            state[instance].have_vertical_accuracy = false;
            state[instance].have_speed_accuracy = false;
            
            // Start fresh recovery validation
            fb.in_recovery_validation = false;
            fb.recovery_validation_start_ms = 0;
            fb.in_recovery_wait = false;
            fb.exit_condition_active = false;
            fb.exit_condition_start_ms = 0;
            
            // Clear preserved state - explicitly zero instead of memset (avoids non-trivial type warning)
            pf.instance_type = GPS_TYPE_NONE;
            pf.was_in_fallback = false;
            pf.baro_gps_offset = 0;
            pf.fallback_alt = 0;
            pf.glitch_type = 0;
            pf.previous_flight_mode = 0;
            pf.should_restore_mode = false;
            pf.fallback_start_ms = 0;
            pf.failsafe_triggered = false;
            pf.preserved_at_ms = 0;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS %u: Driver restored, resuming fallback", instance + 1);
            gcs().send_error_code("0x160B", "GPS %u: Driver restored, resuming fallback", instance + 1);
        }
    }
}

AP_GPS::GPS_Status AP_GPS::highest_supported_status(uint8_t instance) const
{
    if (instance < GPS_MAX_RECEIVERS && drivers[instance] != nullptr) {
        return drivers[instance]->highest_supported_status();
    }
    return AP_GPS::GPS_OK_FIX_3D;
}

bool AP_GPS::should_log() const
{
#if HAL_LOGGING_ENABLED
    AP_Logger *logger = AP_Logger::get_singleton();
    if (logger == nullptr) {
        return false;
    }
    if (_log_gps_bit == (uint32_t)-1) {
        return false;
    }
    if (!logger->should_log(_log_gps_bit)) {
        return false;
    }
    return true;
#else
    return false;
#endif
}


/*
  update one GPS instance. This should be called at 10Hz or greater
 */
void AP_GPS::update_instance(uint8_t instance)
{
    if (_type[instance] == GPS_TYPE_HIL) {
        // in HIL, leave info alone
        return;
    }
    if (_type[instance] == GPS_TYPE_NONE) {
        // not enabled
        state[instance].status = NO_GPS;
        state[instance].hdop = GPS_UNKNOWN_DOP;
        state[instance].vdop = GPS_UNKNOWN_DOP;
        return;
    }
    if (locked_ports & (1U<<instance)) {
        // the port is locked by another driver
        return;
    }

    if (drivers[instance] == nullptr) {
        // we don't yet know the GPS type of this one, or it has timed
        // out and needs to be re-initialised
        detect_instance(instance);
        return;
    }

    if (_auto_config == GPS_AUTO_CONFIG_ENABLE) {
        send_blob_update(instance);
    }

    // we have an active driver for this instance
    bool result = drivers[instance]->read();
    uint32_t tnow = AP_HAL::millis();

    // if we did not get a message, and the idle timer of 2 seconds
    // has expired, re-initialise the GPS. This will cause GPS
    // detection to run again
    bool data_should_be_logged = false;
    if (!result) {
        uint32_t no_data_ms = tnow - timing[instance].last_message_time_ms;
        
        // Detect power loss and upgrade glitch type
        if ((no_data_ms > (uint32_t)_baro_fallback_pwr_timeout) && (no_data_ms < GPS_TIMEOUT_MS) && (drivers[instance] != nullptr) && is_fallback_enabled(instance)) {  // Only if takeoff detected
            
            // Upgrade to power loss glitch
            auto& fb = drivers[instance]->gps_baro_fallback;           
            if (fb.allowed && fb.glitch_type != GLITCH_POWER_LOSS) {
                fb.glitch_type = GLITCH_POWER_LOSS;
                
                // If wasn't in fallback yet, enter now
                if (!fb.in_fallback) {
                    fb.in_fallback = true;
                    fb.fallback_start_ms = tnow;
                    fb.fallback_alt = fb.baro_alt_cm + fb.baro_gps_offset;
                }
                
                if (fb.current_flight_mode != ALTHOLD_MODE) {
                    // Switch to ALTHOLD
                    fb.should_restore_mode = true;

                    // Request mode change by setting driver flags
                    drivers[instance]->mode_changed = false;
                    drivers[instance]->mode_change_requested = true;
                    drivers[instance]->change_mode_to = ALTHOLD_MODE;
                    drivers[instance]->mode_reason = GPS_GLITCH_REASON;
                    drivers[instance]->spray_on_off = false;
                    
                    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "GPS Power fail, triggering Emergency");
                    gcs().send_error_code("0x3606", "GPS Power fail, triggering Emergency");
                } else {
                    // Already in ALTHOLD
                    fb.should_restore_mode = false;
                    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "GPS Power fail, stay in Emergency");
                    gcs().send_error_code("0x3607",  "GPS Power fail, stay in Emergency");
                }

                fb.previous_flight_mode = GUIDED_MODE;
                fb.guided_mode_switched = true;
                fb.failsafe_mode_triggered = true;
            }
        }
        
        // Existing timeout check modified
        if (no_data_ms > GPS_TIMEOUT_MS) {
            // Preserve state before deletion
            if (drivers[instance] != nullptr && is_fallback_enabled(instance)) {
                auto& fb = drivers[instance]->gps_baro_fallback;
                if (fb.allowed && fb.in_fallback) {
                    auto& pf = preserved_fallback[instance];
                    
                    // Preserve only essentials
                    pf.instance_type = _type[instance];
                    pf.was_in_fallback = true;
                    pf.baro_gps_offset = fb.baro_gps_offset;
                    pf.fallback_alt = fb.baro_alt_cm + fb.baro_gps_offset;
                    pf.glitch_type = static_cast<uint8_t>(fb.glitch_type);
                    pf.previous_flight_mode = fb.previous_flight_mode;
                    pf.should_restore_mode = fb.should_restore_mode;
                    pf.fallback_start_ms = fb.fallback_start_ms;
                    pf.failsafe_triggered = fb.failsafe_mode_triggered;
                    pf.preserved_at_ms = tnow;
                    
                    // Keep GPS state valid for EKF (freeze position, update altitude)
                    state[instance].location.alt = pf.fallback_alt;
                    Location preserved_loc = state[instance].location;
                    
                    memset((void *)&state[instance], 0, sizeof(state[instance]));
                    state[instance].instance = instance;
                    state[instance].location = preserved_loc;
                    state[instance].velocity.zero();
                    state[instance].status = GPS_OK_FIX_3D_DGPS;  // Keep valid for EKF
                    state[instance].num_sats = 5;  // Moderate confidence (1.4x noise scaler)
                    
                    // Set accuracy to distrust position but trust altitude
                    state[instance].have_horizontal_accuracy = true;
                    state[instance].horizontal_accuracy = 100.0f;  // Maximum uncertainty
                    state[instance].have_vertical_accuracy = true;
                    state[instance].vertical_accuracy = 2.0f;      // Good accuracy for baro fallback
                    
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS %u: Driver timeout, state preserved", instance + 1);
                    gcs().send_error_code("0x160C", "GPS %u: Driver timeout, state preserved", instance + 1);
                } else {
                    // Not in fallback - normal deletion
                    memset((void *)&state[instance], 0, sizeof(state[instance]));
                    state[instance].instance = instance;
                    state[instance].status = NO_GPS;
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS %u: Driver timeout, state deleted", instance + 1);
                    gcs().send_error_code("0x160D", "GPS %u: Driver timeout, state deleted", instance + 1);
                }
            } else {
                // Normal deletion (fallback not enabled or not in fallback)
                memset((void *)&state[instance], 0, sizeof(state[instance]));
                state[instance].instance = instance;
                state[instance].status = NO_GPS;
            }
            
            // Existing deletion code
            state[instance].hdop = GPS_UNKNOWN_DOP;
            state[instance].vdop = GPS_UNKNOWN_DOP;
            timing[instance].last_message_time_ms = tnow;
            timing[instance].delta_time_ms = GPS_TIMEOUT_MS;
            
            if (_type[instance] != GPS_TYPE_MAV && _type[instance] != GPS_TYPE_UAVCAN) {
                // free the driver before we run the next detection, so we
                // don't end up with two allocated at any time
                delete drivers[instance];
                drivers[instance] = nullptr;
                if (!preserved_fallback[instance].was_in_fallback) {
                    state[instance].status = NO_GPS;
                }
            } else {
                state[instance].status = NO_FIX;
            }
            // log this data as a "flag" that the GPS is no longer
            // valid (see PR#8144)
            data_should_be_logged = true;
        }
    } else {
        if (state[instance].uart_timestamp_ms != 0) {
            // set the timestamp for this messages based on
            // set_uart_timestamp() in backend, if available
            tnow = state[instance].uart_timestamp_ms;
            state[instance].uart_timestamp_ms = 0;
        }
        // delta will only be correct after parsing two messages
        timing[instance].delta_time_ms = tnow - timing[instance].last_message_time_ms;
        timing[instance].last_message_time_ms = tnow;
        // if GPS disabled for flight testing then don't update fix timing value
        if (state[instance].status >= GPS_OK_FIX_2D && !_force_disable_gps) {
            timing[instance].last_fix_time_ms = tnow;
        }

        data_should_be_logged = true;
    }

#if GPS_MAX_RECEIVERS > 1
    if (drivers[instance] && _type[instance] == GPS_TYPE_UBLOX_RTK_BASE) {
        // see if a moving baseline base has some RTCMv3 data
        // which we need to pass along to the rover
        const uint8_t *rtcm_data;
        uint16_t rtcm_len;
        if (drivers[instance]->get_RTCMV3(rtcm_data, rtcm_len)) {
            for (uint8_t i=0; i< GPS_MAX_RECEIVERS; i++) {
                if (i != instance && _type[i] == GPS_TYPE_UBLOX_RTK_ROVER) {
                    // pass the data to the rover
                    inject_data(i, rtcm_data, rtcm_len);
                    drivers[instance]->clear_RTCMV3();
                    break;
                }
            }
        }
    }
#endif

    if (data_should_be_logged) {
        // keep count of delayed frames and average frame delay for health reporting
        const uint16_t gps_max_delta_ms = 245; // 200 ms (5Hz) + 45 ms buffer
        GPS_timing &t = timing[instance];

        if (t.delta_time_ms > gps_max_delta_ms) {
            t.delayed_count++;
        } else {
            t.delayed_count = 0;
        }
        if (t.delta_time_ms < 2000) {
            if (t.average_delta_ms <= 0) {
                t.average_delta_ms = t.delta_time_ms;
            } else {
                t.average_delta_ms = 0.98f * t.average_delta_ms + 0.02f * t.delta_time_ms;
            }
        }
    }

#if HAL_LOGGING_ENABLED
    if (data_should_be_logged && should_log()) {
        Write_GPS(instance);
    }
#endif

#ifndef HAL_BUILD_AP_PERIPH
    if (state[instance].status >= GPS_OK_FIX_3D) {
        const uint64_t now = time_epoch_usec(instance);
        if (now != 0) {
            AP::rtc().set_utc_usec(now, AP_RTC::SOURCE_GPS);
        }
    }
#else
    (void)data_should_be_logged;
#endif
}

/*
  update all GPS instances
 */
void AP_GPS::update(void)
{
    WITH_SEMAPHORE(rsem);

    for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
        update_instance(i);
    }

    // calculate number of instances
    for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
        if (drivers[i] != nullptr) {
            num_instances = i+1;
        }
    }

    update_primary();

#ifndef HAL_BUILD_AP_PERIPH
    // update notify with gps status. We always base this on the primary_instance
    AP_Notify::flags.gps_status = state[primary_instance].status;
    AP_Notify::flags.gps_num_sats = state[primary_instance].num_sats;
#endif
}

// Check GPS parameters against arming thresholds and generate error codes
// This function implements level-based error logging:
// Error messages sent when threshold is crossed (becomes bad)
// Cleared messages sent when returning to normal (becomes good)
void AP_GPS::check_gps_parameters()
{
#ifndef HAL_BUILD_AP_PERIPH
    // Only check the primary instance
    const uint8_t instance = primary_instance;
    
    // Get arming parameters via AP::arming()
    AP_Arming *arming = AP_Arming::get_singleton();
    if (arming == nullptr) {
        return;
    }
    
    const uint8_t min_nsats = arming->get_min_nsats();
    const uint8_t max_hdop = arming->get_max_hdop();
    const uint8_t required_status = arming->get_gps_status_check();
    
    const uint8_t current_nsats = num_sats(instance);
    const uint16_t current_hdop = get_hdop(instance);
    const GPS_Status current_status = status(instance);
    
    // NSats Check (0x1620 lim, 0x1621 cleared)
    if (min_nsats > 0) {
        const bool nsats_bad = (current_nsats < min_nsats);
        
        if (nsats_bad && !gps_error_state[instance].nsats_error_active) {
            gcs().send_error_code("0x1620", "NSats_lim");
            gps_error_state[instance].nsats_error_active = true;
        } else if (!nsats_bad && gps_error_state[instance].nsats_error_active) {
            gcs().send_error_code("0x1621", "NSats_cleared");
            gps_error_state[instance].nsats_error_active = false;
        }
    }
    
    // HDOP Check (0x1622 lim, 0x1623 cleared)
    if (max_hdop > 0) {
        const bool hdop_bad = (current_hdop > max_hdop);
        
        if (hdop_bad && !gps_error_state[instance].hdop_error_active) {
            gcs().send_error_code("0x1622", "HDop_lim");
            gps_error_state[instance].hdop_error_active = true;
        } else if (!hdop_bad && gps_error_state[instance].hdop_error_active) {
            gcs().send_error_code("0x1623", "HDop_cleared");
            gps_error_state[instance].hdop_error_active = false;
        }
    }
    
    // Status Check (0x1624 lim, 0x1625 cleared)
    if (required_status >= GPS_OK_FIX_3D && required_status <= GPS_OK_FIX_3D_RTK_FIXED) {
        const bool status_bad = (current_status != (GPS_Status)required_status);
        
        if (status_bad && !gps_error_state[instance].status_error_active) {
            gcs().send_error_code("0x1624", "Status_lim");
            gps_error_state[instance].status_error_active = true;
        } else if (!status_bad && gps_error_state[instance].status_error_active) {
            gcs().send_error_code("0x1625", "Status_cleared");
            gps_error_state[instance].status_error_active = false;
        }
    }
    
    // SNR and SNRQ checks
    // Support both K827/BD992 modules (K827 has primary and secondary, BD992 has only primary SNR Logging)
    if (drivers[instance]) {
        // Helper lambda for checking SNR/SNRQ thresholds
        auto check_threshold = [&](uint8_t value, uint8_t threshold, bool &error_state, 
                                    const char *error_code, const char *msg_suffix) {
            const bool below_threshold = (value < threshold);
            if (below_threshold && !error_state) {
                gcs().send_error_code(error_code, "%s", msg_suffix);
                error_state = true;
            } else if (!below_threshold && error_state) {
                // Cleared - value is now above threshold
                error_state = false;
            }
        };
        
        // K827 GPS module checks 
        if (drivers[instance]->have_k827_stations_info) {
            const uint8_t snr1 = drivers[instance]->base_snr_value;
            const uint8_t snrq1 = drivers[instance]->base_snr_quality;
            const uint8_t snr2 = drivers[instance]->rover_snr_value;
            const uint8_t snrq2 = drivers[instance]->rover_snr_quality;
            
            // SNR1 checks - 3 levels: 36, 40, 44
            check_threshold(snr1, 36, gps_error_state[instance].snr1_36_active, "0x1626", "SNR1_36");
            check_threshold(snr1, 40, gps_error_state[instance].snr1_40_active, "0x1627", "SNR1_40");
            check_threshold(snr1, 44, gps_error_state[instance].snr1_44_active, "0x1628", "SNR1_44");
            
            // SNR2 checks - 3 levels: 36, 40, 44
            check_threshold(snr2, 36, gps_error_state[instance].snr2_36_active, "0x1629", "SNR2_36");
            check_threshold(snr2, 40, gps_error_state[instance].snr2_40_active, "0x162A", "SNR2_40");
            check_threshold(snr2, 44, gps_error_state[instance].snr2_44_active, "0x162B", "SNR2_44");
            
            // SNRQ1 checks - 3 levels: 75, 80, 85
            check_threshold(snrq1, 75, gps_error_state[instance].snrq1_75_active, "0x162C", "SNRQ1_75");
            check_threshold(snrq1, 80, gps_error_state[instance].snrq1_80_active, "0x162D", "SNRQ1_80");
            check_threshold(snrq1, 85, gps_error_state[instance].snrq1_85_active, "0x162E", "SNRQ1_85");
            
            // SNRQ2 checks - 3 levels: 75, 80, 85
            check_threshold(snrq2, 75, gps_error_state[instance].snrq2_75_active, "0x162F", "SNRQ2_75");
            check_threshold(snrq2, 80, gps_error_state[instance].snrq2_80_active, "0x1630", "SNRQ2_80");
            check_threshold(snrq2, 85, gps_error_state[instance].snrq2_85_active, "0x1631", "SNRQ2_85");
            
           
        }
        // BD992 GPS module checks (L-band SNR)
        else if (drivers[instance]->gsof_msg_num[40]) {
            // BD992 uses g_lband_sat_snr (float) - convert to uint8_t for threshold checking
            const uint8_t bd992_snr = (uint8_t)drivers[instance]->g_lband_sat_snr;
            
            // Use SNR1 codes for BD992 
            check_threshold(bd992_snr, 36, gps_error_state[instance].snr1_36_active, "0x1626", "SNR1_36");
            check_threshold(bd992_snr, 40, gps_error_state[instance].snr1_40_active, "0x1627", "SNR1_40");
            check_threshold(bd992_snr, 44, gps_error_state[instance].snr1_44_active, "0x1628", "SNR1_44");
            
        }
    }
    
    // Antenna Range Check 
    // Check both YBM and GSOF antenna range
    bool antenna_range_est_good = true;
    if (drivers[instance]) {
        const float expected_range_cm = arming->get_antenna_range_expected();

        if (expected_range_cm >= 0.1f) {
            const float tolerance_cm = 5.5f; // ±5.5cm tolerance
            float measured_range_cm = 0.0f;
            bool have_range_data = false;
            
            // Check YBM (in meters, convert to cm)
            if (drivers[instance]->ybm_enabled) {
                measured_range_cm = drivers[instance]->ybm_baseline_length * 100.0f;
                have_range_data = true;
                antenna_range_est_good = false;
            }
            // Check GSOF antenna range (in meters, convert to cm)
            else if (drivers[instance]->gsof_msg_num[27]) {
                measured_range_cm = (float)drivers[instance]->g_antennae_range * 100.0f;
                have_range_data = true;
                antenna_range_est_good = false;
            }
            
            if (have_range_data) {
                const float lower_limit = expected_range_cm - tolerance_cm;
                const float upper_limit = expected_range_cm + tolerance_cm;
                const bool out_of_range = (measured_range_cm < lower_limit) || (measured_range_cm > upper_limit);
                
                antenna_range_est_good = out_of_range ? false : true;

                if (out_of_range && !gps_error_state[instance].antenna_range_error_active) {
                    gcs().send_error_code("0x1632", "AntRng_err");
                    gps_error_state[instance].antenna_range_error_active = true;
                } else if (!out_of_range && gps_error_state[instance].antenna_range_error_active) {
                    // Cleared - back within tolerance
                    gcs().send_error_code("0x1633", "AntRng_cleared");
                    gps_error_state[instance].antenna_range_error_active = false;
                }
            }
        }
    }
    arming->antenna_range_good = antenna_range_est_good;
#endif // HAL_BUILD_AP_PERIPH
}


/*
  update primary GPS instance
 */
void AP_GPS::update_primary(void)
{
#if defined(GPS_BLENDED_INSTANCE)
    // if blending is requested, attempt to calculate weighting for each GPS
    if ((GPSAutoSwitch)_auto_switch.get() == GPSAutoSwitch::BLEND) {
        _output_is_blended = calc_blend_weights();
        // adjust blend health counter
        if (!_output_is_blended) {
            _blend_health_counter = MIN(_blend_health_counter+BLEND_COUNTER_FAILURE_INCREMENT, 100);
        } else if (_blend_health_counter > 0) {
            _blend_health_counter--;
        }
        // stop blending if unhealthy
        if (_blend_health_counter >= 50) {
            _output_is_blended = false;
        }
    } else {
        _output_is_blended = false;
        _blend_health_counter = 0;
    }

    if (_output_is_blended) {
        // Use the weighting to calculate blended GPS states
        calc_blended_state();
        // set primary to the virtual instance
        primary_instance = GPS_BLENDED_INSTANCE;
        return;
    }

    // check the primary param is set to possible GPS
    int8_t primary_param = _primary.get();
    if ((primary_param < 0) || (primary_param>=GPS_MAX_RECEIVERS)) {
        primary_param = 0;
    }
    // if primary is not enabled try first instance
    if (get_type(primary_param) == GPS_TYPE_NONE) {
        primary_param = 0;
    }

    if ((GPSAutoSwitch)_auto_switch.get() == GPSAutoSwitch::NONE) {
        // No switching of GPSs, always use the primary instance
        primary_instance = primary_param;
        return;
    }

    uint32_t now = AP_HAL::millis();

    // special handling of RTK moving baseline pair. Always use the
    // base as the rover position is derived from the base, which
    // means the rover always has worse position and velocity than the
    // base. This overrides the normal logic which would select the
    // rover as it typically is in fix type 6 (RTK) whereas base is
    // usually fix type 3
    for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
        if (_type[i] == GPS_TYPE_UBLOX_RTK_BASE &&
            _type[i^1] == GPS_TYPE_UBLOX_RTK_ROVER &&
            ((state[i].status >= GPS_OK_FIX_3D) || (state[i].status >= state[i^1].status))) {
            if (primary_instance != i) {
                _last_instance_swap_ms = now;
                primary_instance = i;
            }
            // don't do any more switching logic. We don't want the
            // RTK status of the rover to cause a switch
            return;
        }
    }

    // handling switching away from blended GPS
    if (primary_instance == GPS_BLENDED_INSTANCE) {
        primary_instance = 0;
        for (uint8_t i=1; i<GPS_MAX_RECEIVERS; i++) {
            // choose GPS with highest state or higher number of satellites
            if ((state[i].status > state[primary_instance].status) ||
                ((state[i].status == state[primary_instance].status) && (state[i].num_sats > state[primary_instance].num_sats))) {
                primary_instance = i;
                _last_instance_swap_ms = now;
            }
        }
        return;
    }


    // Use primary if 3D fix or better
    if (((GPSAutoSwitch)_auto_switch.get() == GPSAutoSwitch::USE_PRIMARY_IF_3D_FIX) && (state[primary_param].status >= GPS_OK_FIX_3D)) {
        // Primary GPS has a least a 3D fix, switch to it if necessary
        if (primary_instance != primary_param) {
            primary_instance = primary_param;
            _last_instance_swap_ms = now;
        }
        return;
    }

    // handle switch between real GPSs
    for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
        if (i == primary_instance) {
            continue;
        }
        if (state[i].status > state[primary_instance].status) {
            // we have a higher status lock, or primary is set to the blended GPS, change GPS
            primary_instance = i;
            _last_instance_swap_ms = now;
            continue;
        }

        bool another_gps_has_1_or_more_sats = (state[i].num_sats >= state[primary_instance].num_sats + 1);

        if (state[i].status == state[primary_instance].status && another_gps_has_1_or_more_sats) {

            bool another_gps_has_2_or_more_sats = (state[i].num_sats >= state[primary_instance].num_sats + 2);

            if ((another_gps_has_1_or_more_sats && (now - _last_instance_swap_ms) >= 20000) ||
                (another_gps_has_2_or_more_sats && (now - _last_instance_swap_ms) >= 5000)) {
                // this GPS has more satellites than the
                // current primary, switch primary. Once we switch we will
                // then tend to stick to the new GPS as primary. We don't
                // want to switch too often as it will look like a
                // position shift to the controllers.
                primary_instance = i;
                _last_instance_swap_ms = now;
            }
        }
    }
#endif // GPS_BLENDED_INSTANCE
}

void AP_GPS::handle_gps_inject(const mavlink_message_t &msg)
{
    mavlink_gps_inject_data_t packet;
    mavlink_msg_gps_inject_data_decode(&msg, &packet);

    if (packet.len > sizeof(packet.data)) {
        // invalid packet
        return;
    }

    handle_gps_rtcm_fragment(0, packet.data, packet.len);
}

/*
  pass along a mavlink message (for MAV type)
 */
void AP_GPS::handle_msg(const mavlink_message_t &msg)
{
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_GPS_RTCM_DATA:
        // pass data to de-fragmenter
        handle_gps_rtcm_data(msg);
        break;
    case MAVLINK_MSG_ID_GPS_INJECT_DATA:
        handle_gps_inject(msg);
        break;
    default: {
        uint8_t i;
        for (i=0; i<num_instances; i++) {
            if ((drivers[i] != nullptr) && (_type[i] != GPS_TYPE_NONE)) {
                drivers[i]->handle_msg(msg);
            }
        }
        break;
    }
    }
}

#if HAL_MSP_GPS_ENABLED
void AP_GPS::handle_msp(const MSP::msp_gps_data_message_t &pkt)
{
    for (uint8_t i=0; i<num_instances; i++) {
        if (drivers[i] != nullptr && _type[i] == GPS_TYPE_MSP) {
            drivers[i]->handle_msp(pkt);
        }
    }
}
#endif // HAL_MSP_GPS_ENABLED

#if HAL_EXTERNAL_AHRS_ENABLED
void AP_GPS::handle_external(const AP_ExternalAHRS::gps_data_message_t &pkt)
{
    for (uint8_t i=0; i<num_instances; i++) {
        if (drivers[i] != nullptr && _type[i] == GPS_TYPE_EXTERNAL_AHRS) {
            drivers[i]->handle_external(pkt);
        }
    }
}
#endif // HAL_EXTERNAL_AHRS_ENABLED

/**
   Lock a GPS port, preventing the GPS driver from using it. This can
   be used to allow a user to control a GPS port via the
   SERIAL_CONTROL protocol
 */
void AP_GPS::lock_port(uint8_t instance, bool lock)
{

    if (instance >= GPS_MAX_RECEIVERS) {
        return;
    }
    if (lock) {
        locked_ports |= (1U<<instance);
    } else {
        locked_ports &= ~(1U<<instance);
    }
}

// Inject a packet of raw binary to a GPS
void AP_GPS::inject_data(const uint8_t *data, uint16_t len)
{
    //Support broadcasting to all GPSes.
    if (_inject_to == GPS_RTK_INJECT_TO_ALL) {
        for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
            if (_type[i] == GPS_TYPE_UBLOX_RTK_ROVER) {
                // we don't externally inject to moving baseline rover
                continue;
            }
            inject_data(i, data, len);
        }
    } else {
        inject_data(_inject_to, data, len);
    }
}

void AP_GPS::inject_data(uint8_t instance, const uint8_t *data, uint16_t len)
{
    if (instance < GPS_MAX_RECEIVERS && drivers[instance] != nullptr) {
        drivers[instance]->inject_data(data, len);
    }
}

/*
  get GPS yaw following mavlink GPS_RAW_INT and GPS2_RAW
  convention. We return 0 if the GPS is not configured to provide
  yaw. We return 65535 for a GPS configured to provide yaw that can't
  currently provide it. We return from 1 to 36000 for yaw otherwise
 */
uint16_t AP_GPS::gps_yaw_cdeg(uint8_t instance) const
{
    if (!have_gps_yaw_configured(instance)) {
        return 0;
    }
    float yaw_deg, accuracy_deg;
    uint32_t time_ms;
    if (!gps_yaw_deg(instance, yaw_deg, accuracy_deg, time_ms)) {
        return 65535;
    }
    int yaw_cd = wrap_360_cd(yaw_deg * 100);
    if (yaw_cd == 0) {
        return 36000;
    }
    return yaw_cd;
}

void AP_GPS::send_mavlink_gps_raw(mavlink_channel_t chan)
{
    const Location &loc = location(0);
    float hacc = 0.0f;
    float vacc = 0.0f;
    float sacc = 0.0f;
    horizontal_accuracy(0, hacc);
    vertical_accuracy(0, vacc);
    speed_accuracy(0, sacc);
    mavlink_msg_gps_raw_int_send(
        chan,
        last_fix_time_ms(0)*(uint64_t)1000,
        status(0),
        loc.lat,        // in 1E7 degrees
        loc.lng,        // in 1E7 degrees
        loc.alt * 10UL, // in mm
        get_hdop(0),
        get_vdop(0),
        ground_speed(0)*100,  // cm/s
        ground_course(0)*100, // 1/100 degrees,
        num_sats(0),
        0,                    // TODO: Elipsoid height in mm
        hacc * 1000,          // one-sigma standard deviation in mm
        vacc * 1000,          // one-sigma standard deviation in mm
        sacc * 1000,          // one-sigma standard deviation in mm/s
        0,                    // TODO one-sigma heading accuracy standard deviation
        gps_yaw_cdeg(0));
}

#if GPS_MAX_RECEIVERS > 1
void AP_GPS::send_mavlink_gps2_raw(mavlink_channel_t chan)
{
    // always send the message if 2nd GPS is configured
    if (_type[1] == GPS_TYPE_NONE) {
        return;
    }

    const Location &loc = location(1);
    float hacc = 0.0f;
    float vacc = 0.0f;
    float sacc = 0.0f;
    horizontal_accuracy(1, hacc);
    vertical_accuracy(1, vacc);
    speed_accuracy(1, sacc);
    mavlink_msg_gps2_raw_send(
        chan,
        last_fix_time_ms(1)*(uint64_t)1000,
        status(1),
        loc.lat,
        loc.lng,
        loc.alt * 10UL,
        get_hdop(1),
        get_vdop(1),
        ground_speed(1)*100,  // cm/s
        ground_course(1)*100, // 1/100 degrees,
        num_sats(1),
        state[1].rtk_num_sats,
        state[1].rtk_age_ms,
        gps_yaw_cdeg(1),
        0,                    // TODO: Elipsoid height in mm
        hacc * 1000,          // one-sigma standard deviation in mm
        vacc * 1000,          // one-sigma standard deviation in mm
        sacc * 1000,          // one-sigma standard deviation in mm/s
        0);                    // TODO one-sigma heading accuracy standard deviation
}
#endif // GPS_MAX_RECEIVERS

void AP_GPS::send_mavlink_gps_rtk(mavlink_channel_t chan, uint8_t inst)
{
    if (inst >= GPS_MAX_RECEIVERS) {
        return;
    }
    if (drivers[inst] != nullptr && drivers[inst]->supports_mavlink_gps_rtk_message()) {
        drivers[inst]->send_mavlink_gps_rtk(chan);
    }
}

bool AP_GPS::first_unconfigured_gps(uint8_t &instance) const
{
    for (int i = 0; i < GPS_MAX_RECEIVERS; i++) {
        if (_type[i] != GPS_TYPE_NONE && (drivers[i] == nullptr || !drivers[i]->is_configured())) {
            instance = i;
            return true;
        }
    }
    return false;
}

void AP_GPS::broadcast_first_configuration_failure_reason(void) const
{
    uint8_t unconfigured;
    if (first_unconfigured_gps(unconfigured)) {
        if (drivers[unconfigured] == nullptr) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS %d: was not found", unconfigured + 1);
        } else {
            drivers[unconfigured]->broadcast_configuration_failure_reason();
        }
    }
}

// pre-arm check that all GPSs are close to each other.  farthest distance between GPSs (in meters) is returned
bool AP_GPS::all_consistent(float &distance) const
{
    // return true immediately if only one valid receiver
    if (num_instances <= 1 ||
        drivers[0] == nullptr || _type[0] == GPS_TYPE_NONE) {
        distance = 0;
        return true;
    }

    // calculate distance
    distance = state[0].location.get_distance_NED(state[1].location).length();
    // success if distance is within 50m
    return (distance < 50);
}

// pre-arm check of GPS blending.  True means healthy or that blending is not being used
bool AP_GPS::blend_health_check() const
{
    return (_blend_health_counter < 50);
}

/*
   re-assemble fragmented RTCM data
 */
void AP_GPS::handle_gps_rtcm_fragment(uint8_t flags, const uint8_t *data, uint8_t len)
{
    if ((flags & 1) == 0) {
        // it is not fragmented, pass direct
        inject_data(data, len);
        return;
    }

    // see if we need to allocate re-assembly buffer
    if (rtcm_buffer == nullptr) {
        rtcm_buffer = (struct rtcm_buffer *)calloc(1, sizeof(*rtcm_buffer));
        if (rtcm_buffer == nullptr) {
            // nothing to do but discard the data
            return;
        }
    }

    const uint8_t fragment = (flags >> 1U) & 0x03;
    const uint8_t sequence = (flags >> 3U) & 0x1F;

    // see if this fragment is consistent with existing fragments
    if (rtcm_buffer->fragments_received &&
        (rtcm_buffer->sequence != sequence ||
         (rtcm_buffer->fragments_received & (1U<<fragment)))) {
        // we have one or more partial fragments already received
        // which conflict with the new fragment, discard previous fragments
        rtcm_buffer->fragment_count = 0;
        rtcm_buffer->fragments_received = 0;
    }

    // add this fragment
    rtcm_buffer->sequence = sequence;
    rtcm_buffer->fragments_received |= (1U << fragment);

    // copy the data
    memcpy(&rtcm_buffer->buffer[MAVLINK_MSG_GPS_RTCM_DATA_FIELD_DATA_LEN*(uint16_t)fragment], data, len);

    // when we get a fragment of less than max size then we know the
    // number of fragments. Note that this means if you want to send a
    // block of RTCM data of an exact multiple of the buffer size you
    // need to send a final packet of zero length
    if (len < MAVLINK_MSG_GPS_RTCM_DATA_FIELD_DATA_LEN) {
        rtcm_buffer->fragment_count = fragment+1;
        rtcm_buffer->total_length = (MAVLINK_MSG_GPS_RTCM_DATA_FIELD_DATA_LEN*fragment) + len;
    } else if (rtcm_buffer->fragments_received == 0x0F) {
        // special case of 4 full fragments
        rtcm_buffer->fragment_count = 4;
        rtcm_buffer->total_length = MAVLINK_MSG_GPS_RTCM_DATA_FIELD_DATA_LEN*4;
    }


    // see if we have all fragments
    if (rtcm_buffer->fragment_count != 0 &&
        rtcm_buffer->fragments_received == (1U << rtcm_buffer->fragment_count) - 1) {
        // we have them all, inject
        inject_data(rtcm_buffer->buffer, rtcm_buffer->total_length);
        rtcm_buffer->fragment_count = 0;
        rtcm_buffer->fragments_received = 0;
    }
}

/*
   re-assemble GPS_RTCM_DATA message
 */
void AP_GPS::handle_gps_rtcm_data(const mavlink_message_t &msg)
{
    mavlink_gps_rtcm_data_t packet;
    mavlink_msg_gps_rtcm_data_decode(&msg, &packet);

    if (packet.len > sizeof(packet.data)) {
        // invalid packet
        return;
    }

    handle_gps_rtcm_fragment(packet.flags, packet.data, packet.len);
}

void AP_GPS::Write_AP_Logger_Log_Startup_messages()
{
    for (uint8_t instance=0; instance<num_instances; instance++) {
        if (drivers[instance] == nullptr || state[instance].status == NO_GPS) {
            continue;
        }
        drivers[instance]->Write_AP_Logger_Log_Startup_messages();
    }
}

/*
  return the expected lag (in seconds) in the position and velocity readings from the gps
  return true if the GPS hardware configuration is known or the delay parameter has been set
 */
bool AP_GPS::get_lag(uint8_t instance, float &lag_sec) const
{
    // always enusre a lag is provided
    lag_sec = 0.22f;

    if (instance >= GPS_MAX_INSTANCES) {
        return false;
    }

#if defined(GPS_BLENDED_INSTANCE)
    // return lag of blended GPS
    if (instance == GPS_BLENDED_INSTANCE) {
        lag_sec = _blended_lag_sec;
        // auto switching uses all GPS receivers, so all must be configured
        uint8_t inst; // we don't actually care what the number is, but must pass it
        return first_unconfigured_gps(inst);
    }
#endif

    if (_delay_ms[instance] > 0) {
        // if the user has specified a non zero time delay, always return that value
        lag_sec = 0.001f * (float)_delay_ms[instance];
        // the user is always right !!
        return true;
    } else if (drivers[instance] == nullptr || state[instance].status == NO_GPS) {
        // no GPS was detected in this instance so return the worst possible lag term
        if (_type[instance] == GPS_TYPE_NONE) {
            lag_sec = 0.0f;
            return true;
        }
        return _type[instance] == GPS_TYPE_AUTO;
    } else {
        // the user has not specified a delay so we determine it from the GPS type
        return drivers[instance]->get_lag(lag_sec);
    }
}

// return a 3D vector defining the offset of the GPS antenna in meters relative to the body frame origin
const Vector3f &AP_GPS::get_antenna_offset(uint8_t instance) const
{
    if (instance >= GPS_MAX_INSTANCES) {
        // we have to return a reference so use instance 0
        return _antenna_offset[0];
    }

#if defined(GPS_BLENDED_INSTANCE)
    if (instance == GPS_BLENDED_INSTANCE) {
        // return an offset for the blended GPS solution
        return _blended_antenna_offset;
    }
#endif

    return _antenna_offset[instance];
}

/*
  returns the desired gps update rate in milliseconds
  this does not provide any guarantee that the GPS is updating at the requested
  rate it is simply a helper for use in the backends for determining what rate
  they should be configuring the GPS to run at
*/
uint16_t AP_GPS::get_rate_ms(uint8_t instance) const
{
    // sanity check
    if (instance >= num_instances || _rate_ms[instance] <= 0) {
        return GPS_MAX_RATE_MS;
    }
    return MIN(_rate_ms[instance], GPS_MAX_RATE_MS);
}

#if defined(GPS_BLENDED_INSTANCE)
/*
 calculate the weightings used to blend GPSs location and velocity data
*/
bool AP_GPS::calc_blend_weights(void)
{
    // zero the blend weights
    memset(&_blend_weights, 0, sizeof(_blend_weights));


    static_assert(GPS_MAX_RECEIVERS == 2, "GPS blending only currently works with 2 receivers");
    // Note that the early quit below relies upon exactly 2 instances
    // The time delta calculations below also rely upon every instance being currently detected and being parsed

    // exit immediately if not enough receivers to do blending
    if (state[0].status <= NO_FIX || state[1].status <= NO_FIX) {
        return false;
    }

    // Use the oldest non-zero time, but if time difference is excessive, use newest to prevent a disconnected receiver from blocking updates
    uint32_t max_ms = 0; // newest non-zero system time of arrival of a GPS message
    uint32_t min_ms = -1; // oldest non-zero system time of arrival of a GPS message
    uint32_t max_rate_ms = 0; // largest update interval of a GPS receiver
    for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
        // Find largest and smallest times
        if (state[i].last_gps_time_ms > max_ms) {
            max_ms = state[i].last_gps_time_ms;
        }
        if ((state[i].last_gps_time_ms < min_ms) && (state[i].last_gps_time_ms > 0)) {
            min_ms = state[i].last_gps_time_ms;
        }
        max_rate_ms = MAX(get_rate_ms(i), max_rate_ms);
        if (isinf(state[i].speed_accuracy) ||
            isinf(state[i].horizontal_accuracy) ||
            isinf(state[i].vertical_accuracy)) {
            return false;
        }
    }
    if ((max_ms - min_ms) < (2 * max_rate_ms)) {
        // data is not too delayed so use the oldest time_stamp to give a chance for data from that receiver to be updated
        state[GPS_BLENDED_INSTANCE].last_gps_time_ms = min_ms;
    } else {
        // receiver data has timed out so fail out of blending
        return false;
    }

    // calculate the sum squared speed accuracy across all GPS sensors
    float speed_accuracy_sum_sq = 0.0f;
    if (_blend_mask & BLEND_MASK_USE_SPD_ACC) {
        for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
            if (state[i].status >= GPS_OK_FIX_3D) {
                if (state[i].have_speed_accuracy && state[i].speed_accuracy > 0.0f) {
                    speed_accuracy_sum_sq += state[i].speed_accuracy * state[i].speed_accuracy;
                } else {
                    // not all receivers support this metric so set it to zero and don't use it
                    speed_accuracy_sum_sq = 0.0f;
                    break;
                }
            }
        }
    }

    // calculate the sum squared horizontal position accuracy across all GPS sensors
    float horizontal_accuracy_sum_sq = 0.0f;
    if (_blend_mask & BLEND_MASK_USE_HPOS_ACC) {
        for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
            if (state[i].status >= GPS_OK_FIX_2D) {
                if (state[i].have_horizontal_accuracy && state[i].horizontal_accuracy > 0.0f) {
                    horizontal_accuracy_sum_sq += state[i].horizontal_accuracy * state[i].horizontal_accuracy;
                } else {
                    // not all receivers support this metric so set it to zero and don't use it
                    horizontal_accuracy_sum_sq = 0.0f;
                    break;
                }
            }
        }
    }

    // calculate the sum squared vertical position accuracy across all GPS sensors
    float vertical_accuracy_sum_sq = 0.0f;
    if (_blend_mask & BLEND_MASK_USE_VPOS_ACC) {
        for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
            if (state[i].status >= GPS_OK_FIX_3D) {
                if (state[i].have_vertical_accuracy && state[i].vertical_accuracy > 0.0f) {
                    vertical_accuracy_sum_sq += state[i].vertical_accuracy * state[i].vertical_accuracy;
                } else {
                    // not all receivers support this metric so set it to zero and don't use it
                    vertical_accuracy_sum_sq = 0.0f;
                    break;
                }
            }
        }
    }
    // Check if we can do blending using reported accuracy
    bool can_do_blending = (horizontal_accuracy_sum_sq > 0.0f || vertical_accuracy_sum_sq > 0.0f || speed_accuracy_sum_sq > 0.0f);

    // if we can't do blending using reported accuracy, return false and hard switch logic will be used instead
    if (!can_do_blending) {
        return false;
    }

    float sum_of_all_weights = 0.0f;

    // calculate a weighting using the reported horizontal position
    float hpos_blend_weights[GPS_MAX_RECEIVERS] = {};
    if (horizontal_accuracy_sum_sq > 0.0f && (_blend_mask & BLEND_MASK_USE_HPOS_ACC)) {
        // calculate the weights using the inverse of the variances
        float sum_of_hpos_weights = 0.0f;
        for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
            if (state[i].status >= GPS_OK_FIX_2D && state[i].horizontal_accuracy >= 0.001f) {
                hpos_blend_weights[i] = horizontal_accuracy_sum_sq / (state[i].horizontal_accuracy * state[i].horizontal_accuracy);
                sum_of_hpos_weights += hpos_blend_weights[i];
            }
        }
        // normalise the weights
        if (sum_of_hpos_weights > 0.0f) {
            for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
                hpos_blend_weights[i] = hpos_blend_weights[i] / sum_of_hpos_weights;
            }
            sum_of_all_weights += 1.0f;
        }
    }

    // calculate a weighting using the reported vertical position accuracy
    float vpos_blend_weights[GPS_MAX_RECEIVERS] = {};
    if (vertical_accuracy_sum_sq > 0.0f && (_blend_mask & BLEND_MASK_USE_VPOS_ACC)) {
        // calculate the weights using the inverse of the variances
        float sum_of_vpos_weights = 0.0f;
        for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
            if (state[i].status >= GPS_OK_FIX_3D && state[i].vertical_accuracy >= 0.001f) {
                vpos_blend_weights[i] = vertical_accuracy_sum_sq / (state[i].vertical_accuracy * state[i].vertical_accuracy);
                sum_of_vpos_weights += vpos_blend_weights[i];
            }
        }
        // normalise the weights
        if (sum_of_vpos_weights > 0.0f) {
            for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
                vpos_blend_weights[i] = vpos_blend_weights[i] / sum_of_vpos_weights;
            }
            sum_of_all_weights += 1.0f;
        };
    }

    // calculate a weighting using the reported speed accuracy
    float spd_blend_weights[GPS_MAX_RECEIVERS] = {};
    if (speed_accuracy_sum_sq > 0.0f && (_blend_mask & BLEND_MASK_USE_SPD_ACC)) {
        // calculate the weights using the inverse of the variances
        float sum_of_spd_weights = 0.0f;
        for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
            if (state[i].status >= GPS_OK_FIX_3D && state[i].speed_accuracy >= 0.001f) {
                spd_blend_weights[i] = speed_accuracy_sum_sq / (state[i].speed_accuracy * state[i].speed_accuracy);
                sum_of_spd_weights += spd_blend_weights[i];
            }
        }
        // normalise the weights
        if (sum_of_spd_weights > 0.0f) {
            for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
                spd_blend_weights[i] = spd_blend_weights[i] / sum_of_spd_weights;
            }
            sum_of_all_weights += 1.0f;
        }
    }

    if (!is_positive(sum_of_all_weights)) {
        return false;
    }

    // calculate an overall weight
    for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
        _blend_weights[i] = (hpos_blend_weights[i] + vpos_blend_weights[i] + spd_blend_weights[i]) / sum_of_all_weights;
    }

    return true;
}

/*
 calculate a blended GPS state
*/
void AP_GPS::calc_blended_state(void)
{
    // initialise the blended states so we can accumulate the results using the weightings for each GPS receiver
    state[GPS_BLENDED_INSTANCE].instance = GPS_BLENDED_INSTANCE;
    state[GPS_BLENDED_INSTANCE].status = NO_FIX;
    state[GPS_BLENDED_INSTANCE].time_week_ms = 0;
    state[GPS_BLENDED_INSTANCE].time_week = 0;
    state[GPS_BLENDED_INSTANCE].ground_speed = 0.0f;
    state[GPS_BLENDED_INSTANCE].ground_course = 0.0f;
    state[GPS_BLENDED_INSTANCE].hdop = GPS_UNKNOWN_DOP;
    state[GPS_BLENDED_INSTANCE].vdop = GPS_UNKNOWN_DOP;
    state[GPS_BLENDED_INSTANCE].num_sats = 0;
    state[GPS_BLENDED_INSTANCE].velocity.zero();
    state[GPS_BLENDED_INSTANCE].speed_accuracy = 1e6f;
    state[GPS_BLENDED_INSTANCE].horizontal_accuracy = 1e6f;
    state[GPS_BLENDED_INSTANCE].vertical_accuracy = 1e6f;
    state[GPS_BLENDED_INSTANCE].have_vertical_velocity = false;
    state[GPS_BLENDED_INSTANCE].have_speed_accuracy = false;
    state[GPS_BLENDED_INSTANCE].have_horizontal_accuracy = false;
    state[GPS_BLENDED_INSTANCE].have_vertical_accuracy = false;
    state[GPS_BLENDED_INSTANCE].location = {};

    _blended_antenna_offset.zero();
    _blended_lag_sec = 0;

#if HAL_LOGGING_ENABLED
    const uint32_t last_blended_message_time_ms = timing[GPS_BLENDED_INSTANCE].last_message_time_ms;
#endif
    timing[GPS_BLENDED_INSTANCE].last_fix_time_ms = 0;
    timing[GPS_BLENDED_INSTANCE].last_message_time_ms = 0;

    // combine the states into a blended solution
    for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
        // use the highest status
        if (state[i].status > state[GPS_BLENDED_INSTANCE].status) {
            state[GPS_BLENDED_INSTANCE].status = state[i].status;
        }

        // calculate a blended average velocity
        state[GPS_BLENDED_INSTANCE].velocity += state[i].velocity * _blend_weights[i];

        // report the best valid accuracies and DOP metrics

        if (state[i].have_horizontal_accuracy && state[i].horizontal_accuracy > 0.0f && state[i].horizontal_accuracy < state[GPS_BLENDED_INSTANCE].horizontal_accuracy) {
            state[GPS_BLENDED_INSTANCE].have_horizontal_accuracy = true;
            state[GPS_BLENDED_INSTANCE].horizontal_accuracy = state[i].horizontal_accuracy;
        }

        if (state[i].have_vertical_accuracy && state[i].vertical_accuracy > 0.0f && state[i].vertical_accuracy < state[GPS_BLENDED_INSTANCE].vertical_accuracy) {
            state[GPS_BLENDED_INSTANCE].have_vertical_accuracy = true;
            state[GPS_BLENDED_INSTANCE].vertical_accuracy = state[i].vertical_accuracy;
        }

        if (state[i].have_vertical_velocity) {
            state[GPS_BLENDED_INSTANCE].have_vertical_velocity = true;
        }

        if (state[i].have_speed_accuracy && state[i].speed_accuracy > 0.0f && state[i].speed_accuracy < state[GPS_BLENDED_INSTANCE].speed_accuracy) {
            state[GPS_BLENDED_INSTANCE].have_speed_accuracy = true;
            state[GPS_BLENDED_INSTANCE].speed_accuracy = state[i].speed_accuracy;
        }

        if (state[i].hdop > 0 && state[i].hdop < state[GPS_BLENDED_INSTANCE].hdop) {
            state[GPS_BLENDED_INSTANCE].hdop = state[i].hdop;
        }

        if (state[i].vdop > 0 && state[i].vdop < state[GPS_BLENDED_INSTANCE].vdop) {
            state[GPS_BLENDED_INSTANCE].vdop = state[i].vdop;
        }

        if (state[i].num_sats > 0 && state[i].num_sats > state[GPS_BLENDED_INSTANCE].num_sats) {
            state[GPS_BLENDED_INSTANCE].num_sats = state[i].num_sats;
        }

        // report a blended average GPS antenna position
        Vector3f temp_antenna_offset = _antenna_offset[i];
        temp_antenna_offset *= _blend_weights[i];
        _blended_antenna_offset += temp_antenna_offset;

        // blend the timing data
        if (timing[i].last_fix_time_ms > timing[GPS_BLENDED_INSTANCE].last_fix_time_ms) {
            timing[GPS_BLENDED_INSTANCE].last_fix_time_ms = timing[i].last_fix_time_ms;
        }
        if (timing[i].last_message_time_ms > timing[GPS_BLENDED_INSTANCE].last_message_time_ms) {
            timing[GPS_BLENDED_INSTANCE].last_message_time_ms = timing[i].last_message_time_ms;
        }
    }

    /*
     * Calculate an instantaneous weighted/blended average location from the available GPS instances and store in the _output_state.
     * This will be statistically the most likely location, but will be not stable enough for direct use by the autopilot.
    */

    // Use the GPS with the highest weighting as the reference position
    float best_weight = 0.0f;
    uint8_t best_index = 0;
    for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
        if (_blend_weights[i] > best_weight) {
            best_weight = _blend_weights[i];
            best_index = i;
            state[GPS_BLENDED_INSTANCE].location = state[i].location;
        }
    }

    // Calculate the weighted sum of horizontal and vertical position offsets relative to the reference position
    Vector2f blended_NE_offset_m;
    float blended_alt_offset_cm = 0.0f;
    blended_NE_offset_m.zero();
    for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
        if (_blend_weights[i] > 0.0f && i != best_index) {
            blended_NE_offset_m += state[GPS_BLENDED_INSTANCE].location.get_distance_NE(state[i].location) * _blend_weights[i];
            blended_alt_offset_cm += (float)(state[i].location.alt - state[GPS_BLENDED_INSTANCE].location.alt) * _blend_weights[i];
        }
    }

    // Add the sum of weighted offsets to the reference location to obtain the blended location
    state[GPS_BLENDED_INSTANCE].location.offset(blended_NE_offset_m.x, blended_NE_offset_m.y);
    state[GPS_BLENDED_INSTANCE].location.alt += (int)blended_alt_offset_cm;

    // Calculate ground speed and course from blended velocity vector
    state[GPS_BLENDED_INSTANCE].ground_speed = norm(state[GPS_BLENDED_INSTANCE].velocity.x, state[GPS_BLENDED_INSTANCE].velocity.y);
    state[GPS_BLENDED_INSTANCE].ground_course = wrap_360(degrees(atan2f(state[GPS_BLENDED_INSTANCE].velocity.y, state[GPS_BLENDED_INSTANCE].velocity.x)));

    // If the GPS week is the same then use a blended time_week_ms
    // If week is different, then use time stamp from GPS with largest weighting
    // detect inconsistent week data
    uint8_t last_week_instance = 0;
    bool weeks_consistent = true;
    for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
        if (last_week_instance == 0 && _blend_weights[i] > 0) {
            // this is our first valid sensor week data
            last_week_instance = state[i].time_week;
        } else if (last_week_instance != 0 && _blend_weights[i] > 0 && last_week_instance != state[i].time_week) {
            // there is valid sensor week data that is inconsistent
            weeks_consistent = false;
        }
    }
    // calculate output
    if (!weeks_consistent) {
        // use data from highest weighted sensor
        state[GPS_BLENDED_INSTANCE].time_week = state[best_index].time_week;
        state[GPS_BLENDED_INSTANCE].time_week_ms = state[best_index].time_week_ms;
    } else {
        // use week number from highest weighting GPS (they should all have the same week number)
        state[GPS_BLENDED_INSTANCE].time_week = state[best_index].time_week;
        // calculate a blended value for the number of ms lapsed in the week
        double temp_time_0 = 0.0;
        for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
            if (_blend_weights[i] > 0.0f) {
                temp_time_0 += (double)state[i].time_week_ms * (double)_blend_weights[i];
            }
        }
        state[GPS_BLENDED_INSTANCE].time_week_ms = (uint32_t)temp_time_0;
    }

    // calculate a blended value for the timing data and lag
    double temp_time_1 = 0.0;
    double temp_time_2 = 0.0;
    for (uint8_t i=0; i<GPS_MAX_RECEIVERS; i++) {
        if (_blend_weights[i] > 0.0f) {
            temp_time_1 += (double)timing[i].last_fix_time_ms * (double) _blend_weights[i];
            temp_time_2 += (double)timing[i].last_message_time_ms * (double)_blend_weights[i];
            float gps_lag_sec = 0;
            get_lag(i, gps_lag_sec);
            _blended_lag_sec += gps_lag_sec * _blend_weights[i];
        }
    }
    timing[GPS_BLENDED_INSTANCE].last_fix_time_ms = (uint32_t)temp_time_1;
    timing[GPS_BLENDED_INSTANCE].last_message_time_ms = (uint32_t)temp_time_2;

#if HAL_LOGGING_ENABLED
    if (timing[GPS_BLENDED_INSTANCE].last_message_time_ms > last_blended_message_time_ms &&
        should_log()) {
        Write_GPS(GPS_BLENDED_INSTANCE);
    }
#endif
}
#endif // GPS_BLENDED_INSTANCE

bool AP_GPS::is_healthy(uint8_t instance) const
{
    if (instance >= GPS_MAX_INSTANCES) {
        return false;
    }

    if (get_type(_primary.get()) == GPS_TYPE_NONE) {
        return false;
    }

    /*
      allow two lost frames before declaring the GPS unhealthy, but
      require the average frame rate to be close to 5Hz. We allow for
      a bit higher average for a rover due to the packet loss that
      happens with the RTCMv3 data
     */
    const uint8_t delay_threshold = 2;
    const float delay_avg_max = _type[instance] == GPS_TYPE_UBLOX_RTK_ROVER?245:215;
    const GPS_timing &t = timing[instance];
    bool delay_ok = (t.delayed_count < delay_threshold) &&
        t.average_delta_ms < delay_avg_max &&
        state[instance].lagged_sample_count < 5;

#if defined(GPS_BLENDED_INSTANCE)
    if (instance == GPS_BLENDED_INSTANCE) {
        return delay_ok && blend_health_check();
    }
#endif

    return delay_ok && drivers[instance] != nullptr &&
           drivers[instance]->is_healthy();
}

bool AP_GPS::prepare_for_arming(void) {
    bool all_passed = true;
    for (uint8_t i = 0; i < GPS_MAX_RECEIVERS; i++) {
        if (drivers[i] != nullptr) {
            all_passed &= drivers[i]->prepare_for_arming();
        }
    }
    return all_passed;
}

bool AP_GPS::backends_healthy(char failure_msg[], uint16_t failure_msg_len) {
    for (uint8_t i = 0; i < GPS_MAX_RECEIVERS; i++) {
#if HAL_ENABLE_LIBUAVCAN_DRIVERS
        if (_type[i] == GPS_TYPE_UAVCAN) {
            if (!AP_GPS_UAVCAN::backends_healthy(failure_msg, failure_msg_len)) {
                return false;
            }
        }
#endif
        if (_type[i] == GPS_TYPE_UBLOX_RTK_ROVER) {
            if (AP_HAL::millis() - state[i].gps_yaw_time_ms > 15000) {
                hal.util->snprintf(failure_msg, failure_msg_len, "GPS[%u] yaw not available", unsigned(i+1));
                return false;
            }
        }
    }
    return true;
}

bool AP_GPS::logging_failed(void) const {
    if (!logging_enabled()) {
        return false;
    }

    for (uint8_t i = 0; i < GPS_MAX_RECEIVERS; i++) {
        if ((drivers[i] != nullptr) && !(drivers[i]->logging_healthy())) {
            return true;
        }
    }

    return false;
}

// get iTOW, if supported, zero otherwie
uint32_t AP_GPS::get_itow(uint8_t instance) const
{
    if (instance >= GPS_MAX_RECEIVERS || drivers[instance] == nullptr) {
        return 0;
    }
    return drivers[instance]->get_last_itow();
}

bool AP_GPS::get_error_codes(uint8_t instance, uint32_t &error_codes) const
{
    if (instance >= GPS_MAX_RECEIVERS || drivers[instance] == nullptr) {
        return false;
    }

    return drivers[instance]->get_error_codes(error_codes);
}

// Logging support:
// Write an GPS packet
void AP_GPS::Write_GPS(uint8_t i)
{
    const uint64_t time_us = AP_HAL::micros64();
    const struct Location &loc = location(i);
    const Vector3f &vel = velocity(i);

    float yaw_deg=0, yaw_accuracy_deg=0;
    uint32_t yaw_time_ms;
    gps_yaw_deg(i, yaw_deg, yaw_accuracy_deg, yaw_time_ms);

    const struct log_GPS pkt {
        LOG_PACKET_HEADER_INIT(LOG_GPS_MSG),
        time_us       : time_us,
        instance      : i,
        status        : (uint8_t)status(i),
        gps_week_ms   : time_week_ms(i),
        gps_week      : time_week(i),
        num_sats      : num_sats(i),
        hdop          : get_hdop(i),
        latitude      : loc.lat,
        longitude     : loc.lng,
        altitude      : loc.alt,
        ground_speed  : ground_speed(i),
        ground_course : ground_course(i),
        vel_z         : velocity(i).z,
        yaw           : yaw_deg,
        used          : (uint8_t)(AP::gps().primary_sensor() == i)
    };
    AP::logger().WriteBlock(&pkt, sizeof(pkt));

    /* write auxiliary accuracy information as well */
    float hacc = 0, vacc = 0, sacc = 0;
    horizontal_accuracy(i, hacc);
    vertical_accuracy(i, vacc);
    speed_accuracy(i, sacc);
    struct log_GPA pkt2{
        LOG_PACKET_HEADER_INIT(LOG_GPA_MSG),
        time_us       : time_us,
        instance      : i,
        vdop          : get_vdop(i),
        hacc          : (uint16_t)MIN((hacc*100), UINT16_MAX),
        vacc          : (uint16_t)MIN((vacc*100), UINT16_MAX),
        sacc          : (uint16_t)MIN((sacc*100), UINT16_MAX),
        yaw_accuracy  : yaw_accuracy_deg,
        have_vv       : (uint8_t)have_vertical_velocity(i),
        sample_ms     : last_message_time_ms(i),
        delta_ms      : last_message_delta_time_ms(i)
    };
    AP::logger().WriteBlock(&pkt2, sizeof(pkt2));

    AP::logger().Write( "GPD", "TimeUS, I, OrigLat, OrigLng, OrigAlt, delLat, delLng, delAlt",
                        "s#DUmDUm",
                        "F-GGBGGB",
                        "QBLLeLLe",
                        time_us,
                        i,
                        (int32_t)loc.orig_lat,
                        (int32_t)loc.orig_lng,
                        (int32_t)loc.orig_alt,
                        (int32_t)loc.delta_lat,
                        (int32_t)loc.delta_lng,
                        (int32_t)loc.delta_alt
                        );

    AP::logger().Write( "GPV", "TimeUS, I, VelNE, VelN, VelE, VelD",
                        "s#nnnn",
                        "F-0000",
                        "QBffff",
                        time_us,
                        i,
                        vel.xy().length(),
                        vel.x,
                        vel.y,
                        vel.z
                        );

    write_GNSS_stats(i);
}

/*
  get GPS based yaw
 */
bool AP_GPS::gps_yaw_deg(uint8_t instance, float &yaw_deg, float &accuracy_deg, uint32_t &time_ms) const
{
#if GPS_MAX_RECEIVERS > 1
    if (instance < GPS_MAX_RECEIVERS &&
        _type[instance] == GPS_TYPE_UBLOX_RTK_BASE &&
        _type[instance^1] == GPS_TYPE_UBLOX_RTK_ROVER) {
        // return the yaw from the rover
        instance ^= 1;
    }
#endif
    if (!have_gps_yaw(instance)) {
        return false;
    }
    yaw_deg = state[instance].gps_yaw;

    // get lagged timestamp
    time_ms = state[instance].gps_yaw_time_ms;
    float lag_s;
    if (get_lag(instance, lag_s)) {
        uint32_t lag_ms = lag_s * 1000;
        time_ms -= lag_ms;
    }

    if (state[instance].have_gps_yaw_accuracy) {
        accuracy_deg = state[instance].gps_yaw_accuracy;
    } else {
        // fall back to 10 degrees as a generic default
        accuracy_deg = 10;
    }
    return true;
}

/*
  set that EKF is initialized with GPS based yaw
 */
void AP_GPS::set_ekf_init_status(uint8_t instance, bool init_status)
{
#if GPS_MAX_RECEIVERS > 1
    if (instance < GPS_MAX_RECEIVERS &&
        _type[instance] == GPS_TYPE_UBLOX_RTK_BASE &&
        _type[instance^1] == GPS_TYPE_UBLOX_RTK_ROVER) {
        // return the yaw from the rover
        instance ^= 1;
    }
#endif
    if (!have_gps_yaw(instance)) {
        return;
    }
    state[instance].ekf_heading_initialized = init_status;
}

// is GPS heading OK/valid ?
bool AP_GPS::is_yaw_valid(uint8_t instance) const
{
    // Checking GNSS vs. EKF Heading (i.e. making sure EKF has converged to GNSS' value) :
    // ----------------------------------------------------------------------------------
        
    // Bypass, if this value is set negative
    if (_prearm_yaw_error < 0) {
        return true;
    }
    // ignore, if primary GPS is not configured for yaw 
    if (!have_gps_yaw_configured(primary_instance)) {
        return true;
    }

    float yaw_deg = 0.0f, yaw_accuracy_deg = 0.0f;
    uint32_t yaw_time_ms;
    // float raw_compass_heading = AP::ahrs().get_raw_compass_heading();
    // float heading_from_dcm = AP::ahrs().get_dcm_heading();

    if (!gps_yaw_deg(primary_instance, yaw_deg, yaw_accuracy_deg, yaw_time_ms)) {
        return false;
    }
    // primary GPS configured for yaw but no data (i.e. yaw = 0)
    if (is_equal(yaw_deg, 0.0f)) {
        return false;
    }
    float allowed_prearm_yaw_error = MAX(MIN(_prearm_yaw_error, 15), 0); // min & max yaw bias allowed is between 0 & 15 deg.
    if (abs(heading_diff(yaw_deg, (float)AP::ahrs().yaw_sensor/100.0f )) > allowed_prearm_yaw_error) {
        return false;
    }

    // Checking GNSS vs. Compass Heading :
    // ----------------------------------
    // float raw_compass_heading = AP::ahrs().get_raw_compass_heading();
    // float heading_from_dcm = AP::ahrs().get_dcm_heading();

    // Bypass, if this value is set negative
    if (_prearm_comp_yaw_error < 0) {
        return true;
    }

    Vector3f euler;
    if (AP::ahrs().get_secondary_attitude(euler)) {
        allowed_prearm_yaw_error = MAX(MIN(_prearm_comp_yaw_error, 35), 0); // min & max yaw bias allowed is between 0 & 35 deg.
        if (abs(heading_diff(yaw_deg, euler.z)) > allowed_prearm_yaw_error) {
            return false;
        }
    }
    return true;
}

namespace AP {

AP_GPS &gps()
{
    return *AP_GPS::get_singleton();
}

};

// whether to enable the "No GPS messages" timeout checks & also setting up timeout value (only for NMEA GPS)
void AP_GPS::setup_nmea_gps_timeout(bool enable_failsafe, bool enable_warning, bool allow_baro_fallback)
{
    for (uint8_t i=0; i<num_instances; i++) {
        if (drivers[i] != nullptr) {
            drivers[i]->raw_logging_enabled = _log_raw_gps_msg > 0 ? true : false;
        
            if (_type[i] == GPS_TYPE_NMEA ||
                _type[i] == GPS_TYPE_HEMI ||
                _type[i] == GPS_TYPE_ALLYSTAR) {
                drivers[i]->timeout_dur_ms = constrain_float(_gps_msg_timeout_sec, 0.5, 10)*1000; // constraining the parameter value within 0.5 & 10seconds

                if (_fs_gps_msg_timeout_sec > 0) {
                    drivers[i]->fs_msg_timeout_dur_ms = constrain_float(_fs_gps_msg_timeout_sec, 5, 20)*1000; // constraining the parameter value within 5 & 20seconds

                    if (drivers[i]->timeout_dur_ms >= drivers[i]->fs_msg_timeout_dur_ms) {
                        drivers[i]->timeout_dur_ms = constrain_float(drivers[i]->fs_msg_timeout_dur_ms/1000-10, 0.5, 10)*1000;
                        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "param: GPS_MSG_TIMEOUT >= GPS_MSG_TMOUT_FS, constrained GPS_MSG_TIMEOUT = %ums", (uint16_t)drivers[i]->timeout_dur_ms);
                    }
                } else {
                    // If GPS_MSG_TMOUT_FS = 0, then disabling GPS-message-timeout failsafe
                    drivers[i]->fs_msg_timeout_dur_ms = 0;
                }

                if (_fs_gps_status_timeout_sec > 0) {
                    drivers[i]->fs_status_timeout_dur_ms = constrain_float(_fs_gps_status_timeout_sec, 10, 60)*1000; // constraining the parameter value within 10 & 60seconds
                }

                if (drivers[i]->enable_timeout_checks != enable_warning) {
                    drivers[i]->enable_timeout_checks = enable_warning;
                    drivers[i]->enable_timeout_checks ? GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS %i: Enabled status/NMEA-msg timeout checks", i+1) : GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS %i: Disabled status/NMEA-msg timeout checks", i+1);
                }

                if (drivers[i]->gps_baro_fallback.allowed != allow_baro_fallback) {
                    drivers[i]->gps_baro_fallback.allowed = allow_baro_fallback; // fallback is allowed only when GPS failsafes are enabled & flying
                    enable_fallback_for_flight(i, allow_baro_fallback);
                    
                    // Reset degraded accuracy values when disabling fallback (on landing)
                    // This prevents degraded values from persisting into next flight without power cycle
                    if (!allow_baro_fallback && state[i].have_horizontal_accuracy && state[i].horizontal_accuracy >= 100.0f) {
                        // Reset if currently using degraded accuracy values (100m indicates power-loss freeze)
                        state[i].have_horizontal_accuracy = false;
                        state[i].have_vertical_accuracy = false;
                        state[i].have_speed_accuracy = false;
                    }
                    
                    if (drivers[i]->gps_baro_fallback.allowed) {
                        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS %i: Enabled GPS-Baro Alt fallback", i+1);
                        gcs().send_error_code("0x160E", "GPS %i: Enabled GPS-Baro Alt fallback", i+1);
                    } else {
                        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS %i: Disabled GPS-Baro Alt fallback", i+1);
                        gcs().send_error_code("0x160F", "GPS %i: Disabled GPS-Baro Alt fallback", i+1);
                    }
                }

                if (drivers[i]->enable_timeout_failsafe != enable_failsafe) {
                    drivers[i]->enable_timeout_failsafe = enable_failsafe;
                    
                    if (drivers[i]->enable_timeout_failsafe) {
                        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS %i: Enabled status/NMEA-msg timeout failsafes", i+1);
                        gcs().send_error_code("0x1610", "GPS %i: Enabled status/NMEA-msg timeout failsafes", i+1);
                    } else {
                        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS %i: Disabled status/NMEA-msg timeout failsafes", i+1);
                        gcs().send_error_code("0x1611", "GPS %i: Disabled status/NMEA-msg timeout failsafes", i+1);
                    }
                }
                
                if (drivers[i]->enable_BD922_mode != _enable_bd992_messages) {
                    drivers[i]->enable_BD922_mode = _enable_bd992_messages;
                }

                if (drivers[i]->heading_offset != _gnss_heading_offset) {
                    drivers[i]->heading_offset = _gnss_heading_offset;
                }

                // GPS-Baro Fallback Mode (0-2)
                const uint8_t baro_fallback_mode = constrain_int16(_baro_fallback_mode, 0, 2);
                if (drivers[i]->gps_baro_fallback.fallback_mode != baro_fallback_mode) {
                    drivers[i]->gps_baro_fallback.fallback_mode = baro_fallback_mode;
                }

                // Altitude change threshold (100-1000 cm/s)
                const uint16_t baro_fallback_threshold = constrain_int16(_baro_fallback_threshold, 100, 1000);
                if (drivers[i]->gps_baro_fallback.allowed_alt_change_cm_per_sec != baro_fallback_threshold) {
                    drivers[i]->gps_baro_fallback.allowed_alt_change_cm_per_sec = baro_fallback_threshold;
                }

                // Position change threshold (100-3000 cm/s)
                const uint16_t baro_fallback_pos_rate_threshold = constrain_int16(_baro_fallback_pos_rate_threshold, 100, 3000);
                if (drivers[i]->gps_baro_fallback.allowed_pos_change_cm_per_sec != baro_fallback_pos_rate_threshold) {
                    drivers[i]->gps_baro_fallback.allowed_pos_change_cm_per_sec = baro_fallback_pos_rate_threshold;
                }

                // Exit Alt threshold (50-500 cm)
                const uint16_t baro_fallback_exit_threshold = constrain_int16(_baro_fallback_exit_threshold, 50, 500);
                if (drivers[i]->gps_baro_fallback.exit_alt_diff_threshold_cm != baro_fallback_exit_threshold) {
                    drivers[i]->gps_baro_fallback.exit_alt_diff_threshold_cm = baro_fallback_exit_threshold;
                }

                // Filter for Baro data (0-1)
                const float baro_alpha = constrain_float(_baro_alpha, 0.0f, 1.0f);
                if (!is_zero(drivers[i]->gps_baro_fallback.filt_alpha - baro_alpha)) {
                    drivers[i]->gps_baro_fallback.filt_alpha = baro_alpha;
                }

                // Exit Alt rate threshold (200-1500 cm)
                const uint16_t baro_fallback_exit_rate_threshold = constrain_int16(_baro_fallback_exit_rate_threshold, 200, 1500);
                if (drivers[i]->gps_baro_fallback.max_rate_diff_exit_cm_per_sec != baro_fallback_exit_rate_threshold) {
                    drivers[i]->gps_baro_fallback.max_rate_diff_exit_cm_per_sec = baro_fallback_exit_rate_threshold;
                }

                // Maximum wait time (5-300 seconds -> milliseconds)
                const uint16_t baro_fallback_rec_max_wait = constrain_float(_baro_fallback_recovery_max_wait, 0.0f, 300.f) * 1000;
                if (drivers[i]->gps_baro_fallback.alt_recovery_max_wait_ms != baro_fallback_rec_max_wait) {
                    drivers[i]->gps_baro_fallback.alt_recovery_max_wait_ms = baro_fallback_rec_max_wait;
                }

                // GUIDED mode delay (0.5-5 seconds -> milliseconds)
                const uint16_t baro_fallback_guided_delay = constrain_float(_baro_fallback_guided_delay, 0.0f, 5.0f) * 1000;
                if (drivers[i]->gps_baro_fallback.guided_mode_delay_ms != baro_fallback_guided_delay) {
                    drivers[i]->gps_baro_fallback.guided_mode_delay_ms = baro_fallback_guided_delay;
                }

                // Exit persistence time (1-15 seconds -> milliseconds)
                const uint16_t baro_fallback_persistence = constrain_float(_baro_fallback_persistence, 1.0f, 15.0f) * 1000;
                if (drivers[i]->gps_baro_fallback.exit_persistence_ms != baro_fallback_persistence) {
                    drivers[i]->gps_baro_fallback.exit_persistence_ms = baro_fallback_persistence;
                }

                // Re-entry debounce time (1-10 seconds -> milliseconds)
                const uint16_t baro_fallback_debounce = constrain_float(_baro_fallback_debounce, 1.0f, 10.0f) * 1000;
                if (drivers[i]->gps_baro_fallback.reentry_debounce_ms != baro_fallback_debounce) {
                    drivers[i]->gps_baro_fallback.reentry_debounce_ms = baro_fallback_debounce;
                }
            }
        }
    }
}

void AP_GPS::status_shift_decaying_setup(bool value) {
    for (uint8_t i=0; i<num_instances; i++) {
        if (drivers[i]->enable_status_shift_decay != value) {
            drivers[i]->enable_status_shift_decay = value;
            drivers[i]->enable_status_shift_decay ? GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Test feature -Status shift delta decay- enabled") : GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Test feature -Status shift delta decay- disabled");
        }
    }
}

// REPLACE the entire update_baro_for_fallback() function

void AP_GPS::update_baro_for_fallback(int32_t baro_alt_cm)
{
    uint32_t now = AP_HAL::millis();
    
    for (uint8_t i = 0; i < GPS_MAX_RECEIVERS; i++) {
        if (drivers[i] != nullptr) {
            drivers[i]->gps_baro_fallback.baro_alt_cm = baro_alt_cm;
            drivers[i]->update_baro_data();

            // driver will be inactive and need to handle the altitude variations for 4 seconds until the driver is deleted
            if (drivers[i]->gps_baro_fallback.in_fallback && drivers[i]->gps_baro_fallback.glitch_type == GLITCH_POWER_LOSS) {
                drivers[i]->gps_baro_fallback.fallback_alt = baro_alt_cm + drivers[i]->gps_baro_fallback.baro_gps_offset;
                state[i].location.alt = drivers[i]->gps_baro_fallback.fallback_alt;
                state[i].status = GPS_OK_FIX_3D_DGPS;  // Keep valid for EKF
            }

        } else if (preserved_fallback[i].was_in_fallback) {
            // Handle no-driver period

            // Expire after no-driver fallback timeout duration
            if ((now - preserved_fallback[i].preserved_at_ms) > GPS_NO_DRIVER_FALLBACK_TIMEOUT_MS) {
                // Explicitly zero PreservedFallbackState instead of memset (avoids non-trivial type warning)
                preserved_fallback[i].instance_type = GPS_TYPE_NONE;
                preserved_fallback[i].was_in_fallback = false;
                preserved_fallback[i].baro_gps_offset = 0;
                preserved_fallback[i].fallback_alt = 0;
                preserved_fallback[i].glitch_type = 0;
                preserved_fallback[i].previous_flight_mode = 0;
                preserved_fallback[i].should_restore_mode = false;
                preserved_fallback[i].fallback_start_ms = 0;
                preserved_fallback[i].failsafe_triggered = false;
                preserved_fallback[i].preserved_at_ms = 0;
                state[i].status = NO_GPS;
                continue;
            }
            
            // Calculate and apply fallback altitude
            int32_t fallback_alt = baro_alt_cm + preserved_fallback[i].baro_gps_offset;
            state[i].location.alt = fallback_alt;
            preserved_fallback[i].fallback_alt = fallback_alt;           
        }
    }
}

// Validate GPS recovery with comprehensive checks
bool AP_GPS::validate_gps_recovery(uint8_t instance)
{
    if (instance >= GPS_MAX_INSTANCES || drivers[instance] == nullptr) {
        return false;
    }
    
    // 1. Fix status check - minimum 3D-DGPS fix
    if (state[instance].status < GPS_OK_FIX_3D_DGPS) {
        return false;
    }
    
    // 2. Satellite count - minimum 12 satellites
    if (state[instance].num_sats < 12) {
        return false;
    }
    
    // 3. HDOP check - maximum 1.0 (100 in cm units)
    if (state[instance].hdop > 100) {
        return false;
    }
    
    // 4. SNR check (for K827/BD992 if available)
    if (drivers[instance]->have_k827_stations_info) {
        if (drivers[instance]->base_snr_quality < 80) {
            return false;
        }
    }
    
    auto& fb = drivers[instance]->gps_baro_fallback;
    
    // 5. Altitude rate stability
    if (fabsf(fb.smoothed_rate_difference) > fb.max_rate_diff_exit_cm_per_sec) {
        return false;
    }
    
    // 6. Altitude difference
    if (abs(state[instance].location.alt - fb.fallback_alt) > fb.exit_alt_diff_threshold_cm) {
        return false;
    }
    
    return true;
}

void AP_GPS::update_vehicle_mode_number(uint8_t mode_number)
{
    for (uint8_t i=0; i<num_instances; i++) {
        if (drivers[i] != nullptr) {
            drivers[i]->gps_baro_fallback.current_flight_mode = mode_number;
        }
    }
}

bool AP_GPS::set_mode(uint8_t &mode, uint8_t &reason, bool &spray_status)
{
    for (uint8_t i=0; i<num_instances; i++) {
        if (drivers[i]->mode_change_requested && !drivers[i]->mode_changed) {
            mode = drivers[i]->change_mode_to;
            reason = drivers[i]->mode_reason;
            spray_status = drivers[i]->spray_on_off;

            drivers[i]->mode_changed = true;
            return drivers[i]->mode_changed;
        }
    }
    return false;
}

// Query GPS data status (after checking GPS data)
bool AP_GPS::gps_data_status(uint8_t instance, size_t buflen, char * buffer) const 
{
    if (instance < num_instances) {
        if (drivers[instance]->gps_data_is_good) {
            return true;
        } else {
            // this logic needs improvement (starting from GPS_backend side)
            if (state[instance].gps_yaw_configured) {
                strncpy(buffer, "bad GPS yaw data", buflen);
            } else {
                strncpy(buffer, "unknown reason", buflen);
            }
            return false;
        }
    }

    strncpy(buffer, "No such GPS instance", buflen);
    return false;
}

// check GPS failsafe status (only for NMEA GPS)
uint8_t AP_GPS::gps_failsafe_status(void) const
{
    uint8_t fs_status = 0;
    for (uint8_t i=0; i<num_instances; i++) {
        fs_status = MAX(fs_status, drivers[i]->gps_fs_trigger);
    }

    return fs_status;
}

// check GPS emergency triggered status (only for NMEA GPS)
bool AP_GPS::gps_fallback_failsafe_triggered(void) const
{
    bool emergency_triggered = false;
    for (uint8_t i=0; i<num_instances; i++) {
        emergency_triggered = emergency_triggered || drivers[i]->gps_baro_fallback.failsafe_mode_triggered;
    }

    return emergency_triggered;
}

// check GNSS satellites and accuracy status
void AP_GPS::write_GNSS_stats(uint8_t instance)
{
    uint64_t time_ms = AP_HAL::millis();
    if (instance >= num_instances || drivers[instance] == nullptr) {
        return;
    }

    uint8_t i = instance;
    bool other_logging_required = drivers[i]->enable_rawinfo_logging  || drivers[i]->enable_posstatus_logging || 
                                  drivers[i]->gsof_msg_num[8]         || drivers[i]->gsof_msg_num[27]         ||
                                  drivers[i]->gsof_msg_num[10]        || drivers[i]->gsof_msg_num[38]         ||
                                  drivers[i]->gsof_msg_num[40]        ||
                                  drivers[i]->have_k827_stations_info || drivers[i]->ybm_enabled              ||
                                  drivers[i]->gps_baro_fallback.fallback_mode;

    if (other_logging_required) {
        if (drivers[i]->gps_baro_fallback.fallback_mode) {
            const auto &fb = drivers[i]->gps_baro_fallback;
            
            float change_rate = 0.0f;
            if (fb.glitch_type == GlitchType::GLITCH_POSITION) {
                change_rate = fb.detected_pos_change_rate;
            } else if (fb.glitch_type == GlitchType::GLITCH_ALTITUDE) {
                change_rate = fb.detected_alt_change_rate;
            }

            AP::logger().Write( "GPBF", "TimeUS,I,Allow,Status,FailRate,Dur,ExtDur,ADiff,FBAlt,Off,SB,SR",
                                "s#--nssmmmmn",
                                "F-----------",
                                "QBBBffffffff",
                                AP_HAL::micros64(),
                                i,
                                ((uint8_t)fb.allowed*10 + (uint8_t)fb.glitch_type),
                                fb.fallback_status,
                                change_rate * 0.01f,                    // Convert cm/s to m/s
                                (float)fb.fallback_duration / 1000.0f,  // Convert ms to s
                                (float)fb.exit_duration / 1000.0f,      // Convert ms to s
                                (float)fb.alt_diff * 0.01f,             // Convert cm to m
                                (float)fb.fallback_alt * 0.01f,         // Convert cm to m
                                (float)fb.baro_gps_offset * 0.01f,      // Convert cm to m
                                (float)fb.smoothed_baro_alt_cm * 0.01f, // Convert cm to m
                                fb.smoothed_rate_difference * 0.01f     // Convert cm to m
                                );
        }
        if (drivers[i]->gsof_msg_num[8]) {
            AP::logger().Write( "GSVE", "TimeUS, I, VelFlag, VelNE, COG, VelD", // getting this info from GSOF message number 08
                "s#-ndn",
                "F-----",
                "QBBfff",
                AP_HAL::micros64(),
                i,
                drivers[i]->g_velocity_flag,
                drivers[i]->g_horizontal_vel,
                drivers[i]->g_ground_course,
                drivers[i]->g_vertical_vel
                );
        }
        if (drivers[i]->gsof_msg_num[27]) {
            AP::logger().Write( "GSAT", "TimeUS, I, Flag, SVsol, CalcM, Yaw, AntRng, YawVar, AntVar, HDT", // getting this info from GSOF message number 27
                "s#---dmdmd",
                "F---------",
                "QBBBBfffff",
                AP_HAL::micros64(),
                i,
                drivers[i]->g_attitude_flag,
                drivers[i]->g_attitude_num_of_sats_used,
                drivers[i]->g_calculation_mode,
                (float)drivers[i]->g_heading,
                (float)drivers[i]->g_antennae_range,
                drivers[i]->g_yaw_variance,
                drivers[i]->g_antennae_range_variance,
                drivers[i]->hdt_heading
                );
        }
        if (drivers[i]->gsof_msg_num[10] || drivers[i]->gsof_msg_num[38]) {
            AP::logger().Write( "GSCP", "TimeUS, I, CF, COff, FOff, SF, RTK, Age, NF1, NF2, Tect, PTyp", // getting this info from GSOF message number 10 & 38
                "s#----------",
                "F-----------",
                "QBBffBBfBBBB",
                AP_HAL::micros64(),
                i,
                drivers[i]->g_clock_flag,
                (float)drivers[i]->g_clock_offset,
                (float)drivers[i]->g_frequency_offset,
                drivers[i]->g_solution_flag,
                drivers[i]->g_rtk_condition,
                (float)drivers[i]->g_correction_age,
                drivers[i]->g_network_flag,
                drivers[i]->g_network_flag2,
                drivers[i]->g_tectonic_plate,
                drivers[i]->g_position_type
                );
        }
        if (drivers[i]->gsof_msg_num[40]) {
            AP::logger().Write( "GSLB", "TimeUS, I, MHz, SNR, XE, XM, VM, BM, M, HS, VS, IQ, FVal, MsHz", // getting this info from GSOF message number 40
                "s#------------",
                "F-------------",
                "QBffBBBBBfffBf",
                AP_HAL::micros64(),
                i,
                (float)drivers[i]->g_lband_sat_mhz,
                (float)drivers[i]->g_lband_sat_snr,
                drivers[i]->g_hpxp_engine,
                drivers[i]->g_hpxp_mode,
                drivers[i]->g_vbs_mode,
                drivers[i]->g_lband_beam_mode,
                drivers[i]->g_omnistar_motion,
                (float)drivers[i]->g_3sigma_horz,
                (float)drivers[i]->g_3sigma_vert,
                (float)drivers[i]->g_iq_ratio,
                drivers[i]->g_meas_freq_valid,
                (float)drivers[i]->g_meas_freq_hz
                );

            static char g_lband_sat_name_prev[6] = "";
            if ((strcmp(drivers[i]->g_lband_sat_name, g_lband_sat_name_prev) != 0) && AP::logger().vehicle_is_armed()) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "L-Band Sat = %s", drivers[i]->g_lband_sat_name);
                memcpy(g_lband_sat_name_prev, drivers[i]->g_lband_sat_name, sizeof(drivers[i]->g_lband_sat_name));
            }
        }
        if (drivers[i]->ybm_enabled) {
            AP::logger().Write( "GPYB", "TimeUS, I, SVtrk, SVsol, Yaw, AntRng, VelN, VelE, VelD, VelG", // getting this info from GPYBM message
                "s#--------",
                "F---------",
                "QBBBffffff",
                AP_HAL::micros64(),
                i,
                drivers[i]->ybm_sats_tracked,
                drivers[i]->ybm_sats_sol_used,
                drivers[i]->ybm_heading,
                drivers[i]->ybm_baseline_length,
                drivers[i]->ybm_vel_n,
                drivers[i]->ybm_vel_e,
                drivers[i]->ybm_vel_d,
                drivers[i]->ybm_vel_ground
                );
        }
        if (drivers[i]->have_k827_stations_info) {
            AP::logger().Write( "GPK1", "TimeUS, I, PosQ, AntSt, SVtrk, SVsol, SNR, SNRQ, Obs, HavT, Osc", // getting this info from KSXT & SYSRTS messages
                "s#---------",
                "F----------",
                "QBBBBBBBBBH",
                AP_HAL::micros64(),
                i,
                drivers[i]->position_quality,
                drivers[i]->base_antenna_status,
                drivers[i]->base_tracked_sats,
                drivers[i]->base_solution_sats,
                drivers[i]->base_snr_value,
                drivers[i]->base_snr_quality,
                drivers[i]->base_obstruction_percentage,
                drivers[i]->sys_time_available,
                drivers[i]->vcxo_oscillator_value
                );
            AP::logger().Write( "GPK2", "TimeUS, I, HdgQ, AntSt, SVtrk, SVsol, SNR, SNRQ, Obs", // getting this info from KSXT & SYSRTS messages
                "s#-------",
                "F--------",
                "QBBBBBBBB",
                AP_HAL::micros64(),
                i,
                drivers[i]->heading_quality,
                drivers[i]->rover_antenna_status,
                drivers[i]->rover_tracked_sats,
                drivers[i]->rover_solution_sats,
                drivers[i]->rover_snr_value,
                drivers[i]->rover_snr_quality,
                drivers[i]->rover_obstruction_percentage
                );
            AP::logger().Write( "GPKI", "TimeUS, I, CPUutil, CPUtemp, DRmode, IMUstat, StnID", // getting this info from SYSRTS message
                "s#-----",
                "F------",
                "QBBBBBH",
                AP_HAL::micros64(),
                i,
                drivers[i]->cpu_utilization,
                drivers[i]->cpu_temperature,
                drivers[i]->dead_reckoning_mode,
                drivers[i]->imu_status,
                drivers[i]->gga_station_id
                );
        }
        if (time_ms - last_gnss_stats_check[i] >= 500) {
            if (drivers[i]->enable_posstatus_logging) {
                AP::logger().Write( "GPI", "TimeUS, I, LatE, LngE, AltE, YawE, GP, GL, GA, BE, QZ, U1, U2", // getting this info from NMEA GNS & GST messages
                    "s#mmmd-------",
                    "F------------",
                    "QBffffbbbbbbb",
                    AP_HAL::micros64(),
                    i,
                    drivers[i]->latitude_error,
                    drivers[i]->longitude_error,
                    drivers[i]->altitude_error,
                    drivers[i]->heading_error,
                    drivers[i]->constellation_status[0],
                    drivers[i]->constellation_status[1],
                    drivers[i]->constellation_status[2],
                    drivers[i]->constellation_status[3],
                    drivers[i]->constellation_status[4],
                    drivers[i]->constellation_status[5],
                    drivers[i]->constellation_status[6]
                    );
            }
            if (drivers[i]->enable_rawinfo_logging) {
                AP::logger().Write( "GPE", "TimeUS, I, NE, EE, UE, RMSE, StdDevE, PAT, PPT", // getting this info from RAWDATA enhanced type 29
                    "s#mmmmmmm",
                    "F--------",
                    "QBfffffbb",
                    AP_HAL::micros64(),
                    i,
                    drivers[i]->north_pos_error,
                    drivers[i]->east_pos_error,
                    drivers[i]->up_pos_error,
                    drivers[i]->rms_pos_error,
                    drivers[i]->std_dev_pos_error,
                    drivers[i]->pos_augment_type,
                    drivers[i]->pos_process_type
                    );
                AP::logger().Write( "GPX", "TimeUS, I, CLKoff, CLKdrft, Motion, SVtrk, SVsol, Lat, Lng, Alt", // getting this info from RAWDATA enhanced type message
                    "s#-----ddm",
                    "F---------",
                    "QBffbbbfff",
                    AP_HAL::micros64(),
                    i,
                    drivers[i]->clock_offset,
                    drivers[i]->clock_drift,
                    drivers[i]->motion_state,
                    drivers[i]->sats_num_tracked,
                    drivers[i]->sats_num_used_in_solution,
                    (float)drivers[i]->r_latitude,
                    (float)drivers[i]->r_longitude,
                    (float)drivers[i]->r_altitude
                    );
            }
            last_gnss_stats_check[i] = time_ms;
        }
    }
}