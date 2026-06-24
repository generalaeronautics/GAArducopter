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
// Date: 2026-04-16


/*
 *  ArduCopter (also known as APM, APM:Copter or just Copter)
 *  Wiki:           copter.ardupilot.org
 *  Creator:        Jason Short
 *  Lead Developer: Randy Mackay
 *  Lead Tester:    Marco Robustini
 *  Based on code and ideas from the Arducopter team: Leonard Hall, Andrew Tridgell, Robert Lefebvre, Pat Hickey, Michael Oborne, Jani Hirvinen,
                                                      Olivier Adler, Kevin Hester, Arthur Benemann, Jonathan Challinger, John Arne Birkeland,
                                                      Jean-Louis Naudin, Mike Smith, and more
 *  Thanks to: Chris Anderson, Jordi Munoz, Jason Short, Doug Weibel, Jose Julio
 *
 *  Special Thanks to contributors (in alphabetical order by first name):
 *
 *  Adam M Rivera       :Auto Compass Declination
 *  Amilcar Lucas       :Camera mount library
 *  Andrew Tridgell     :General development, Mavlink Support
 *  Andy Piper          :Harmonic notch, In-flight FFT, Bi-directional DShot, various drivers
 *  Angel Fernandez     :Alpha testing
 *  AndreasAntonopoulous:GeoFence
 *  Arthur Benemann     :DroidPlanner GCS
 *  Benjamin Pelletier  :Libraries
 *  Bill King           :Single Copter
 *  Christof Schmid     :Alpha testing
 *  Craig Elder         :Release Management, Support
 *  Dani Saez           :V Octo Support
 *  Doug Weibel         :DCM, Libraries, Control law advice
 *  Emile Castelnuovo   :VRBrain port, bug fixes
 *  Gregory Fletcher    :Camera mount orientation math
 *  Guntars             :Arming safety suggestion
 *  HappyKillmore       :Mavlink GCS
 *  Hein Hollander      :Octo Support, Heli Testing
 *  Igor van Airde      :Control Law optimization
 *  Jack Dunkle         :Alpha testing
 *  James Goppert       :Mavlink Support
 *  Jani Hiriven        :Testing feedback
 *  Jean-Louis Naudin   :Auto Landing
 *  John Arne Birkeland :PPM Encoder
 *  Jose Julio          :Stabilization Control laws, MPU6k driver
 *  Julien Dubois       :PosHold flight mode
 *  Julian Oes          :Pixhawk
 *  Jonathan Challinger :Inertial Navigation, CompassMot, Spin-When-Armed
 *  Kevin Hester        :Andropilot GCS
 *  Max Levine          :Tri Support, Graphics
 *  Leonard Hall        :Flight Dynamics, Throttle, Loiter and Navigation Controllers
 *  Marco Robustini     :Lead tester
 *  Michael Oborne      :Mission Planner GCS
 *  Mike Smith          :Pixhawk driver, coding support
 *  Olivier Adler       :PPM Encoder, piezo buzzer
 *  Pat Hickey          :Hardware Abstraction Layer (HAL)
 *  Robert Lefebvre     :Heli Support, Copter LEDs
 *  Roberto Navoni      :Library testing, Porting to VRBrain
 *  Sandro Benigno      :Camera support, MinimOSD
 *  Sandro Tognana      :PosHold flight mode
 *  Sebastian Quilter   :SmartRTL
 *  ..and many more.
 *
 *  Code commit statistics can be found here: https://github.com/ArduPilot/ardupilot/graphs/contributors
 *  Wiki: https://copter.ardupilot.org/
 *
 */

#include "Copter.h"

#define FORCE_VERSION_H_INCLUDE
#include "version.h"
#undef FORCE_VERSION_H_INCLUDE

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#define SCHED_TASK(func, rate_hz, max_time_micros) SCHED_TASK_CLASS(Copter, &copter, func, rate_hz, max_time_micros)

/*
  scheduler table for fast CPUs - all regular tasks apart from the fast_loop()
  should be listed here, along with how often they should be called (in hz)
  and the maximum time they are expected to take (in microseconds)
 */
const AP_Scheduler::Task Copter::scheduler_tasks[] = {
    SCHED_TASK(rc_loop,              100,    130),
    SCHED_TASK(throttle_loop,         50,     75),
    SCHED_TASK_CLASS(AP_GPS, &copter.gps, update, 50, 200),
#if OPTFLOW == ENABLED
    SCHED_TASK_CLASS(OpticalFlow,          &copter.optflow,             update,         200, 160),
#endif
    SCHED_TASK(update_batt_compass,   10,    120),
    SCHED_TASK_CLASS(RC_Channels,          (RC_Channels*)&copter.g2.rc_channels,      read_aux_all,    10,     50),
    SCHED_TASK(arm_motors_check,      10,     50),
#if TOY_MODE_ENABLED == ENABLED
    SCHED_TASK_CLASS(ToyMode,              &copter.g2.toy_mode,         update,          10,  50),
#endif
    SCHED_TASK(auto_disarm_check,     10,     50),
    SCHED_TASK(auto_trim,             10,     75),
#if RANGEFINDER_ENABLED == ENABLED
    SCHED_TASK(read_rangefinder,      20,    100),
#endif
#if HAL_PROXIMITY_ENABLED
    SCHED_TASK_CLASS(AP_Proximity,         &copter.g2.proximity,        update,         200,  50),
#endif
#if BEACON_ENABLED == ENABLED
    SCHED_TASK_CLASS(AP_Beacon,            &copter.g2.beacon,           update,         400,  50),
#endif
    SCHED_TASK(update_altitude,       10,    100),
    SCHED_TASK(run_nav_updates,       50,    100),
    SCHED_TASK(update_throttle_hover,100,     90),
#if MODE_SMARTRTL_ENABLED == ENABLED
    SCHED_TASK_CLASS(ModeSmartRTL, &copter.mode_smartrtl,       save_position,    3, 100),
#endif
#if SPRAYER_ENABLED == ENABLED
    SCHED_TASK_CLASS(AC_Sprayer,           &copter.sprayer,             update,           3,  90),
#endif
    SCHED_TASK(three_hz_loop,          3,     75),
    SCHED_TASK_CLASS(AP_ServoRelayEvents,  &copter.ServoRelayEvents,      update_events, 50,     75),
    SCHED_TASK_CLASS(AP_Baro,              &copter.barometer,           accumulate,      50,  90),
#if AC_FENCE == ENABLED
    SCHED_TASK_CLASS(AC_Fence,             &copter.fence,               update,          10, 100),
#endif
#if PRECISION_LANDING == ENABLED
    SCHED_TASK(update_precland,      400,     50),
#endif
#if FRAME_CONFIG == HELI_FRAME
    SCHED_TASK(check_dynamic_flight,  50,     75),
#endif
#if LOGGING_ENABLED == ENABLED
    SCHED_TASK(fourhundred_hz_logging,400,    50),
#endif
    SCHED_TASK_CLASS(AP_Notify,            &copter.notify,              update,          50,  90),
    SCHED_TASK(one_hz_loop,            1,    100),
    SCHED_TASK(ekf_check,             10,     75),
    SCHED_TASK(check_ec_param_limits, 10,    75),
    SCHED_TASK(check_vibration,       10,     50),
    SCHED_TASK(gpsglitch_check,       10,     50),
    SCHED_TASK_CLASS(AP_GPS,               &copter.gps,                check_gps_parameters, 10, 50),
#if LANDING_GEAR_ENABLED == ENABLED
    SCHED_TASK(landinggear_update,    10,     75),
#endif
    SCHED_TASK(standby_update,        100,    75),
    SCHED_TASK(lost_vehicle_check,    10,     50),
    SCHED_TASK_CLASS(GCS,                  (GCS*)&copter._gcs,          update_receive, 400, 180),
    SCHED_TASK_CLASS(GCS,                  (GCS*)&copter._gcs,          update_send,    400, 550),
#if HAL_MOUNT_ENABLED
    SCHED_TASK_CLASS(AP_Mount,             &copter.camera_mount,        update,          50,  75),
#endif
#if CAMERA == ENABLED
    SCHED_TASK_CLASS(AP_Camera,            &copter.camera,              update,          50,  75),
#endif
#if LOGGING_ENABLED == ENABLED
    SCHED_TASK(ten_hz_logging_loop,   10,    350),
    SCHED_TASK(twentyfive_hz_logging, 25,    110),
    SCHED_TASK_CLASS(AP_Logger,      &copter.logger,           periodic_tasks, 400, 300),
#endif
    SCHED_TASK_CLASS(AP_InertialSensor,    &copter.ins,                 periodic,       400,  50),

    SCHED_TASK_CLASS(AP_Scheduler,         &copter.scheduler,           update_logging, 0.1,  75),
#if RPM_ENABLED == ENABLED
    SCHED_TASK(rpm_update,            40,    200),
#endif
    SCHED_TASK(compass_cal_update,   100,    100),
    SCHED_TASK(accel_cal_update,      10,    100),
    SCHED_TASK_CLASS(AP_TempCalibration,   &copter.g2.temp_calibration, update,          10, 100),
#if HAL_ADSB_ENABLED
    SCHED_TASK(avoidance_adsb_update, 10,    100),
#endif
#if ADVANCED_FAILSAFE == ENABLED
    SCHED_TASK(afs_fs_check,          10,    100),
#endif
#if AC_TERRAIN == ENABLED
    SCHED_TASK(terrain_update,        10,    100),
#endif
#if GRIPPER_ENABLED == ENABLED
    SCHED_TASK_CLASS(AP_Gripper,           &copter.g2.gripper,          update,          10,  75),
#endif
#if WINCH_ENABLED == ENABLED
    SCHED_TASK_CLASS(AP_Winch,             &copter.g2.winch,            update,          50,  50),
#endif
#ifdef USERHOOK_FASTLOOP
    SCHED_TASK(userhook_FastLoop,    100,     75),
#endif
#ifdef USERHOOK_50HZLOOP
    SCHED_TASK(userhook_50Hz,         50,     75),
#endif
#ifdef USERHOOK_MEDIUMLOOP
    SCHED_TASK(userhook_MediumLoop,   10,     75),
#endif
#ifdef USERHOOK_SLOWLOOP
    SCHED_TASK(userhook_SlowLoop,     3.3,    75),
#endif
#ifdef USERHOOK_SUPERSLOWLOOP
    SCHED_TASK(userhook_SuperSlowLoop, 1,   75),
#endif
#if BUTTON_ENABLED == ENABLED
    SCHED_TASK_CLASS(AP_Button,            &copter.button,           update,           5, 100),
#endif
#if STATS_ENABLED == ENABLED
    SCHED_TASK_CLASS(AP_Stats,             &copter.g2.stats,            update,           1, 100),
#endif
};

void Copter::get_scheduler_tasks(const AP_Scheduler::Task *&tasks,
                                 uint8_t &task_count,
                                 uint32_t &log_bit)
{
    tasks = &scheduler_tasks[0];
    task_count = ARRAY_SIZE(scheduler_tasks);
    log_bit = MASK_LOG_PM;
}

constexpr int8_t Copter::_failsafe_priorities[7];

// Main loop - 400hz
void Copter::fast_loop()
{
    // update INS immediately to get current gyro data populated
    ins.update();

    // run low level rate controllers that only require IMU data
    attitude_control->rate_controller_run();

    // send outputs to the motors library immediately
    motors_output();

    // run EKF state estimator (expensive)
    // --------------------
    read_AHRS();

#if FRAME_CONFIG == HELI_FRAME
    update_heli_control_dynamics();
    #if MODE_AUTOROTATE_ENABLED == ENABLED
        heli_update_autorotation();
    #endif
#endif //HELI_FRAME

    // Inertial Nav
    // --------------------
    read_inertia();

    // check if ekf has reset target heading or position
    check_ekf_reset();

    // run the attitude controllers
    update_flight_mode();

    // update home from EKF if necessary
    update_home_from_EKF();

    // check if we've landed or crashed
    update_land_and_crash_detectors();

#if HAL_MOUNT_ENABLED
    // camera mount's fast update
    camera_mount.update_fast();
#endif

    // log sensor health
    if (should_log(MASK_LOG_ANY)) {
        Log_Sensor_Health();
    }

    // Update angle history buffer at 2Hz to track maximum lean angles (16 samples = 8 seconds)
    bool in_althold = (flightmode == &mode_althold);
    // Use ANGLE_MAX_ALTH if set (non-zero), otherwise fall back to general ANGLE_MAX
    float angle_max_for_althold = (g2.angle_max_althold > 0) ? g2.angle_max_althold : aparm.angle_max;
    attitude_control->update_angle_history_buffer(in_althold, angle_max_for_althold);

    AP_Vehicle::fast_loop();
}

#ifdef ENABLE_SCRIPTING
// start takeoff to given altitude (for use by scripting)
bool Copter::start_takeoff(float alt)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    if (mode_guided.do_user_takeoff_start(alt * 100.0f)) {
        copter.set_auto_armed(true);
        return true;
    }
    return false;
}

// set target location (for use by scripting)
bool Copter::set_target_location(const Location& target_loc)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    return mode_guided.set_destination(target_loc);
}

// set target position (for use by scripting)
bool Copter::set_target_pos_NED(const Vector3f& target_pos, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool yaw_relative, bool terrain_alt)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    const Vector3f pos_neu_cm(target_pos.x * 100.0f, target_pos.y * 100.0f, -target_pos.z * 100.0f);

    return mode_guided.set_destination(pos_neu_cm, use_yaw, yaw_deg * 100.0, use_yaw_rate, yaw_rate_degs * 100.0, yaw_relative, terrain_alt);
}

// set target position and velocity (for use by scripting)
bool Copter::set_target_posvel_NED(const Vector3f& target_pos, const Vector3f& target_vel)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    const Vector3f pos_neu_cm(target_pos.x * 100.0f, target_pos.y * 100.0f, -target_pos.z * 100.0f);
    const Vector3f vel_neu_cms(target_vel.x * 100.0f, target_vel.y * 100.0f, -target_vel.z * 100.0f);

    return mode_guided.set_destination_posvelaccel(pos_neu_cm, vel_neu_cms, Vector3f());
}

// set target position, velocity and acceleration (for use by scripting)
bool Copter::set_target_posvelaccel_NED(const Vector3f& target_pos, const Vector3f& target_vel, const Vector3f& target_accel, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool yaw_relative)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    const Vector3f pos_neu_cm(target_pos.x * 100.0f, target_pos.y * 100.0f, -target_pos.z * 100.0f);
    const Vector3f vel_neu_cms(target_vel.x * 100.0f, target_vel.y * 100.0f, -target_vel.z * 100.0f);
    const Vector3f accel_neu_cms(target_accel.x * 100.0f, target_accel.y * 100.0f, -target_accel.z * 100.0f);

    return mode_guided.set_destination_posvelaccel(pos_neu_cm, vel_neu_cms, accel_neu_cms, use_yaw, yaw_deg * 100.0, use_yaw_rate, yaw_rate_degs * 100.0, yaw_relative);
}

bool Copter::set_target_velocity_NED(const Vector3f& vel_ned)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    // convert vector to neu in cm
    const Vector3f vel_neu_cms(vel_ned.x * 100.0f, vel_ned.y * 100.0f, -vel_ned.z * 100.0f);
    mode_guided.set_velocity(vel_neu_cms);
    return true;
}

// set target velocity and acceleration (for use by scripting)
bool Copter::set_target_velaccel_NED(const Vector3f& target_vel, const Vector3f& target_accel, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool relative_yaw)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    // convert vector to neu in cm
    const Vector3f vel_neu_cms(target_vel.x * 100.0f, target_vel.y * 100.0f, -target_vel.z * 100.0f);
    const Vector3f accel_neu_cms(target_accel.x * 100.0f, target_accel.y * 100.0f, -target_accel.z * 100.0f);

    mode_guided.set_velaccel(vel_neu_cms, accel_neu_cms, use_yaw, yaw_deg * 100.0, use_yaw_rate, yaw_rate_degs * 100.0, relative_yaw);
    return true;
}

bool Copter::set_target_angle_and_climbrate(float roll_deg, float pitch_deg, float yaw_deg, float climb_rate_ms, bool use_yaw_rate, float yaw_rate_degs)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    Quaternion q;
    q.from_euler(radians(roll_deg),radians(pitch_deg),radians(yaw_deg));

    mode_guided.set_angle(q, climb_rate_ms*100, use_yaw_rate, radians(yaw_rate_degs), false);
    return true;
}

// circle mode controls
bool Copter::get_circle_radius(float &radius_m)
{
    radius_m = circle_nav->get_radius() * 0.01f;
    return true;
}

bool Copter::set_circle_rate(float rate_dps)
{
    circle_nav->set_rate(rate_dps);
    return true;
}

#endif // ENABLE_SCRIPTING


// rc_loops - reads user input from transmitter/receiver
// called at 100hz
void Copter::rc_loop()
{
    // Read radio and 3-position switch on radio
    // -----------------------------------------
    read_radio();
    rc().read_mode_switch();
}

// throttle_loop - should be run at 50 hz
// ---------------------------
void Copter::throttle_loop()
{
    // update throttle_low_comp value (controls priority of throttle vs attitude control)
    update_throttle_mix();

    // check auto_armed status
    update_auto_armed();

#if FRAME_CONFIG == HELI_FRAME
    // update rotor speed
    heli_update_rotor_speed_targets();

    // update trad heli swash plate movement
    heli_update_landing_swash();
#endif

    // compensate for ground effect (if enabled)
    update_ground_effect_detector();
    update_ekf_terrain_height_stable();
    toggle_gain_reduc();
}

// update_batt_compass - read battery and compass
// should be called at 10hz
void Copter::update_batt_compass(void)
{
    // read battery before compass because it may be used for motor interference compensation
    battery.read();

    if(AP::compass().enabled()) {
        // update compass with throttle value - used for compassmot
        compass.set_throttle(motors->get_throttle());
        compass.set_voltage(battery.voltage());
        compass.read();
    }

    // enable no/redundant "NMEA GPS messages" timeout, after take-off
    uint32_t now = AP_HAL::millis();
    static uint32_t on_land_time_ms = 0;
    static bool latch_it = false;
    if (copter.motors->armed() && !ap.land_complete) {
        float posD;
        copter.ahrs.get_relative_position_D_home(posD);
        if ((-posD > 2.0f) || (now - on_land_time_ms > 10000) || latch_it) {
            latch_it = true;
            copter.gps.setup_nmea_gps_timeout(true, true && enable_gps_warnings, true);
        } else {
            copter.gps.setup_nmea_gps_timeout(false, true && enable_gps_warnings, false);
        }
    } else {
        on_land_time_ms = now;
        latch_it = false;
        copter.gps.setup_nmea_gps_timeout(true, false, false);
    }

    copter.barometer.rfnd_alt = copter.surface_tracking.get_valid_rangefinder_alt();

    // GPS Baro fallback
    copter.gps.update_baro_for_fallback((int32_t)(AP::baro().get_altitude(0)*100));
    uint8_t mode;
    uint8_t reason;
    static bool spray_status;
    static uint8_t sent_countdown = 0;
    if (copter.gps.set_mode(mode, reason, spray_status)) {
        set_mode((Mode::Number)mode, (ModeReason)reason);
        sent_countdown = 3;
    }
    if (sent_countdown > 0) {
        gcs().instruct_that("SPRAY_STATUS_VAL", spray_status ? "1" : "0");
        sent_countdown --;
    }
}

// Full rate logging of attitude, rate and pid loops
// should be run at 400hz
void Copter::fourhundred_hz_logging()
{
    if (should_log(MASK_LOG_ATTITUDE_FAST) && !copter.flightmode->logs_attitude()) {
        Log_Write_Attitude();
    }
}

// ten_hz_logging_loop
// should be run at 10hz
void Copter::ten_hz_logging_loop()
{
    // log attitude data if we're not already logging at the higher rate
    if (should_log(MASK_LOG_ATTITUDE_MED) && !should_log(MASK_LOG_ATTITUDE_FAST) && !copter.flightmode->logs_attitude()) {
        Log_Write_Attitude();
    }
    // log EKF attitude data
    if (should_log(MASK_LOG_ATTITUDE_MED) || should_log(MASK_LOG_ATTITUDE_FAST)) {
        Log_Write_EKF_POS();
    }
    if (should_log(MASK_LOG_MOTBATT)) {
        Log_Write_MotBatt();
    }
    if (should_log(MASK_LOG_RCIN)) {
        logger.Write_RCIN();
        if (rssi.enabled()) {
            logger.Write_RSSI();
        }
    }
    if (should_log(MASK_LOG_RCOUT)) {
        logger.Write_RCOUT();
    }
    if (should_log(MASK_LOG_NTUN) && (flightmode->requires_GPS() || landing_with_GPS() || !flightmode->has_manual_throttle())) {
        pos_control->write_log();
    }
    if (should_log(MASK_LOG_IMU) || should_log(MASK_LOG_IMU_FAST) || should_log(MASK_LOG_IMU_RAW)) {
        AP::ins().Write_Vibration();
    }
    if (should_log(MASK_LOG_CTUN)) {
        attitude_control->control_monitor_log();
#if HAL_PROXIMITY_ENABLED
        logger.Write_Proximity(g2.proximity);  // Write proximity sensor distances
#endif
#if BEACON_ENABLED == ENABLED
        logger.Write_Beacon(g2.beacon);
#endif
    }
#if FRAME_CONFIG == HELI_FRAME
    Log_Write_Heli();
#endif
#if WINCH_ENABLED == ENABLED
    if (should_log(MASK_LOG_ANY)) {
        g2.winch.write_log();
    }
#endif
    Log_GA_Payload_info();
}

// twentyfive_hz_logging - should be run at 25hz
void Copter::twentyfive_hz_logging()
{
    if (should_log(MASK_LOG_ATTITUDE_FAST)) {
        Log_Write_EKF_POS();
    }

    if (should_log(MASK_LOG_IMU)) {
        AP::ins().Write_IMU();
    }

#if MODE_AUTOROTATE_ENABLED == ENABLED
    if (should_log(MASK_LOG_ATTITUDE_MED) || should_log(MASK_LOG_ATTITUDE_FAST)) {
        //update autorotation log
        g2.arot.Log_Write_Autorotation();
    }
#endif
}

// three_hz_loop - 3.3hz loop
void Copter::three_hz_loop()
{
    // check if we've lost contact with the ground station
    failsafe_gcs_check();

    // check if we've lost contact with the companion computer
    failsafe_cc_check();

    // check if we've lost proper GPS data & Pilot has still not switched to AltHold
    failsafe_gps_check();

    // check if radio failsafe active in Auto mode needs escalation to RTL
    if (failsafe.radio &&
        failsafe.radio_start_ms != 0 &&
        motors->armed() &&
        !ap.land_complete &&
        flightmode->mode_number() == Mode::Number::AUTO) {
        const uint32_t auto_timeout_ms = uint32_t(constrain_float(g2.fs_thr_auto_timeout * 1000.0f, 0.0f, UINT32_MAX));
        if (auto_timeout_ms > 0 && (millis() - failsafe.radio_start_ms) >= auto_timeout_ms) {
            failsafe.radio_start_ms = 0; // one-shot: prevent repeated triggering
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Radio Failsafe %.0fs Auto - RTL", g2.fs_thr_auto_timeout.get());
            gcs().send_error_code("0x1533", "Radio Failsafe Auto - Triggering RTL");
            AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_RADIO, LogErrorCode::FAILSAFE_OCCURRED);
            do_failsafe_action(Failsafe_Action_RTL, ModeReason::RADIO_FAILSAFE);
        }
    }

    // check if we've lost terrain data
    failsafe_terrain_check();

#if AC_FENCE == ENABLED
    // check if we have breached a fence
    fence_check();
#endif // AC_FENCE_ENABLED


    // update ch6 in flight tuning
    tuning();

    // check if avoidance should be enabled based on alt
    low_alt_avoidance();
}

// one_hz_loop - runs at 1Hz
void Copter::one_hz_loop()
{
    if (should_log(MASK_LOG_ANY)) {
        Log_Write_Data(LogDataID::AP_STATE, ap.value);
    }

    arming.update();

    if (!motors->armed()) {
        // make it possible to change ahrs orientation at runtime during initial config
        ahrs.update_orientation();

        update_using_interlock();

        // check the user hasn't updated the frame class or type
        motors->set_frame_class_and_type((AP_Motors::motor_frame_class)g2.frame_class.get(), (AP_Motors::motor_frame_type)g.frame_type.get());

#if FRAME_CONFIG != HELI_FRAME
        // set all throttle channel settings
        motors->set_throttle_range(channel_throttle->get_radio_min(), channel_throttle->get_radio_max());

        // test features can only be enabled/disabled before arming
        uint32_t now = AP_HAL::millis();
        static uint32_t updated_test_features = 0;
        // updating every 3 seconds
        if ((updated_test_features == 0 || (now - updated_test_features > 3000))) {
            updated_test_features = now;
            copter.g2.sys_test_feature = (copter.g2.sys_test_feature <= 0) ? 0 : copter.g2.sys_test_feature;
            for (uint8_t bit_num = 0; bit_num < 15; bit_num++) {
                bool enable_feature = (int32_t)copter.g2.sys_test_feature & (int32_t)pow(2,bit_num);
                switch (bit_num) 
                {
                    case 0:
                        // enable/disable test feature - 1
                        AP::logger().log_renaming_setup(enable_feature);
                        break;
                    case 1:
                        // enable/disable test feature - 2
                        AP::gps().status_shift_decaying_setup(enable_feature);
                        break;
                    case 2:
                        // enable/disable test feature - 3
                        AP::baro().use_baro_processed_setup(enable_feature);
                        break;
                    case 3:
                        // enable/disable gps warning messages
                        enable_gps_warnings_setup(enable_feature);
                        break;
                    default:
                        // do nothing
                        break;
                }
            }
        }
#endif
    }

    // update assigned functions and enable auxiliary servos
    SRV_Channels::enable_aux_servos();

    // log terrain data
    terrain_logging();

    // 1 Hz check loop
    one_hz_check();

#if HAL_ADSB_ENABLED
    adsb.set_is_flying(!ap.land_complete);
#endif

    AP_Notify::flags.flying = !ap.land_complete;
}

void Copter::init_simple_bearing()
{
    // capture current cos_yaw and sin_yaw values
    simple_cos_yaw = ahrs.cos_yaw();
    simple_sin_yaw = ahrs.sin_yaw();

    // initialise super simple heading (i.e. heading towards home) to be 180 deg from simple mode heading
    super_simple_last_bearing = wrap_360_cd(ahrs.yaw_sensor+18000);
    super_simple_cos_yaw = simple_cos_yaw;
    super_simple_sin_yaw = simple_sin_yaw;

    // log the simple bearing
    if (should_log(MASK_LOG_ANY)) {
        Log_Write_Data(LogDataID::INIT_SIMPLE_BEARING, ahrs.yaw_sensor);
    }
}

// update_simple_mode - rotates pilot input if we are in simple mode
void Copter::update_simple_mode(void)
{
    float rollx, pitchx;

    // exit immediately if no new radio frame or not in simple mode
    if (simple_mode == SimpleMode::NONE || !ap.new_radio_frame) {
        return;
    }

    // mark radio frame as consumed
    ap.new_radio_frame = false;

    if (simple_mode == SimpleMode::SIMPLE) {
        // rotate roll, pitch input by -initial simple heading (i.e. north facing)
        rollx = channel_roll->get_control_in()*simple_cos_yaw - channel_pitch->get_control_in()*simple_sin_yaw;
        pitchx = channel_roll->get_control_in()*simple_sin_yaw + channel_pitch->get_control_in()*simple_cos_yaw;
    }else{
        // rotate roll, pitch input by -super simple heading (reverse of heading to home)
        rollx = channel_roll->get_control_in()*super_simple_cos_yaw - channel_pitch->get_control_in()*super_simple_sin_yaw;
        pitchx = channel_roll->get_control_in()*super_simple_sin_yaw + channel_pitch->get_control_in()*super_simple_cos_yaw;
    }

    // rotate roll, pitch input from north facing to vehicle's perspective
    channel_roll->set_control_in(rollx*ahrs.cos_yaw() + pitchx*ahrs.sin_yaw());
    channel_pitch->set_control_in(-rollx*ahrs.sin_yaw() + pitchx*ahrs.cos_yaw());
}

// update_super_simple_bearing - adjusts simple bearing based on location
// should be called after home_bearing has been updated
void Copter::update_super_simple_bearing(bool force_update)
{
    if (!force_update) {
        if (simple_mode != SimpleMode::SUPERSIMPLE) {
            return;
        }
        if (home_distance() < SUPER_SIMPLE_RADIUS) {
            return;
        }
    }

    const int32_t bearing = home_bearing();

    // check the bearing to home has changed by at least 5 degrees
    if (labs(super_simple_last_bearing - bearing) < 500) {
        return;
    }

    super_simple_last_bearing = bearing;
    const float angle_rad = radians((super_simple_last_bearing+18000)/100);
    super_simple_cos_yaw = cosf(angle_rad);
    super_simple_sin_yaw = sinf(angle_rad);
}

void Copter::read_AHRS(void)
{
    // we tell AHRS to skip INS update as we have already done it in fast_loop()
    ahrs.update(true);
}

// read baro and log control tuning
void Copter::update_altitude()
{
    // read in baro altitude
    read_barometer();

    if (should_log(MASK_LOG_CTUN)) {
        Log_Write_Control_Tuning();
#if HAL_GYROFFT_ENABLED
        gyro_fft.write_log_messages();
#else
        write_notch_log_messages();
#endif
    }
}

// vehicle specific waypoint info helpers
bool Copter::get_wp_distance_m(float &distance) const
{
    // see GCS_MAVLINK_Copter::send_nav_controller_output()
    distance = flightmode->wp_distance() * 0.01;
    return true;
}

// vehicle specific waypoint info helpers
bool Copter::get_wp_bearing_deg(float &bearing) const
{
    // see GCS_MAVLINK_Copter::send_nav_controller_output()
    bearing = flightmode->wp_bearing() * 0.01;
    return true;
}

// vehicle specific waypoint info helpers
bool Copter::get_wp_crosstrack_error_m(float &xtrack_error) const
{
    // see GCS_MAVLINK_Copter::send_nav_controller_output()
    xtrack_error = flightmode->crosstrack_error() * 0.01;
    return true;
}

/*
  constructor for main Copter class
 */
Copter::Copter(void)
    : logger(g.log_bitmask),
    flight_modes(&g.flight_mode1),
    simple_cos_yaw(1.0f),
    super_simple_cos_yaw(1.0),
    land_accel_ef_filter(LAND_DETECTOR_ACCEL_LPF_CUTOFF),
    rc_throttle_control_in_filter(1.0f),
    inertial_nav(ahrs),
    param_loader(var_info),
    flightmode(&mode_stabilize)
{
    // init sensor error logging flags
    sensor_health.baro = true;
    sensor_health.compass = true;
}

Copter copter;
AP_Vehicle& vehicle = copter;

AP_HAL_MAIN_CALLBACKS(&copter);

void Copter::toggle_gain_reduc()
{
    uint32_t tnow_ms = AP_HAL::millis();
    const uint16_t NOT_LAND_TIME_MIN_MS = 2100; // minimum time in NOT_LANDED status after which de-limiting should happen
    static uint32_t last_land_complete_stat_ev_ms = 0;
    int32_t terrAlt[3] = {0, 0, 0};

    int16_t en_tkoff_gain_reduc = g2.enable_tkoff_gains_reduc.get(); // enable limiting attitude controller's I-gain during take-off
    int16_t gain_reduc_altmax_cm = g2.gain_reduc_alt_max_cm.get(); // altitude till which the I-gain is limited after take-off
    uint32_t gain_reduc_timeout_ms = g2.gain_reduc_timeout_sec.get()*1000; // timeout duration (in milliseconds) after which the I-gain is de-limited since NOT_LANDED status

    terrAlt[0] = copter.flightmode->get_alt_above_ground_cm_from_alt_type(1); // for RFND Alt, alt_type requested is 1
    terrAlt[1] = copter.flightmode->get_alt_above_ground_cm_from_alt_type(2); // for EKF based terrain Alt, alt_type requested is 2
    uint8_t activeAlt = (terrAlt[0] != -10000) ? 0 : ((terrAlt[1] != -10000) ? 1 : 2);
    uint8_t AltOffset_cm = (activeAlt == 0) ? 0 : 20; // to account for drifting in EKF_Alt/EKF_Terrain_Alt value since arming

    if (ap.land_complete) {
        last_land_complete_stat_ev_ms = tnow_ms;
        if (copter.motors->armed()) {
            if (terrAlt[0] != -10000) {
                armed_alt_cm[0] = MAX(MIN(terrAlt[0], abs(rangefinder.ground_clearance_cm_orient(ROTATION_PITCH_270))), 0); // RFND alt on-ground is constrained between (0, GND_CLEARANCE)cm
            }
            if (terrAlt[1] != -10000) {
                armed_alt_cm[1] = terrAlt[1]; // EKF based Terrain alt on ground is not constrained
            }
        }
    } else if (armed_alt_cm[2] == 0) {
        // Note: terrAlt[2] & armed_alt_cm[2] is not used in any terrain computations
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,"Limited IGAIN at Alt-ref (%i, %i) (%i, %i)", (int16_t)armed_alt_cm[0], (int16_t)armed_alt_cm[1], (int16_t)terrAlt[0], (int16_t)terrAlt[1]);
        armed_alt_cm[2] = 1;
    }

    bool terrAlt_diff_within_limits = abs(terrAlt[activeAlt] - armed_alt_cm[activeAlt]) <= (DEL_EKFALT_TO_DEL_RFNDALT_ERR_CM + gain_reduc_altmax_cm); // to prevent I-gain delimiting due to RFND glitch during take-off

    bool go_true =  ap.land_complete && 
                    (!attitude_control->get_rate_roll_pid()._enable_gain_reduc || !attitude_control->get_rate_pitch_pid()._enable_gain_reduc);
    bool go_false = (((terrAlt[activeAlt] > (gain_reduc_altmax_cm + armed_alt_cm[activeAlt] + AltOffset_cm)) && terrAlt_diff_within_limits && (tnow_ms - last_land_complete_stat_ev_ms >= NOT_LAND_TIME_MIN_MS)) || 
                     ((gain_reduc_timeout_ms > 0) && (tnow_ms - last_land_complete_stat_ev_ms >= gain_reduc_timeout_ms))) && 
                    (attitude_control->get_rate_roll_pid()._enable_gain_reduc || attitude_control->get_rate_pitch_pid()._enable_gain_reduc);

    if ((prev_armed_state == 0) && (copter.motors->armed())) {
        go_true = true;
        prev_armed_state = 1;
    } else if ((prev_armed_state == 1) && (!copter.motors->armed())) {
        go_true = true;
        prev_armed_state = 0;
        memset(armed_alt_cm, 0, sizeof(armed_alt_cm));
    }

    if ((en_tkoff_gain_reduc == 1) && copter.motors->armed()) {
        if (go_true) {
            // gains limiting happens only when the vehicle state switches between landed/takeoff
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,"Limiting Pitch/Roll rates IGAIN (%i, %i)", (int16_t)terrAlt[0], (int16_t)terrAlt[1]);
            attitude_control->get_rate_roll_pid()._enable_gain_reduc = true;
            attitude_control->get_rate_pitch_pid()._enable_gain_reduc = true;
        } else if (go_false) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,"De-limiting Pitch/Roll rates IGAIN (%i, %i)", (int16_t)terrAlt[0], (int16_t)terrAlt[1]);
            attitude_control->get_rate_roll_pid()._enable_gain_reduc = false;
            attitude_control->get_rate_pitch_pid()._enable_gain_reduc = false;
        }
    } else if ((en_tkoff_gain_reduc <= 0) &&
               (attitude_control->get_rate_roll_pid()._enable_gain_reduc || attitude_control->get_rate_pitch_pid()._enable_gain_reduc)) {
        attitude_control->get_rate_roll_pid()._enable_gain_reduc = false;
        attitude_control->get_rate_pitch_pid()._enable_gain_reduc = false;
    }
}

void Copter::one_hz_check()
{
    if (copter.mode_auto.mission.notify_flight_plan_received > 0) {
        gcs().notify_that("FLIGHT_PLAN", "RECEIVED");
        copter.mode_auto.mission.notify_flight_plan_received--;
    }

    if (copter.misalign_notify_all > 0) {
        char misalgn_cat[10];
        snprintf(misalgn_cat, sizeof(misalgn_cat), "%u", copter.misalign_category);
        gcs().notify_that("MOTOR_MISALIGNED", misalgn_cat);
        copter.misalign_notify_all--;
    }


    // Param setup within constraints? checks
    // -----------------------------------------------------------------------------------------------------------------
    float wait_time = constrain_float(g2.auto_tkoff_spool_wait, 0.0f, 5.0f);
    if (!is_zero(wait_time - g2.auto_tkoff_spool_wait)) {
        // setting the parameter back within contraints if greater than the range defined
        g2.auto_tkoff_spool_wait.set_and_notify(wait_time);
        g2.auto_tkoff_spool_wait.set_and_save(wait_time);
    }

    int16_t check_val = 0;

    check_val = constrain_int16(g2.enable_tkoff_gains_reduc.get(), 0, 1); // enable limiting attitude controller's I-gain during take-off
    if (check_val != (int16_t)g2.enable_tkoff_gains_reduc.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.enable_tkoff_gains_reduc.set_and_notify(check_val);
        g2.enable_tkoff_gains_reduc.set_and_save(check_val);
    }

    check_val = constrain_int16(g2.gain_reduc_alt_max_cm.get(), 10, 200); // altitude till which the I-gain is limited after take-off
    if (check_val != (int16_t)g2.gain_reduc_alt_max_cm.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.gain_reduc_alt_max_cm.set_and_notify(check_val);
        g2.gain_reduc_alt_max_cm.set_and_save(check_val);
    }

    check_val = constrain_int16(g2.gain_reduc_timeout_sec.get(), -1, 90); // timeout duration after which the I-gain is de-limited since NOT_LANDED status
    if (check_val >= 0) {
        check_val = constrain_int16(check_val, 10, 90);
    }
    if (check_val != (int16_t)g2.gain_reduc_timeout_sec.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.gain_reduc_timeout_sec.set_and_notify(check_val);
        g2.gain_reduc_timeout_sec.set_and_save(check_val);
    }

    check_val = constrain_int16(g2.ws_enable.get(), 0, 2); // enable well-snubber functionality
    if (check_val != (int16_t)g2.ws_enable.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.ws_enable.set_and_notify(check_val);
        g2.ws_enable.set_and_save(check_val);
    }
    well_snubber_enable = (uint8_t)g2.ws_enable;

    check_val = constrain_int16(g2.orchard_enable.get(), 0, 3); // controls whether terrain tracking is disabled/enabled. If 0, then terrain tracking is enabled.
    if (check_val != (int16_t)g2.orchard_enable.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.orchard_enable.set_and_notify(check_val);
        g2.orchard_enable.set_and_save(check_val);
    }
    orchard_mode_enable = (uint8_t)g2.orchard_enable;

    check_val = constrain_int16(g2.pit_threshold.get(), 10, 3000); // well-snubber pit-detection's slope threshold
    if (check_val != (int16_t)g2.pit_threshold.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.pit_threshold.set_and_notify(check_val);
        g2.pit_threshold.set_and_save(check_val);
    }
    ws_pit_slope_threshold = (uint16_t)g2.pit_threshold;

    check_val = constrain_int16(g2.pit_hexit_threshold.get(), 100, 31000); // well-snubber pit horizontal-exit threshold
    if (check_val != (int16_t)g2.pit_hexit_threshold.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.pit_hexit_threshold.set_and_notify(check_val);
        g2.pit_hexit_threshold.set_and_save(check_val);
    }
    ws_pit_hexit_threshold = (uint16_t)g2.pit_hexit_threshold;

    check_val = constrain_int16(g2.pit_vexit_threshold.get(), 50, 1500); // well-snubber pit vertical-exit threshold
    if (check_val != (int16_t)g2.pit_vexit_threshold.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.pit_vexit_threshold.set_and_notify(check_val);
        g2.pit_vexit_threshold.set_and_save(check_val);
    }
    ws_pit_vexit_threshold = (uint16_t)g2.pit_vexit_threshold;

    check_val = constrain_int16(g2.obj_det_threshold.get(), 50, 3000); // well-snubber object-detection's slope threshold
    if (check_val != (int16_t)g2.obj_det_threshold.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.obj_det_threshold.set_and_notify(check_val);
        g2.obj_det_threshold.set_and_save(check_val);
    }
    ws_obj_threshold = (uint16_t)g2.obj_det_threshold;

    check_val = constrain_int16(g2.obj_hexit_threshold.get(), 100, 4000); // well-snubber object horizontal-exit threshold
    if (check_val != (int16_t)g2.obj_hexit_threshold.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.obj_hexit_threshold.set_and_notify(check_val);
        g2.obj_hexit_threshold.set_and_save(check_val);
    }
    ws_obj_hexit_threshold = (uint16_t)g2.obj_hexit_threshold;

    check_val = constrain_int16(g2.obj_vexit_threshold.get(), 50, 1500); // well-snubber object vertical-exit threshold
    if (check_val != (int16_t)g2.obj_vexit_threshold.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.obj_vexit_threshold.set_and_notify(check_val);
        g2.obj_vexit_threshold.set_and_save(check_val);
    }
    ws_obj_vexit_threshold = (uint16_t)g2.obj_vexit_threshold;

    check_val = constrain_int16(g2.hvr_terr_vchnge_threshold.get(), 50, 1500); // well-snubber hover vertical terrain change threshold
    if (check_val != (int16_t)g2.hvr_terr_vchnge_threshold.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.hvr_terr_vchnge_threshold.set_and_notify(check_val);
        g2.hvr_terr_vchnge_threshold.set_and_save(check_val);
    }
    ws_hvr_terr_vchnge_threshold = (uint16_t)g2.hvr_terr_vchnge_threshold;

    check_val = constrain_int16(g2.land_consider_local_Terr_und.get(), -1, 10000);; // local terrain undulations/variations wrt home
    if (check_val != (int16_t)g2.land_consider_local_Terr_und.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.land_consider_local_Terr_und.set_and_notify(check_val);
        g2.land_consider_local_Terr_und.set_and_save(check_val);
    }

    check_val = constrain_int16(g2.log_rotation_num.get(), -1, 180); // maximum number of logs to keep, after which the logs will be rotated
    if (check_val >= 0) {
        check_val = constrain_int16(check_val, 30, 180); // minimum number of logs to keep cannot be less than 30
    }
    if (check_val != (int16_t)g2.log_rotation_num.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.log_rotation_num.set_and_notify(check_val);
        g2.log_rotation_num.set_and_save(check_val);
    }

    check_val = constrain_int16(g2.sugarcane_enable.get(), 0, 5);; // crop type; 0 = disabled, 1 = Sugarcane
    if (check_val != (int16_t)g2.sugarcane_enable.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g2.sugarcane_enable.set_and_notify(check_val);
        g2.sugarcane_enable.set_and_save(check_val);
    }

    check_val = constrain_int16(g.gps_hdop_good.get(), 0, 250);; // max HDOP limit
    if (check_val != (int16_t)g.gps_hdop_good.get()) {
        // setting the parameter back within contraints if greater than the range defined
        g.gps_hdop_good.set_and_notify(check_val);
        g.gps_hdop_good.set_and_save(check_val);
    }
    arming.check_max_hdop = (uint8_t)g.gps_hdop_good;
}