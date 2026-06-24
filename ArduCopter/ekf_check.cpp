// Modified by General Aeronautics Pvt. Ltd.
// Date: 2026-02-05

#include "Copter.h"

/**
 *
 * Detects failures of the ekf or inertial nav system triggers an alert
 * to the pilot and helps take countermeasures
 *
 */

#ifndef EKF_CHECK_ITERATIONS_MAX
 # define EKF_CHECK_ITERATIONS_MAX          10      // 1 second (ie. 10 iterations at 10hz) of bad variances signals a failure
#endif

#ifndef EKF_CHECK_WARNING_TIME
 # define EKF_CHECK_WARNING_TIME            (30*1000)   // warning text messages are sent to ground no more than every 30 seconds
#endif

////////////////////////////////////////////////////////////////////////////////
// EKF_check structure
////////////////////////////////////////////////////////////////////////////////
static struct {
    uint8_t fail_count;         // number of iterations ekf or dcm have been out of tolerances
    uint8_t bad_variance : 1;   // true if ekf should be considered untrusted (fail_count has exceeded EKF_CHECK_ITERATIONS_MAX)
    bool has_ever_passed;       // true if the ekf checks have ever passed
    uint32_t last_warn_time;    // system time of last warning in milliseconds.  Used to throttle text warnings sent to GCS
} ekf_check_state;

// EKF parameter limit occurrence counting and severity tracking
static struct {
    // Occurrence counts (incremented when limit exceeded, reset to 0 when under limit)
    uint8_t sv_count;      // Velocity sigma
    uint8_t sp_count;      // Position sigma
    uint8_t sh_count;      // Height sigma
    uint8_t sm_count;      // Magnetic sigma
    uint8_t ivn_count;     // Velocity North innovation
    uint8_t ive_count;     // Velocity East innovation
    uint8_t ivd_count;     // Velocity Down innovation
    uint8_t ipn_count;     // Position North innovation
    uint8_t ipe_count;     // Position East innovation
    uint8_t ipd_count;     // Position Down innovation
    uint8_t iyaw_count;    // Yaw innovation
    
    // Last severity sent (0=none/cleared, 1=warn, 2=fail)
    uint8_t sv_severity;
    uint8_t sp_severity;
    uint8_t sh_severity;
    uint8_t sm_severity;
    uint8_t ivn_severity;
    uint8_t ive_severity;
    uint8_t ivd_severity;
    uint8_t ipn_severity;
    uint8_t ipe_severity;
    uint8_t ipd_severity;
    uint8_t iyaw_severity;
} ec_param_check;

// ekf_check - detects if ekf variance are out of tolerance and triggers failsafe
// should be called at 10hz
void Copter::ekf_check()
{
    // ensure EKF_CHECK_ITERATIONS_MAX is at least 7
    static_assert(EKF_CHECK_ITERATIONS_MAX >= 7, "EKF_CHECK_ITERATIONS_MAX must be at least 7");

    // exit immediately if ekf has no origin yet - this assumes the origin can never become unset
    Location temp_loc;
    if (!ahrs.get_origin(temp_loc)) {
        return;
    }

    // return immediately if ekf check is disabled
    if (g.fs_ekf_thresh <= 0.0f) {
        ekf_check_state.fail_count = 0;
        ekf_check_state.bad_variance = false;
        AP_Notify::flags.ekf_bad = ekf_check_state.bad_variance;
        failsafe_ekf_off_event();   // clear failsafe
        return;
    }

    // compare compass and velocity variance vs threshold and also check
    // if we has a position estimate
    const bool over_threshold = ekf_over_threshold();
    const bool has_position = ekf_has_relative_position() || ekf_has_absolute_position();
    const bool checks_passed = !over_threshold && has_position;

    // return if ekf checks have never passed
    ekf_check_state.has_ever_passed |= checks_passed;
    if (!ekf_check_state.has_ever_passed) {
        return;
    }

    // increment or decrement counters and take action
    if (!checks_passed) {
        // if compass is not yet flagged as bad
        if (!ekf_check_state.bad_variance) {
            // increase counter
            ekf_check_state.fail_count++;
            if (ekf_check_state.fail_count == (EKF_CHECK_ITERATIONS_MAX-2) && over_threshold) {
                // we are two iterations away from declaring an EKF failsafe, ask the EKF if we can reset
                // yaw to resolve the issue
                ahrs.request_yaw_reset();
            }
            if (ekf_check_state.fail_count == (EKF_CHECK_ITERATIONS_MAX-1)) {
                // we are just about to declare a EKF failsafe, ask the EKF if we can
                // change lanes to resolve the issue
                ahrs.check_lane_switch();
            }
            // if counter above max then trigger failsafe
            if (ekf_check_state.fail_count >= EKF_CHECK_ITERATIONS_MAX) {
                // limit count from climbing too high
                ekf_check_state.fail_count = EKF_CHECK_ITERATIONS_MAX;
                ekf_check_state.bad_variance = true;
                AP::logger().Write_Error(LogErrorSubsystem::EKFCHECK, LogErrorCode::EKFCHECK_BAD_VARIANCE);
                // send message to gcs
                if ((AP_HAL::millis() - ekf_check_state.last_warn_time) > EKF_CHECK_WARNING_TIME) {
                    gcs().send_text(MAV_SEVERITY_CRITICAL, "EKF variance");
                    gcs().send_error_code("0x3700", "EKF variance");
                    ekf_check_state.last_warn_time = AP_HAL::millis();
                }
                failsafe_ekf_event();
            }
        }
    } else {
        // reduce counter
        if (ekf_check_state.fail_count > 0) {
            ekf_check_state.fail_count--;

            // if compass is flagged as bad and the counter reaches zero then clear flag
            if (ekf_check_state.bad_variance && ekf_check_state.fail_count == 0) {
                ekf_check_state.bad_variance = false;
                AP::logger().Write_Error(LogErrorSubsystem::EKFCHECK, LogErrorCode::EKFCHECK_VARIANCE_CLEARED);
                // clear failsafe
                failsafe_ekf_off_event();
            }
        }
    }

    // set AP_Notify flags
    AP_Notify::flags.ekf_bad = ekf_check_state.bad_variance;

    // To-Do: add ekf variances to extended status
}

// ekf_over_threshold - returns true if the ekf's variance are over the tolerance
bool Copter::ekf_over_threshold()
{
    // return false immediately if disabled
    if (g.fs_ekf_thresh <= 0.0f) {
        return false;
    }

    // use EKF to get variance
    float position_variance, vel_variance, height_variance, tas_variance;
    Vector3f mag_variance;
    ahrs.get_variances(vel_variance, position_variance, height_variance, mag_variance, tas_variance);

    const float mag_max = fmaxf(fmaxf(mag_variance.x,mag_variance.y),mag_variance.z);

    // return true if two of compass, velocity and position variances are over the threshold OR velocity variance is twice the threshold
    uint8_t over_thresh_count = 0;
    if (mag_max >= g.fs_ekf_thresh) {
        over_thresh_count++;
    }

    bool optflow_healthy = false;
#if OPTFLOW == ENABLED
    optflow_healthy = optflow.healthy();
#endif
    if (!optflow_healthy && (vel_variance >= (2.0f * g.fs_ekf_thresh))) {
        over_thresh_count += 2;
    } else if (vel_variance >= g.fs_ekf_thresh) {
        over_thresh_count++;
    }

    if ((position_variance >= g.fs_ekf_thresh && over_thresh_count >= 1) || over_thresh_count >= 2) {
        return true;
    }

    return false;
}


// failsafe_ekf_event - perform ekf failsafe
void Copter::failsafe_ekf_event()
{
    // return immediately if ekf failsafe already triggered
    if (failsafe.ekf) {
        return;
    }

    // EKF failsafe event has occurred
    failsafe.ekf = true;
    AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_EKFINAV, LogErrorCode::FAILSAFE_OCCURRED);

    // if disarmed take no action
    if (!motors->armed()) {
        return;
    }

    // If in GPS fallback failsafe (AltHold mode) & Failsafe action required is Land mode due to EKF failsafe
    if (!copter.gps.gps_fallback_failsafe_triggered()) {
        // sometimes LAND *does* require GPS so ensure we are in non-GPS land
        if (flightmode->mode_number() == Mode::Number::LAND && landing_with_GPS()) {
            mode_land.do_not_use_GPS();
            return;
        }

        // does this mode require position?
        if (!copter.flightmode->requires_GPS() && (g.fs_ekf_action != FS_EKF_ACTION_LAND_EVEN_STABILIZE)) {
            return;
        }

        // take action based on fs_ekf_action parameter
        switch (g.fs_ekf_action) {
            case FS_EKF_ACTION_ALTHOLD:
                // AltHold
                if (failsafe.radio || !set_mode(Mode::Number::ALT_HOLD, ModeReason::EKF_FAILSAFE)) {
                    set_mode_land_with_pause(ModeReason::EKF_FAILSAFE);
                }
                break;
            case FS_EKF_ACTION_LAND:
            case FS_EKF_ACTION_LAND_EVEN_STABILIZE:
            default:
                set_mode_land_with_pause(ModeReason::EKF_FAILSAFE);
                break;
        }

        // set true if ekf action is triggered
        AP_Notify::flags.failsafe_ekf = true;
        gcs().send_text(MAV_SEVERITY_CRITICAL, "EKF Failsafe: changed to %s Mode", flightmode->name());
        gcs().send_error_code("0x3500", "EKF Failsafe: changed to %s Mode", flightmode->name());

    } else { 
        // in GPS fallback failsafe (AltHold mode) maybe due to Power/Pos failure
        gcs().send_text(MAV_SEVERITY_WARNING, "EKF Failsafe - Land mode blocked - in GPS Emergency mode");
        gcs().send_error_code("0x180F", "EKF Failsafe - Land mode blocked - in GPS Emergency mode");

        if (flightmode->mode_number() != Mode::Number::ALT_HOLD) {
            set_mode(Mode::Number::ALT_HOLD, ModeReason::EKF_FAILSAFE);
            gcs().send_text(MAV_SEVERITY_WARNING, "EKF Failsafe - in GPS Emergency mode - switching to Emergencey mode");
            gcs().send_error_code("0x1810", "EKF Failsafe - in GPS Emergency mode - switching to Emergencey mode");
        }
    }
}

// failsafe_ekf_off_event - actions to take when EKF failsafe is cleared
void Copter::failsafe_ekf_off_event(void)
{
    // return immediately if not in ekf failsafe
    if (!failsafe.ekf) {
        return;
    }

    failsafe.ekf = false;
    if (AP_Notify::flags.failsafe_ekf) {
        AP_Notify::flags.failsafe_ekf = false;
        gcs().send_text(MAV_SEVERITY_CRITICAL, "EKF Failsafe Cleared");
        gcs().send_error_code("0x3501", "EKF Failsafe Cleared");
    }
    AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_EKFINAV, LogErrorCode::FAILSAFE_RESOLVED);
}

// check for ekf yaw reset and adjust target heading, also log position reset
void Copter::check_ekf_reset()
{
    // check for yaw reset
    float yaw_angle_change_rad;
    uint32_t new_ekfYawReset_ms = ahrs.getLastYawResetAngle(yaw_angle_change_rad);
    if (new_ekfYawReset_ms != ekfYawReset_ms) {
        attitude_control->inertial_frame_reset();
        ekfYawReset_ms = new_ekfYawReset_ms;
        AP::logger().Write_Event(LogEvent::EKF_YAW_RESET);
    }

#if AP_AHRS_NAVEKF_AVAILABLE && (HAL_NAVEKF2_AVAILABLE || HAL_NAVEKF3_AVAILABLE)
    // check for change in primary EKF, reset attitude target and log.  AC_PosControl handles position target adjustment
    if ((ahrs.get_primary_core_index() != ekf_primary_core) && (ahrs.get_primary_core_index() != -1)) {
        attitude_control->inertial_frame_reset();
        ekf_primary_core = ahrs.get_primary_core_index();
        AP::logger().Write_Error(LogErrorSubsystem::EKF_PRIMARY, LogErrorCode(ekf_primary_core));
        gcs().send_text(MAV_SEVERITY_WARNING, "EKF primary changed:%d", (unsigned)ekf_primary_core);
        gcs().send_error_code("0x1707", "EKF primary changed:1");
    }
#endif
}

// check for high vibrations affecting altitude control
void Copter::check_vibration()
{
    uint32_t now = AP_HAL::millis();

    // assume checks will succeed
    bool innovation_checks_valid = true;

    // check if vertical velocity and position innovations are positive (NKF3.IVD & NKF3.IPD are both positive)
    Vector3f vel_innovation;
    Vector3f pos_innovation;
    Vector3f mag_innovation;
    float tas_innovation;
    float yaw_innovation;
    if (!ahrs.get_innovations(vel_innovation, pos_innovation, mag_innovation, tas_innovation, yaw_innovation)) {
        innovation_checks_valid = false;
    }
    const bool innov_velD_posD_positive = is_positive(vel_innovation.z) && is_positive(pos_innovation.z);

    // check if vertical velocity variance is at least 1 (NK4.SV >= 1.0)
    float position_variance, vel_variance, height_variance, tas_variance;
    Vector3f mag_variance;
    if (!ahrs.get_variances(vel_variance, position_variance, height_variance, mag_variance, tas_variance)) {
        innovation_checks_valid = false;
    }

    const bool is_vibration_affected = ahrs.is_vibration_affected();
    const bool bad_vibe_detected = (innovation_checks_valid && innov_velD_posD_positive && (vel_variance > 1.0f)) || is_vibration_affected;
    const bool do_bad_vibe_actions = (g2.fs_vibe_enabled == 1) && bad_vibe_detected && motors->armed();

    // static uint32_t frame_count=0;
    // frame_count++;
    // if (frame_count > 10) {
    //     frame_count=0;
    //     AP::logger().Write(
    //         "CEVC",
    //         "TimeUS,icv,ivpp,vv,iva,dbva",
    //         "Qbbfbb",
    //         AP_HAL::micros64(),
    //         innovation_checks_valid,
    //         innov_velD_posD_positive,
    //         vel_variance,
    //         is_vibration_affected,
    //         do_bad_vibe_actions);
    // }

    if (!vibration_check.high_vibes) {
        // initialise timers
        if (!do_bad_vibe_actions) {
            vibration_check.start_ms = now;
        }
        // check if failure has persisted for at least 1 second
        if (now - vibration_check.start_ms > 1000) {
            // switch ekf to use resistant gains
            vibration_check.clear_ms = 0;
            vibration_check.high_vibes = true;
            pos_control->set_vibe_comp(true);
            AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_VIBE, LogErrorCode::FAILSAFE_OCCURRED);
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Vibration compensation ON");
            gcs().send_error_code("0x3701", "Vibration compensation ON");
        }
    } else {
        // initialise timer
        if (do_bad_vibe_actions) {
            vibration_check.clear_ms = now;
        }
        // turn off vibration compensation after 15 seconds
        if (now - vibration_check.clear_ms > 15000) {
            // restore ekf gains, reset timers and update user
            vibration_check.start_ms = 0;
            vibration_check.high_vibes = false;
            pos_control->set_vibe_comp(false);
            vibration_check.clear_ms = 0;
            AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_VIBE, LogErrorCode::FAILSAFE_RESOLVED);
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Vibration compensation OFF");
            gcs().send_error_code("0x3702", "Vibration compensation OFF");
        }
    }

    return;
}

// Check EKF parameters against configured limits with occurrence-based severity
// Implements warn (count ≤20) and fail (count >20) severity levels
// Should be called at 10Hz from scheduler
void Copter::check_ec_param_limits()
{
    // Skip if EKF not available or no origin
    Location temp_loc;
    if (!ahrs.get_origin(temp_loc)) {
        return;
    }

    // Determine if we're in AUTO mode (for mode-dependent limits)
    const bool in_auto_mode = (flightmode->mode_number() == Mode::Number::AUTO ||
                                flightmode->mode_number() == Mode::Number::GUIDED ||
                                flightmode->mode_number() == Mode::Number::RTL ||
                                flightmode->mode_number() == Mode::Number::LAND);

    // Helper lambda for checking parameters with separate error codes per severity
    auto check_param = [this](float current, float limit, uint8_t &count, uint8_t &severity,
                          const char *lim_code, const char *warn_code, const char *healthy_code,
                          const char *param_base) {
        if (limit <= 0.0f) {
            return; // Check disabled
        }

        const bool exceeds_limit = (current > limit);
        
        if (exceeds_limit) {
            // Increment count (cap at 255)
            if (count < 255) {
                count++;
            }
            
            // Determine severity: 1=warn (≤20), 2=lim/fail (>20)
            const uint8_t new_severity = (count <= 20) ? 1 : 2;
            
            // Send message only if severity changed
            if (new_severity != severity) {
                // Construct message with appropriate suffix
                char msg[32];
                if (new_severity == 1) {
                    hal.util->snprintf(msg, sizeof(msg), "%s_warn", param_base);
                    gcs().send_error_code(warn_code, "%s", msg);
                } else {
                    hal.util->snprintf(msg, sizeof(msg), "%s_lim", param_base);
                    gcs().send_error_code(lim_code, "%s", msg);
                }
                severity = new_severity;
            }
        } else {
            // Under limit - reset count and send healthy message if previously flagged
            if (count > 0) {
                char msg[32];
                hal.util->snprintf(msg, sizeof(msg), "%s_healthy", param_base);
                gcs().send_error_code(healthy_code, "%s", msg);
                count = 0;
                severity = 0;
            }
        }
    };

    // Get EKF variances (XKF4)
    float vel_variance, pos_variance, hgt_variance, tas_variance;
    Vector3f mag_field_variance;
    ahrs.get_variances(vel_variance, pos_variance, hgt_variance, mag_field_variance, tas_variance);

    // Extract total magnetic variance from vector
    const float mag_variance = mag_field_variance.length();

    // Check XKF4 Standard Deviations (mode-independent)
    check_param(sqrtf(vel_variance), g2.ec_sv_lim, ec_param_check.sv_count, ec_param_check.sv_severity,
                "0x1710", "0x1711", "0x1712", "SV");
    check_param(sqrtf(pos_variance), g2.ec_sp_lim, ec_param_check.sp_count, ec_param_check.sp_severity,
                "0x1713", "0x1714", "0x1715", "SP");
    check_param(sqrtf(hgt_variance), g2.ec_sh_lim, ec_param_check.sh_count, ec_param_check.sh_severity,
                "0x1716", "0x1717", "0x1718", "SH");
    check_param(sqrtf(mag_variance), g2.ec_sm_lim, ec_param_check.sm_count, ec_param_check.sm_severity,
                "0x1719", "0x171A", "0x171B", "SM");

    // Get EKF innovations (XKF3)
    Vector3f velInnov, posInnov, magInnov;
    float tasInnov, yawInnov;
    ahrs.get_innovations(velInnov, posInnov, magInnov, tasInnov, yawInnov);

    // TODO: Implement acceleration gating
    // For now, always check innovations (acceleration gating to be implemented if needed)
    const bool check_pos_innov = true;  // Should check accel < g2.ec_psc_accl_lim over last 2s
    const bool check_vel_innov = true;  // Should check accel < g2.ec_vel_accl_lim over last 2s

    // Select limits based on flight mode
    const float ipn_limit = in_auto_mode ? g2.ec_ipn_lim_auto : g2.ec_ipn_lim_man;
    const float ipe_limit = in_auto_mode ? g2.ec_ipe_lim_auto : g2.ec_ipe_lim_man;
    const float ipd_limit = in_auto_mode ? g2.ec_ipd_lim_auto : g2.ec_ipd_lim_man;
    const float ivn_limit = in_auto_mode ? g2.ec_ivn_lim_auto : g2.ec_ivn_lim_man;
    const float ive_limit = in_auto_mode ? g2.ec_ive_lim_auto : g2.ec_ive_lim_man;
    const float ivd_limit = in_auto_mode ? g2.ec_ivd_lim_auto : g2.ec_ivd_lim_man;

    // Check velocity innovations (XKF3.IVN, IVE, IVD)
    if (check_vel_innov) {
        check_param(fabsf(velInnov.x), ivn_limit, ec_param_check.ivn_count, ec_param_check.ivn_severity,
                    "0x171C", "0x171D", "0x171E", "IVN");
        check_param(fabsf(velInnov.y), ive_limit, ec_param_check.ive_count, ec_param_check.ive_severity,
                    "0x171F", "0x1720", "0x1721", "IVE");
        check_param(fabsf(velInnov.z), ivd_limit, ec_param_check.ivd_count, ec_param_check.ivd_severity,
                    "0x1722", "0x1723", "0x1724", "IVD");
    }

    // Check position innovations (XKF3.IPN, IPE, IPD)
    if (check_pos_innov) {
        check_param(fabsf(posInnov.x), ipn_limit, ec_param_check.ipn_count, ec_param_check.ipn_severity,
                    "0x1725", "0x1726", "0x1727", "IPN");
        check_param(fabsf(posInnov.y), ipe_limit, ec_param_check.ipe_count, ec_param_check.ipe_severity,
                    "0x1728", "0x1729", "0x172A", "IPE");
        check_param(fabsf(posInnov.z), ipd_limit, ec_param_check.ipd_count, ec_param_check.ipd_severity,
                    "0x172B", "0x172C", "0x172D", "IPD");
    }

    // Check yaw innovation (XKF3.IYAW) - mode-independent
    check_param(fabsf(degrees(yawInnov)), g2.ec_iyaw_lim, ec_param_check.iyaw_count, ec_param_check.iyaw_severity,
                "0x172E", "0x172F", "0x1730", "IYAW");
}
