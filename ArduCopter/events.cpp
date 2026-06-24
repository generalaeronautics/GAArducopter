// Modified by General Aeronautics Pvt. Ltd.
// Date: 2026-04-16

#include "Copter.h"
#include <cstdint>

/*
 *       This event will be called when the failsafe changes
 *       boolean failsafe reflects the current state
 */

bool Copter::failsafe_option(FailsafeOption opt) const
{
    return (g2.fs_options & (uint32_t)opt);
}

// failsafe_radio_on_event - actions to take when RC/throttle signal is lost
// Mode-aware action determination:
//   Guided  → RTL (at existing radio timeout)
//   Auto    → no immediate action; 10s escalation to RTL via FS_THR_AUTO_TMOUT
//   Manual  → RTL (at existing radio timeout)
//   Emergency (GPS pos/heading bad) → Land
//   Emergency (baro fallback only, pos OK) → RTL
void Copter::failsafe_radio_on_event()
{
    AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_RADIO, LogErrorCode::FAILSAFE_OCCURRED);
    failsafe.radio_start_ms = millis(); // record when failsafe started for Auto mode escalation

    // --- GPS emergency handling (highest priority after disarm/landing checks) ---
    // Check if GPS has actual position/velocity/yaw issues (not just altitude fallback)
    const bool gps_unreliable = (failsafe.gps || failsafe.gps_minor);
    const bool baro_fallback_only = copter.gps.gps_fallback_failsafe_triggered() && !gps_unreliable;

    // --- Determine action based on GPS state and flight mode ---
    Failsafe_Action desired_action;
    const Mode::Number cur_mode = flightmode->mode_number();
    const bool in_auto = (cur_mode == Mode::Number::AUTO);

    if (gps_unreliable) {
        // GPS has position/velocity/yaw issues → Land (unsafe to navigate)
        desired_action = Failsafe_Action_Land;
    } else if (in_auto) {
        // Auto mode: no immediate action; 10s escalation handled in three_hz_loop
        desired_action = Failsafe_Action_None;
    } else {
        // All other modes (Guided, Manual, Loiter, etc.): use FS_THR_ENABLE parameter
        switch (g.failsafe_throttle) {
            case FS_THR_DISABLED:
                desired_action = Failsafe_Action_None;
                break;
            case FS_THR_ENABLED_ALWAYS_RTL:
            case FS_THR_ENABLED_CONTINUE_MISSION:
                desired_action = Failsafe_Action_RTL;
                break;
            case FS_THR_ENABLED_ALWAYS_SMARTRTL_OR_RTL:
                desired_action = Failsafe_Action_SmartRTL;
                break;
            case FS_THR_ENABLED_ALWAYS_SMARTRTL_OR_LAND:
                desired_action = Failsafe_Action_SmartRTL_Land;
                break;
            case FS_THR_ENABLED_ALWAYS_LAND:
                desired_action = Failsafe_Action_Land;
                break;
            default:
                desired_action = Failsafe_Action_Land;
        }
    }

    // --- Priority overrides (disarm, battery, landing) ---
    if (should_disarm_on_failsafe()) {
        // should immediately disarm when we're on the ground
        gcs().send_text(MAV_SEVERITY_WARNING, "Radio Failsafe - Disarming");
        gcs().send_error_code("0x1509", "Radio Failsafe - Disarming");
        arming.disarm(AP_Arming::Method::RADIOFAILSAFE);
        desired_action = Failsafe_Action_None;

    } else if (flightmode->is_landing() && ((battery.has_failsafed() && battery.get_highest_failsafe_priority() <= FAILSAFE_LAND_PRIORITY))) {
        // Allow landing to continue when battery failsafe requires it (not a user option)
        gcs().send_text(MAV_SEVERITY_WARNING, "Radio + Battery Failsafe - Continuing Landing");
        gcs().send_error_code("0x150A", "Radio + Battery Failsafe - Continuing Landing");
        desired_action = Failsafe_Action_Land;

    } else if (flightmode->is_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING)) {
        // Allow landing to continue when FS_OPTIONS is set to continue landing
        gcs().send_text(MAV_SEVERITY_WARNING, "Radio Failsafe - Continuing Landing");
        gcs().send_error_code("0x150B", "Radio Failsafe - Continuing Landing");
        desired_action = Failsafe_Action_Land;

    } else if (in_auto && !gps_unreliable) {
        // Auto mode with good GPS: start escalation timer, no immediate mode change
        gcs().send_text(MAV_SEVERITY_WARNING, "Radio Failsafe - Auto %.0fs timer", g2.fs_thr_auto_timeout.get());
        gcs().send_error_code("0x1530", "Radio Failsafe - Auto timer started");

    } else if (gps_unreliable) {
        // GPS unreliable: landing for safety
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Radio Failsafe - Landing (GPS unreliable)");
        gcs().send_error_code("0x1531", "Radio Failsafe - Landing (GPS unreliable)");

    } else {
        // Log the action
        gcs().send_text(MAV_SEVERITY_WARNING, "Radio Failsafe");
        gcs().send_error_code("0x150E", "Radio Failsafe");
    }

    // Execute action — special handling for baro fallback
    // Baro fallback has good position/heading, so RTL is safe.
    // do_failsafe_action() normally blocks RTL during baro fallback,
    // so we bypass it when baro fallback is the only GPS issue.
    if (baro_fallback_only && desired_action != Failsafe_Action_None && desired_action != Failsafe_Action_Land) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Radio Failsafe - RTL (baro fallback, GPS pos OK)");
        gcs().send_error_code("0x1532", "Radio Failsafe - RTL in baro fallback");
        set_mode_RTL_or_land_with_pause(ModeReason::RADIO_FAILSAFE);
    } else {
        do_failsafe_action(desired_action, ModeReason::RADIO_FAILSAFE);
    }
}

// failsafe_off_event - respond to radio contact being regained
void Copter::failsafe_radio_off_event()
{
    // no need to do anything except log the error as resolved
    // user can now override roll, pitch, yaw and throttle and even use flight mode switch to restore previous flight mode
    failsafe.radio_start_ms = 0; // clear escalation timer
    AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_RADIO, LogErrorCode::FAILSAFE_RESOLVED);
    gcs().send_text(MAV_SEVERITY_WARNING, "Radio Failsafe Cleared");
    gcs().send_error_code("0x150F", "Radio Failsafe Cleared");
}

void Copter::handle_battery_failsafe(const char *type_str, const int8_t action)
{
    AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_BATT, LogErrorCode::FAILSAFE_OCCURRED);

    Failsafe_Action desired_action = (Failsafe_Action)action;

    // Conditions to deviate from BATT_FS_XXX_ACT parameter setting
    if (should_disarm_on_failsafe()) {
        // should immediately disarm when we're on the ground
        arming.disarm(AP_Arming::Method::BATTERYFAILSAFE);
        desired_action = Failsafe_Action_None;
        gcs().send_text(MAV_SEVERITY_WARNING, "Battery Failsafe - Disarming");
        gcs().send_error_code("0x1510", "Battery Failsafe - Disarming");

    } else if (flightmode->is_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING) && desired_action != Failsafe_Action_None) {
        // Allow landing to continue when FS_OPTIONS is set to continue when landing
        desired_action = Failsafe_Action_Land;
        gcs().send_text(MAV_SEVERITY_WARNING, "Battery Failsafe - Continuing Landing");
        gcs().send_error_code("0x1511", "Battery Failsafe - Continuing Landing");
    } else {
        gcs().send_text(MAV_SEVERITY_WARNING, "Battery Failsafe");
        gcs().send_error_code("0x1512", "Battery Failsafe");
    }

    // Battery FS options already use the Failsafe_Options enum. So use them directly.
    do_failsafe_action(desired_action, ModeReason::BATTERY_FAILSAFE);

}

// failsafe_gcs_check - check for ground station failsafe
// Implements mode-aware GCS failsafe with per-mode configurable timeouts:
//   Guided  : FS_GCS_GUID_TMOUT (default 0.5 s) → RTL
//   Auto    : FS_GCS_AUTO_TMOUT (default 10 s)  → RTL only when NED-cal Z ≠ 0; else continue mission
//   Manual  : FS_GCS_TIMEOUT detects loss, then FS_GCS_MAN_TMOUT (default 60 s) escalation → RTL
//   Other   : FS_GCS_TIMEOUT → action per FS_GCS_ENABLE
void Copter::failsafe_gcs_check()
{
    // Bypass GCS failsafe checks if disabled or GCS never connected
    if (g.failsafe_gcs == FS_GCS_DISABLED) {
        return;
    }

    const uint32_t gcs_last_seen_ms = gcs().sysid_myggcs_last_seen_time_ms();
    if (gcs_last_seen_ms == 0) {
        return;
    }

    // calc time since last gcs update
    // note: this only looks at the heartbeat from the device id set by g.sysid_my_gcs
    const uint32_t last_gcs_update_ms = millis() - gcs_last_seen_ms;

    // --- Determine effective timeout based on current flight mode ---
    const Mode::Number cur_mode = flightmode->mode_number();
    const bool in_guided = flightmode->in_guided_mode();
    const bool in_auto   = (cur_mode == Mode::Number::AUTO);
    const bool is_manual_mode = (cur_mode == Mode::Number::STABILIZE ||
                                  cur_mode == Mode::Number::ALT_HOLD ||
                                  cur_mode == Mode::Number::LOITER ||
                                  cur_mode == Mode::Number::POSHOLD ||
                                  cur_mode == Mode::Number::SPORT ||
                                  cur_mode == Mode::Number::ACRO ||
                                  cur_mode == Mode::Number::DRIFT);

    // Default timeout from FS_GCS_TIMEOUT parameter
    const uint32_t default_timeout_ms = uint32_t(constrain_float(g2.fs_gcs_timeout * 1000.0f, 0.0f, UINT32_MAX));

    // Select per-mode timeout for initial GCS failsafe trigger
    uint32_t effective_timeout_ms = default_timeout_ms;
    if (in_guided) {
        const uint32_t guided_timeout_ms = uint32_t(constrain_float(g2.fs_gcs_guided_timeout * 1000.0f, 0.0f, UINT32_MAX));
        if (guided_timeout_ms > 0) {
            effective_timeout_ms = guided_timeout_ms;
        }
    } else if (in_auto) {
        const uint32_t auto_timeout_ms = uint32_t(constrain_float(g2.fs_gcs_auto_timeout * 1000.0f, 0.0f, UINT32_MAX));
        if (auto_timeout_ms > 0) {
            effective_timeout_ms = auto_timeout_ms;
        }
    }
    // Manual modes: use the default FS_GCS_TIMEOUT for initial detection,
    // then escalate to RTL after FS_GCS_MAN_TMOUT seconds (handled below when already in failsafe)

    // --- Determine which event to trigger ---
    if (last_gcs_update_ms < effective_timeout_ms && failsafe.gcs) {
        // Recovery from a GCS failsafe
        set_failsafe_gcs(false);
        failsafe_gcs_off_event();

    } else if (last_gcs_update_ms < effective_timeout_ms && !failsafe.gcs) {
        // No problem, do nothing

    } else if (last_gcs_update_ms > effective_timeout_ms && failsafe.gcs) {
        // Already in GCS failsafe — check for manual-mode escalation to RTL
        if (failsafe.gcs_start_ms != 0 &&
            motors->armed() &&
            !ap.land_complete &&
            is_manual_mode) {
            const uint32_t man_timeout_ms = uint32_t(constrain_float(g2.fs_gcs_manual_timeout * 1000.0f, 0.0f, UINT32_MAX));
            if (man_timeout_ms > 0 && (millis() - failsafe.gcs_start_ms) >= man_timeout_ms) {
                failsafe.gcs_start_ms = 0; // one-shot: prevent repeated triggering
                gcs().send_text(MAV_SEVERITY_CRITICAL, "GCS Failsafe %.0fs Manual - RTL", g2.fs_gcs_manual_timeout.get());
                gcs().send_error_code("0x1523", "GCS Failsafe Manual - Triggering RTL");
                AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_GCS, LogErrorCode::FAILSAFE_OCCURRED);
                do_failsafe_action(Failsafe_Action_RTL, ModeReason::GCS_FAILSAFE);
            }
        }

    } else if (last_gcs_update_ms > effective_timeout_ms && !failsafe.gcs) {
        // New GCS failsafe event, trigger events
        set_failsafe_gcs(true);
        failsafe_gcs_on_event();
    }
}

// failsafe_gcs_on_event - actions to take when GCS contact is lost
// Mode-aware action determination:
//   Guided  → immediate RTL (0.5s timeout already applied above)
//   Auto    → RTL if NED cal Z ≠ 0; else continue mission (no action)
//   Manual  → no immediate action; 60s escalation handled in failsafe_gcs_check()
//   Other   → action per FS_GCS_ENABLE parameter
void Copter::failsafe_gcs_on_event(void)
{
    AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_GCS, LogErrorCode::FAILSAFE_OCCURRED);
    RC_Channels::clear_overrides();
    failsafe.gcs_start_ms = millis(); // record when failsafe started for escalation timers

    // --- Mode-aware action selection ---
    Failsafe_Action desired_action;
    const Mode::Number cur_mode = flightmode->mode_number();
    const bool in_guided = flightmode->in_guided_mode();
    const bool in_auto   = (cur_mode == Mode::Number::AUTO);
    const bool is_manual_mode = (cur_mode == Mode::Number::STABILIZE ||
                                  cur_mode == Mode::Number::ALT_HOLD ||
                                  cur_mode == Mode::Number::LOITER ||
                                  cur_mode == Mode::Number::POSHOLD ||
                                  cur_mode == Mode::Number::SPORT ||
                                  cur_mode == Mode::Number::ACRO ||
                                  cur_mode == Mode::Number::DRIFT);

    if (in_guided) {
        // Guided: immediate RTL (0.5s timeout triggers this event rapidly)
        desired_action = Failsafe_Action_RTL;
    } else if (in_auto) {
        // Auto mode: check NED calibration Z offset
        if (gcs()._gps_offset_info.gps_offset_down != 0) {
            // With Z-axis NED calibration: RTL
            desired_action = Failsafe_Action_RTL;
        } else {
            // Without Z-axis NED calibration: continue mission, RTL at mission end
            desired_action = Failsafe_Action_None;
        }
    } else if (is_manual_mode) {
        // Manual modes: no immediate action; escalation to RTL after FS_GCS_MAN_TMOUT
        desired_action = Failsafe_Action_None;
    } else {
        // All other modes (RTL, Land, etc.): use FS_GCS_ENABLE parameter for action
        switch (g.failsafe_gcs) {
            case FS_GCS_DISABLED:
                desired_action = Failsafe_Action_None;
                break;
            case FS_GCS_ENABLED_ALWAYS_RTL:
            case FS_GCS_ENABLED_CONTINUE_MISSION:
                desired_action = Failsafe_Action_RTL;
                break;
            case FS_GCS_ENABLED_ALWAYS_SMARTRTL_OR_RTL:
                desired_action = Failsafe_Action_SmartRTL;
                break;
            case FS_GCS_ENABLED_ALWAYS_SMARTRTL_OR_LAND:
                desired_action = Failsafe_Action_SmartRTL_Land;
                break;
            case FS_GCS_ENABLED_ALWAYS_LAND:
                desired_action = Failsafe_Action_Land;
                break;
            default:
                desired_action = Failsafe_Action_RTL;
        }
    }

    // --- Priority overrides (disarm, battery, landing) ---
    if (!motors->armed()) {
        desired_action = Failsafe_Action_None;
        gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe");
        gcs().send_error_code("0x1513", "GCS Failsafe");

    } else if (should_disarm_on_failsafe()) {
        // should immediately disarm when we're on the ground
        arming.disarm(AP_Arming::Method::GCSFAILSAFE);
        desired_action = Failsafe_Action_None;
        gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe - Disarming");
        gcs().send_error_code("0x1514", "GCS Failsafe - Disarming");

    } else if (flightmode->is_landing() && ((battery.has_failsafed() && battery.get_highest_failsafe_priority() <= FAILSAFE_LAND_PRIORITY))) {
        // Allow landing to continue when battery failsafe requires it (not a user option)
        gcs().send_text(MAV_SEVERITY_WARNING, "GCS + Battery Failsafe - Continuing Landing");
        gcs().send_error_code("0x1515", "GCS + Battery Failsafe - Continuing Landing");
        desired_action = Failsafe_Action_Land;

    } else if (flightmode->is_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING)) {
        // Allow landing to continue when FS_OPTIONS is set to continue landing
        gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe - Continuing Landing");
        gcs().send_error_code("0x1516", "GCS Failsafe - Continuing Landing");
        desired_action = Failsafe_Action_Land;

    } else {
        // Log the mode-specific action
        if (in_guided) {
            gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe - Guided RTL");
            gcs().send_error_code("0x1524", "GCS Failsafe - Guided RTL");
        } else if (in_auto) {
            if (desired_action == Failsafe_Action_RTL) {
                gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe - Auto RTL (NED cal)");
                gcs().send_error_code("0x1525", "GCS Failsafe - Auto RTL (NED cal)");
            } else {
                gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe - Auto Continue (no NED cal)");
                gcs().send_error_code("0x1526", "GCS Failsafe - Auto Continue (no NED cal)");
            }
        } else if (is_manual_mode) {
            gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe - Manual %.0fs timer", g2.fs_gcs_manual_timeout.get());
            gcs().send_error_code("0x1527", "GCS Failsafe - Manual timer started");
        } else {
            gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe");
            gcs().send_error_code("0x1519", "GCS Failsafe");
        }
    }

    // Call the failsafe action handler
    do_failsafe_action(desired_action, ModeReason::GCS_FAILSAFE);
}

// failsafe_gcs_off_event - actions to take when GCS contact is restored
void Copter::failsafe_gcs_off_event(void)
{
    failsafe.gcs_start_ms = 0; // clear escalation timer
    gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe Cleared");
    gcs().send_error_code("0x151A", "GCS Failsafe Cleared");
    AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_GCS, LogErrorCode::FAILSAFE_RESOLVED);
}


// failsafe_cc_check - check for companion computer failsafe
// copy/reuse of failsafe_gcs_check()
void Copter::failsafe_cc_check()
{
    // CC failsafe parameter checks & contraints
    const uint8_t failsafe_cc_option = uint8_t(constrain_int16(g2.failsafe_cc, 0, 1));
    const uint32_t cc_timeout_ms = uint32_t(constrain_int16(g2.fs_cc_timeout, 1, 60)* 1000.0f);

    if (failsafe_cc_option != (uint8_t)g2.failsafe_cc.get()) {
        g2.failsafe_cc.set_and_notify(failsafe_cc_option); // setting the parameter back within contraints
    }

    if (cc_timeout_ms != (uint32_t)(g2.fs_cc_timeout.get()*1000.0f)) {
        g2.fs_cc_timeout.set_and_notify((uint8_t)(cc_timeout_ms/1000)); // setting the parameter back within contraints
    }

    // Bypass CC failsafe checks if disabled
    if (failsafe_cc_option == (uint8_t)FS_GCS_DISABLED) {
        return;
    }

    const uint32_t cc_last_seen_ms = gcs().sysid_mycc_last_seen_time_ms();
    if (cc_last_seen_ms == 0) {
        return;
    }

    // calc time since last seen cc update
    // note: this only looks at the heartbeat/communication from the device_id set by sysid_my_cc
    const uint32_t last_cc_update_ms = millis() - cc_last_seen_ms;

    // Determine which event to trigger
    if (last_cc_update_ms < cc_timeout_ms && failsafe.cc) {
        // Recovery from a CC failsafe
        set_failsafe_cc(false);
        failsafe_cc_off_event();

    } else if (last_cc_update_ms < cc_timeout_ms && !failsafe.cc) {
        // No problem, do nothing

    } else if (last_cc_update_ms > cc_timeout_ms && failsafe.cc) {
        // Already in failsafe, do nothing

    } else if (last_cc_update_ms > cc_timeout_ms && !failsafe.cc) {
        // New CC failsafe event, trigger events
        set_failsafe_cc(true);
        failsafe_cc_on_event();
    }
}


// failsafe_cc_on_event - action(s) to take when companion computer contact is lost
// copy/reuse of failsafe_gcs_on_event()
void Copter::failsafe_cc_on_event(void)
{
    AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_CC, LogErrorCode::FAILSAFE_OCCURRED);
    RC_Channels::clear_overrides();

    // convert the desired failsafe response to the Failsafe_Action enum
    Failsafe_Action desired_action;
    switch (g2.failsafe_cc) {
        case (int8_t)FS_GCS_DISABLED:
            desired_action = Failsafe_Action_None;
            break;
        case (int8_t)FS_GCS_ENABLED_ALWAYS_RTL:
            desired_action = Failsafe_Action_RTL;
            break;
        default: // if an invalid parameter value is set, the fallback is RTL
            desired_action = Failsafe_Action_RTL;
    }

    // Conditions to deviate from FS_CC_ENABLE parameter setting
    if (!motors->armed()) {
        desired_action = Failsafe_Action_None;
        gcs().send_text(MAV_SEVERITY_WARNING, "Payload system Failsafe");
        gcs().send_error_code("0x151B", "Payload system Failsafe");

    } else if (should_disarm_on_failsafe()) {
        // should immediately disarm when we're on the ground
        arming.disarm(AP_Arming::Method::CCFAILSAFE);
        desired_action = Failsafe_Action_None;
        gcs().send_text(MAV_SEVERITY_WARNING, "Payload system Failsafe -> Disarming");
        gcs().send_error_code("0x151C", "Payload system Failsafe -> Disarming");

    } else if (flightmode->is_landing() && ((battery.has_failsafed() && battery.get_highest_failsafe_priority() <= FAILSAFE_LAND_PRIORITY))) {
        // Allow landing to continue when battery failsafe requires it (not a user option)
        gcs().send_text(MAV_SEVERITY_WARNING, "Payload system + Battery Failsafe -> Continuing Landing");
        gcs().send_error_code("0x151D", "Payload system + Battery Failsafe -> Continuing Landing");
        desired_action = Failsafe_Action_Land;

    } else if (flightmode->is_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING)) {
        // Allow landing to continue when FS_OPTIONS is set to continue landing
        gcs().send_text(MAV_SEVERITY_WARNING, "Payload system Failsafe -> Continuing Landing");
        gcs().send_error_code("0x151E", "Payload system Failsafe -> Continuing Landing");
        desired_action = Failsafe_Action_Land;

    } else {
        gcs().send_text(MAV_SEVERITY_WARNING, "Payload system Failsafe");
        gcs().send_error_code("0x151F", "Payload system Failsafe");
    }

    // Call the failsafe action handler
    do_failsafe_action(desired_action, ModeReason::CC_FAILSAFE);
}


// failsafe_cc_off_event - actions to take when companion computer contact is restored
// copy/reuse of failsafe_gcs_off_event()
void Copter::failsafe_cc_off_event(void)
{
    gcs().send_text(MAV_SEVERITY_WARNING, "Payload system Failsafe Cleared");
    gcs().send_error_code("0x1520", "Payload system Failsafe Cleared");
    AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_CC, LogErrorCode::FAILSAFE_RESOLVED);
}


// failsafe_gps_check - check for GPS failsafe
// copy/reuse of failsafe_gcs_check()
void Copter::failsafe_gps_check()
{
    gps_fs_category = copter.gps.gps_failsafe_status();

    // The appropriate failsafe is triggered in either of these scenarios: 1. Message timeout & not in AltHold mode
    //                                                                     2. Message timeout & On-ground
    uint8_t gps_fs_type = 0;
    if ((gps_fs_category >= 2) && ((copter.get_mode() != (uint8_t)Mode::Number::ALT_HOLD) || copter.ap.land_complete)) {
        if (gps_fs_category >= 3) {        // if pos/vel message timeout, then trigger LAND
            gps_fs_type = 2;
        } else if (gps_fs_category == 2) { // if yaw message timeout, then trigger RTL
            gps_fs_type = 1;
        }
    // If its a GPS status timeout, then trigger RTL
    } else if (gps_fs_category == 1) {
        gps_fs_type = 1;
    }

    // Determine which event to trigger => gps_fs_type == 1, triggers RTL (minor gps failsafe)
    //                                     gps_fs_type == 2, triggers Land (gps failsafe)
    if (!gps_fs_type && (failsafe.gps || failsafe.gps_minor)) {
        // Recovery from a GPS failsafe
        set_failsafe_gps(false, 0);
        failsafe_gps_off_event();

    } else if (!gps_fs_type && !failsafe.gps && !failsafe.gps_minor) {
        // No problem, do nothing

    } else if (((gps_fs_type == 1) && failsafe.gps_minor) || ((gps_fs_type == 2) && failsafe.gps)) {
        // Already in failsafe, do nothing

    } else if (((gps_fs_type == 1) && !failsafe.gps_minor) || ((gps_fs_type == 2) && !failsafe.gps)) {
        bool trigger_ON = false;
        bool elevate_ON = false;
        
        if (!failsafe.gps_minor && !failsafe.gps) {
        // New GPS failsafe event, trigger events
            trigger_ON = true;
        } else if (failsafe.gps_minor && !failsafe.gps) {
        // Elevate GPS failsafe event, triggers mode change from RTL -> Land
            elevate_ON = true;
        }

        set_failsafe_gps(true, gps_fs_type);
        if (trigger_ON || elevate_ON) {
            failsafe_gps_on_event(gps_fs_type);
        }
    }
}


// failsafe_gps_on_event
// copy/reuse of failsafe_gcs_on_event()
void Copter::failsafe_gps_on_event(uint8_t failsafe_type)
{
    AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_GPS, LogErrorCode::FAILSAFE_OCCURRED);
    RC_Channels::clear_overrides();

    // convert the desired failsafe response to the Failsafe_Action enum
    Failsafe_Action desired_action;
    char fs_category[50] = "";

    desired_action = Failsafe_Action_None;
   
    if (failsafe_type == 1) {
        desired_action = Failsafe_Action_RTL;
    } else if (failsafe_type == 2) {
        desired_action = Failsafe_Action_Land;
    }

    switch (gps_fs_category) {
    case 1:
        memcpy(fs_category, "status timeout", sizeof "status timeout");
        break;
    case 2:
        memcpy(fs_category, "yaw timeout", sizeof "yaw timeout");
        break;
    case 3:
        memcpy(fs_category, "vel timeout", sizeof "vel timeout");
        break;
    case 4:
        memcpy(fs_category, "pos timeout", sizeof "pos timeout");
        break;
    default:
        memcpy(fs_category, "unknown", sizeof "unknown");
        break;
    }
    memcpy(AP::notify().flags.gps_fs_info, fs_category, sizeof(fs_category));

    // Conditions to deviate from desired_action
    if (!motors->armed()) {
        desired_action = Failsafe_Action_None;
        gcs().send_text(MAV_SEVERITY_CRITICAL, "GPS (%s) Failsafe", fs_category);
        char error_code_str[10];
        hal.util->snprintf(error_code_str, sizeof(error_code_str), "0x%04X", 0x3502 + gps_fs_category);
        gcs().send_error_code(error_code_str, "GPS (%s) Failsafe", fs_category);

    } else if (should_disarm_on_failsafe()) {
        // should immediately disarm when we're on the ground
        arming.disarm(AP_Arming::Method::GPSFAILSAFE);
        desired_action = Failsafe_Action_None;
        gcs().send_text(MAV_SEVERITY_CRITICAL, "GPS (%s) Failsafe -> Disarming", fs_category);
        char error_code_str[10];
        hal.util->snprintf(error_code_str, sizeof(error_code_str), "0x%04X", 0x3510 + gps_fs_category);
        gcs().send_error_code(error_code_str, "GPS (%s) Failsafe -> Disarming", fs_category);

    } else if (flightmode->is_landing() && ((battery.has_failsafed() && battery.get_highest_failsafe_priority() <= FAILSAFE_LAND_PRIORITY))) {
        // Allow landing to continue when battery failsafe requires it (not a user option)
        gcs().send_text(MAV_SEVERITY_CRITICAL, "GPS (%s) + Battery Failsafe -> Continuing Landing", fs_category);
        char error_code_str[10];
        hal.util->snprintf(error_code_str, sizeof(error_code_str), "0x%04X", 0x3520 + gps_fs_category);
        gcs().send_error_code(error_code_str, "GPS (%s) + Battery Failsafe -> Continuing Landing", fs_category);
        desired_action = Failsafe_Action_Land;

    } else if (flightmode->is_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING)) {
        // Allow landing to continue when FS_OPTIONS is set to continue landing
        gcs().send_text(MAV_SEVERITY_CRITICAL, "GPS (%s) Failsafe -> Continuing Landing", fs_category);
        char error_code_str[10];
        hal.util->snprintf(error_code_str, sizeof(error_code_str), "0x%04X", 0x3530 + gps_fs_category);
        gcs().send_error_code(error_code_str, "GPS (%s) Failsafe -> Continuing Landing", fs_category);
        desired_action = Failsafe_Action_Land;

    } else {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "GPS (%s) Failsafe", fs_category);
        char error_code_str[10];
        hal.util->snprintf(error_code_str, sizeof(error_code_str), "0x%04X", 0x3540 + gps_fs_category);
        gcs().send_error_code(error_code_str, "GPS (%s) Failsafe", fs_category);
    }

    // Call the failsafe action handler
    do_failsafe_action(desired_action, ModeReason::GPS_FAILSAFE);
}


// failsafe_gps_off_event
// copy/reuse of failsafe_gcs_off_event()
void Copter::failsafe_gps_off_event(void)
{
    gcs().send_text(MAV_SEVERITY_WARNING, "GPS Failsafe Cleared");
    gcs().send_error_code("0x1521", "GPS Failsafe Cleared");
    AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_GPS, LogErrorCode::FAILSAFE_RESOLVED);
}


// executes terrain failsafe if data is missing for longer than a few seconds
void Copter::failsafe_terrain_check()
{
    // trigger within <n> milliseconds of failures while in various modes
    bool is_pilot_safe = copter.delta.time >= 15000 || copter.delta.alt >= 300 || copter.delta.rfnd_alt >= 300; // checks to ensure pilot safety, if triggering Failsafe
    bool timeout = (failsafe.terrain_last_failure_ms - failsafe.terrain_first_failure_ms) > FS_TERRAIN_TIMEOUT_MS;
    bool trigger_event = timeout && flightmode->requires_terrain_failsafe() && is_pilot_safe;

    // check for clearing of event
    if (trigger_event != failsafe.terrain) {
        if (trigger_event) {
            failsafe_terrain_on_event();
        } else {
            AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_TERRAIN, LogErrorCode::ERROR_RESOLVED);
            failsafe.terrain = false;
        }
    }
}

// set terrain data status (found or not found)
void Copter::failsafe_terrain_set_status(bool data_ok)
{
    uint32_t now = millis();

    // record time of first and latest failures (i.e. duration of failures)
    if (!data_ok) {
        failsafe.terrain_last_failure_ms = now;
        if (failsafe.terrain_first_failure_ms == 0) {
            failsafe.terrain_first_failure_ms = now;
        }
    } else {
        // failures cleared after 0.1 seconds of persistent successes
        if (now - failsafe.terrain_last_failure_ms > 100) {
            failsafe.terrain_last_failure_ms = 0;
            failsafe.terrain_first_failure_ms = 0;
        }
    }
}

// terrain failsafe action
void Copter::failsafe_terrain_on_event()
{
    failsafe.terrain = true;
    gcs().send_text(MAV_SEVERITY_CRITICAL, "Failsafe: Terrain data missing");
    gcs().send_error_code("0x3507", "Failsafe: Terrain data missing");
    AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_TERRAIN, LogErrorCode::FAILSAFE_OCCURRED);

    if (should_disarm_on_failsafe()) {
        arming.disarm(AP_Arming::Method::TERRAINFAILSAFE);
#if MODE_RTL_ENABLED == ENABLED
    } else if (flightmode->mode_number() == Mode::Number::RTL) {
        mode_rtl.restart_without_terrain();
#endif
    } else {
        set_mode_RTL_or_land_with_pause(ModeReason::TERRAIN_FAILSAFE);
    }
}

// check for gps glitch failsafe
void Copter::gpsglitch_check()
{
    // get filter status
    nav_filter_status filt_status = inertial_nav.get_filter_status();
    bool gps_glitching = filt_status.flags.gps_glitching;

    // log start or stop of gps glitch.  AP_Notify update is handled from within AP_AHRS
    if (ap.gps_glitching != gps_glitching) {
        ap.gps_glitching = gps_glitching;
        if (gps_glitching) {
            AP::logger().Write_Error(LogErrorSubsystem::GPS, LogErrorCode::GPS_GLITCH);
            gcs().send_text(MAV_SEVERITY_CRITICAL, "GPS Glitch");
            gcs().send_error_code("0x3600", "GPS Glitch");
        } else {
            AP::logger().Write_Error(LogErrorSubsystem::GPS, LogErrorCode::ERROR_RESOLVED);
            gcs().send_text(MAV_SEVERITY_CRITICAL, "GPS Glitch cleared");
            gcs().send_error_code("0x3601", "GPS Glitch cleared");
        }
    }
}

// set_mode_RTL_or_land_with_pause - sets mode to RTL if possible or LAND with 4 second delay before descent starts
//  this is always called from a failsafe so we trigger notification to pilot
void Copter::set_mode_RTL_or_land_with_pause(ModeReason reason)
{
    // attempt to switch to RTL, if this fails then switch to Land
    if (!set_mode(Mode::Number::RTL, reason)) {
        // set mode to land will trigger mode change notification to pilot
        set_mode_land_with_pause(reason);
    } else {
        // alert pilot to mode change
        AP_Notify::events.failsafe_mode_change = 1;
    }
}

// set_mode_SmartRTL_or_land_with_pause - sets mode to SMART_RTL if possible or LAND with 4 second delay before descent starts
// this is always called from a failsafe so we trigger notification to pilot
void Copter::set_mode_SmartRTL_or_land_with_pause(ModeReason reason)
{
    // attempt to switch to SMART_RTL, if this failed then switch to Land
    if (!set_mode(Mode::Number::SMART_RTL, reason)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "SmartRTL Unavailable, Using Land Mode");
        set_mode_land_with_pause(reason);
    } else {
        AP_Notify::events.failsafe_mode_change = 1;
    }
}

// set_mode_SmartRTL_or_RTL - sets mode to SMART_RTL if possible or RTL if possible or LAND with 4 second delay before descent starts
// this is always called from a failsafe so we trigger notification to pilot
void Copter::set_mode_SmartRTL_or_RTL(ModeReason reason)
{
    // attempt to switch to SmartRTL, if this failed then attempt to RTL
    // if that fails, then land
    if (!set_mode(Mode::Number::SMART_RTL, reason)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "SmartRTL Unavailable, Trying RTL Mode");
        set_mode_RTL_or_land_with_pause(reason);
    } else {
        AP_Notify::events.failsafe_mode_change = 1;
    }
}

bool Copter::should_disarm_on_failsafe() {
    if (ap.in_arming_delay) {
        return true;
    }

    switch (flightmode->mode_number()) {
        case Mode::Number::STABILIZE:
        case Mode::Number::ACRO:
            // if throttle is zero OR vehicle is landed disarm motors
            return ap.throttle_zero || ap.land_complete;
        case Mode::Number::AUTO:
            // if mission has not started AND vehicle is landed, disarm motors
            return !ap.auto_armed && ap.land_complete;
        default:
            // used for AltHold, Guided, Loiter, RTL, Circle, Drift, Sport, Flip, Autotune, PosHold
            // if landed disarm
            return ap.land_complete;
    }
}


void Copter::do_failsafe_action(Failsafe_Action action, ModeReason reason) {

    // If in GPS fallback failsafe (AltHold mode) & Failsafe action required is not Land mode then do nothing
    if (copter.gps.gps_fallback_failsafe_triggered() && (action != Failsafe_Action_Land)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "RTL blocked - in GPS Emergency mode");
        gcs().send_error_code("0x1804", "RTL blocked - in GPS Emergency mode");
        return;
    }

    // Execute the specified desired_action
    switch (action) {
        case Failsafe_Action_None:
            return;
        case Failsafe_Action_Land:
            set_mode_land_with_pause(reason);
            break;
        case Failsafe_Action_RTL:
            set_mode_RTL_or_land_with_pause(reason);
            break;
        case Failsafe_Action_SmartRTL:
            set_mode_SmartRTL_or_RTL(reason);
            break;
        case Failsafe_Action_SmartRTL_Land:
            set_mode_SmartRTL_or_land_with_pause(reason);
            break;
        case Failsafe_Action_Terminate: {
#if ADVANCED_FAILSAFE == ENABLED
            g2.afs.gcs_terminate(true, "Failsafe");
#else
            arming.disarm(AP_Arming::Method::FAILSAFE_ACTION_TERMINATE);
#endif
        }
        break;
    }

#if GRIPPER_ENABLED == ENABLED
    if (failsafe_option(FailsafeOption::RELEASE_GRIPPER)) {
        copter.g2.gripper.release();
    }
#endif
}

