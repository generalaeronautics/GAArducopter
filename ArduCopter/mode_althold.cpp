#include "Copter.h"


/*
 * Init and run calls for althold, flight mode
 */

// althold_init - initialise althold controller
bool ModeAltHold::init(bool ignore_checks)
{

    // initialise the vertical position controller
    float pos_off_z =  pos_control->get_pos_offset_z_cm();
    if (!pos_control->is_active_z()) {
        pos_control->init_z_controller();
        pos_control->set_pos_offset_z_cm(pos_off_z);
    }

    // set vertical speed and acceleration limits
    pos_control->set_max_speed_accel_z(-get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);
    pos_control->set_correction_speed_accel_z(-get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);

    // Record AltHold entry time for time-limited braking multiplier
    _althold_start_ms = AP_HAL::millis();

    return true;
}

// althold_run - runs the althold controller
// should be called at 100hz or more
void ModeAltHold::run()
{
    // set vertical speed and acceleration limits
    pos_control->set_max_speed_accel_z(-get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);

    // apply SIMPLE mode transform to pilot inputs
    update_simple_mode();

    // ---- angle handling with maximum from history for roll and pitch ----

    // global max lean angle
    const int16_t global_angle_max_cdeg = copter.aparm.angle_max;

    // Get minimum and maximum angles from history for roll and pitch separately (with buffer sums)
    float roll_min_rad, roll_max_rad, pitch_min_rad, pitch_max_rad;
    float roll_sum_rad, pitch_sum_rad;
    attitude_control->get_historical_min_max_angles(roll_min_rad, roll_max_rad, pitch_min_rad, pitch_max_rad, roll_sum_rad, pitch_sum_rad);

    // Apply braking multiplier only for 8 seconds after entering AltHold,
    // and only in the braking direction (opposite to buffer sum sign)
    const float braking_multiplier = 1.5f;
    const uint32_t braking_duration_ms = 8000;
    bool apply_multiplier = (AP_HAL::millis() - _althold_start_ms) < braking_duration_ms;

    // Determine per-axis multipliers: apply 1.5x only in the braking direction
    // NOTE: upper (positive) limit = -roll_min, lower (negative) limit = -roll_max
    //   So to widen positive limit → multiply roll_min (makes it more negative → -min becomes larger)
    //   To widen negative limit → multiply roll_max (makes it larger → -max becomes more negative)
    float roll_min_mult = 1.0f, roll_max_mult = 1.0f;
    float pitch_min_mult = 1.0f, pitch_max_mult = 1.0f;
    if (apply_multiplier) {
        if (roll_sum_rad < 0.0f) {
            // Buffer net negative → widen positive (braking) side → multiply roll_min
            roll_min_mult = braking_multiplier;
        } else if (roll_sum_rad > 0.0f) {
            // Buffer net positive → widen negative (braking) side → multiply roll_max
            roll_max_mult = braking_multiplier;
        }
        if (pitch_sum_rad < 0.0f) {
            pitch_min_mult = braking_multiplier;
        } else if (pitch_sum_rad > 0.0f) {
            pitch_max_mult = braking_multiplier;
        }
    }

    // Convert to centidegrees with directional multipliers
    int16_t roll_min_cdeg = degrees(roll_min_rad) * 100.0f * roll_min_mult;
    int16_t roll_max_cdeg = degrees(roll_max_rad) * 100.0f * roll_max_mult;
    int16_t pitch_min_cdeg = degrees(pitch_min_rad) * 100.0f * pitch_min_mult;
    int16_t pitch_max_cdeg = degrees(pitch_max_rad) * 100.0f * pitch_max_mult;


    // uint32_t now_ms = AP_HAL::millis();
    // // DEBUG: Print historical min/max angles from buffer (throttled to 1Hz)
    // static uint32_t last_debug_print_ms = 0;
    // if (now_ms - last_debug_print_ms >= 1000) {
    //     last_debug_print_ms = now_ms;
    //     GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Historical: roll(max_pos=%.2f, min_neg=%.2f) pitch(max_pos=%.2f, min_neg=%.2f) deg", 
    //                   (double)(roll_max_cdeg * 0.01f),
    //                   (double)(roll_min_cdeg * 0.01f),
    //                   (double)(pitch_max_cdeg * 0.01f),
    //                   (double)(pitch_min_cdeg * 0.01f));
    // }
    
    // DEBUG: Print final angle limits being used (throttled to 1Hz)
    // if (now_ms - last_debug_print_ms < 100) {  // Only print if we just printed the historical values
    //     int16_t angle_max_alth_cdeg_debug = (copter.g2.angle_max_althold > 0) ? copter.g2.angle_max_althold : global_angle_max_cdeg;
        
        // Calculate the actual limits that will be applied
        // Upper = -min_neg (constrained by +angle_max_alth and +global_max)
        // Lower = -max_pos (constrained by -global_max and -angle_max_alth)
        // float roll_limit_upper = constrain_float(-roll_min_cdeg, angle_max_alth_cdeg_debug, global_angle_max_cdeg);
        // float roll_limit_lower = constrain_float(-roll_max_cdeg, -global_angle_max_cdeg, -angle_max_alth_cdeg_debug);
        // float pitch_limit_upper = constrain_float(-pitch_min_cdeg, angle_max_alth_cdeg_debug, global_angle_max_cdeg);
        // float pitch_limit_lower = constrain_float(-pitch_max_cdeg, -global_angle_max_cdeg, -angle_max_alth_cdeg_debug);
        
        // GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Limits: roll(%.2f to %.2f) pitch(%.2f to %.2f) deg", 
        //               (double)(roll_limit_lower * 0.01f),
        //               (double)(roll_limit_upper * 0.01f),
        //               (double)(pitch_limit_lower * 0.01f),
        //               (double)(pitch_limit_upper * 0.01f));
    // }

    // get pilot desired lean angles using the global max (for input scaling)
    // Use global_angle_max for input scaling so pilot stick can access the full calculated range
    // We will constrain the result by get_althold_lean_angle_max() manually below
    float target_roll, target_pitch;
    get_pilot_desired_lean_angles(target_roll, target_pitch, global_angle_max_cdeg, global_angle_max_cdeg);

    // Get ANGLE_MAX_ALTH parameter (with fallback to global max)
    int16_t angle_max_alth_cdeg = (copter.g2.angle_max_althold > 0) ? copter.g2.angle_max_althold : global_angle_max_cdeg;
    


    // Implement asymmetric angle limits using negative of min/max:
    // - Upper limit = constrain(-min_neg, +angle_max_alth, +global_angle_max)
    // - Lower limit = constrain(-max_pos, -global_angle_max, -angle_max_alth)
    
    // Calculate Roll Limits (Buffer + Global Cap)
    float roll_limit_upper = constrain_float(-roll_min_cdeg, angle_max_alth_cdeg, global_angle_max_cdeg);
    float roll_limit_lower = constrain_float(-roll_max_cdeg, -global_angle_max_cdeg, -angle_max_alth_cdeg);
    
    // Calculate Pitch Limits (Buffer + Global Cap)
    float pitch_limit_upper = constrain_float(-pitch_min_cdeg, angle_max_alth_cdeg, global_angle_max_cdeg);
    float pitch_limit_lower = constrain_float(-pitch_max_cdeg, -global_angle_max_cdeg, -angle_max_alth_cdeg);

    // Apply Final Constraints to Target
    target_roll = constrain_float(target_roll, roll_limit_lower, roll_limit_upper);
    target_pitch = constrain_float(target_pitch, pitch_limit_lower, pitch_limit_upper);
    
    // // Use separate static timer for this debug block
    // static uint32_t last_limit_print_ms = 0;
    // // update now_ms if needed or just use the one from earlier
    // now_ms = AP_HAL::millis();
    // if (now_ms - last_limit_print_ms >= 1000) {
    //     last_limit_print_ms = now_ms;
    //     GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Limits: roll(%.2f to %.2f) pitch(%.2f to %.2f) deg", 
    //                     (double)(roll_limit_lower * 0.01f),
    //                     (double)(roll_limit_upper * 0.01f),
    //                     (double)(pitch_limit_lower * 0.01f),
    //                     (double)(pitch_limit_upper * 0.01f));
        
    //     GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Target: roll(%.2f) pitch(%.2f) deg", 
    //                     (double)(target_roll * 0.01f),
    //                     (double)(target_pitch * 0.01f));
    // }
    
    // Use the maximum of the excursions for avoidance adjustments
    // Ensure we include negative excursions and the base parameter max
    int16_t max_roll_excursion = MAX(roll_max_cdeg, -roll_min_cdeg);
    int16_t max_pitch_excursion = MAX(pitch_max_cdeg, -pitch_min_cdeg);
    const int16_t althold_angle_max_cdeg = (int16_t)constrain_float(MAX(max_roll_excursion, max_pitch_excursion), angle_max_alth_cdeg, global_angle_max_cdeg);

    // get pilot's desired yaw rate
    float target_yaw_rate = get_pilot_desired_yaw_rate(channel_yaw->get_control_in());

    // get pilot desired climb rate
    float target_climb_rate = get_pilot_desired_climb_rate(channel_throttle->get_control_in());
    target_climb_rate = constrain_float(target_climb_rate, -get_pilot_speed_dn(), g.pilot_speed_up);

    // Alt Hold State Machine Determination
    AltHoldModeState althold_state = get_alt_hold_state(target_climb_rate);

    // Alt Hold State Machine
    switch (althold_state) {

    case AltHold_MotorStopped:
        attitude_control->reset_rate_controller_I_terms();
        attitude_control->reset_yaw_target_and_rate(false);
        pos_control->relax_z_controller(0.0f);   // forces throttle output to decay to zero
        break;

    case AltHold_Landed_Ground_Idle:
        attitude_control->reset_yaw_target_and_rate();
        FALLTHROUGH;

    case AltHold_Landed_Pre_Takeoff:
        attitude_control->reset_rate_controller_I_terms_smoothly();
        pos_control->relax_z_controller(0.0f);   // forces throttle output to decay to zero
        break;

    case AltHold_Takeoff:
        // initiate take-off
        if (!takeoff.running()) {
            takeoff.start(constrain_float(g.pilot_takeoff_alt,0.0f,1000.0f));
        }

        // get avoidance adjusted climb rate
        target_climb_rate = get_avoidance_adjusted_climbrate(target_climb_rate);

        // set position controller targets adjusted for pilot input
        takeoff.do_pilot_takeoff(target_climb_rate);
        break;

    case AltHold_Flying:
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

#if AC_AVOID_ENABLED == ENABLED
        // apply avoidance
        copter.avoid.adjust_roll_pitch(target_roll, target_pitch, althold_angle_max_cdeg);
#endif

        // get avoidance adjusted climb rate
        target_climb_rate = get_avoidance_adjusted_climbrate(target_climb_rate);

        // update the vertical offset based on the surface measurement
        copter.surface_tracking.update_surface_offset();

        // Send the commanded climb rate to the position controller
        pos_control->set_pos_target_z_from_climb_rate_cm(target_climb_rate);
        break;
    }

    // call attitude controller
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw(target_roll, target_pitch, target_yaw_rate);

    // run the vertical position controller and set output throttle
    pos_control->update_z_controller();
}
