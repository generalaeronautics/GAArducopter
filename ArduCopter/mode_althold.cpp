// Modified by General Aeronautics Pvt. Ltd.
// Date: 2026-05-08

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
    gcs().send_text(MAV_SEVERITY_INFO, "AltHold Initiated: 5x Braking Active for 8s");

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
    const float braking_multiplier = 5.0f;
    const uint32_t braking_duration_ms = 8000;
    const int16_t accelerating_limit_window_cdeg = 1000; // 10 degrees
    bool apply_multiplier = (AP_HAL::millis() - _althold_start_ms) < braking_duration_ms;

    // Get ANGLE_MAX_ALTH parameter (with fallback to global max)
    int16_t angle_max_alth_cdeg = (copter.g2.angle_max_althold > 0) ? copter.g2.angle_max_althold : global_angle_max_cdeg;

    // ---- Direct symmetric braking limit calculation ----
    // Use fabsf() on the historical excursion magnitude to avoid sign-chain bugs.
    // The braking direction is determined by the sign of the buffer sum.
    // The braking limit = fabsf(historical_excursion_in_braking_direction) * 5x,
    // capped at global_angle_max_cdeg (no lower floor, so 5x always takes effect).
    // The acceleration side is restricted to accelerating_limit_window_cdeg (10 deg).
    // Default limits (no multiplier / buffer neutral): symmetric at angle_max_alth.

    // Compute excursion magnitudes in centidegrees (always positive)
    float roll_pos_excursion_cdeg  = fabsf(degrees(roll_max_rad)) * 100.0f;  // rightward history
    float roll_neg_excursion_cdeg  = fabsf(degrees(roll_min_rad)) * 100.0f;  // leftward history
    float pitch_pos_excursion_cdeg = fabsf(degrees(pitch_max_rad)) * 100.0f; // nose-up history
    float pitch_neg_excursion_cdeg = fabsf(degrees(pitch_min_rad)) * 100.0f; // nose-down (forward) history

    // Default limits based on historical excursions, clamped to [angle_max_alth, global_max].
    // Upper (positive) limit is proportional to the negative-direction excursion (forward flight history),
    // enabling appropriate braking capacity when returning from forward flight.
    // Lower (negative) limit is proportional to the positive-direction excursion, and vice versa.
    // The floor ensures limits never fall below angle_max_alth even with a neutral buffer.
    float roll_limit_upper  =  constrain_float(roll_neg_excursion_cdeg,  (float)angle_max_alth_cdeg, (float)global_angle_max_cdeg);
    float roll_limit_lower  = -constrain_float(roll_pos_excursion_cdeg,  (float)angle_max_alth_cdeg, (float)global_angle_max_cdeg);
    float pitch_limit_upper =  constrain_float(pitch_neg_excursion_cdeg, (float)angle_max_alth_cdeg, (float)global_angle_max_cdeg);
    float pitch_limit_lower = -constrain_float(pitch_pos_excursion_cdeg, (float)angle_max_alth_cdeg, (float)global_angle_max_cdeg);

    if (apply_multiplier) {
        // ROLL braking direction
        // Excursion values are always positive (fabsf applied above).
        // Braking limit = excursion * 5, capped at ANGLE_MAX. No lower floor.
        // Example: buffer roll_min = -5deg → excursion = 5deg → 5x = 25deg
        //          → roll range becomes [-10, +25] for 8s.
        //          After 8s, buffer fills with ±15 from AltHold → limits become ±15.
        if (roll_sum_rad < 0.0f) {
            // Was rolling left (negative). Brake = positive roll (right).
            float braking_limit = MIN(roll_neg_excursion_cdeg * braking_multiplier,
                                      (float)global_angle_max_cdeg);
            roll_limit_upper = braking_limit;
            roll_limit_lower = -(float)accelerating_limit_window_cdeg;
        } else if (roll_sum_rad > 0.0f) {
            // Was rolling right (positive). Brake = negative roll (left).
            float braking_limit = MIN(roll_pos_excursion_cdeg * braking_multiplier,
                                      (float)global_angle_max_cdeg);
            roll_limit_lower = -braking_limit;
            roll_limit_upper = (float)accelerating_limit_window_cdeg;
        }

        // PITCH braking direction
        if (pitch_sum_rad < 0.0f) {
            // Was moving forward (negative pitch = nose down). Brake = positive pitch (nose up).
            float braking_limit = MIN(pitch_neg_excursion_cdeg * braking_multiplier,
                                      (float)global_angle_max_cdeg);
            pitch_limit_upper = braking_limit;
            pitch_limit_lower = -(float)accelerating_limit_window_cdeg;
        } else if (pitch_sum_rad > 0.0f) {
            // Was moving backward (positive pitch = nose up). Brake = negative pitch (nose down).
            float braking_limit = MIN(pitch_pos_excursion_cdeg * braking_multiplier,
                                      (float)global_angle_max_cdeg);
            pitch_limit_lower = -braking_limit;
            pitch_limit_upper = (float)accelerating_limit_window_cdeg;
        }
    }

    // For the avoidance excursion tracking (used below), derive centidegree min/max values
    // from the raw (unmultiplied) historical data.
    int16_t roll_min_cdeg  = (int16_t)(degrees(roll_min_rad)  * 100.0f);
    int16_t roll_max_cdeg  = (int16_t)(degrees(roll_max_rad)  * 100.0f);
    int16_t pitch_min_cdeg = (int16_t)(degrees(pitch_min_rad) * 100.0f);
    int16_t pitch_max_cdeg = (int16_t)(degrees(pitch_max_rad) * 100.0f);


    // get pilot desired lean angles using the global max (for input scaling)
    // Use global_angle_max for input scaling so pilot stick can access the full calculated range
    // We will constrain the result by get_althold_lean_angle_max() manually below
    float target_roll, target_pitch;
    get_pilot_desired_lean_angles(target_roll, target_pitch, global_angle_max_cdeg, global_angle_max_cdeg);

    // Apply Final Constraints to Target
    // roll/pitch limits are already computed directly above (symmetric braking block)
    target_roll  = constrain_float(target_roll,  roll_limit_lower,  roll_limit_upper);
    target_pitch = constrain_float(target_pitch, pitch_limit_lower, pitch_limit_upper);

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
