// Modified by General Aeronautics Pvt. Ltd.
// Date: 2026-05-08

#include "Copter.h"

// return barometric altitude in centimeters
void Copter::read_barometer(void)
{
    barometer.update();
    baro_alt = barometer.get_altitude() * 100.0f;

    motors->set_air_density_ratio(barometer.get_air_density_ratio());
}

void Copter::init_rangefinder(void)
{
#if RANGEFINDER_ENABLED == ENABLED
   rangefinder.set_log_rfnd_bit(MASK_LOG_CTUN);
   rangefinder.init(ROTATION_PITCH_270);
   rangefinder_state.alt_cm_filt.set_cutoff_frequency(g2.rangefinder_filt);
   rangefinder_state.enabled = rangefinder.has_orientation(ROTATION_PITCH_270);

   // upward facing range finder
   rangefinder_up_state.alt_cm_filt.set_cutoff_frequency(g2.rangefinder_filt);
   rangefinder_up_state.enabled = rangefinder.has_orientation(ROTATION_PITCH_90);
#endif
}

// return rangefinder altitude in centimeters
void Copter::read_rangefinder(void)
{
#if RANGEFINDER_ENABLED == ENABLED
    rangefinder.update();

#if RANGEFINDER_TILT_CORRECTION == ENABLED
    const float tilt_correction = MAX(0.707f, ahrs.get_rotation_body_to_ned().c.z);
#else
    const float tilt_correction = 1.0f;
#endif

    // iterate through downward and upward facing lidar
    struct {
        RangeFinderState &state;
        enum Rotation orientation;
    } rngfnd[2] = {{rangefinder_state, ROTATION_PITCH_270}, {rangefinder_up_state, ROTATION_PITCH_90}};

    for (uint8_t i=0; i < ARRAY_SIZE(rngfnd); i++) {
        uint32_t now = AP_HAL::millis();
        // local variables to make accessing simpler
        RangeFinderState &rf_state = rngfnd[i].state;
        enum Rotation rf_orient = rngfnd[i].orientation;
        RangeFinderState &rf_tmp_state = (rf_orient == ROTATION_PITCH_270) ? rangefinder_tmp_state : rangefinder_tmp_up_state;

        // update health
        rf_state.alt_healthy = ((rangefinder.status_orient(rf_orient) == RangeFinder::Status::Good) &&
                                (rangefinder.range_valid_count_orient(rf_orient) >= RANGEFINDER_HEALTH_MAX));

        if (rf_state.alt_healthy || !copter.motors->armed()) {
            last_good_rfnd_status_ms = now;
        }

        // tilt corrected but unfiltered, not glitch protected alt
        rf_state.alt_cm = tilt_correction * rangefinder.distance_cm_orient(rf_orient);

        // remember inertial alt to allow us to interpolate rangefinder
        rf_state.inertial_alt_cm = inertial_nav.get_altitude();

        const uint8_t within_takeoff_point_m = 50;
        static bool do_rfnd_glitch_rejection_tkoff = true;
        static bool was_in_glitch_state = false;
        static int32_t del_alt_delrf_delekf_before_glitch = 0;

        bool rangefinder_alt_invalid = false;
        bool process_rfnd_down = copter.rangefinder_state.enabled && (rf_orient == ROTATION_PITCH_270);
        int16_t rfnd_min = rangefinder.min_distance_cm_orient(rf_orient);
    
        if (process_rfnd_down) {
            static uint8_t buffer_threshold_cm;
            if (ap.land_complete || ap.land_complete_maybe) {
                buffer_threshold_cm = 0;
                rfnd_epoch.initialised = false;
                rfnd_epoch.do_checks = true;
                do_rfnd_glitch_rejection_tkoff = true;
                rfnd_epoch.time = now;
                rfnd_epoch.spd = inertial_nav.get_speed_xy();
                rfnd_epoch.vel = inertial_nav.get_velocity();
                rfnd_epoch.pos = inertial_nav.get_position();
                rfnd_epoch.alt = inertial_nav.get_altitude();
                rf_state.alt_cm  = MAX(0, MIN(rf_state.alt_cm, rangefinder.ground_clearance_cm_orient(ROTATION_PITCH_270))); // forcing value within the ground clearance height of the sensor (to avoid glitches affecting controller initialization)
            } else if ((now - rfnd_epoch.time < 3000) && !rfnd_epoch.initialised) {               
                if (rf_state.alt_healthy && rf_state.alt_cm <= 50) {
                    rfnd_epoch.pos = inertial_nav.get_position();
                    rfnd_epoch.alt = inertial_nav.get_altitude();
                    rfnd_epoch.rfnd_alt = rf_state.alt_cm;
                    rfnd_epoch.initialised = true;
                } else {
                    rf_state.alt_cm  = MAX(0, MIN(rf_state.alt_cm, rangefinder.ground_clearance_cm_orient(ROTATION_PITCH_270))); // forcing value within the ground clearance height of the sensor (to avoid glitches affecting controller initialization)
                }
                if ((now - rfnd_epoch.time >= 2750) && !rfnd_epoch.initialised) {
                    // Still not initialized, due to un-healthy Rangefinder
                    // So, we will initialize assuming Rangefinder altitude = 0 and adding some Buffer threshold
                    buffer_threshold_cm = 150;
                    rfnd_epoch.pos = inertial_nav.get_position();
                    rfnd_epoch.alt = inertial_nav.get_altitude();
                    rfnd_epoch.rfnd_alt = rf_state.alt_cm;
                    rfnd_epoch.initialised = true;
                }
            } else if (rfnd_epoch.initialised) {
                delta.time = now - rfnd_epoch.time;
                delta.spd = inertial_nav.get_speed_xy() - rfnd_epoch.spd; 
                delta.vel = inertial_nav.get_velocity() - rfnd_epoch.vel;
                delta.pos = inertial_nav.get_position() - rfnd_epoch.pos;
                delta.alt = inertial_nav.get_altitude() - rfnd_epoch.alt;
                delta.rfnd_alt = rf_state.alt_cm - rfnd_epoch.rfnd_alt;

                if (rfnd_epoch.do_checks && ((abs(delta.pos.xy().length()) > within_takeoff_point_m) || (delta.time > 90000))) { // checks are done and validated within the takeoff vicinity and only in the first 90sec after take-off
                    rfnd_epoch.do_checks = false;
                } else if (rfnd_epoch.do_checks && rf_state.alt_healthy && delta.alt >= rfnd_min+50) {
                    if (abs(delta.alt - delta.rfnd_alt) > (DEL_EKFALT_TO_DEL_RFNDALT_ERR_CM + buffer_threshold_cm)) {
                        rangefinder_alt_invalid = true;
                    }
                } 
                
                if (do_rfnd_glitch_rejection_tkoff && (abs(delta.pos.xy().length()) > within_takeoff_point_m)) { // checks are done and validated within the takeoff vicinity
                    do_rfnd_glitch_rejection_tkoff = false;
                }
            }
        }

        if (rangefinder_alt_invalid || rf_state.alt_cm < 0) {
            rf_state.alt_healthy = false;
        } else {
            last_valid_rfnd_meas_ms = now;
        }

        // handling Rangefinder status messages here...
        if (hal.util->get_soft_armed()) {
            uint32_t rfnd_bad_tmout_ms = 3*RANGEFINDER_TIMEOUT_MS; // bad rangefinder status timeout in ms
            uint32_t last_armed_time_ms = hal.util->get_last_armed_change();

            if (rf_state.enabled && !copter.ap.land_complete) {
                static uint32_t last_notified_time = last_armed_time_ms + 30000;
                if ((now - last_good_rfnd_status_ms >= rfnd_bad_tmout_ms) && 
                    (now - last_notified_time >= 60000) &&
                    (now - last_armed_time_ms >= 30000)) {
                    if (rangefinder.status_orient(rf_orient) < RangeFinder::Status::Good) {
                        if (rangefinder.status_orient(rf_orient) <= RangeFinder::Status::NoData) {
                            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RFND %01u: Warning: No data", i+1);
                            gcs().send_error_code("0x1201", "RFND %01u: Warning: No data", i+1);
                            last_notified_time = now;
                        } else {
                            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RFND %01u: Warning: Out of range data", i+1);
                            gcs().send_error_code("0x1202", "RFND %01u: Warning: Out of range data", i+1);
                            last_notified_time = now;
                        }
                    }
                }
            }
        }

        // glitch handling.  rangefinder readings more than rangefinder_glitch_alt_cm from the last good reading
        // are considered a glitch and glitch_count becomes non-zero
        // glitches clear after rangefinder_glitch_num_samples samples in a row.
        // glitch_cleared_ms is set so surface tracking (or other consumers) can trigger a target reset
        bool in_glitch_state = false;
        const uint16_t rangefinder_glitch_alt_cm = MIN(1000, MAX(100, abs(copter.g2.rfnd_glitch_max_alt_cm)));
        const bool sugarcane_function_enable = copter.g2.sugarcane_enable > 0;
        bool pos_glitch_enabled = true; // +ve glitch detection is enabled
        bool neg_glitch_enabled = true; // -ve glitch detection is enabled
        if (sugarcane_function_enable) {
            switch ((uint8_t)copter.g2.sugarcane_enable) {
                case 1:
                    pos_glitch_enabled = true;
                    neg_glitch_enabled = false;
                    break;
                case 2:
                    pos_glitch_enabled = false;
                    neg_glitch_enabled = true;
                    break;
                case 3:
                    pos_glitch_enabled = false;
                    neg_glitch_enabled = false;
                    break;
            }
        }
        
        rf_tmp_state.alt_cm = rf_state.alt_cm;
        const int32_t glitch_cm = rf_tmp_state.alt_cm - rf_tmp_state.alt_cm_glitch_protected;
        if ((glitch_cm >= rangefinder_glitch_alt_cm) && pos_glitch_enabled) {
            rf_tmp_state.glitch_count = MAX(rf_tmp_state.glitch_count+1, 1);
            in_glitch_state = true;
        } else if ((glitch_cm <= -rangefinder_glitch_alt_cm) && neg_glitch_enabled) {
            rf_tmp_state.glitch_count = MIN(rf_tmp_state.glitch_count-1, -1);
            in_glitch_state = true;
        } else {
            rf_tmp_state.glitch_count = 0;
            rf_tmp_state.alt_cm_glitch_protected = rf_tmp_state.alt_cm;
        }

        if (process_rfnd_down) {
            if (!was_in_glitch_state && in_glitch_state) {
                del_alt_delrf_delekf_before_glitch = rf_tmp_state.alt_cm_glitch_protected - delta.alt;
            }
            was_in_glitch_state = in_glitch_state;
        }

        bool autonomous_mode = false;
        uint8_t mode_num = copter.get_mode();
        switch (mode_num) {
            case (uint8_t)Mode::Number::AUTO:
            case (uint8_t)Mode::Number::RTL:
            case (uint8_t)Mode::Number::GUIDED:
                autonomous_mode = true;
                break;
            default:
                autonomous_mode = false;
                break;
        }

        rf_state.glitch_count = rf_tmp_state.glitch_count;
        rf_state.alt_cm_glitch_protected = rf_tmp_state.alt_cm_glitch_protected;

        // Well solution works in all modes if well_snubber_enable=1, and works only in AUTO mode if well_snubber_enable=2
        process_well_snubber = (well_snubber_enable == 1) || ((well_snubber_enable == 2) && autonomous_mode) || (orchard_mode_enable > 0);
        
        if (process_rfnd_down) {
            if (process_well_snubber) {
                well_snubber(inertial_nav.get_position(), inertial_nav.get_altitude(), rf_state.alt_cm, mode_num); // rf_state.alt_cm is modified by this function
                if (do_rfnd_glitch_rejection_tkoff) {
                    rf_state.alt_cm = rf_tmp_state.alt_cm;
                } else {
                    // rf_state.alt_cm is updated by well_snubber()
                    rf_state.glitch_count = 0;
                    rf_state.alt_cm_glitch_protected = rf_state.alt_cm;
                }
            } else {
                // FIX: Ensure flag drops when snubber/orchard mode is bypassed!
                cc_well_detected_flag = 0;
                gcs().well_detected = 0;
            }
        }

        if (abs(rf_state.glitch_count) != 0) {
            if (do_rfnd_glitch_rejection_tkoff) {
                rf_state.alt_cm_glitch_protected = delta.alt + del_alt_delrf_delekf_before_glitch; // arresting RFND_Alt value within the allowed RFND_Alt error w.r.t EKF_Alt
                rf_tmp_state.alt_cm_glitch_protected = rf_state.alt_cm_glitch_protected;
            }
            rf_state.alt_cm_filt.reset(rf_state.alt_cm_glitch_protected);
        }
        
        // Since this (function) runs at 20Hz, num. of samples is computed using frequency and time
        const uint8_t rangefinder_glitch_num_samples = ceil(MIN(3.0, MAX(0.0, copter.g2.rfnd_glitch_max_time)) * 20);
        if (abs(rf_tmp_state.glitch_count) >= rangefinder_glitch_num_samples) {
            // clear glitch and record time so consumers (i.e. surface tracking) can reset their target altitudes
            rf_tmp_state.glitch_count = 0;
            if (!do_rfnd_glitch_rejection_tkoff) {
                rf_tmp_state.alt_cm_glitch_protected = rf_tmp_state.alt_cm;
            }
            rf_tmp_state.glitch_cleared_ms = AP_HAL::millis();
        }

        // filter rangefinder altitude
        const bool timed_out = (now - rf_state.last_healthy_ms) > RANGEFINDER_TIMEOUT_MS;
        if (rf_state.alt_healthy) {
            if (timed_out) {
                rf_state.alt_cm_filt.reset(rf_state.alt_cm);
            } else {
                rf_state.alt_cm_filt.apply(rf_state.alt_cm, 0.05f);
            }
            rf_state.last_healthy_ms = now;
        }
        rangefinder.set_distance_glitch_prot_cm_orient(rf_orient, (uint16_t)rf_tmp_state.alt_cm_glitch_protected);

        // send downward facing lidar altitude and health to the libraries that require it
        if (rf_orient == ROTATION_PITCH_270) {
            if (rangefinder_state.alt_healthy || timed_out) {
                // Pass both modified and raw rangefinder data
                // Modified (well-snubber): rangefinder_state.alt_cm_filt.get()
                // Raw (glitch-protected): rangefinder_tmp_state.alt_cm_glitch_protected
                wp_nav->set_rangefinder_alt(rangefinder_state.enabled, rangefinder_state.alt_healthy, rangefinder_state.alt_cm_filt.get(), rangefinder_tmp_state.alt_cm_glitch_protected);
#if MODE_CIRCLE_ENABLED
                circle_nav->set_rangefinder_alt(rangefinder_state.enabled && wp_nav->rangefinder_used(), rangefinder_state.alt_healthy, rangefinder_state.alt_cm_filt.get());
#endif
#if HAL_PROXIMITY_ENABLED
                g2.proximity.set_rangefinder_alt(rangefinder_state.enabled, rangefinder_state.alt_healthy, rangefinder_state.alt_cm_filt.get());
#endif
            }
        }
    }

#else
    // downward facing rangefinder
    rangefinder_state.enabled = false;
    rangefinder_state.alt_healthy = false;
    rangefinder_state.alt_cm = 0;

    // upward facing rangefinder
    rangefinder_up_state.enabled = false;
    rangefinder_up_state.alt_healthy = false;
    rangefinder_up_state.alt_cm = 0;
#endif
}

// return true if rangefinder_alt can be used
bool Copter::rangefinder_alt_ok() const
{
    return (rangefinder_state.enabled && rangefinder_state.alt_healthy);
}

// return true if rangefinder_alt can be used
bool Copter::rangefinder_up_ok() const
{
    return (rangefinder_up_state.enabled && rangefinder_up_state.alt_healthy);
}

/*
  get inertially interpolated rangefinder height (well processed). Inertial height is
  recorded whenever we update the rangefinder height, then we use the
  difference between the inertial height at that time and the current
  inertial height to give us interpolation of height from rangefinder
 */
bool Copter::get_rangefinder_height_interpolated_cm(int32_t& ret)
{
    if (!rangefinder_alt_ok()) {
        return false;
    }
    ret = rangefinder_state.alt_cm_glitch_protected;
    float inertial_alt_cm = inertial_nav.get_altitude();
    ret += inertial_alt_cm - rangefinder_state.inertial_alt_cm;
    return true;
}

/*
  get inertially interpolated rangefinder height (original glitch protected). 
  Inertial height is recorded whenever we update the rangefinder height, 
  then we use the difference between the inertial height at that time and the 
  current inertial height to give us interpolation of height from rangefinder
 */
bool Copter::get_rangefinder_raw_height_interpolated_cm(int32_t& ret)
{
    if (!rangefinder_alt_ok()) {
        return false;
    }
    ret = rangefinder_tmp_state.alt_cm_glitch_protected;
    float inertial_alt_cm = inertial_nav.get_altitude();
    ret += inertial_alt_cm - rangefinder_state.inertial_alt_cm;
    return true;
}

/*
  update RPM sensors
 */
void Copter::rpm_update(void)
{
#if RPM_ENABLED == ENABLED
    rpm_sensor.update();
    if (rpm_sensor.enabled(0) || rpm_sensor.enabled(1)) {
        if (should_log(MASK_LOG_RCIN)) {
            logger.Write_RPM(rpm_sensor);
        }
    }
#endif
}

void Copter::compass_cal_update()
{
    compass.cal_update();

    if (hal.util->get_soft_armed()) {
        return;
    }

    static uint32_t compass_cal_stick_gesture_begin = 0;

    if (compass.is_calibrating()) {
        if (channel_yaw->get_control_in() < -4000 && channel_throttle->get_control_in() > 900) {
            compass.cancel_calibration_all();
        }
    } else {
        bool stick_gesture_detected = compass_cal_stick_gesture_begin != 0 && !motors->armed() && channel_yaw->get_control_in() > 4000 && channel_throttle->get_control_in() > 900;
        uint32_t tnow = millis();

        if (!stick_gesture_detected) {
            compass_cal_stick_gesture_begin = tnow;
        } else if (tnow-compass_cal_stick_gesture_begin > 1000*COMPASS_CAL_STICK_GESTURE_TIME) {
#ifdef CAL_ALWAYS_REBOOT
            compass.start_calibration_all(true,true,COMPASS_CAL_STICK_DELAY,true);
#else
            compass.start_calibration_all(true,true,COMPASS_CAL_STICK_DELAY,false);
#endif
        }
    }
}

void Copter::accel_cal_update()
{
    if (hal.util->get_soft_armed()) {
        return;
    }
    ins.acal_update();
    // check if new trim values, and set them
    float trim_roll, trim_pitch;
    if(ins.get_new_trim(trim_roll, trim_pitch)) {
        ahrs.set_trim(Vector3f(trim_roll, trim_pitch, 0));
    }

#ifdef CAL_ALWAYS_REBOOT
    if (ins.accel_cal_requires_reboot()) {
        hal.scheduler->delay(1000);
        hal.scheduler->reboot(false);
    }
#endif
}

// initialise proximity sensor
void Copter::init_proximity(void)
{
#if HAL_PROXIMITY_ENABLED
    g2.proximity.init();
#endif
}

// ============================================================
// ORCHARD MODE ALTITUDE DRIFT CORRECTION
// ============================================================
//
// Two modes controlled by orchard_mode_enable:
//   1 → Layer 1 (CF) + Layer 2 (GPS revisit) + Layer 3 (correction ramp)
//   2 → Layer 1 (CF) only
//
// Layer 1: EKF-Baro Complementary Filter
//   Replaces raw EKF delta with a blend: EKF increments (high-freq) +
//   baro delta (low-freq anchor). Baro drifts 4x less than EKF alone.
//   Expected residual drift ≤ 2.4m over 20 min (baro floor).
//
// Layer 2: GPS Revisit Drift Corrector (mode 1 only)
//   When drone returns to a previously-stored GPS position, terrain
//   height at that point is identical → altimeter difference = true
//   altitude change → drift can be measured and corrected.
//   Expected residual drift ≤ 0.5m with revisit interval ≤ 90s.
//
// Layer 3: Rate-limited correction ramp (mode 1 only)
//   Applies correction via EMA (tau=5s) to prevent controller transients.
//
// All altitudes in cm throughout. inertial_nav.get_altitude() returns cm.
// ============================================================

// ── orchard_alt_get_phys() ────────────────────────────────────────────────
//
// Validates the physical altimeter reading and computes terrain-change rate.
// Returns the reading (cm) if valid and rate is below the tree-edge threshold.
// Returns NAN if sensor is unhealthy, out of bounds, or rate is too high.
//
// Rate is computed using actual elapsed time since the last valid reading —
// NOT a fixed DT constant. This correctly handles re-acquisition after the
// altimeter has been out-of-range for an extended period:
//
//   Drone above sensor range for 5s, re-acquires at same terrain height:
//     rate = |same_cm - same_cm| / 5.0 = 0 cm/s  → passes gate ✓
//   Tree entry edge (6m tree, 0.5s transition at 3 m/s):
//     rate = 600 / 0.05 = 12000 cm/s              → blocked ✓
//   20° slope at 5 m/s (max credible agricultural slope):
//     rate = 5 * sin(20°) * 100 / 0.05 ≈ 171 cm/s → passes gate ✓
//
// orchard_alti_prev_cm / orchard_alti_prev_ms are updated only when the
// reading passes the bounds check (healthy + range). They are NOT updated
// when the sensor is unhealthy or out of range so that re-acquisition after
// a long gap correctly computes rate against the last trustworthy reading.
// They ARE updated when the reading is bounds-valid but rate-blocked (tree
// edge), so that the very next sample can compute rate from the current
// terrain position rather than the pre-edge value.
//
float Copter::orchard_alt_get_phys(int16_t rfnd_cm, uint32_t now_ms)
{
    // Validity bounds (cm).
    // ALTI_MIN_CM = 50: rejects ground effect / rotor wash near ground.
    // ALTI_MAX_CM = 5000: accepts full sensor range (50m).
    const float ALTI_MIN_CM        = 50.0f;
    const float ALTI_MAX_CM        = 5000.0f;
    const float ALTI_RATE_MAX_CM_S = 200.0f;

    const float rfalti_cm = (float)rfnd_cm;

    // Bounds check — if it fails, do NOT update prev (the reading is
    // meaningless and must not corrupt future rate calculations).
    if (!rangefinder_state.alt_healthy || (rfalti_cm <= ALTI_MIN_CM) || (rfalti_cm >= ALTI_MAX_CM)) {
        return NAN;
    }

    // Compute terrain rate using elapsed time since last bounds-valid reading.
    // Default to invalid (MAX+1) when no previous valid reading exists yet.
    float rate_cm_s = ALTI_RATE_MAX_CM_S + 1.0f;
    if (orchard_alti_prev_ms != 0) {
        const float elapsed_s = (now_ms - orchard_alti_prev_ms) / 1000.0f;
        if (elapsed_s > 0.0f) {
            rate_cm_s = fabsf(rfalti_cm - orchard_alti_prev_cm) / elapsed_s;
        }
        // elapsed_s == 0: two calls within the same millisecond at 20Hz —
        // should not occur (50ms period >> 1ms timer resolution), but if it
        // does, rate stays at MAX+1 (safe, conservative block).
    }

    // Update prev state for ALL bounds-valid readings, including rate-blocked
    // ones. This ensures the next sample computes rate from the current
    // terrain position. Without this, the tree-exit sample would compute rate
    // against the pre-tree value and produce a false block.
    orchard_alti_prev_cm = rfalti_cm;
    orchard_alti_prev_ms = now_ms;

    if (rate_cm_s >= ALTI_RATE_MAX_CM_S) {
        // Rate too high: tree edge or steep abrupt terrain transition.
        // Return NAN to block anchor use this cycle; prev is already updated
        // so the next sample can evaluate correctly.
        return NAN;
    }

    return rfalti_cm;
}

// ── orchard_alt_init() ────────────────────────────────────────────────────
//
// Captures all takeoff references and resets orchard-mode state.
// Called exactly once per flight, on the first cycle after !is_init_rel_alt.
//
// inertial_nav.get_altitude() returns cm — inertial_altitude is cm, NO *100.
// baro_alt is cm (set in read_barometer() as get_altitude()*100).
//
void Copter::orchard_alt_init(float ekf_alt_cm, float phys_alti_cm, uint32_t now_ms)
{
    // Capture altitude references at takeoff.
    init_rel_alt            = ekf_alt_cm;            // retained for compatibility
    // Use the ground baro EMA (continuously updated while land_complete = true)
    // rather than a single raw baro sample.  The EMA (alpha=0.8, tau=0.25s)
    // has converged over the entire landed period, smoothing out arming noise
    // and any momentary spike at the exact NOT_LANDED transition.
    orchard_baro_at_init_cm = orchard_baro_ground_ema_cm;  // cm — noise-averaged ground baro
    orchard_cf_alt_cm       = 0.0f;                  // CF output starts at 0 (relative)
    orchard_ekf_prev_cm     = ekf_alt_cm;             // seed EKF prev for first increment

    // Seed altimeter prev state.
    // phys_alti_cm will be NAN on the init cycle because orchard_alti_prev_ms
    // is 0 at that point (reset in land_complete), which forces rate = MAX+1
    // inside orchard_alt_get_phys() → NAN returned.
    // When NAN: prev_ms stays 0 so the first valid reading after this is
    // also rate-blocked (one extra conservative block), then normal from t+2.
    if (!isnan(phys_alti_cm)) {
        orchard_alti_prev_cm = phys_alti_cm;
        orchard_alti_prev_ms = now_ms;
    } else {
        orchard_alti_prev_cm = 0.0f;
        orchard_alti_prev_ms = 0;
    }

    // Reset correction state.
    // orchard_alt_correction_cm stays 0 throughout mode 2 flights since
    // orchard_correction_ramp() is never called in mode 2.
    orchard_alt_correction_cm        = 0.0f;
    orchard_alt_correction_target_cm = 0.0f;

    // Reset anchor buffer.
    for (auto &a : orchard_anchors) { a = {}; }
    orchard_protected_count       = 0;
    orchard_rolling_filled        = 0;
    orchard_rolling_phase         = 1;   // first overwrite cycle targets even slots
    orchard_rolling_phase_idx     = 0;
    orchard_last_anchor_store_ms  = 0;   // 0 → time guard passes immediately on first valid reading

    // Mark init complete so this function is not called again until next landing.
    is_init_rel_alt = true;
}

// ── orchard_cf_update() ──────────────────────────────────────────────────
//
// Layer 1: EKF-Baro Complementary Filter.
// Updates orchard_cf_alt_cm (cm, relative to takeoff altitude).
//
//   cf(k) = alpha × [cf(k-1) + d_ekf(k)]  +  (1-alpha) × baro_delta(k)
//            └── HP path (EKF increments) ──    └── LP path (baro anchor)
//
// HP path — EKF altitude increment each cycle: accurate short-term dynamics,
//           no terrain sensitivity, low noise.
// LP path — baro delta from takeoff reference: stable long-term anchor,
//           ~4× less drift than EKF alone over 20 min flights.
// Neither path is sensitive to terrain below the drone — safe for orchard
// constant-altitude mode.
//
// tau = 10s at 20Hz: crossover at 1/(2π×10) = 0.016 Hz.
//   Above crossover (f > 0.016 Hz): EKF increments dominate → accurate dynamics.
//   Below crossover (f < 0.016 Hz): baro dominates → long-term stability.
//
void Copter::orchard_cf_update(float ekf_alt_cm)
{
    // alpha = tau / (tau + dt) = 10 / (10 + 0.05) = 0.99502
    const float CF_ALPHA = 10.0f / (10.0f + 0.05f);

    const float d_ekf_cm      = ekf_alt_cm - orchard_ekf_prev_cm;  // cm increment
    orchard_ekf_prev_cm       = ekf_alt_cm;

    // baro_alt is cm (read_barometer: get_altitude() * 100).
    // orchard_baro_at_init_cm is cm (captured from baro_alt at init).
    const float baro_delta_cm = baro_alt - orchard_baro_at_init_cm;
    orchard_cf_alt_cm = CF_ALPHA * (orchard_cf_alt_cm + d_ekf_cm) + (1.0f - CF_ALPHA) * baro_delta_cm;
}

// ── orchard_anchor_update() ──────────────────────────────────────────────
//
// Layer 2: GPS Revisit Drift Corrector. Called only when orchard_mode_enable==1.
//
// PRINCIPLE: terrain height at any GPS position is constant within a flight.
// When the drone revisits position P:
//   alti_now - alti_stored = H_drone_now - H_drone_stored  (terrain cancels)
//   cf_now   - cf_stored   = same true change + accumulated drift
//   measured_drift = (cf_now - cf_stored) - (alti_now - alti_stored)
//   correction     = -measured_drift  (applied via ramp in Layer 3)
//
// phys_alti_cm: output of orchard_alt_get_phys(). NAN = unusable this cycle.
//   NAN can occur when: sensor unhealthy, out of range, or terrain rate too
//   high (tree edge). Any NAN → entire anchor logic skipped for this cycle.
//
// BUFFER LAYOUT (orchard_anchors[32]):
//   Slots [0–11]  — Protected zone (PROTECTED_ZONE_SIZE=12):
//                   Filled once sequentially. Never overwritten.
//                   Oldest anchors → highest correction leverage on revisit.
//
//   Slots [12–31] — Rolling zone (ROLLING_ZONE_SIZE=20):
//                   Phase 1: overwrites even-offset slots (12,14,...,30)
//                   Phase 2: overwrites odd-offset  slots (13,15,...,31)
//                   Toggle after every ROLLING_PHASE_SLOTS=10 stores.
//                   At any time: 10 fresh (just written) + 10 older (from
//                   previous phase) rolling anchors remain available.
//
// SPACING: ANCHOR_MIN_SPACING_CM=300 > 2×REVISIT_RADIUS_CM=100, so at most
//          one anchor is ever within revisit radius at the same time.
//
void Copter::orchard_anchor_update(float phys_alti_cm, uint32_t now_ms)
{
    // Buffer layout constants — must match orchard_anchors[32] declaration.
    const uint8_t  PROTECTED_ZONE_SIZE   = 12;
    const uint8_t  ROLLING_ZONE_SIZE     = 20;      // must be even
    const uint8_t  ROLLING_PHASE_SLOTS   = ROLLING_ZONE_SIZE / 2;  // 10

    // Compile-time check: constants must sum to array size.
    static_assert(PROTECTED_ZONE_SIZE + ROLLING_ZONE_SIZE == ARRAY_SIZE(orchard_anchors),
                  "orchard_anchors size mismatch with PROTECTED + ROLLING zone constants");

    const float    REVISIT_RADIUS_CM     = 100.0f;   // revisit trigger (cm)
    const float    ANCHOR_MIN_SPACING_CM = 300.0f;   // min dist between stored anchors (cm)
    const uint32_t ANCHOR_STORE_MIN_MS   = 10000;    // min time between new stores (ms)
    const float    CORRECTION_MAX_CM     = 200.0f;   // sanity clamp on correction

    // NAN → altimeter unusable this cycle: skip all anchor logic.
    if (isnan(phys_alti_cm)) {
        return;
    }

    // inertial_nav.get_position() returns Vector3f in cm from home.
    const Vector3f ekf_pos_3d  = inertial_nav.get_position();
    const Vector2f curr_pos_cm(ekf_pos_3d.x, ekf_pos_3d.y);

    // Total valid anchors to search: all filled protected + all filled rolling.
    const uint8_t total_valid = orchard_protected_count + MIN(orchard_rolling_filled, ROLLING_ZONE_SIZE);

    // ── Revisit check ─────────────────────────────────────────────────────
    // Search all valid anchors. At most one can be within REVISIT_RADIUS_CM
    // (guaranteed by ANCHOR_MIN_SPACING_CM = 300 > 2×100).
    bool revisit_found = false;
    for (uint8_t i = 0; i < total_valid; i++) {
        if ((curr_pos_cm - orchard_anchors[i].pos_cm).length() < REVISIT_RADIUS_CM) {

            const float true_alt_change = phys_alti_cm - orchard_anchors[i].alti_cm;
            const float cf_alt_change   = orchard_cf_alt_cm - orchard_anchors[i].cf_cm;

            // positive measured_drift: CF has drifted up relative to terrain truth.
            // Correction subtracts this drift from the output.
            const float measured_drift = cf_alt_change - true_alt_change;
            orchard_alt_correction_target_cm = constrain_float(orchard_alt_correction_cm - measured_drift, -CORRECTION_MAX_CM, CORRECTION_MAX_CM);

            // Refresh anchor values for the next revisit to this position.
            // This measures drift accumulated since THIS visit only, not since
            // the original capture — preventing double-counting.
            // pos_cm is NOT refreshed: position is fixed at the original capture point.
            orchard_anchors[i].alti_cm = phys_alti_cm;
            orchard_anchors[i].cf_cm   = orchard_cf_alt_cm;

            revisit_found = true;
            last_visited_anchor_id = i;
            break;
        }
    }
    // Use 0xFF as "no revisit this cycle" sentinel.
    // Slot 0 is a valid anchor, so zeroing on no-revisit would be ambiguous.
    last_visited_anchor_id = revisit_found ? last_visited_anchor_id : 0xFF;

    // ── Anchor store ──────────────────────────────────────────────────────
    // Do not store if: a revisit was just processed, or time guard has not elapsed.
    // orchard_last_anchor_store_ms=0 at reset → guard passes when now_ms > 10000ms.
    // Typical arm + takeoff time ≥ 15-20s, so the guard passes on the first valid
    // flight reading in practice. In the unlikely edge case of boot-to-flight in
    // under 10s, the first anchor is delayed by at most (10s - boot_time), which
    // is safe — no anchor means no revisit correction, not a crash.
    if (revisit_found || ((now_ms - orchard_last_anchor_store_ms) <= ANCHOR_STORE_MIN_MS)) {
        return;
    }

    // Reject if too close to any existing anchor (prevents double-storage
    // when drone slows down or hovers over an already-anchored area).
    for (uint8_t i = 0; i < total_valid; i++) {
        if ((curr_pos_cm - orchard_anchors[i].pos_cm).length() < ANCHOR_MIN_SPACING_CM) {
            return;
        }
    }

    // ── Determine write slot ──────────────────────────────────────────────
    uint8_t write_slot;

    if (orchard_protected_count < PROTECTED_ZONE_SIZE) {
        // ── Protected zone: slots [0–11] ──────────────────────────────────
        // Fill sequentially. Once PROTECTED_ZONE_SIZE is reached this branch
        // never executes again for the remainder of the flight.
        write_slot = orchard_protected_count;
        orchard_protected_count++;

    } else if (orchard_rolling_filled < ROLLING_ZONE_SIZE) {
        // ── Rolling zone initial fill: slots [12–31] ──────────────────────
        // Fill sequentially until all 20 rolling slots have been written once.
        write_slot = PROTECTED_ZONE_SIZE + orchard_rolling_filled;
        orchard_rolling_filled++;

        if (orchard_rolling_filled == ROLLING_ZONE_SIZE) {
            // Initial fill complete. Arm cyclic overwrite at phase 1, index 0.
            // orchard_rolling_phase = 1 already set at reset / land_complete.
            orchard_rolling_phase_idx = 0;
        }

    } else {
        // ── Rolling zone cyclic overwrite ─────────────────────────────────
        // Phase 1: even-offset slots  → absolute slots 12, 14, 16, ..., 30
        //   write_slot = 12 + (phase_idx * 2)
        //
        // Phase 2: odd-offset  slots  → absolute slots 13, 15, 17, ..., 31
        //   write_slot = 12 + (phase_idx * 2) + 1
        //
        // After ROLLING_PHASE_SLOTS (10) stores: phase_idx wraps to 0,
        // phase toggles (1→2 or 2→1).
        // Protected slots [0–11] are never touched.
        if (orchard_rolling_phase == 1) {
            write_slot = PROTECTED_ZONE_SIZE + (orchard_rolling_phase_idx * 2);
        } else {
            write_slot = PROTECTED_ZONE_SIZE + (orchard_rolling_phase_idx * 2) + 1;
        }

        orchard_rolling_phase_idx++;
        if (orchard_rolling_phase_idx >= ROLLING_PHASE_SLOTS) {
            orchard_rolling_phase_idx = 0;
            orchard_rolling_phase     = (orchard_rolling_phase == 1) ? 2 : 1;
        }
    }

    orchard_anchors[write_slot].pos_cm  = curr_pos_cm;
    orchard_anchors[write_slot].alti_cm = phys_alti_cm;
    orchard_anchors[write_slot].cf_cm   = orchard_cf_alt_cm;
    orchard_last_anchor_store_ms        = now_ms;
    last_updated_anchor_id = write_slot;
}

// ── orchard_correction_ramp() ────────────────────────────────────────────
//
// Layer 3: Rate-limited correction ramp. Called only when orchard_mode_enable==1.
// EMA ramps orchard_alt_correction_cm toward orchard_alt_correction_target_cm.
//
// tau = 5s at 20Hz: 63% of a step correction applied after ~5s, 99% after ~23s.
// This prevents abrupt changes in rangefinder_alt_cm output that would cause
// the position controller to react with a sudden altitude manoeuvre.
//
void Copter::orchard_correction_ramp()
{
    // alpha = dt / (tau + dt) = 0.05 / (5.0 + 0.05) = 0.0099
    const float CORRECTION_ALPHA = 0.05f / (5.0f + 0.05f);
    orchard_alt_correction_cm += CORRECTION_ALPHA * (orchard_alt_correction_target_cm - orchard_alt_correction_cm);
}

// ── orchard_alt_output() ─────────────────────────────────────────────────
//
// Returns the final int16_t rangefinder_alt_cm output (cm).
//
//   mode 1: CF output + EMA-ramped correction from GPS revisit
//   mode 2: CF output only (orchard_alt_correction_cm == 0.0f always)
//
// constrain_float guards against float→int16_t overflow in any unexpected
// edge case. Normal operating range is well within int16_t (±32767 cm = ±327m).
//
int16_t Copter::orchard_alt_output()
{
    const float out = orchard_cf_alt_cm + orchard_alt_correction_cm;
    return (int16_t)constrain_float(out, (float)INT16_MIN, (float)INT16_MAX);
}

// ============================================================
// WELL SNUBBER
// ============================================================

// To detect well and modify rangefinder altitude to avoid terrain altitude corrections
void Copter::well_snubber(Vector3f inertial_position, float inertial_altitude, int16_t &rangefinder_alt_cm, uint8_t mode_number) {
    if (ap.land_complete || ap.land_complete_maybe) {
        well_snubber_update_ref(inertial_position, inertial_altitude, rangefinder_alt_cm);
        well_detected = false;
        prev_well_detected = false;
        actual_terr = 0;
        del_dist_since_l_step = 0;
        del_dist_since_well = 0;
        add_alt_offset = 0;
        salt_mod = rangefinder_alt_cm;
        salt_mod_past = salt_mod;
        curr_alt = inertial_altitude;
        prev_alt = curr_alt;
        pos_offset_z_cm_past = 0;
        salt_target = 0.0f;
        poz_branch_num = 0;
        prev_mode_num = mode_number;
        terrain_tracking_enabled = (orchard_mode_enable == 0);
        is_init_rel_alt = false;
        init_rel_alt = 0.0f;
        if (!terrain_tracking_enabled) {
            rangefinder_alt_cm = 0;
        }
        gcs().update_orchard_values(!terrain_tracking_enabled, rangefinder_alt_cm);

        // ── Orchard mode drift correction: reset all state ────────────────
        // inertial_altitude is in cm (inertial_nav.get_altitude() returns cm).
        // baro_alt is in cm (read_barometer: get_altitude() * 100).
        //
        // baro_at_init is NOT set here directly.  Instead, every landed cycle
        // updates a running EMA of the barometer so that by takeoff it holds a
        // clean, noise-averaged ground reference.  orchard_alt_init() reads
        // orchard_baro_ground_ema_cm into orchard_baro_at_init_cm.
        // alpha = 0.8 → tau = dt/(1-α) = 0.05/0.2 = 0.25 s;
        // after 1 s on the ground (~20 cycles at 20 Hz) the EMA is ≥98 %
        // converged. The member is zero-initialised at construction; the drone
        // always sits landed for several seconds before arming so convergence
        // is complete well before the first orchard_alt_init() call.
        {
            constexpr float ORCHARD_BARO_EMA_ALPHA = 0.8f;
            orchard_baro_ground_ema_cm = ORCHARD_BARO_EMA_ALPHA * orchard_baro_ground_ema_cm + (1.0f - ORCHARD_BARO_EMA_ALPHA) * baro_alt;
        }
        // GPS MSL altitude EMA — updated every landed cycle when 3D fix available.
        // orchard_gps_init_cm is the GPS_init reference for drift-corrected altitude:
        //   GPS_init + CF_delta  →  sent to GCS/CC during flight.
        // AP::gps().location().alt is in cm MSL (ArduPilot AP_GPS convention).
        // If GPS fix is absent the EMA holds its last valid value unchanged.
        if (AP::gps().status() >= AP_GPS::GPS_OK_FIX_3D) {
            constexpr float ORCHARD_GPS_EMA_ALPHA = 0.8f;
            const float gps_alt_cm = static_cast<float>(AP::gps().location().alt);  // cm MSL
            orchard_gps_init_cm = ORCHARD_GPS_EMA_ALPHA * orchard_gps_init_cm + (1.0f - ORCHARD_GPS_EMA_ALPHA) * gps_alt_cm;
        }
        orchard_drift_corrected_gps_cm   = 0.0f;  // cleared on landing; valid only in flight
        orchard_cf_alt_cm                = 0.0f;
        orchard_ekf_prev_cm              = inertial_altitude;  // cm, NO *100
        orchard_alti_prev_cm             = 0.0f;
        orchard_alti_prev_ms             = 0;
        // Correction reset to 0 — this also ensures mode 2 output = CF only
        // since orchard_correction_ramp() is never called in mode 2.
        orchard_alt_correction_cm        = 0.0f;
        orchard_alt_correction_target_cm = 0.0f;
        for (auto &a : orchard_anchors) { a = {}; }
        orchard_protected_count          = 0;
        orchard_rolling_filled           = 0;
        orchard_rolling_phase            = 1;
        orchard_rolling_phase_idx        = 0;
        orchard_last_anchor_store_ms     = 0;

    } else {
        // ── CF computation runs every flying cycle, regardless of orchard mode ─
        //
        // When orchard mode is disabled (terrain_tracking_enabled = true) the CF
        // still maintains orchard_cf_alt_cm as a drift-corrected altitude delta.
        // The caller can add this delta to the GPS altitude captured at takeoff
        // (orchard_ekf_prev_cm / init_rel_alt) to obtain a drift-corrected GPS
        // altitude at any point in time, without overriding rangefinder_alt_cm.
        //
        // When orchard mode is active (terrain_tracking_enabled = false):
        //   rangefinder_alt_cm = orchard_alt_output()
        //   gcs().update_orchard_values(true, rangefinder_alt_cm)
        // are called so the output is used for altitude hold as before.
        //
        // inertial_altitude is cm — inertial_nav.get_altitude() returns cm.
        // All internal variables are in cm.

        const uint32_t now_ms     = AP_HAL::millis();
        const float    ekf_alt_cm = inertial_altitude;   // cm, NO *100

        // Validate physical altimeter and compute terrain-change rate.
        // Must be called every cycle to keep prev state current.
        // Returns NAN if sensor unhealthy, out of range, or rate too high.
        // NOTE: rangefinder_alt_cm is read here before the well snubber can
        // modify it, so phys_alti_cm always reflects the raw sensor value.
        const float phys_alti_cm = orchard_alt_get_phys(rangefinder_alt_cm, now_ms);

        if (!is_init_rel_alt) {
            // First cycle after takeoff: capture all references.
            // Sets is_init_rel_alt = true so this runs exactly once per flight.
            orchard_alt_init(ekf_alt_cm, phys_alti_cm, now_ms);
            // Zero rangefinder output only when orchard mode is controlling it.
            if (!terrain_tracking_enabled) {
                rangefinder_alt_cm = 0;
            }

            char orchard_gps_init_cm_str[12];
            snprintf(orchard_gps_init_cm_str, sizeof(orchard_gps_init_cm_str), "%0.3f", (float)orchard_gps_init_cm/100.0f);
            gcs().send_text(MAV_SEVERITY_INFO, "GPS_INIT_ORCHARD = %s", orchard_gps_init_cm_str);
            for (uint8_t i = 0; i < 3; i++) {
                gcs().instruct_cc_that("GPS_INIT_ORCHARD", orchard_gps_init_cm_str);
            }

        } else {
            // All correction layers are gated on altimeter height.
            // ALTI_BARO_GATE_CM = 100cm (1.0m): below this threshold rotor
            // wash contaminates the barometer, so CF and corrections are
            // frozen regardless of whether phys_alti_cm is valid or NAN.
            // Note: ALTI_MIN_CM = 50cm so phys_alti_cm can be valid (>=50cm)
            // yet still below the baro gate — hence the explicit < 100 check.
            // While frozen, orchard_ekf_prev_cm is kept in sync so that on
            // resume the first CF increment is d_ekf = 0 (no spike).
            const float ALTI_BARO_GATE_CM = 100.0f;
            const bool baro_ok = !isnan(phys_alti_cm) && (phys_alti_cm >= ALTI_BARO_GATE_CM);
            if (baro_ok) {
                // Layer 1: EKF-Baro CF — active when altimeter >= 1.0m.
                orchard_cf_update(ekf_alt_cm);

                if (orchard_mode_enable == 1) {
                    // Layer 2: GPS revisit drift corrector — mode 1 only.
                    orchard_anchor_update(phys_alti_cm, now_ms);

                    // Layer 3: EMA correction ramp — mode 1 only.
                    // orchard_alt_correction_cm stays 0 in mode 2 (never modified).
                    orchard_correction_ramp();
                }
            } else {
                // Altimeter < 1.0m or invalid: baro LP anchor and corrections
                // are frozen, but the EKF increment is still integrated into
                // orchard_cf_alt_cm so the output continues to track real
                // altitude changes (e.g. drone descending from 1.5m to 0.5m).
                // Without this, orchard_alt_output() would return a stale
                // frozen value while the drone is actually moving.
                // orchard_ekf_prev_cm is updated inside this block so that
                // when baro_ok resumes, orchard_cf_update() computes a
                // correct first increment (no spike).
                const float d_ekf_cm    = ekf_alt_cm - orchard_ekf_prev_cm;
                orchard_ekf_prev_cm     = ekf_alt_cm;
                orchard_cf_alt_cm      += d_ekf_cm;   // pure EKF integration, no baro pull
            }

            // Output CF result to rangefinder only when orchard mode is active.
            if (!terrain_tracking_enabled) {
                rangefinder_alt_cm = orchard_alt_output();
            }
        }

        // Drift-corrected absolute GPS altitude — computed every flying cycle.
        // GPS_init (cm MSL, EMA-averaged while landed) + CF delta (altitude change
        // since takeoff) = GPS-scale absolute altitude that resists EKF/GPS drift.
        // Stored in orchard_drift_corrected_gps_cm for logging and GCS transmission.
        orchard_drift_corrected_gps_cm = orchard_gps_init_cm + orchard_cf_alt_cm;

        if (!terrain_tracking_enabled) {
            // GCS orchard telemetry: rangefinder alt + drift-corrected GPS alt, and
            // sends drift-corrected GPS alt to GCS_MAVLINK so that
            // send_global_position_int() can replace the MSL alt field
            // with the CF-based GPS altitude when orchard/well mode is active.
            gcs().update_orchard_values(true, rangefinder_alt_cm);
            gcs().update_orchard_gps_alt(orchard_drift_corrected_gps_cm);
        } else {
            // ── Well snubber: runs only in terrain tracking mode ──────────────
            // When orchard mode is active the well snubber is bypassed; the CF
            // output above already owns rangefinder_alt_cm in that case.
            Vector3f curr_pos = inertial_position;
            prev_alt = curr_alt;
            curr_alt = inertial_altitude;

            salt_mod_past = salt_mod;
            salt_mod = rangefinder_alt_cm;

            prev_well_detected = well_detected;

            poz_branch_num = 0;
            const float poz = copter.pos_control->get_pos_offset_z_cm();
            const bool poz_is_zero = (is_zero(poz) || (abs(poz) <= 10.0f));
            if (!well_detected && !poz_is_zero && !surface_tracking.get_reset_target()) {
                pos_offset_z_cm_past = poz;
                poz_branch_num = 1;
            } else if (!well_detected && poz_is_zero) {
                float origin_terr_offset;
                const bool use_raw_terrain = (orchard_mode_enable == 0);
                if (wp_nav->get_terrain_offset(origin_terr_offset, use_raw_terrain) && !is_zero(origin_terr_offset)) {
                    pos_offset_z_cm_past = origin_terr_offset;
                    poz_branch_num = 2;
                }
            }
            if (well_detected && !poz_is_zero && !surface_tracking.get_reset_target()) {
                pos_offset_z_cm_past = poz;
                poz_branch_num = 3;
            } else if (well_detected && (poz_is_zero || surface_tracking.get_reset_target())) {
                // pos_offset_z_cm_past is retained
                poz_branch_num = 4;
            }

            add_alt_offset = 0;
            float del_dist = (curr_pos - ws_ref.pos).xy().length();
            if (del_dist >= DIST_LIM) {
                terr_change = (rangefinder_alt_cm - ws_ref.rfnd_alt) - (curr_alt - ws_ref.alt);
                terr_change_per_m = terr_change/(del_dist/100);
                float prev_actual_terr = actual_terr;
                actual_terr = actual_terr - terr_change;
                enable_well_detect = true;

                if (!well_detected && (terr_change <= -ws_obj_threshold)) {
                    if (!l_step_detected) {
                        l_step_detected = true;
                        l_step_pos = ws_ref.pos;
                        l_step_terr = prev_actual_terr;
                        // GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Object detected");
                    } else {
                        // GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Object detected again");
                    }
                } else if (l_step_detected) {
                    del_dist_since_l_step = (curr_pos - l_step_pos).xy().length();
                    if (del_dist_since_l_step >= ws_obj_hexit_threshold) {
                        l_step_detected = false;
                        // GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Object exited (h)");
                    }
                    if (abs(actual_terr - l_step_terr) <= ws_obj_vexit_threshold) {
                        l_step_detected = false;
                        // GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Object exited (v)");
                    }
                    if (!l_step_detected) {
                        well_snubber_update_ref(inertial_position, inertial_altitude, rangefinder_alt_cm);
                        enable_well_detect = false;
                    }
                }

                if (enable_well_detect) {
                    if (terr_change_per_m > ws_pit_slope_threshold) {
                        if (!well_detected) {
                            if (l_step_detected && actual_terr >= (l_step_terr + ws_obj_vexit_threshold)) {
                                // do nothing
                            } else {
                                well_detected = true;
                                well_pos = ws_ref.pos;
                                well_terr = prev_actual_terr;
                                if (l_step_detected) {
                                    well_terr = l_step_terr;
                                    l_step_detected = false;
                                }
                                // GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Well detected");
                                // gcs().notify_cc_that((char*)"WELL_FUNCTION", (char*)"DETECTED");
                            }
                        } else {
                            // well_salt = ws_ref.rfnd_alt;
                            // GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Well detected again");
                        }
                    } else if (well_detected) {
                        del_dist_since_well = (curr_pos - well_pos).xy().length();
                        if (del_dist_since_well >= ws_pit_hexit_threshold) {
                            well_detected = false;
                            // GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Well exited (h)");
                            // gcs().notify_cc_that((char*)"WELL_FUNCTION", (char*)"EXITED");
                        }
                        float act_terr_diff = actual_terr - well_terr;
                        if ((abs(act_terr_diff) <= ws_pit_vexit_threshold) || (act_terr_diff >= ws_pit_vexit_threshold)) {
                            well_detected = false;
                            // GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Well exited (v)");
                            // gcs().notify_cc_that((char*)"WELL_FUNCTION", (char*)"EXITED");
                        }
                    }
                    well_snubber_update_ref(inertial_position, inertial_altitude, rangefinder_alt_cm);
                }

                if (!l_step_detected) {
                    del_dist_since_l_step = 0;
                }
                if (!well_detected) {
                    del_dist_since_well = 0;
                }
            } else if (((salt_mod - salt_mod_past) - (curr_alt - prev_alt)) >= ws_hvr_terr_vchnge_threshold) {
                add_alt_offset = curr_alt - prev_alt;
                salt_mod = salt_mod_past;
                curr_alt = prev_alt;
            }

            actual_salt = rangefinder_alt_cm;
            if (well_detected) {
                salt_target = (copter.pos_control->get_pos_target_z_cm() - pos_offset_z_cm_past);
                rangefinder_alt_cm = salt_target;
            } else {
                rangefinder_alt_cm = salt_mod + add_alt_offset;
            }

            prev_mode_num = mode_number;
        }
    }
    if (orchard_mode_enable > 0) {
        cc_well_detected_flag = 2; // Orchard Mode (matches ORM log condition)
    } else if (well_detected) {
        cc_well_detected_flag = 1; // Normal Well Mode
    } else {
        cc_well_detected_flag = 0;
    }
    gcs().well_detected = cc_well_detected_flag;
}

// This function updates the reference position, altitude and rangefinder altitude for well snubber
void Copter::well_snubber_update_ref(Vector3f inertial_position, float inertial_altitude, int16_t &rangefinder_alt_cm) {
    ws_ref.pos = inertial_position;
    ws_ref.alt = inertial_altitude;
    ws_ref.rfnd_alt = rangefinder_alt_cm;
}
