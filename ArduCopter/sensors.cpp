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
        process_well_snubber = (well_snubber_enable == 1) || ((well_snubber_enable == 2) && autonomous_mode);
        if (process_rfnd_down && process_well_snubber) {
            well_snubber(inertial_nav.get_position(), inertial_nav.get_altitude(), rf_state.alt_cm, mode_num); // rf_state.alt_cm is modified by this function
            if (do_rfnd_glitch_rejection_tkoff) {
                rf_state.alt_cm = rf_tmp_state.alt_cm;
            } else {
                // rf_state.alt_cm is updated by well_snubber()
                rf_state.glitch_count = 0;
                rf_state.alt_cm_glitch_protected = rf_state.alt_cm;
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
        reset_target_type = 0;
        poz_branch_num = 0;
        prev_mode_num = mode_number;

    } else {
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
            if (wp_nav->get_terrain_offset(origin_terr_offset, true) && !is_zero(origin_terr_offset)) {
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
        // float del_dist_well = 0.0f;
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
                // del_dist_well = del_dist_since_well;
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

        // when exiting well logic, set the target_pos_off_z as current rangefinder_alt_cm to prevent altitude corrections
        bool enable_reset_target = (well_snubber_reset_target_dist > 1);
        bool enable_reset_target_v = (well_snubber_reset_target_vdist > 1);
        bool enable_reset_target_obj = (well_snubber_reset_target_obj >= 1);
        resetted_target_poz = false;

        reset_allowed_for_mode =         (!(mode_number == (uint8_t)Mode::Number::AUTO) && !(mode_number == (uint8_t)Mode::Number::RTL) && !(mode_number == (uint8_t)Mode::Number::GUIDED));
        reset_target_for_no_correction = ((prev_mode_num == (uint8_t)Mode::Number::GUIDED) && ((mode_number == (uint8_t)Mode::Number::AUTO) || (mode_number == (uint8_t)Mode::Number::RTL)) && well_detected);

        reset_target_for_well = (enable_reset_target && enable_reset_target_v && (prev_well_detected && !well_detected));
        reset_target_for_object = (enable_reset_target_obj && enable_reset_target_v && l_step_detected);
        reset_target_type = ((uint8_t)reset_target_for_well * 1) + ((uint8_t)reset_target_for_object * 2) + ((uint8_t)reset_allowed_for_mode * 4) + ((uint8_t)reset_target_for_no_correction * 8); // reset_target bitmask

        if (reset_allowed_for_mode && (reset_target_for_well || reset_target_for_object)) {
            float min_tar_pos_offset = 150.0f; // for safety reasons and to prevent crashes due to severe glitches, the minimum target pos_offset is limited to 1m (with 0.5m buffer)
            reset_surface_alt_cm_val = MIN(copter.pos_control->get_pos_target_z_cm() - rangefinder_alt_cm, copter.pos_control->get_pos_target_z_cm() - min_tar_pos_offset);           
            curr_dsalt = reset_target_for_well ? salt_target : (copter.pos_control->get_pos_target_z_cm() - pos_offset_z_cm_past);
            
            if ((abs(reset_surface_alt_cm_val - curr_dsalt) > well_snubber_reset_target_vdist)) {
                copter.pos_control->set_pos_offset_z_cm(reset_surface_alt_cm_val);
                pos_offset_z_cm_past = reset_surface_alt_cm_val;
                poz_branch_num = 5;
                resetted_target_poz = true;
            }
        } else if (reset_target_for_no_correction) {
            if (wp_nav->origin_and_destination_are_terrain_alt()) {
                float terrain_alt_target = wp_nav->get_wp_destination().z;
                reset_surface_alt_cm_val = copter.pos_control->get_pos_target_z_cm() - terrain_alt_target;
                copter.pos_control->set_pos_offset_z_cm(reset_surface_alt_cm_val);
                pos_offset_z_cm_past = reset_surface_alt_cm_val;
                poz_branch_num = 6;
                resetted_target_poz = true;
            }
        }
        if (reset_target_for_object) {
            l_step_detected = false;
        }
        prev_mode_num = mode_number;
    }
    gcs().well_detected = (uint8_t)well_detected;
}

// This function updates the reference position, altitude and rangefinder altitude for well snubber
void Copter::well_snubber_update_ref(Vector3f inertial_position, float inertial_altitude, int16_t &rangefinder_alt_cm) {
    ws_ref.pos = inertial_position;
    ws_ref.alt = inertial_altitude;
    ws_ref.rfnd_alt = rangefinder_alt_cm;
}
