// Modified by General Aeronautics Pvt. Ltd.
// Date: 2026-03-19

#include "Copter.h"

// update_surface_offset - manages the vertical offset of the position controller to follow the measured ground or ceiling
//   level measured using the range finder.
void Copter::SurfaceTracking::update_surface_offset()
{
#if RANGEFINDER_ENABLED == ENABLED
    // check for timeout
    const uint32_t now_ms = millis();
    const bool timeout = (now_ms - last_update_ms) > SURFACE_TRACKING_TIMEOUT_MS;

    // check tracking state and that range finders are healthy
    if (((surface == Surface::GROUND) && copter.rangefinder_alt_ok() && (copter.rangefinder_state.glitch_count == 0)) ||
        ((surface == Surface::CEILING) && copter.rangefinder_up_ok() && (copter.rangefinder_up_state.glitch_count == 0))) {

        // calculate surfaces height above the EKF origin
        // e.g. if vehicle is 10m above the EKF origin and rangefinder reports alt of 3m.  curr_surface_alt_cm is 7m (or 700cm)
        RangeFinderState &rf_state = (surface == Surface::GROUND) ? copter.rangefinder_state : copter.rangefinder_up_state;
        const float dir = (surface == Surface::GROUND) ? 1.0f : -1.0f;
        const float curr_surface_alt_cm = rf_state.inertial_alt_cm - dir * rf_state.alt_cm_filt.get();

        // update position controller target offset to the surface's alt above the EKF origin
        copter.pos_control->set_pos_offset_target_z_cm(curr_surface_alt_cm);
		_surf_tracking_offset = curr_surface_alt_cm * 0.01f;
        last_update_ms = now_ms;
        valid_for_logging = true;

        // reset target altitude if this controller has just been engaged
        // target has been changed between upwards vs downwards
        // or glitch has cleared
        if (timeout || reset_target || (last_glitch_cleared_ms != rf_state.glitch_cleared_ms)) {
            float min_tar_pos_offset = 0.0f;
            if (!copter.ap.land_complete && !copter.attitude_control->get_rate_roll_pid()._enable_gain_reduc) {
                min_tar_pos_offset = 120.0f; // for safety reasons and to prevent crashes due to severe glitches, the minimum target pos_offset is limited to 1m (after take-off)
            }
            const float reset_surface_alt_cm = MIN(curr_surface_alt_cm, rf_state.inertial_alt_cm - dir * min_tar_pos_offset);
            copter.pos_control->set_pos_offset_z_cm(reset_surface_alt_cm);
            reset_target = false;
            last_glitch_cleared_ms = rf_state.glitch_cleared_ms;
        }

    } else {
        // reset position controller offsets if surface tracking is inactive
        // flag target should be reset when/if it next becomes active
        if (timeout) {
            reset_target = true;
            copter.pos_control->set_pos_offset_z_cm(0);
            copter.pos_control->set_pos_offset_target_z_cm(0);
        }
    }
#else
    copter.pos_control->set_pos_offset_z_cm(0);
    copter.pos_control->set_pos_offset_target_z_cm(0);
#endif
}


// get target altitude (in cm) above ground
// returns true if there is a valid target
bool Copter::SurfaceTracking::get_target_alt_cm(float &target_alt_cm) const
{
    // fail if we are not tracking downwards
    if (surface != Surface::GROUND) {
        return false;
    }
    // check target has been updated recently
    if (AP_HAL::millis() - last_update_ms > SURFACE_TRACKING_TIMEOUT_MS) {
        return false;
    }
    target_alt_cm = (copter.pos_control->get_pos_target_z_cm() - copter.pos_control->get_pos_offset_z_cm());
    return true;
}

// set target altitude (in cm) above ground
void Copter::SurfaceTracking::set_target_alt_cm(float _target_alt_cm)
{
    // fail if we are not tracking downwards
    if (surface != Surface::GROUND) {
        return;
    }
    copter.pos_control->set_pos_offset_z_cm(copter.inertial_nav.get_altitude() - _target_alt_cm);
    last_update_ms = AP_HAL::millis();
}

bool Copter::SurfaceTracking::get_target_dist_for_logging(float &target_dist) const
{
    if (!valid_for_logging || (surface == Surface::NONE)) {
        return false;
    }

    const float dir = (surface == Surface::GROUND) ? 1.0f : -1.0f;
    target_dist = dir * (copter.pos_control->get_pos_target_z_cm() - copter.pos_control->get_pos_offset_z_cm()) * 0.01f;
    return true;
}

float Copter::SurfaceTracking::get_dist_for_logging() const
{
    return ((surface == Surface::CEILING) ? copter.rangefinder_up_state.alt_cm : copter.rangefinder_state.alt_cm) * 0.01f;
}

void Copter::SurfaceTracking::log_surface_tracking() 
{
    // log surface tracking related info
    if (copter.rangefinder_state.enabled && copter.rangefinder.has_orientation(ROTATION_PITCH_270)) {
            RangeFinderState &rf_state = copter.rangefinder_state;
            RangeFinderState &rf_tmp_state = copter.rangefinder_tmp_state;
            AP::logger().Write( "SURF", "TimeUS, Hlt, Gli, SAltG, SAltFilt, ETerr, valT, Pzo, Vzo, Azo",
                "s--mmmsmno",
                "F-----C---",
                "QBbfffIfff",
                AP_HAL::micros64(),
                (uint8_t)rf_state.alt_healthy,
                rf_tmp_state.glitch_count,
                (rf_tmp_state.alt_cm_glitch_protected * 0.01f),
                (rf_state.alt_cm_filt.get() * 0.01f),
                (copter.flightmode->get_alt_above_ground_cm_from_alt_type(2) * 0.01f),
                copter.last_valid_rfnd_meas_ms,
                copter.pos_control->get_pos_offset_z_cm() * 0.01f,
                copter.pos_control->get_vel_offset_z_cms() * 0.01f,
                copter.pos_control->get_accel_offset_z_cmss() * 0.01f
                );

            AP::logger().Write( "SURD", "TimeUS, DelA, DelRfA, DelPosNE, DelTime, SpdNE",
                "smmmsn",
                "F---C-",
                "QfffIf",
                AP_HAL::micros64(),
                (copter.delta.alt * 0.01f),
                (float)(copter.delta.rfnd_alt * 0.01f),
                (copter.delta.pos.xy().length() * 0.01f),
                 copter.delta.time,
                (copter.delta.spd * 0.01f)
                );

            if (copter.process_well_snubber) {
                AP::logger().Write( "WSF", "TimeUS, E, ASAlt, WDet, ODet, ATer, dT, dTpm, WDist, ODist",
                    "s-m--mm-mm",
                    "F---------",
                    "QBffffffff",
                    AP_HAL::micros64(),
                    uint8_t(copter.enable_well_detect) + (is_zero(copter.add_alt_offset) ? 0 : 2),
                    copter.actual_salt * 0.01f,
                    uint8_t(copter.well_detected) * (copter.well_terr * 0.01f),
                    uint8_t(copter.l_step_detected) * (copter.l_step_terr * 0.01f),  
                    copter.actual_terr * 0.01f,
                    copter.terr_change * 0.01f,
                    copter.terr_change_per_m * 0.01f,
                    copter.del_dist_since_well * 0.01f,
                    copter.del_dist_since_l_step * 0.01f
                    );

                AP::logger().Write( "WST", "TimeUS, TEnable, CCWell, PozType, OldPoz, TSAlt",
                    "s---mm",
                    "F-----",
                    "QBBBff",
                    AP_HAL::micros64(),
                    uint8_t(copter.terrain_tracking_enabled),
                    uint8_t(copter.cc_well_detected_flag),
                    copter.poz_branch_num,
                    copter.pos_offset_z_cm_past * 0.01f,
                    copter.salt_target * 0.01f
                    );

                AP::logger().Write( "ORM", "TimeUS,OMode,Init,BInit,GInit,UpdAnc,VisAnc,Corr,Alt,GPSAlt",
                    "s--mm--mmm",
                    "F---------",
                    "QBBffBBfff",
                    AP_HAL::micros64(),
                    copter.orchard_mode_enable,                           // B
                    uint8_t(copter.is_init_rel_alt),                      // B  ← was in wrong position
                    copter.orchard_baro_ground_ema_cm * 0.01f,            // f  BInit
                    copter.orchard_gps_init_cm * 0.01f,                   // f  GInit
                    copter.last_updated_anchor_id,                        // B  UpdAnc
                    copter.last_visited_anchor_id,                        // B  VisAnc
                    copter.orchard_alt_correction_target_cm * 0.01f,      // f  AltCorr
                    copter.orchard_cf_alt_cm * 0.01f,                     // f  Alt
                    copter.orchard_drift_corrected_gps_cm * 0.01f         // f  GPSAlt
                    );

            }
    }
}

// set direction
void Copter::SurfaceTracking::set_surface(Surface new_surface)
{
    if (surface == new_surface) {
        return;
    }
    // check we have a range finder in the correct direction
    if ((new_surface == Surface::GROUND) && !copter.rangefinder.has_orientation(ROTATION_PITCH_270)) {
        copter.gcs().send_text(MAV_SEVERITY_WARNING, "SurfaceTracking: no downward rangefinder");
        copter.gcs().send_error_code("0x1203", "SurfaceTracking: no downward rangefinder");
        AP_Notify::events.user_mode_change_failed = 1;
        return;
    }
    if ((new_surface == Surface::CEILING) && !copter.rangefinder.has_orientation(ROTATION_PITCH_90)) {
        copter.gcs().send_text(MAV_SEVERITY_WARNING, "SurfaceTracking: no upward rangefinder");
        AP_Notify::events.user_mode_change_failed = 1;
        return;
    }
    surface = new_surface;
    reset_target = true;
}

// this function essentially replicates logics defined function: Copter::SurfaceTracking::update_surface_offset()
// get a valid rangefinder altitude (returns -1, when not valid/not available)
int32_t Copter::SurfaceTracking::get_valid_rangefinder_alt() const
{
#if RANGEFINDER_ENABLED == ENABLED  
    // Valid only if Rangefinder is terrain/ground facing
    // check tracking state and that range finders are healthy
    if ((surface == Surface::GROUND) && copter.rangefinder.has_orientation(ROTATION_PITCH_270) && copter.rangefinder_alt_ok() && (copter.rangefinder_state.glitch_count == 0)) {
        if (copter.rangefinder.status_orient(ROTATION_PITCH_270) == RangeFinder::Status::Good) {
            RangeFinderState &rf_state = copter.rangefinder_state;
            
            int32_t max_rngfnd_alt = copter.rangefinder.max_distance_cm_orient(ROTATION_PITCH_270); // max-reliably-measureable-distance of the rangefinder that is facing downwards
            int32_t min_rngfnd_alt = copter.rangefinder.min_distance_cm_orient(ROTATION_PITCH_270); // min-reliably-measureable-distance of the rangefinder that is facing downwards
            int32_t rng_fnd_alt = (int32_t)rf_state.alt_cm; // RangeFinder Altitude
            int32_t rng_fnd_alt_filt = (int32_t)rf_state.alt_cm_filt.get(); // RangeFinder Altitude filtered
 
            if ((rng_fnd_alt >= min_rngfnd_alt) && (rng_fnd_alt <= max_rngfnd_alt)) {
                return rng_fnd_alt_filt;       
            }
        }
    }

    return -1;
#else
    return -1;
#endif
}