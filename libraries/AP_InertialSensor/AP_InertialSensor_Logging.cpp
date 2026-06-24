// Modified by General Aeronautics Pvt. Ltd.
// Date: 2026-01-09

#include "AP_InertialSensor.h"
#include "AP_InertialSensor_Backend.h"

#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

extern const AP_HAL::HAL& hal;

// Write ACC data packet: raw accel data
void AP_InertialSensor_Backend::Write_ACC(const uint8_t instance, const uint64_t sample_us, const Vector3f &accel) const
{
        const uint64_t now = AP_HAL::micros64();
        const struct log_ACC pkt {
            LOG_PACKET_HEADER_INIT(LOG_ACC_MSG),
            time_us   : now,
            instance  : instance,
            sample_us : sample_us?sample_us:now,
            AccX      : accel.x,
            AccY      : accel.y,
            AccZ      : accel.z
        };
        AP::logger().WriteBlock(&pkt, sizeof(pkt));
}

// Write GYR data packet: raw gyro data
void AP_InertialSensor_Backend::Write_GYR(const uint8_t instance, const uint64_t sample_us, const Vector3f &gyro) const
{
        const uint64_t now = AP_HAL::micros64();
        const struct log_GYR pkt{
            LOG_PACKET_HEADER_INIT(LOG_GYR_MSG),
            time_us   : now,
            instance  : instance,
            sample_us : sample_us?sample_us:now,
            GyrX      : gyro.x,
            GyrY      : gyro.y,
            GyrZ      : gyro.z
        };
        AP::logger().WriteBlock(&pkt, sizeof(pkt));
}

// Write IMU data packet: raw accel/gyro data
void AP_InertialSensor::Write_IMU_instance(const uint64_t time_us, const uint8_t imu_instance) const
{
    const Vector3f &gyro = get_gyro(imu_instance);
    const Vector3f &accel = get_accel(imu_instance);
    const struct log_IMU pkt{
        LOG_PACKET_HEADER_INIT(LOG_IMU_MSG),
        time_us : time_us,
        instance: imu_instance,
        gyro_x  : gyro.x,
        gyro_y  : gyro.y,
        gyro_z  : gyro.z,
        accel_x : accel.x,
        accel_y : accel.y,
        accel_z : accel.z,
        gyro_error  : get_gyro_error_count(imu_instance),
        accel_error : get_accel_error_count(imu_instance),
        temperature : get_temperature(imu_instance),
        gyro_health : (uint8_t)get_gyro_health(imu_instance),
        accel_health : (uint8_t)get_accel_health(imu_instance),
        gyro_rate : get_gyro_rate_hz(imu_instance),
        accel_rate : get_accel_rate_hz(imu_instance),
    };
    AP::logger().WriteBlock(&pkt, sizeof(pkt));
}

// Write IMU data packet for all instances
void AP_InertialSensor::Write_IMU() const
{
    const uint64_t time_us = AP_HAL::micros64();

    uint8_t n = MAX(get_accel_count(), get_gyro_count());
    for (uint8_t i=0; i<n; i++) {
        Write_IMU_instance(time_us, i);
    }
}

// Write VIBE data packet for all instances
void AP_InertialSensor::Write_Vibration() const
{
    const uint64_t time_us = AP_HAL::micros64();
    for (uint8_t i = 0; i < INS_MAX_INSTANCES; i++) {
        if (!use_accel(i)) {
            continue;
        }
        const Vector3f vibration = get_vibration_levels(i);
        const uint32_t clip_count = get_accel_clip_count(i);  // ← Store once, reuse
        
        const struct log_Vibe pkt{
            LOG_PACKET_HEADER_INIT(LOG_VIBE_MSG),
            time_us     : time_us,
            imu         : i,
            vibe_x      : vibration.x,
            vibe_y      : vibration.y,
            vibe_z      : vibration.z,
            clipping    : clip_count
        };
        AP::logger().WriteBlock(&pkt, sizeof(pkt));
        
        // Check and send vibration/clipping error codes
        check_and_send_vibration_errors(i, vibration, clip_count);
    }
}

// Check vibration/clipping thresholds and send error codes
void AP_InertialSensor::check_and_send_vibration_errors(uint8_t instance, const Vector3f &vibration, uint32_t clip_count) const
{
    // Base error code for this instance (each instance gets 16 code block)
    const uint16_t base_code = 0x1310 + (instance * 0x10);
    
    // Check Vibration X-axis
    uint8_t vibe_x_threshold = 0;
    if (vibration.x > VIBE_THRESHOLD_LEVEL3) {
        vibe_x_threshold = (uint8_t)VIBE_THRESHOLD_LEVEL3;
    } else if (vibration.x > VIBE_THRESHOLD_LEVEL2) {
        vibe_x_threshold = (uint8_t)VIBE_THRESHOLD_LEVEL2;
    } else if (vibration.x > VIBE_THRESHOLD_LEVEL1) {
        vibe_x_threshold = (uint8_t)VIBE_THRESHOLD_LEVEL1;
    }
    
    if (vibe_x_threshold != vibe_threshold_state[instance].vibe_x_last_threshold) {
        if (vibe_x_threshold > 0) {
            char msg[32];
            char error_code[8];
            hal.util->snprintf(msg, sizeof(msg), "VibeX%u(%0.1f) > %u", instance+1, vibration.x, vibe_x_threshold);
            uint16_t code = base_code + 0x03 + (vibe_x_threshold == (uint8_t)VIBE_THRESHOLD_LEVEL1 ? 0 : 
                                                vibe_x_threshold == (uint8_t)VIBE_THRESHOLD_LEVEL2 ? 1 : 2);
            hal.util->snprintf(error_code, sizeof(error_code), "0x%04X", code);
            gcs().send_error_code(error_code, msg, instance+1);
        }
        vibe_threshold_state[instance].vibe_x_last_threshold = vibe_x_threshold;
    }
    
    // Check Vibration Y-axis
    uint8_t vibe_y_threshold = 0;
    if (vibration.y > VIBE_THRESHOLD_LEVEL3) {
        vibe_y_threshold = (uint8_t)VIBE_THRESHOLD_LEVEL3;
    } else if (vibration.y > VIBE_THRESHOLD_LEVEL2) {
        vibe_y_threshold = (uint8_t)VIBE_THRESHOLD_LEVEL2;
    } else if (vibration.y > VIBE_THRESHOLD_LEVEL1) {
        vibe_y_threshold = (uint8_t)VIBE_THRESHOLD_LEVEL1;
    }
    
    if (vibe_y_threshold != vibe_threshold_state[instance].vibe_y_last_threshold) {
        if (vibe_y_threshold > 0) {
            char msg[32];
            char error_code[8];
            hal.util->snprintf(msg, sizeof(msg), "VibeY%u(%0.1f) > %u", instance+1, vibration.y, vibe_y_threshold);
            uint16_t code = base_code + 0x06 + (vibe_y_threshold == (uint8_t)VIBE_THRESHOLD_LEVEL1 ? 0 : 
                                                vibe_y_threshold == (uint8_t)VIBE_THRESHOLD_LEVEL2 ? 1 : 2);
            hal.util->snprintf(error_code, sizeof(error_code), "0x%04X", code);
            gcs().send_error_code(error_code, msg, instance+1);
        }
        vibe_threshold_state[instance].vibe_y_last_threshold = vibe_y_threshold;
    }
    
    // Check Vibration Z-axis
    uint8_t vibe_z_threshold = 0;
    if (vibration.z > VIBE_THRESHOLD_LEVEL3) {
        vibe_z_threshold = (uint8_t)VIBE_THRESHOLD_LEVEL3;
    } else if (vibration.z > VIBE_THRESHOLD_LEVEL2) {
        vibe_z_threshold = (uint8_t)VIBE_THRESHOLD_LEVEL2;
    } else if (vibration.z > VIBE_THRESHOLD_LEVEL1) {
        vibe_z_threshold = (uint8_t)VIBE_THRESHOLD_LEVEL1;
    }
    
    if (vibe_z_threshold != vibe_threshold_state[instance].vibe_z_last_threshold) {
        if (vibe_z_threshold > 0) {
            char msg[32];
            char error_code[8];
            hal.util->snprintf(msg, sizeof(msg), "VibeZ%u(%0.1f) > %u", instance+1, vibration.z, vibe_z_threshold);
            uint16_t code = base_code + 0x09 + (vibe_z_threshold == (uint8_t)VIBE_THRESHOLD_LEVEL1 ? 0 : 
                                                vibe_z_threshold == (uint8_t)VIBE_THRESHOLD_LEVEL2 ? 1 : 2);
            hal.util->snprintf(error_code, sizeof(error_code), "0x%04X", code);
            gcs().send_error_code(error_code, msg, instance+1);
        }
        vibe_threshold_state[instance].vibe_z_last_threshold = vibe_z_threshold;
    }
    
    // Check Clipping
    uint8_t clipping_threshold = 0;
    if (clip_count > CLIP_THRESHOLD_LEVEL4) {
        clipping_threshold = CLIP_THRESHOLD_LEVEL4;
    } else if (clip_count > CLIP_THRESHOLD_LEVEL3) {
        clipping_threshold = CLIP_THRESHOLD_LEVEL3;
    } else if (clip_count > CLIP_THRESHOLD_LEVEL2) {
        clipping_threshold = CLIP_THRESHOLD_LEVEL2;
    } else if (clip_count > CLIP_THRESHOLD_LEVEL1) {
        clipping_threshold = CLIP_THRESHOLD_LEVEL1;
    }
    
    if (clipping_threshold != vibe_threshold_state[instance].clipping_last_threshold) {
        if (clipping_threshold > 0) {
            char msg[32];
            char error_code[8];
            hal.util->snprintf(msg, sizeof(msg), "Clipping%u(%u) > %u", instance+1, clip_count, clipping_threshold);
            uint16_t code = base_code + 0x0C + (clipping_threshold == CLIP_THRESHOLD_LEVEL1 ? 0 : 
                                                clipping_threshold == CLIP_THRESHOLD_LEVEL2 ? 1 : 
                                                clipping_threshold == CLIP_THRESHOLD_LEVEL3 ? 2 : 3);
            hal.util->snprintf(error_code, sizeof(error_code), "0x%04X", code);
            gcs().send_error_code(error_code, msg, instance+1);
        }
        vibe_threshold_state[instance].clipping_last_threshold = clipping_threshold;
    }
}

// Write information about a series of IMU readings to log:
bool AP_InertialSensor::BatchSampler::Write_ISBH(const float sample_rate_hz) const
{
    const struct log_ISBH pkt{
        LOG_PACKET_HEADER_INIT(LOG_ISBH_MSG),
        time_us        : AP_HAL::micros64(),
        seqno          : isb_seqnum,
        sensor_type    : (uint8_t)type,
        instance       : instance,
        multiplier     : multiplier,
        sample_count   : (uint16_t)_required_count,
        sample_us      : measurement_started_us,
        sample_rate_hz : sample_rate_hz,
    };

    return AP::logger().WriteBlock_first_succeed(&pkt, sizeof(pkt));
}

// Write a series of IMU readings to log:
bool AP_InertialSensor::BatchSampler::Write_ISBD() const
{
    struct log_ISBD pkt = {
        LOG_PACKET_HEADER_INIT(LOG_ISBD_MSG),
        time_us    : AP_HAL::micros64(),
        isb_seqno  : isb_seqnum,
        seqno      : (uint16_t) (data_read_offset/samples_per_msg)
    };
    memcpy(pkt.x, &data_x[data_read_offset], sizeof(pkt.x));
    memcpy(pkt.y, &data_y[data_read_offset], sizeof(pkt.y));
    memcpy(pkt.z, &data_z[data_read_offset], sizeof(pkt.z));

    return AP::logger().WriteBlock_first_succeed(&pkt, sizeof(pkt));
}
