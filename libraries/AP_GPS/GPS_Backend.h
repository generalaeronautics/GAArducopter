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
// Date: 2026-01-14


/*
  GPS driver backend class
 */
#pragma once

#include <GCS_MAVLink/GCS_MAVLink.h>
#include <AP_RTC/JitterCorrection.h>
#include "AP_GPS.h"

#ifndef AP_GPS_DEBUG_LOGGING_ENABLED
// enable this to log all bytes from the GPS. Also needs a call to
// log_data() in each backend
#define AP_GPS_DEBUG_LOGGING_ENABLED 1 // enabled
#endif

#if AP_GPS_DEBUG_LOGGING_ENABLED
#include <AP_HAL/utility/RingBuffer.h>
#endif

#define ALTHOLD_MODE 2U                     // Mode Number for ALTHOLD
#define AUTO_MODE 3U                        // Mode Number for AUTO
#define GUIDED_MODE 4U                      // Mode Number for GUIDED
#define LOITER_MODE 5U                      // Mode Number for LOITER
#define RTL_MODE 6U                         // Mode Number for RTL
#define LAND_MODE 9U                        // Mode Number for LAND

#define GPS_Z_GLITCH_REASON 47U             // ModeReason GPS_Z_GLITCH
#define GPS_Z_GLITCH_RECOVERY_REASON 48U    // ModeReason GPS_Z_GLITCH_RECOVERY
#define GPS_GLITCH_REASON 7U                // ModeReason GPS_GLITCH

#define GPS_BARO_OFFSET_SAMPLES 10

// GPS Baro Fallback Glitch Types
enum GlitchType : uint8_t {
    GLITCH_NONE = 0,
    GLITCH_ALTITUDE = 1,    // Baro only, no mode change
    GLITCH_POSITION = 2,    // Baro + ALTHOLD mode
    GLITCH_POWER_LOSS = 3   // Baro + ALTHOLD + driver delete
};

class AP_GPS_Backend
{
public:
    AP_GPS_Backend(AP_GPS &_gps, AP_GPS::GPS_State &_state, AP_HAL::UARTDriver *_port);

    // we declare a virtual destructor so that GPS drivers can
    // override with a custom destructor if need be.
    virtual ~AP_GPS_Backend(void) {}

    // The read() method is the only one needed in each driver. It
    // should return true when the backend has successfully received a
    // valid packet from the GPS.
    virtual bool read() = 0;

    // Highest status supported by this GPS. 
    // Allows external system to identify type of receiver connected.
    virtual AP_GPS::GPS_Status highest_supported_status(void) { return AP_GPS::GPS_OK_FIX_3D; }

    virtual bool is_configured(void) const { return true; }

    virtual void inject_data(const uint8_t *data, uint16_t len);

    //MAVLink methods
    virtual bool supports_mavlink_gps_rtk_message() const { return false; }
    virtual void send_mavlink_gps_rtk(mavlink_channel_t chan);

    virtual void broadcast_configuration_failure_reason(void) const { return ; }

    virtual void handle_msg(const mavlink_message_t &msg) { return ; }
#if HAL_MSP_GPS_ENABLED
    virtual void handle_msp(const MSP::msp_gps_data_message_t &pkt) { return; }
#endif
#if HAL_EXTERNAL_AHRS_ENABLED
    virtual void handle_external(const AP_ExternalAHRS::gps_data_message_t &pkt) { return; }
#endif
    
    // driver specific lag, returns true if the driver is confident in the provided lag
    virtual bool get_lag(float &lag) const { lag = 0.2f; return true; }

    // driver specific health, returns true if the driver is healthy
    virtual bool is_healthy(void) const { return true; }
    // returns true if the GPS is doing any logging it is expected to
    virtual bool logging_healthy(void) const { return true; }

    virtual const char *name() const = 0;

    void broadcast_gps_type() const;
    virtual void Write_AP_Logger_Log_Startup_messages() const;

    virtual bool prepare_for_arming(void) { return true; }

    // optional support for retrieving RTCMv3 data from a moving baseline base
    virtual bool get_RTCMV3(const uint8_t *&bytes, uint16_t &len) { return false; }
    virtual void clear_RTCMV3(void) {};

    virtual bool get_error_codes(uint32_t &error_codes) const { return false; }

    // return iTOW of last message, or zero if not supported
    uint32_t get_last_itow(void) const {
        return _last_itow;
    }

    enum DriverOptions : int16_t {
        UBX_MBUseUart2    = (1U << 0U),
        SBF_UseBaseForYaw = (1U << 1U),
        UBX_Use115200     = (1U << 2U),
    };

    // GPS NMEA timeout parameters (only used in NMEA based GPS)
    uint32_t timeout_dur_ms = 0;
    uint32_t fs_msg_timeout_dur_ms = 0;
    uint32_t fs_status_timeout_dur_ms = 0;
    uint8_t gps_fs_trigger = 0;                     // GPS failsafe trigger type (0-no trigger; 1-trigger RTL mode; 2-trigger Land mode)
    bool enable_timeout_checks = false;
    bool enable_timeout_failsafe = false;

    struct {
        uint8_t fallback_mode = 0;                     // 0=disabled, 1=switch to GUIDED, 2=No mode switch
        bool allowed = false;                          // controls whether the fallback logic is allowed now
        bool in_fallback = false;                      // flag to indicate if currently in fallback mode
        bool recovered_from_fallback = false;          // flag to indicate if recovered from fallback mode
        bool guided_mode_switched = false;             // flag to track if GUIDED mode was switched
        bool failsafe_mode_triggered = false;          // flag to track if ALTHOLD mode was switched
        uint32_t fallback_start_ms = 0;                // timestamp when fallback started
        uint32_t exit_condition_start_ms = 0;          // timestamp when exit condition first met
        bool exit_condition_active = false;            // flag indicating exit condition is being checked
        uint8_t condition_inactive_wait_counter = 0;   // counter ignoring specific samples when exit condition is not met, but was active before
        bool pos_glitch_detected = false;              // flag indicating position glitch is identified
        
        // NEW: Glitch type and recovery tracking
        GlitchType glitch_type = GLITCH_NONE;          // Type of glitch that triggered fallback
        bool in_recovery_validation = false;           // Currently validating GPS for recovery
        uint32_t recovery_validation_start_ms = 0;     // When validation started
        uint32_t recovery_wait_start_ms = 0;           // When recovery wait started
        bool in_recovery_wait = false;                 // In 5-second wait after EKF reset
        
        // processing parameters
        int32_t prev_altitude = 0;
        int32_t baro_alt_cm = 0;                       // baro altitude
        float smoothed_rate_difference = 0.0f;         // difference between GPS Alt change and Baro alt change
        int32_t baro_gps_offset = 0;                   // altitude difference between baro & gps
        uint32_t last_updated_gps_at_ms = 0;           // GPS alt was last updated at time
        uint32_t last_exit_ms = 0;                     // timestamp when last exited fallback
        uint8_t previous_flight_mode = 0;              // Flight mode before switching to GUIDED
        uint8_t current_flight_mode = 0;               // Flight mode currently
        bool should_restore_mode = false;              // Flag to indicate if mode should be restored
        bool should_reset_ekf = true;                  // Flag to indicate if mode should be restored

        // averaging for offset calculation
        int32_t offset_samples[GPS_BARO_OFFSET_SAMPLES];// circular buffer for offset samples
        uint8_t offset_sample_index = 0;               // current index in circular buffer
        uint8_t offset_sample_count = 0;               // number of valid samples in buffer

        // in-fallback fallback-alt vs gps-alt
        int32_t fallback_alt_gps_offset_min = 0;       // altitude difference between fallback-alt & gps max val
        int32_t fallback_alt_gps_offset_avg = 0;       // altitude difference between fallback-alt & gps avg val
        int32_t fallback_alt_gps_offset_max = 0;       // altitude difference between fallback-alt & gps min val
        uint8_t fallback_alt_gps_offset_counter = 0;   // counter for difference between fallback-alt & gps min val

        // user-defined parameters
        uint16_t allowed_alt_change_cm_per_sec = 450;  // rate of change threshold (default 450 = 125% of the actual possible speed)
        uint16_t allowed_pos_change_cm_per_sec = 1600; // rate of change threshold (default 1600 = 125% of the actual possible speed)
        uint16_t exit_alt_diff_threshold_cm = 150;     // altitude difference threshold for exit
        uint16_t max_rate_diff_exit_cm_per_sec = 500;  // maximum alt rate difference allowed between GPS & Baro for recovery/exit
        uint16_t alt_recovery_max_wait_ms = 10000;        // maximum fallback time before LAND
        uint16_t guided_mode_delay_ms = 1000;          // delay before switching to GUIDED mode
        uint16_t exit_persistence_ms = 3000;           // persistence time for exit condition
        uint16_t reentry_debounce_ms = 3000;           // debounce time between exit and re-entry

        // smoothing baro data
        int32_t prev_smoothed_baro_alt_cm = 0;
        int32_t smoothed_baro_alt_cm = 0;
        float filt_alpha = 0.4f;
        bool baro_smoothing_initialized = false;

        // logging/debug parameters
        int32_t fallback_alt = 0;                      // Altitude when in fallback
        float detected_alt_change_rate = 0.0f;         // rate that triggered fallback
        float detected_pos_change_rate = 0.0f;         // position change rate
        uint8_t fallback_entry_count = 0;              // number of times fallback was entered
        
        // derived logging parameters
        uint8_t fallback_status = 0;                   // combined status flags
        uint32_t fallback_duration = 0;                // current fallback duration (0 when not active)
        uint32_t exit_duration = 0;                    // exit persistence duration (0 when not active)
        int32_t alt_diff = 0;                          // GPS vs fallback altitude difference (0 when not active)
    } gps_baro_fallback;
    void update_baro_data();

    bool mode_changed = false;
    bool mode_change_requested = false;
    bool spray_on_off;
    uint8_t change_mode_to;
    uint8_t mode_reason;


    // GPS NMEA parameters (only used in NMEA based GPS)
    uint8_t enable_BD922_mode = 0;                  // enable requesting for RAWDATA & using GSOF messages from Trimble BD992 module
    bool request_subscription_info = false;         // If enabled, asks BD992 for subscription related info
    bool enable_status_shift_decay = false;         // false => because, disabling the functionality
    int16_t heading_offset = 0;                     // Heading offset subtracted from the Heading computed by the GNSS module
    float hdt_heading = 0;                          // HDT heading for logging purpose

    // GPS data check status
    bool gps_data_is_good = true;
    // Is raw GPS stream data logging enabled
    bool raw_logging_enabled = false;


    // Obtained from K827
    bool have_k827_stations_info = false;
    bool have_k827_raw_gnss_posinfo = false;
    bool have_k827_raw_gnss_velinfo = false;
    uint8_t position_quality;                       // Position quality
    uint8_t heading_quality;                        // Heading quality
    uint8_t sys_time_available;                     // System time available
    uint16_t vcxo_oscillator_value;                 // VCXO crystal oscillator value
    uint8_t base_tracked_sats;                      // Base station tracked satellites
    uint8_t base_solution_sats;                     // Base station solution satellites
    uint8_t base_snr_quality;                       // Base SNR quality
    uint8_t base_snr_value;                         // Base SNR value
    uint8_t base_antenna_status;                    // Base Antenna status
    uint8_t base_obstruction_percentage;            // Base obstruction rate
    uint8_t rover_tracked_sats;                     // Rover station tracked satellites
    uint8_t rover_solution_sats;                    // Rover station solution satellites
    uint8_t rover_snr_quality;                      // Rover SNR quality
    uint8_t rover_snr_value;                        // Rover SNR value
    uint8_t rover_antenna_status;                   // Rover Antenna status
    uint8_t rover_obstruction_percentage;           // Rover obstruction rate

    uint16_t gga_station_id;                        // GGA message Station ID

    uint8_t cpu_temperature = 0;                    // K827 CPU temperature (deg. Celsius)
    uint8_t cpu_utilization = 0;                    // K827 CPU utilization (%)
    uint8_t imu_status = 0;                         // K827 INS/IMU initialization status
    uint8_t dead_reckoning_mode = 0;                // Dead reckoning mode

    // Obtained from BD992
    bool have_error_info = false;
    bool have_constellation_status = false;
    bool enable_rawinfo_logging = false;
    bool enable_posstatus_logging = false;
    float heading_error;                                       // error in heading (deg.) w.r.t True North
    float latitude_error;                                      // (1-sigma) error in latitude (meters)
    float longitude_error;                                     // (1-sigma) error in longitude (meters)
    float altitude_error;                                      // (1-sigma) error in altitude (meters)
    float north_pos_error;                                     // (1-sigma) error in north (meters)
    float east_pos_error;                                      // (1-sigma) error in east (meters)
    float up_pos_error;                                        // (1-sigma) error in up (meters)
    float rms_pos_error;                                       // Position error RMS value
    float std_dev_pos_error;                                   // Position error Std. Dev. value
    float clock_drift;                                         // Receiver Clock drift
    float clock_offset;                                        // Receiver Clock offset
    double r_latitude;                                         // latitude data in RAWDATA message
    double r_longitude;                                        // longitude data in RAWDATA message
    double r_altitude;                                         // altitude data in RAWDATA message (meters)
    uint8_t sats_num_used_in_solution;                         // Number of satellites used in the solution
    uint8_t sats_num_tracked;                                  // Number of satellites actually tracked
    uint8_t motion_state;                                      // Receiver Motion State
    uint8_t pos_augment_type;                                  // BD992 - RAWDATA position augmentation type
    uint8_t pos_process_type;                                  // BD992 - RAWDATA position processing type
    int8_t constellation_status[8];                            // Constellation fix status   (order: GPS, GLONASS, Galileo, BeiDou, QZSS, unassigned, unassigned, unassigned)

    // GSOF data available
    bool gsof_msg_num[300] = {false};                          // The GSOF_msg_num index get set as True when a particular GSOF message is available

    // GSOF data
    uint8_t g_velocity_flag;
    uint8_t g_attitude_flag;
    uint8_t g_attitude_num_of_sats_used;
    uint8_t g_calculation_mode;
    float g_horizontal_vel;
    float g_vertical_vel;
    float g_ground_course;
    float g_yaw_variance;
    float g_antennae_range_variance;
    double g_heading;
    double g_antennae_range;
    uint8_t g_clock_flag;
    double g_clock_offset;
    double g_frequency_offset;

    uint8_t g_solution_flag;
    uint8_t g_rtk_condition;
    double g_correction_age;
    uint8_t g_network_flag;
    uint8_t g_network_flag2;
    uint8_t g_tectonic_plate;
    uint8_t g_position_type;

    char g_lband_sat_name[6] = "";
    float g_lband_sat_mhz;
    float g_lband_sat_snr;
    uint8_t g_hpxp_engine;
    uint8_t g_hpxp_mode;
    uint8_t g_vbs_mode;
    uint8_t g_lband_beam_mode;
    uint8_t g_omnistar_motion;
    float g_3sigma_horz;
    float g_3sigma_vert;
    float g_iq_ratio;
    uint8_t g_meas_freq_valid;
    double g_meas_freq_hz;

    bool ybm_enabled = false;
    float ybm_vel_n;
    float ybm_vel_e;
    float ybm_vel_d;
    float ybm_vel_ground;
    float ybm_heading;
    float ybm_baseline_length;
    uint8_t ybm_sats_tracked;
    uint8_t ybm_sats_sol_used;

protected:
    AP_HAL::UARTDriver *port;           ///< UART we are attached to
    AP_GPS &gps;                        ///< access to frontend (for parameters)
    AP_GPS::GPS_State &state;           ///< public state for this instance

    // common utility functions
    int32_t swap_int32(int32_t v) const;
    int16_t swap_int16(int16_t v) const;

    /*
      fill in 3D velocity from 2D components
     */
    void fill_3d_velocity(void);

    /*
       fill in time_week_ms and time_week from BCD date and time components
       assumes MTK19 millisecond form of bcd_time
    */
    void make_gps_time(uint32_t bcd_date, uint32_t bcd_milliseconds);

    void _detection_message(char *buffer, uint8_t buflen) const;

    bool should_log() const;

    /*
      set a timestamp based on arrival time on uart at current byte,
      assuming the message started nbytes ago
     */
    void set_uart_timestamp(uint16_t nbytes);

    void check_new_itow(uint32_t itow, uint32_t msg_length);

    /*
      access to driver option bits
     */
    DriverOptions driver_options(void) const {
        return DriverOptions(gps._driver_options.get());
    }

#if GPS_MOVING_BASELINE
    bool calculate_moving_base_yaw(const float reported_heading_deg, const float reported_distance, const float reported_D);
#endif //GPS_MOVING_BASELINE

    // get GPS type, for subtype config
    AP_GPS::GPS_Type get_type() const {
        return gps.get_type(state.instance);
    }

#if AP_GPS_DEBUG_LOGGING_ENABLED
    // log some data for debugging
    void log_data(const uint8_t *data, uint16_t length);
#endif

private:
    // itow from previous message
    uint32_t _last_itow;
    uint64_t _pseudo_itow;
    uint32_t _last_ms;
    uint32_t _rate_ms;
    uint32_t _last_rate_ms;
    uint16_t _rate_counter;

    JitterCorrection jitter_correction;

#if AP_GPS_DEBUG_LOGGING_ENABLED
    // support raw GPS logging
    static struct loginfo {
        int fd = -1;
        ByteBuffer buf{20000};
        uint32_t last_written_time_ms;
        // convert to buffer write format
        uint32_t buf_convert(uint32_t data) {
            uint32_t ret_val = 0;
            uint32_t m = 0;
            for(uint32_t i=8; i<=32; i=i+8) {
                uint32_t tmp = (powf(2, i) - powf(2, i-8));
                tmp = data & tmp;
                int32_t comp = -(32-i)+(8*m);
                ret_val |= (comp <= 0) ? (tmp << abs(comp)) : (tmp >> abs(comp));
                m++;
            }
            return ret_val;
        }
        // convert number to ASCII character
        uint32_t num_to_char(uint32_t data) {
            uint32_t ret_val = 0;
            uint32_t m = 0;
            if (data < 9999) {
                for(uint32_t i=0; i<4; i++) {
                    uint32_t tmp = (uint32_t)(data/10);
                    tmp = (uint32_t)(data - tmp*10);
                    tmp = 0x00000030U | tmp;
                    ret_val |= (tmp << (8*m));

                    data = (uint32_t)(data/10);
                    m++;
                }
            }
            return ret_val;
        }
    } logging[2];
    static bool log_thread_created;
    static void logging_loop(void);
    void logging_start(void);
    void remove_gps_raw_logs(uint8_t instance, char* _log_dir, uint16_t start_num, uint16_t end_num, bool delete_full_list = false);
    // raw logger file setup parameters
    static struct logparams {
        uint8_t num_instances;
        bool enable_logging[2];
        char *raw_log_directory = nullptr;
        char *raw_log_names[2];
    } log_param;
#endif
};
