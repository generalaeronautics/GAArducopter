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

//
// NMEA parser, adapted by Michael Smith from TinyGPS v9:
//
// TinyGPS - a small GPS library for Arduino providing basic NMEA parsing
// Copyright (C) 2008-9 Mikal Hart
// All rights reserved.
//
//

/// @file	AP_GPS_NMEA.h
/// @brief	NMEA protocol parser
///
/// This is a lightweight NMEA parser, derived originally from the
/// TinyGPS parser by Mikal Hart.  It is frugal in its use of memory
/// and tries to avoid unnecessary arithmetic.
///
/// The parser handles GPGGA, GPRMC and GPVTG messages, and attempts to be
/// robust in the face of occasional corruption in the input stream.  It
/// makes a basic effort to configure GPS' that are likely to be connected in
/// NMEA mode (SiRF, MediaTek and ublox) to emit the correct message
/// stream, but does not validate that the correct stream is being received.
/// In particular, a unit emitting just GPRMC will show as having a fix
/// even though no altitude data is being received.
///
/// GPVTG data is parsed, but as the message may not contain the the
/// qualifier field (this is common with e.g. older SiRF units) it is
/// not considered a source of fix-valid information.
///
#pragma once

#include "AP_GPS.h"
#include "GPS_Backend.h"

/// NMEA parser
///
class AP_GPS_NMEA : public AP_GPS_Backend
{
    friend class AP_GPS_NMEA_Test;

public:

    using AP_GPS_Backend::AP_GPS_Backend;

    /// Checks the serial receive buffer for characters,
    /// attempts to parse NMEA data and updates internal state
    /// accordingly.
    bool        read() override;

	static bool _detect(struct NMEA_detect_state &state, uint8_t data);

    const char *name() const override { return "NMEA"; }

private:
    /// Coding for the GPS sentences that the parser handles
    enum _sentence_types : uint16_t {       //there are some more than 10 fields in some sentences , thus we have to increase these value.
        _GPS_SENTENCE_RMC = 32,
        _GPS_SENTENCE_GGA = 64,
        _GPS_SENTENCE_VTG = 96,
        _GPS_SENTENCE_HDT = 128,
        _GPS_SENTENCE_PHD = 138,            // extension for AllyStar GPS modules
        _GPS_SENTENCE_THS = 160,            // True heading with quality indicator, available on Trimble MB-Two
        _GPS_SENTENCE_VEL = 200,            // VEL Message from Trimble MB Two
        _GPS_SENTENCE_PBN = 230,            // PBN Message from Trimble
        _GPS_SENTENCE_GST = 260,
        _GPS_SENTENCE_RAWDATA = 300,        // RAWDATA 57h from Trimble
        _GPS_SENTENCE_GNS = 340,
        _GPS_SENTENCE_KSXT = 370,           // Velocity data from SinoGNSS K827 module
        _GPS_SENTENCE_SYSRTS = 400,         // Antenna status data from SinoGNSS K827 module
        _GPS_SENTENCE_YBM = 440,            // Serial No. status data from SinoGNSS K827 module
        _GPS_SENTENCE_RETOPT = 480,         // RETOPT 4Bh from Trimble
        _GPS_SENTENCE_BESTPOS = 520,        // Raw Position data from SinoGNSS K827 module
        _GPS_SENTENCE_BESTVEL = 560,        // Raw Velocity data from SinoGNSS K827 module
        _GPS_SENTENCE_TYPE_SHR = 2000,      // SHR Message from Trimble
        _GPS_SENTENCE_TYPE_GSOF = 3000,     // GSOF data from Trimble
        _GPS_SENTENCE_TYPE_SKIPIT = 3001,   // Data from Trimble that needs to be skipped
        _GPS_SENTENCE_OTHER = 0
    };

    /// Update the decode state machine with a new character
    ///
    /// @param	c		The next character in the NMEA input stream
    /// @returns		True if processing the character has resulted in
    ///					an update to the GPS state
    ///
    bool                        _decode(char c);

    /// Parses the @p as a NMEA-style decimal number with
    /// up to 3 decimal digits.
    ///
    /// @returns		The value expressed by the string in @p,
    ///					multiplied by 100.
    ///
    static int32_t _parse_decimal_100(const char *p);

    /// Parses the current term as a NMEA-style degrees + minutes
    /// value with up to four decimal digits.
    ///
    /// This gives a theoretical resolution limit of around 1cm.
    ///
    /// @returns		The value expressed by the string in _term,
    ///					multiplied by 1e7.
    ///
    uint32_t    _parse_degrees();

    /// Processes the current term when it has been deemed to be
    /// complete.
    ///
    /// Each GPS message is broken up into terms separated by commas.
    /// Each term is then processed by this function as it is received.
    ///
    /// @returns		True if completing the term has resulted in
    ///					an update to the GPS state.
    bool                        _term_complete();

    /// return true if we have a new set of NMEA messages
    bool _have_new_message(void);

    uint8_t _parity;                                            ///< NMEA message checksum accumulator
    bool _is_checksum_term;                                     ///< current term is the checksum
    char _term[15];                                             ///< buffer for the current term within the current sentence
    uint16_t _sentence_type;                                    ///< the sentence type currently being processed
    uint8_t _term_number;                                       ///< term index within the current sentence
    uint8_t _term_offset;                                       ///< character offset with the term being received
    uint16_t _sentence_length;
    bool _gps_data_good;                                        ///< set when the sentence indicates data is good
    bool _sentence_done;                                        ///< set when a sentence has been fully decoded
    float vel_multiplier = 1;                                   ///< velocity multiplier, used to convert input data to meter/seconds
    bool _have_gps_vel = false;
    bool _have_gps_yaw = false;

    bool _rawdata_requested = false;                            // requested RAWDATA info
    bool _data_looks_like_rawdata = false;                      // verifying whether response is (Trimble) RAWDATA type 29
    bool _data_looks_like_gsof = false;                         // verifying whether data is (Trimble) GSOF
    bool _data_looks_like_retopt = false;                       // verifying whether data is (Trimble) RETOPT
    bool _data_needs_be_skipped = false;                        // data thant needs to skipped in Trimble
    uint8_t _packet_message_length = 0;
    uint8_t _gsof_page_index = 0;
    uint8_t _gsof_max_page_index = 0;
    uint16_t _gsof_transmission_num = 0;
    uint16_t _gsof_msg_type = 0;                                // Trimble GSOF message type
    uint16_t _gsof_msg_length = 0;                              // Trimble GSOF message length

    unsigned char Packet_message_bytes[300];                        // data from 40h Report packet (GSOF) & 57h Report packet (RAWDATA) are stored here
    void gsof_decode(uint8_t pos, uint8_t length, uint64_t &out);   // decode function for GSOF for 64-bit unsigned integer data
    void gsof_decode(uint8_t pos, uint8_t length, uint8_t &out);    // decode function for GSOF for 8-bit unsigned integer data
    void gsof_decode(uint8_t pos, uint8_t length, uint16_t &out);   // decode function for GSOF for 16-bit unsigned integer data
    void gsof_decode(uint8_t pos, uint8_t length, int8_t &out);     // decode function for GSOF for 8-bit signed integer data
    void gsof_decode(uint8_t pos, uint8_t length, int16_t &out);    // decode function for GSOF for 16-bit signed integer data
    void gsof_decode(uint8_t pos, uint8_t length, float &out);      // decode function for GSOF for float data
    void gsof_decode(uint8_t pos, uint8_t length, double &out);     // decode function for GSOF for double data

    uint16_t rtx_start_date;                                   // RTX subscription start day (wrt 6 Jan 1980)
    uint16_t rtx_expiry_date;                                  // RTX subscription end day (wrt 6 Jan 1980)
    char rtx_type[15] = "";                                    // RTX subscription type

    void get_date_from(uint8_t &day, uint8_t &month, uint16_t &year, int elapsedDays);
    uint8_t daysInMonth(uint8_t month, uint16_t year);
    bool isLeapYear(int year);

    void gps_baro_fallback_process(uint32_t now, int32_t new_altitude, int32_t prev_altitude, int32_t new_latitude, int32_t prev_lat, int32_t new_longitude, int32_t prev_lng);
    void set_mode(uint8_t mode, uint8_t reason, bool spray_status);
    float distance_m(int32_t _lat1, int32_t _lat2, int32_t _lon1, int32_t _lon2);

    // The result of parsing terms within a message is stored temporarily until
    // the message is completely processed and the checksum validated.
    // This avoids the need to buffer the entire message.
    int32_t _new_time;                                                  ///< time parsed from a term
    int32_t _new_date;                                                  ///< date parsed from a term
    int32_t _new_latitude;                                      ///< latitude parsed from a term
    int32_t _new_longitude;                                     ///< longitude parsed from a term
    int32_t _new_altitude;                                      ///< altitude parsed from a term
    int32_t _new_speed;                                                 ///< speed parsed from a term
    int32_t _new_course;                                        ///< course parsed from a term
    float   _new_gps_yaw;                                        ///< yaw parsed from a term
    double _vel_x;
    double _vel_y;
    double _vel_z;

    bool _have_data = false;
    uint8_t _have_error_info = 0;
    uint32_t _last_err_info_ms;
    double _heading_err;                                       // error in heading (deg.) w.r.t True North
    double _latitude_err;                                      // (1-sigma) error in latitude (meters)
    double _longitude_err;                                     // (1-sigma) error in longitude (meters)
    double _altitude_err;                                      // (1-sigma) error in altitude (meters)
    bool _have_constellation_fix_status = false;
    uint32_t _last_constellation_status_ms;
    int8_t _rst_fix_status[8] = {-1};
    int8_t _constellation_fix_status[8];                       ///< Constellation fix status   (order: GPS, GLONASS, Galileo, BeiDou, QZSS, unassigned, unassigned, unassigned)
                                                               //                              (status: -1=Unknown, 0=NoFix, 2=Non-differential mode, 3=Differential mode, 4=Precise, 5=RTK fix, 6=RTK float)

    uint16_t _new_hdop;                                                 ///< HDOP parsed from a term
    uint8_t _new_satellite_count;                       ///< satellite count parsed from a term
    uint8_t _new_quality_indicator;                                     ///< GPS quality indicator parsed from a term

    uint32_t _last_RMC_ms;
    uint32_t _last_GGA_ms;
    uint32_t _last_VTG_ms;
    uint32_t _last_Heading_ms;
    uint32_t _last_PHD_12_ms;
    uint32_t _last_PHD_26_ms;
    uint32_t _last_fix_ms;
    uint32_t _last_VEL_ms = 0;

    float _last_gps_yaw = 0;
    float _last_vel_x = 0;
    float _last_vel_y = 0;
    float _last_vel_z = 0;
    int32_t _last_pos_lat = 0;
    int32_t _last_pos_lng = 0;
    int32_t _last_pos_alt = 0;
    int8_t _last_gps_status = 0;

    bool _add_pos_delta = false;

    uint32_t _last_yaw_changed_ms = 0;
    uint32_t _last_bad_yaw_calc = 0;
    uint32_t _last_vel_changed_ms = 0;
    uint32_t _last_pos_changed_ms = 0;
    uint32_t _last_gps_status_as_five_ms = 0;

    char _serial_no[52] = "";
    bool _model_no_updated = false;
    bool _serial_no_updated = false;

    uint32_t _last_glitch_msg_ms = 0;
    uint32_t _last_pos_glitch_msg_ms = 0;
    uint32_t _last_guided_msg_ms = 0;
    uint32_t _last_already_emer_msg_ms = 0;
    uint32_t _last_recovery_with_mode_msg_ms = 0;  // For mode restoration case
    uint32_t _last_recovery_without_mode_msg_ms = 0;  // For non-restoration case
    uint32_t _last_timeout_msg_ms = 0;

    /// @name	Init strings
    ///			In ::init, an attempt is made to configure the GPS
    ///			unit to send just the messages that we are interested
    ///			in using these strings
    //@{
    static const char _SiRF_init_string[];         ///< init string for SiRF units
    static const char _MTK_init_string[];                  ///< init string for MediaTek units
    static const char _ublox_init_string[];        ///< init string for ublox units
    //@}

    static const char _initialisation_blob[];

    /*
      the $PHD message is an extension from AllyStar that gives
      vertical velocity and more accuracy estimates. It is designed as
      a mapping from ublox UBX protocol messages to NMEA. So class 1,
      message 12 is a mapping to NMEA of the NAV-VELNED UBX message
      and contains the same fields. Class 1 message 26 is called
      "NAV-PVERR", but does not correspond to a UBX message

      example:
        $PHD,01,12,TIIITTITT,,245808000,0,0,0,0,0,10260304,0,0*27
        $PHD,01,26,TTTTTTT,,245808000,877,864,1451,11,11,17*17
     */
    struct {
        uint8_t msg_class;
        uint8_t msg_id;
        uint32_t itow;
        int32_t fields[8];
    } _phd;
};

#define AP_GPS_NMEA_HEMISPHERE_INIT_STRING \
        "$JATT,NMEAHE,0\r\n" /* Prefix of GP on the HDT message */      \
        "$JASC,GPGGA,5\r\n" /* GGA at 5Hz */                            \
        "$JASC,GPRMC,5\r\n" /* RMC at 5Hz */                            \
        "$JASC,GPVTG,5\r\n" /* VTG at 5Hz */                            \
        "$JASC,GPHDT,5\r\n" /* HDT at 5Hz */                            \
        "$JMODE,SBASR,YES\r\n" /* Enable SBAS */
