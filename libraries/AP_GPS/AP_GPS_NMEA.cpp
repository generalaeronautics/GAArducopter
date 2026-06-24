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
// Date: 2026-02-05


//
// NMEA parser, adapted by Michael Smith from TinyGPS v9:
//
// TinyGPS - a small GPS library for Arduino providing basic NMEA parsing
// Copyright (C) 2008-9 Mikal Hart
// All rights reserved.
//

/// @file	AP_GPS_NMEA.cpp
/// @brief	NMEA protocol parser
///
/// This is a lightweight NMEA parser, derived originally from the
/// TinyGPS parser by Mikal Hart.
///

#include <AP_Common/AP_Common.h>
#include <AP_Common/NMEA.h>
#include <GCS_MAVLink/GCS.h>

#include <ctype.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <cmath>

#include "AP_GPS_NMEA.h"

extern const AP_HAL::HAL& hal;

// Convenience macros //////////////////////////////////////////////////////////
//
#define DIGIT_TO_VAL(_x)        (_x - '0')
#define hexdigit(x) ((x)>9?'A'+((x)-10):'0'+(x))

bool AP_GPS_NMEA::read(void)
{
    int16_t numc;
    bool parsed = false;

    uint32_t now = AP_HAL::millis();
    static uint32_t last_RAWDATA_request_ms = 0;
    const uint8_t RAWDATA_request_interval_ms = 70;
    if (enable_BD922_mode && ((now - last_RAWDATA_request_ms) > (7*RAWDATA_request_interval_ms))) {
        // By chance, if for any scenario, RAWDATA request was not sent for more than 500ms, then 
        // request is forced by manipulating the variables 
        _rawdata_requested = false;
        last_RAWDATA_request_ms = now - (2*RAWDATA_request_interval_ms);
    }
    if (enable_BD922_mode && !_rawdata_requested && ((now - last_RAWDATA_request_ms) > RAWDATA_request_interval_ms)) {
        // RAWDATA request (GETRAW)
        port->write((uint8_t)0x02); // start of request
        port->write((uint8_t)0x00);
        port->write((uint8_t)0x56);
        port->write((uint8_t)0x03);
        port->write((uint8_t)0x01);
        port->write((uint8_t)0x00);
        port->write((uint8_t)0x01);
        port->write((uint8_t)0x5b); // checksum (excludes start & end byte)
        port->write((uint8_t)0x03); // end of request
        last_RAWDATA_request_ms = now;
        _rawdata_requested = true;
    } else if (_rawdata_requested && _sentence_type != _GPS_SENTENCE_RAWDATA && ((now - last_RAWDATA_request_ms) > (3*RAWDATA_request_interval_ms))) {
        // have been waiting too long for a RAWDATA response, 
        // therefore initiate a new request by resetting the flag to false
        _rawdata_requested = false;
    }

    static uint32_t last_GETOPT_request_ms = 0;
    if (request_subscription_info && ((now - last_GETOPT_request_ms) > 180000) && now < 540000) {
        // RETOPT request (GETOPT)
        port->write((uint8_t)0x02); // start of request
        port->write((uint8_t)0x00);
        port->write((uint8_t)0x4a);
        port->write((uint8_t)0x01);
        port->write((uint8_t)0x02);
        port->write((uint8_t)0x4d); // checksum (excludes start & end byte)
        port->write((uint8_t)0x03); // end of request
        last_GETOPT_request_ms = now;
    }

    numc = port->available();
    while (numc--) {
        char c = port->read();
#ifdef AP_GPS_DEBUG_LOGGING_ENABLED
        log_data((const uint8_t *)&c, 1);
#endif
        if (_decode(c)) {
            parsed = true;
        }
    }

    return parsed;
}

bool AP_GPS_NMEA::_decode(char c)
{
    bool valid_sentence = false;

    _sentence_length++;

    // Checking for RAWDATA type 29 message
    ////////////////////////////////////////////////////////////////////////////////////////////////////
    {
    // static uint8_t byte_number_ss = 0;
    // static uint8_t Packet_message_bytes_ss[10];
    // Packet_message_bytes_ss[byte_number_ss++] = c;
    // if (byte_number_ss == 8) {
    //     GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%x %x %x %x %x %x %x %x", 
    //                     Packet_message_bytes_ss[0], Packet_message_bytes_ss[1], Packet_message_bytes_ss[2], Packet_message_bytes_ss[3],
    //                     Packet_message_bytes_ss[4], Packet_message_bytes_ss[5], Packet_message_bytes_ss[6], Packet_message_bytes_ss[7]);
    //     byte_number_ss = 0;
    // }

    static uint16_t byte_number = 0;
    static uint8_t computed_checksum = 0;
    static uint8_t dropped_msgs_count[5] = {0};
    static uint8_t ref_id = 0;
    if (_sentence_type == _GPS_SENTENCE_RAWDATA || _sentence_type == _GPS_SENTENCE_TYPE_GSOF || 
        _sentence_type == _GPS_SENTENCE_RETOPT || _sentence_type == _GPS_SENTENCE_TYPE_SKIPIT) {
        if (!_serial_no_updated && !_model_no_updated) {
            snprintf(state.board_serial_num, sizeof(state.board_serial_num), "BD992");
        }

        _term_offset++;
        if (_term_offset < _packet_message_length) {
            computed_checksum += (uint8_t)c;
        }
        Packet_message_bytes[byte_number++] = c;

        if (_term_offset == _packet_message_length+1 && c == 0x03) {
            bool checksum_matched = false;
            uint8_t checksum = Packet_message_bytes[_packet_message_length+4]; // +4 because there are four bytes not accounted here between [LENGTH] & [DATA]

            if ((_sentence_type == _GPS_SENTENCE_RAWDATA) && (computed_checksum == checksum)) {
                //
                // Data record subtype 7: Enhanced position (record type 29)
                // link: https://receiverhelp.trimble.com/oem-gnss/icd-pkt-response57h-rawdata.html
                //
                // Byte     Item                            Type        Unit                                Msg. no. in code
                // ------------------------------------------------------------------------------------------------------------
                // 9-10	    WEEK NUMBER	                    2 (short)	                                    1
                // 11-14	RECEIVER TIME	                4 (long)	msec                                2
                // 15	    RECEIVER MOTION STATE	        1 (byte)	                                    3
                // 17	    NUMBER OF SVs USED IN SOLUTION	1 (byte)	                                    4
                // 21	    POSITION AUGMENTATION TYPE	    1 (byte)	                                    5
                // 22	    POSITION PROCESSING TYPE	    1 (byte)	                                    6
                // 24-29	LATITUDE	                    6 (integer)	Degrees                             7
                // 30-35	LONGITUDE	                    6 (integer)	Degrees                             8
                // 36-39	ALTITUDE	                    4 (long)	Meters                              9
                // 40-43	VELOCITY N	                    4 (long)	Meters/sec                          10
                // 44-47	VELOCITY E	                    4 (long)	Meters/sec                          11
                // 48-51	VELOCITY U	                    4 (long)	Meters/sec                          12
                // 66-67	1SIGMA N	                    2 (short)	Meters                              13
                // 68-69	1SIGMA E	                    2 (short)	Meters                              14
                // 70-71	1SIGMA U	                    2 (short)	Meters                              15
                // 72-73	RMS	                            2 (short)	Meters                              16
                // 74-75	UNIT STD DEV	                2 (short)	Square root of the unit variance    17
                // 52-55	RECEIVER CLOCK OFFSET	        4 (long)	Milliseconds                        18
                // 56-59	RECEIVER CLOCK DRIFT	        4 (long)	Clock drift in PPM                  19
                // 16	    NUMBER SVs TRACKED	            1 (byte)	                                    20
                //
                const uint8_t RAW_msg_contents = 20;
                const uint8_t RAW_msg_byte_start[RAW_msg_contents]  = {9,  11, 15, 17, 21, 22, 24, 30, 36, 40, 44, 48, 66, 68, 70, 72, 74, 52, 56, 16};  // start byte location of each message in RAWDATA sentence
                const uint8_t RAW_msg_byte_length[RAW_msg_contents] = {2,   4,  1,  1,  1,  1,  6,  6,  4,  4,  4,  4,  2,  2,  2,  2,  2,  4,  4,  1};  // length of each message in RAWDATA sentence
                const uint8_t RAW_msg_byte_split[RAW_msg_contents]  = {16, 32,  8,  8,  8,  8,  8,  9, 20, 11, 11, 11,  5,  5,  5,  2,  5,  6, 15,  8};  // integer|decimal split bit from start for each item in RAWDATA sentence

                uint8_t msg_num = 0, int_bits = 0, dec_bits = 0;
                uint16_t week_num = 0;
                uint32_t gpsmsec = 0;
                uint64_t temp = 0;
                double temp_val = 0.0f, north_vel = 0.0f, east_vel = 0.0f, up_vel = 0.0f;

                msg_num = 1; // Week number
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    week_num = (week_num << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k];
                }

                msg_num = 2; // Milliseconds of the GPS week
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    gpsmsec = (gpsmsec << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k];
                }

                msg_num = 3; // Receiver Motion State
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    motion_state = (motion_state << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k];
                }

                msg_num = 4; // Number of satellites used in the solution
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    sats_num_used_in_solution = (sats_num_used_in_solution << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k];
                }

                msg_num = 5; // Position augmentation type values
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    pos_augment_type = (pos_augment_type << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k];
                }

                msg_num = 6; // Position processing type values
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    pos_process_type = (pos_process_type << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k];
                }

                msg_num = 7; // Latitude
                temp = 0;
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    temp = ((temp << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k]);
                }
                int_bits = RAW_msg_byte_split[msg_num-1];
                dec_bits = RAW_msg_byte_length[msg_num-1]*8 - int_bits;
                temp_val = (double)((uint64_t)(temp))/pow(2,dec_bits);
                if (temp_val > pow(2,int_bits-1)) {
                    temp_val = temp_val - pow(2,int_bits);
                }
                r_latitude = temp_val;

                msg_num = 8; // Longitude
                temp = 0;
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    temp = ((temp << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k]);
                }
                int_bits = RAW_msg_byte_split[msg_num-1];
                dec_bits = RAW_msg_byte_length[msg_num-1]*8 - int_bits;
                temp_val = (double)((uint64_t)(temp))/pow(2,dec_bits);
                if (temp_val > pow(2,int_bits-1)) {
                    temp_val = temp_val - pow(2,int_bits);
                }
                r_longitude = temp_val;

                msg_num = 9; // Altitude
                temp = 0;
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    temp = ((temp << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k]);
                }
                int_bits = RAW_msg_byte_split[msg_num-1];
                dec_bits = RAW_msg_byte_length[msg_num-1]*8 - int_bits;
                temp_val = (double)((uint64_t)(temp))/pow(2,dec_bits);
                if (temp_val > pow(2,int_bits-1)) {
                    temp_val = temp_val - pow(2,int_bits);
                }
                r_altitude = temp_val;

                msg_num = 10; // North velocity
                temp = 0;
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    temp = ((temp << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k]);
                }
                int_bits = RAW_msg_byte_split[msg_num-1];
                dec_bits = RAW_msg_byte_length[msg_num-1]*8 - int_bits;
                temp_val = (double)((uint64_t)(temp))/pow(2,dec_bits);
                if (temp_val > pow(2,int_bits-1)) {
                    temp_val = temp_val - pow(2,int_bits);
                }
                north_vel = temp_val;

                msg_num = 11; // East velocity
                temp = 0;
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    temp = ((temp << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k]);
                }
                int_bits = RAW_msg_byte_split[msg_num-1];
                dec_bits = RAW_msg_byte_length[msg_num-1]*8 - int_bits;
                temp_val = (double)((uint64_t)(temp))/pow(2,dec_bits);
                if (temp_val > pow(2,int_bits-1)) {
                    temp_val = temp_val - pow(2,int_bits);
                }
                east_vel = temp_val;

                msg_num = 12; // Up velocity
                temp = 0;
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    temp = ((temp << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k]);
                }
                int_bits = RAW_msg_byte_split[msg_num-1];
                dec_bits = RAW_msg_byte_length[msg_num-1]*8 - int_bits;
                temp_val = (double)((uint64_t)(temp))/pow(2,dec_bits);
                if (temp_val > pow(2,int_bits-1)) {
                    temp_val = temp_val - pow(2,int_bits);
                }
                up_vel = temp_val;

                msg_num = 13; // 1-sigma N position error
                temp = 0;
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    temp = ((temp << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k]);
                }
                int_bits = RAW_msg_byte_split[msg_num-1];
                dec_bits = RAW_msg_byte_length[msg_num-1]*8 - int_bits;
                temp_val = (double)((uint64_t)(temp))/pow(2,dec_bits);
                if (temp_val > pow(2,int_bits-1)) {
                    temp_val = temp_val - pow(2,int_bits);
                }
                north_pos_error = (float)temp_val;

                msg_num = 14; // 1-sigma E position error
                temp = 0;
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    temp = ((temp << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k]);
                }
                int_bits = RAW_msg_byte_split[msg_num-1];
                dec_bits = RAW_msg_byte_length[msg_num-1]*8 - int_bits;
                temp_val = (double)((uint64_t)(temp))/pow(2,dec_bits);
                if (temp_val > pow(2,int_bits-1)) {
                    temp_val = temp_val - pow(2,int_bits);
                }
                east_pos_error = (float)temp_val;

                msg_num = 15; // 1-sigma U position error
                temp = 0;
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    temp = ((temp << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k]);
                }
                int_bits = RAW_msg_byte_split[msg_num-1];
                dec_bits = RAW_msg_byte_length[msg_num-1]*8 - int_bits;
                temp_val = (double)((uint64_t)(temp))/pow(2,dec_bits);
                if (temp_val > pow(2,int_bits-1)) {
                    temp_val = temp_val - pow(2,int_bits);
                }
                up_pos_error = (float)temp_val;

                msg_num = 16; // Position error RMS
                temp = 0;
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    temp = ((temp << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k]);
                }
                int_bits = RAW_msg_byte_split[msg_num-1];
                dec_bits = RAW_msg_byte_length[msg_num-1]*8 - int_bits;
                temp_val = (double)((uint64_t)(temp))/pow(2,dec_bits);
                if (temp_val > pow(2,int_bits-1)) {
                    temp_val = temp_val - pow(2,int_bits);
                }
                rms_pos_error = (float)temp_val;

                msg_num = 17; // Position error Standard Deviation
                temp = 0;
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    temp = ((temp << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k]);
                }
                int_bits = RAW_msg_byte_split[msg_num-1];
                dec_bits = RAW_msg_byte_length[msg_num-1]*8 - int_bits;
                temp_val = (double)((uint64_t)(temp))/pow(2,dec_bits);
                if (temp_val > pow(2,int_bits-1)) {
                    temp_val = temp_val - pow(2,int_bits);
                }
                std_dev_pos_error = (float)temp_val;

                msg_num = 18; // Receiver Clock offset
                temp = 0;
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    temp = ((temp << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k]);
                }
                int_bits = RAW_msg_byte_split[msg_num-1];
                dec_bits = RAW_msg_byte_length[msg_num-1]*8 - int_bits;
                temp_val = (double)((uint64_t)(temp))/pow(2,dec_bits);
                if (temp_val > pow(2,int_bits-1)) {
                    temp_val = temp_val - pow(2,int_bits);
                }
                clock_offset = temp_val;

                msg_num = 19; // Receiver Clock drift
                temp = 0;
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    temp = ((temp << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k]);
                }
                int_bits = RAW_msg_byte_split[msg_num-1];
                dec_bits = RAW_msg_byte_length[msg_num-1]*8 - int_bits;
                temp_val = (double)((uint64_t)(temp))/pow(2,dec_bits);
                if (temp_val > pow(2,int_bits-1)) {
                    temp_val = temp_val - pow(2,int_bits);
                }
                clock_drift = temp_val;

                msg_num = 20; // Number of satellites actually tracked
                for (uint8_t k = 0; k < RAW_msg_byte_length[msg_num-1]; k++) {
                    sats_num_tracked = (sats_num_tracked << 8u) | Packet_message_bytes[RAW_msg_byte_start[msg_num-1]+k];
                }

                // checksum matches
                checksum_matched = true;
                _have_gps_vel = true;
                enable_rawinfo_logging = true;

                _vel_x = north_vel;  // North velocity
                _vel_y = east_vel;   // East velocity
                _vel_z = -1*up_vel;  // Down velocity
            } else if ((_sentence_type == _GPS_SENTENCE_RETOPT) && (computed_checksum == checksum)) {
                //
                // RETOPT (Report Packet 4Bh) Page 2
                // link: https://receiverhelp.trimble.com/oem-gnss/icd-pkt-response4Bh-retopt.html
                //
                // Byte     Item                    Type            Description                                 Msg. no. in code
                // ------------------------------------------------------------------------------------------------------------
                // 85-86	Extended Receiver ID	2 (short)		Receiver ID (which may exceed 255)          1
                // 77-78	CP-RTX Start		    2 (short)		CenterPoint RTX start day                   2
                // 64-65	CP-RTX Expiration	    2 (short)		CenterPoint RTX expiration day              3
                // 87-88	FP-RTX Start		    2 (short)		FieldPoint RTX start day                    4
                // 89-90	FP-RTX Expiration	    2 (short)		FieldPoint RTX expiration day               5
                // 91-92	RP-RTX Start		    2 (short)		RangePoint RTX start day                    6
                // 93-94	RP-RTX Expiration	    2 (short)		RangePoint RTX expiration day               7
                // 95-96	VP-RTX Start		    2 (short)		ViewPoint RTX start day                     8
                // 97-98	VP-RTX Expiration	    2 (short)		ViewPoint RTX expiration day                9
                //
                // Note: Days are calculated as 'GPS days' from '6 Jan 1980'
                //       0 or 0xFFFF = no subscription
                //
                const uint8_t OPT_msg_contents = 13;
                const uint8_t OPT_msg_byte_start[OPT_msg_contents]  = {85, 77, 64, 87, 89, 91, 93, 95, 97}; // start byte location of each message in RETOPT sentence
                const uint8_t OPT_msg_byte_length[OPT_msg_contents] = {2,  2,  2,  2,  2,  2,  2,  2,  2};  // length of each message in RETOPT sentence

                uint8_t msg_num = 2; // CP-RTX Start
                snprintf(rtx_type, sizeof(rtx_type), "CenterPoint");
                while (msg_num > 0) {
                    uint16_t temp = 0;
                    for (uint8_t k = 0; k < OPT_msg_byte_length[msg_num-1]; k++) {
                        temp = (temp << 8u) | Packet_message_bytes[OPT_msg_byte_start[msg_num-1]+k];
                    }

                    if (temp == 0x0000 || temp == 0xFFFF) {
                        switch (msg_num)
                        {
                            case 2:
                                msg_num = 4; // FP-RTX Start
                                snprintf(rtx_type, sizeof(rtx_type), "FieldPoint");
                                break;
                            case 4:
                                msg_num = 6; // RP-RTX Start
                                snprintf(rtx_type, sizeof(rtx_type), "RangePoint");
                                break;
                            case 6:
                                msg_num = 8; // VP-RTX Start
                                snprintf(rtx_type, sizeof(rtx_type), "ViewPoint");
                                break;
                            case 8:
                            default:
                                msg_num = 0;
                                snprintf(state.gnss_xinfo, sizeof(state.gnss_xinfo), "RTX Subscription info unavailable");
                                break;
                        }
                    } else {
                        rtx_start_date = temp;
                        rtx_expiry_date = 0;
                        msg_num += 1;
                        for (uint8_t k = 0; k < OPT_msg_byte_length[msg_num-1]; k++) {
                            rtx_expiry_date = (rtx_expiry_date << 8u) | Packet_message_bytes[OPT_msg_byte_start[msg_num-1]+k];
                        }
                        uint8_t ref_day = 06;
                        uint8_t ref_mon = 01;
                        uint16_t ref_year = 1980;
                        get_date_from(ref_day, ref_mon, ref_year, rtx_expiry_date);
                        snprintf(state.gnss_xinfo, sizeof(state.gnss_xinfo), "%s RTX  expiry date = %04u/%02u/%02u", rtx_type, ref_year, ref_mon, ref_day);
                        break;
                    }
                }

                // checksum matches
                checksum_matched = true;
                request_subscription_info = false;
            } else if ((_sentence_type == _GPS_SENTENCE_TYPE_GSOF) && (computed_checksum == checksum)) {
                uint16_t process_byte = 7; // 0-based index

                while ((process_byte+1) < (_packet_message_length+4)) {
                    _gsof_msg_type = Packet_message_bytes[process_byte];
                    _gsof_msg_length = Packet_message_bytes[process_byte+1];
                    if (((process_byte+_gsof_msg_length) >= (_packet_message_length+4)) || (_gsof_page_index > 0)) { 
                        // Data probably is overflowing in to the next page/packet
                        // This kind of data needs to be handled
                        break;
                    }
                    //
                    // GSOF Messages: Overview
                    // link: https://receiverhelp.trimble.com/alloy-gnss/en-us/GSOFmessages_Overview.html
                    // link: https://receiverhelp.trimble.com/alloy-gnss/en-us/gsof-messages-overview.html
                    //
                    // Message                              Msg. #          Function
                    // ------------------------------------------------------------------------------------------------------------
                    // Position Time	                    1	            Position time
                    // Lat, Long, Height	                2	            Latitude, longitude, height
                    // ECEF Position	                    3	            ECEF Position
                    // Local LLH	                        4	            Local datum position - latitude, longitude, height
                    // Local ENU	                        5	            Local zone north, east, and height - projection/calibration based
                    // Delta ECEF	                        6	            Earth-Centered, Earth-Fixed Delta position
                    // TPlane ENU	                        7	            Tangent Plane Delta
                    // Velocity 	                        8	            Velocity data
                    // DOP Info	                            9	            PDOP info
                    // Clock Info	                        10	            Clock info
                    // Position VCV	                        11	            Position VCV info
                    // Position Sigma	                    12	            Position sigma information
                    // Brief SV Info	                    13	            GPS SV brief info
                    // Detail SV Info	                    14	            Detailed satellite information
                    // Receiver Serial	                    15	            Receiver serial number
                    // Current Time UTC	                    16	            Current UTC time
                    // RTK Info	                            18	            [No info available]
                    // RTK Stats	                        19	            [No info available]
                    // RTK Error Report	                    20	            [No info available]
                    // RTCM Gen Info	                    21	            [No info available]
                    // RTCM SV Info	                        22	            [No info available]
                    // Technical SV Info	                23	            [No info available]
                    // Fault Detect Info	                24	            [No info available]
                    // Receiver AD	                        25	            [No info available]
                    // Attitude Info	                    27	            Attitude info
                    // Rcvr Diagnostic	                    28	            [No info available]
                    // Slave Rcvr Diag	                    29	            [No info available]
                    // Controls Info	                    30	            [No info available]
                    // Beta Info	                        31	            [No info available]
                    // Compact Err Stats	                32	            [No info available]
                    // Brief All SV Info	                33	            SV brief info (all satellite systems)
                    // Detail All SV	                    34	            Detailed satellite information for all tracked satellites (all tracked satellite systems)
                    // Received Base	                    35	            Received information about the base station
                    // RTK Rover Info	                    36	            [No info available]
                    // Battery/Memory Info	                37	            Receiver battery and memory status
                    // Position Type Information	        38	            Position Type information
                    // Quality Indicator	                39	            [No info available]
                    // L-Band Status Info	                40	            L-Band status information
                    // Base Position and Quality	        41	            Base station position and its quality
                    // Multiple Page ALL SV Detailed Info	48	            Detailed satellite information for all tracked satellites in all tracked satellite systems
                    // Event Markers	                    51	            Event Marker information
                    // Radio Info	                        57	            [No info available]
                    // Code Lat, Long, Ht	                62	            LLH from the code (pseudorange) position solution
                    // Lat, Long, MSL Height	            70	            Latitude, longitude, MSL height
                    //
                    switch (_gsof_msg_type) {
                        case 8: // Velocity data --------------------------------------------------
                            {
                            uint8_t msg_num = 0;

                            uint8_t len = 4;
                            uint8_t field_pos[len] =   {2, 3, 7, 11}; // byte position wrt start of GSOF message
                            uint8_t data_length[len] = {1, 4, 4, 4};  // byte length

                            msg_num = 1; // Velocity flag
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_velocity_flag);

                            msg_num = 2; // Horizontal velocity
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_horizontal_vel);

                            msg_num = 3; // Heading
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_ground_course);
                            g_ground_course = RAD_TO_DEG * g_ground_course;                          

                            msg_num = 4; // Vertical velocity (Up)
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_vertical_vel);
                            g_vertical_vel = -1*g_vertical_vel; // converting to Down velocity
                            }
                            break;

                        case 15: // Receiver serial number -----------------------------------------
                            {
                            _serial_no[0] = '\0'; // emptying the char arrays
                            request_subscription_info = true;
                            uint8_t msg_num = 0;
                            uint64_t temp = 0;

                            uint8_t len = 1;
                            uint8_t field_pos[len] =   {2}; // byte position wrt start of GSOF message
                            uint8_t data_length[len] = {4}; // byte length

                            msg_num = 1; // Serial number
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], temp);
                            hal.util->snprintf(_serial_no, sizeof(_serial_no), "%u", temp);
                            }
                            break;

                        case 27: // Attitude info ---------------------------------------------------
                            {
                            uint8_t msg_num = 0;
                            
                            uint8_t len = 7;
                            uint8_t field_pos[len] =   {6, 7, 8, 18, 34, 48, 68}; // byte position wrt start of GSOF message
                            uint8_t data_length[len] = {1, 1, 1, 8,  8,  4,  4};  // byte length

                            msg_num = 1; // Attitude flag
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_attitude_flag);

                            msg_num = 2; // Number of satellites used in calculating attitude
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_attitude_num_of_sats_used);

                            msg_num = 3; // Calculation mode
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_calculation_mode);

                            msg_num = 4; // Yaw
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_heading);
                            g_heading = RAD_TO_DEG * g_heading;

                            msg_num = 5; // Master-Slave antenna range
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_antennae_range);

                            msg_num = 6; // Yaw variance
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_yaw_variance);
                            g_yaw_variance = RAD_TO_DEG * g_yaw_variance;

                            msg_num = 7; // Master-Slave antenna range variance
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_antennae_range_variance);
                            }
                            break;

                        case 10: // Clock information ---------------------------------------------------
                            {
                            uint8_t msg_num = 0;
                            
                            uint8_t len = 3;
                            uint8_t field_pos[len] =   {2, 3, 11}; // byte position wrt start of GSOF message
                            uint8_t data_length[len] = {1, 8, 8};  // byte length

                            msg_num = 1; // Clock flag information related to the clock fix process
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_clock_flag);

                            msg_num = 2; // Current clock offset in milliseconds
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_clock_offset);

                            msg_num = 3; // Frequency offset of the local oscillator from the nominal GPS L1 frequency in parts per million
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_frequency_offset);
                            }
                            break;

                        case 38: // Position Type ---------------------------------------------------
                            {
                            uint8_t msg_num = 0;
                            
                            uint8_t len = 7;
                            uint8_t field_pos[len] =   {6, 7, 8, 12, 13, 17, 27}; // byte position wrt start of GSOF message
                            uint8_t data_length[len] = {1, 1, 4, 1,  1,  1,  1};  // byte length

                            msg_num = 1; // Solution Flags
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_solution_flag);

                            msg_num = 2; // RTK Condition
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_rtk_condition);

                            msg_num = 3; // Correction Age (in seconds)
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_correction_age);

                            msg_num = 4; // Network Flags
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_network_flag);

                            msg_num = 5; // Network Flags2
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_network_flag2);

                            msg_num = 6; // Tectonic Plate
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_tectonic_plate);

                            msg_num = 7; // Position Type
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_position_type);
                            }
                            break;

                        case 40: // L-Band status information ---------------------------------------------------
                            {
                            uint8_t msg_num = 0;
                            
                            uint8_t len = 13;
                            uint8_t field_pos[len] =   {2, 7, 13, 17, 18, 19, 20, 21, 22, 26, 31, 63, 64}; // byte position wrt start of GSOF message
                            uint8_t data_length[len] = {5, 4, 4,  1,  1,  1,  1,  1,  4,  4,  4,  1,  8};  // byte length

                            msg_num = 1; // Name of the L-band satellite the receiver is trying to track
                            g_lband_sat_name[5] = '\0'; // adding end-of-string NULL char
                            g_lband_sat_name[0] = '\0'; // emptying the char arrays
                            memcpy(g_lband_sat_name, &Packet_message_bytes[process_byte+field_pos[msg_num-1]], data_length[msg_num-1]);

                            msg_num = 2; // Frequency of the tracked satellite, in MHz
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_lband_sat_mhz);

                            msg_num = 3; // SNR (C/No dB-Hz) value of the tracked satellite
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_lband_sat_snr);

                            msg_num = 4; // Subscribed HP/XP engine
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_hpxp_engine);

                            msg_num = 5; // HP/XP library mode
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_hpxp_mode);

                            msg_num = 6; // VBS library mode
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_vbs_mode);

                            msg_num = 7; // L-band beam mode
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_lband_beam_mode);

                            msg_num = 8; // OmniSTAR motion
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_omnistar_motion);

                            msg_num = 9; // Configured 3-sigma horizontal precision threshold
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_3sigma_horz); 

                            msg_num = 10; // Configured 3-sigma vertical precision threshold
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_3sigma_vert);

                            msg_num = 11; // I/Q ratio - Mean power in I and mean power in Q
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_iq_ratio);

                            msg_num = 12; // Measured satellite frequency valid flag
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_meas_freq_valid);

                            msg_num = 13; // Measured satellite frequency in Hz
                            gsof_decode(process_byte+field_pos[msg_num-1], data_length[msg_num-1], g_meas_freq_hz);
                            }
                            break;

                        case 12: // Position Sigma ---------------------------------------------------
                        default:
                            break;
                    }
                    gsof_msg_num[_gsof_msg_type] = true;
                    process_byte += (2 + _gsof_msg_length); // move on to the next GSOF message in the Report packet 40h (GENOUT)
                }

                // checksum matches
                checksum_matched = true;
            } else if (_sentence_type == _GPS_SENTENCE_TYPE_SKIPIT) {
                // Not handled

                // And, forcing a checksum match also
                checksum_matched = true;
            }

            if (checksum_matched) {
                // modifying to comply with _term_complete() function runs
                dropped_msgs_count[ref_id] = 0;
                _gps_data_good = true;
                _is_checksum_term = true;
                _term[0] = '0'; 
                _term[1] = '0';
                uint8_t nibble_high = 0;
                uint8_t nibble_low  = 0;
                if (!hex_to_uint8(_term[0], nibble_high) || !hex_to_uint8(_term[1], nibble_low)) {
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "ROG process error");
                    dropped_msgs_count[ref_id]++;
                } else {
                    _parity = (nibble_high << 4u) | nibble_low;
                    valid_sentence = _term_complete();                    
                }
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "ROG checksum error");
                dropped_msgs_count[ref_id]++;
            }

            if (_sentence_type == _GPS_SENTENCE_RAWDATA) {
                _rawdata_requested = false;
            }
            _sentence_type = _GPS_SENTENCE_OTHER;

        } else if (_term_offset > _packet_message_length+1) {
            // abort RAWDATA/GSOF processing
            // because, sentence length has gone beyond the defined length and still End of Transmission byte (0x03) is yet to be received
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "ROG length error %u - %u %u", ref_id, _term_offset, _packet_message_length);

            dropped_msgs_count[ref_id]++;
            if (_sentence_type == _GPS_SENTENCE_RAWDATA) {
                _rawdata_requested = false;
            }
            _sentence_type = _GPS_SENTENCE_OTHER;
        }

        if (_sentence_type == _GPS_SENTENCE_OTHER) {
            byte_number = 0;
            if (dropped_msgs_count[ref_id]%5 == 1) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%u - %u messages dropped", ref_id, dropped_msgs_count[ref_id]);
            }
        }       
        return valid_sentence;

    } else {
        // RAWDATA type 29 & GSOF message detection
        switch (byte_number) {
            case 0:
                _data_looks_like_rawdata = c == (uint8_t)0x02;
                _data_looks_like_gsof = _data_looks_like_rawdata;
                _data_looks_like_retopt = _data_looks_like_rawdata;
                computed_checksum = 0;
                break;
            case 1:
                // because sometimes GPS reply status comes as 0xA8, 0x28, and sometimes as 0x08; therefore, taking only the last 4 bits
                _data_looks_like_rawdata = _data_looks_like_rawdata && (c & 0x0F) == (uint8_t)0x08;
                _data_looks_like_gsof = _data_looks_like_rawdata;
                _data_looks_like_retopt = _data_looks_like_rawdata;
                break;
            case 2:
                _data_looks_like_rawdata = _data_looks_like_rawdata && c == (uint8_t)0x57;
                _data_looks_like_gsof = _data_looks_like_gsof && c == (uint8_t)0x40;
                _data_looks_like_retopt = _data_looks_like_retopt && c == (uint8_t)0x4b;
                break;
            case 3:
                _packet_message_length = (uint8_t)c;
                break;
            case 4:
                if (_data_looks_like_gsof) {
                    _gsof_transmission_num = (uint8_t)c;
                } else {
                    _data_looks_like_rawdata = _data_looks_like_rawdata && c == (uint8_t)0x07;
                    _data_needs_be_skipped = _data_looks_like_rawdata && c == (uint8_t)0x0c;
                    _data_looks_like_retopt = _data_looks_like_retopt && c == (uint8_t)0x5c;
                }
                break;
            case 5:
                _gsof_page_index = (uint8_t)c;
                break;
            case 6:
                _gsof_max_page_index = (uint8_t)c;
                break;
            default:
                _data_looks_like_rawdata = false;
                _data_looks_like_gsof = false;
                _data_looks_like_retopt = false;
                break;
        }
        if (_data_looks_like_rawdata || _data_looks_like_gsof || _data_looks_like_retopt || _data_needs_be_skipped) {
            if (byte_number != 0) {
                computed_checksum += (uint8_t)c;
            }

            if (_data_looks_like_rawdata && byte_number == 4) {
                _term_offset = 0;
                _have_gps_vel = false;
                _sentence_type = _GPS_SENTENCE_RAWDATA;
                ref_id = 1;
            } else if (_data_looks_like_retopt && byte_number == 4) {
                _term_offset = 0;
                _sentence_type = _GPS_SENTENCE_RETOPT;
                ref_id = 2;
            } else if (_data_looks_like_gsof && byte_number == 6) {
                _term_offset = 2;
                _sentence_type = _GPS_SENTENCE_TYPE_GSOF;
                ref_id = 3;
            } else if (_data_needs_be_skipped) {
                _term_offset = 0;
                _sentence_type = _GPS_SENTENCE_TYPE_SKIPIT;
                ref_id = 0;
            }
            Packet_message_bytes[byte_number++] = c;

            if (_sentence_type == _GPS_SENTENCE_RAWDATA || _sentence_type == _GPS_SENTENCE_TYPE_GSOF || 
                _sentence_type == _GPS_SENTENCE_RETOPT || _sentence_type == _GPS_SENTENCE_TYPE_SKIPIT) {
                _term_number = 0;
                _parity = 0;
                _is_checksum_term = false;
                _gps_data_good = false;
                _sentence_length = 1;
                _sentence_done = false;
                return valid_sentence;
            }
        } else {
            _packet_message_length = 0;
            byte_number = 0;
        }
    }
    }
    ////////////////////////////////////////////////////////////////////////////////////////////////////


    switch (c) {
    case ',': // term terminators
    case ';': // header terminator for K827 ASCII logs
        _parity ^= c;
        FALLTHROUGH;
    case '\r':
    case '\n':
    case '*':
        if (_sentence_done) {
            return false;
        }
        if (_term_offset < sizeof(_term)) {
            _term[_term_offset] = 0;
            valid_sentence = _term_complete();
        }
        ++_term_number;
        _term_offset = 0;
        _is_checksum_term = c == '*';
        return valid_sentence;

    case '$': // sentence begin
    case '#': // sentence begin for K827 ASCII logs
        _term_number = _term_offset = 0;
        _parity = 0;
        _sentence_type = _GPS_SENTENCE_OTHER;
        _is_checksum_term = false;
        _gps_data_good = false;
        _sentence_length = 1;
        _sentence_done = false;
        return valid_sentence;
    }

    // ordinary characters
    if (_term_offset < sizeof(_term) - 1)
        _term[_term_offset++] = c;
    if (!_is_checksum_term)
        _parity ^= c;

    return valid_sentence;
}

int32_t AP_GPS_NMEA::_parse_decimal_100(const char *p)
{
    char *endptr = nullptr;
    long ret = 100 * strtol(p, &endptr, 10);
    int sign = ret < 0 ? -1 : 1;

    if (ret >= (long)INT32_MAX) {
        return INT32_MAX;
    }
    if (ret <= (long)INT32_MIN) {
        return INT32_MIN;
    }
    if (endptr == nullptr || *endptr != '.') {
        return ret;
    }

    if (isdigit(endptr[1])) {
        ret += sign * 10 * DIGIT_TO_VAL(endptr[1]);
        if (isdigit(endptr[2])) {
            ret += sign * DIGIT_TO_VAL(endptr[2]);
            if (isdigit(endptr[3])) {
                ret += sign * (DIGIT_TO_VAL(endptr[3]) >= 5);
            }
        }
    }
    return ret;
}

/*
  parse a NMEA latitude/longitude degree value. The result is in degrees*1e7
 */
uint32_t AP_GPS_NMEA::_parse_degrees()
{
    char *p, *q;
    uint8_t deg = 0, min = 0;
    float frac_min = 0;
    int32_t ret = 0;

    // scan for decimal point or end of field
    for (p = _term; *p && isdigit(*p); p++)
        ;
    q = _term;

    // convert degrees
    while ((p - q) > 2 && *q) {
        if (deg)
            deg *= 10;
        deg += DIGIT_TO_VAL(*q++);
    }

    // convert minutes
    while (p > q && *q) {
        if (min)
            min *= 10;
        min += DIGIT_TO_VAL(*q++);
    }

    // convert fractional minutes
    if (*p == '.') {
        q = p + 1;
        float frac_scale = 0.1f;
        while (*q && isdigit(*q)) {
            frac_min += DIGIT_TO_VAL(*q) * frac_scale;
            q++;
            frac_scale *= 0.1f;
        }
    }
    ret = (deg * (int32_t)10000000UL);
    ret += (min * (int32_t)10000000UL / 60);
    ret += (int32_t) (frac_min * (1.0e7f / 60.0f));
    return ret;
}

/*
  see if we have a new set of NMEA messages
 */
bool AP_GPS_NMEA::_have_new_message()
{
    if (_last_RMC_ms == 0 ||
        _last_GGA_ms == 0) {
        return false;
    }
    uint32_t now = AP_HAL::millis();
    if (now - _last_RMC_ms > 150 ||
        now - _last_GGA_ms > 150) {
        return false;
    }
    if (_last_VTG_ms != 0 && 
        now - _last_VTG_ms > 150) {
        return false;
    }

    /*
      if we have seen the $PHD messages then wait for them again. This
      is important as the have_vertical_velocity field will be
      overwritten by fill_3d_velocity()
     */
 /* if (_last_PHD_12_ms != 0 &&
        now - _last_PHD_12_ms > 150 &&
        now - _last_PHD_12_ms < 1000) {
        // waiting on PHD_12
        return false;
    }
    if (_last_PHD_26_ms != 0 &&
        now - _last_PHD_26_ms > 150 &&
        now - _last_PHD_26_ms < 1000) {
        // waiting on PHD_26
        return false;
    } */

    // prevent these messages being used again
    if (_last_VTG_ms != 0) {
        _last_VTG_ms = 1;
    }

    // handling VEL Message from Trimble MB Two
    if (_last_VEL_ms != 0 &&
        now - _last_VEL_ms > 300) {
        return false;
    }

    if ((state.gps_yaw_configured == true) && 
        (now - _last_Heading_ms > 300)) {
        // we have lost GPS yaw
        state.have_gps_yaw = false; // this status is used by EKF only for initialising the core
    }

    if (now - _last_err_info_ms > 30000) {
        have_error_info = false;
    }

    if (now - _last_constellation_status_ms > 30000) {
        have_constellation_status = false;
    }

    // Performing (inelegant) GPS glitch detection, after a buffer of 10seconds since start-up and with enable_timeout_checks=true, 
    //                                              so that the GPS would get proper values before performing our timeout checks.
    // Logic: Assuming it is practically impossible to send a constant GPS (position, velocity or Heading) value continuously, even if the vehicle is static.  
    if (now > 10000) {
        bool yaw_fs_trigger = false;
        bool pos_fs_trigger = false;
        bool vel_fs_trigger = false;
        bool gps_status_fs_trigger = false;

        if (now - _last_pos_changed_ms > timeout_dur_ms) {
        // we have lost GPS position (value did not update for past timeout_dur_ms second)
            //state.have_xyz_position = false;
            static uint32_t msg_printed_time = 0;
            if (enable_timeout_checks && (msg_printed_time == 0 || (now - msg_printed_time > 3000))) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING,"Switch to AltHold: GPSpos timeout");
                msg_printed_time = now;
            }

            if (enable_timeout_failsafe && (fs_msg_timeout_dur_ms > 0) && (now - _last_pos_changed_ms > fs_msg_timeout_dur_ms)) {
                pos_fs_trigger = true; // trigger Land
            }
            //return false;
        }

        if (now - _last_vel_changed_ms > timeout_dur_ms) {
        // we have lost GPS velocity (value did not update for past timeout_dur_ms second)
            //state.have_xyz_velocities = false;
            //state.have_vertical_velocity = false;
            static uint32_t msg_printed_time = 0;
            if (enable_timeout_checks && (msg_printed_time == 0 || (now - msg_printed_time > 3000))) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING,"Switch to AltHold: GPSvel timeout");
                msg_printed_time = now;
            }

            if (enable_timeout_failsafe && (fs_msg_timeout_dur_ms > 0) && (now - _last_vel_changed_ms > fs_msg_timeout_dur_ms)) {
                vel_fs_trigger = true; // trigger Land
            }
            //return false;
        }

        // // BD992 RAWDATA request is enabled, but RAWDATA information was never received even once for the the past 2 minutes
        // if (enable_BD922_mode && !enable_rawinfo_logging) {
        //     if (enable_timeout_failsafe && (fs_msg_timeout_dur_ms > 0) && (now > 120000)) {
        //         vel_fs_trigger = true; // trigger Land
        //     }
        // } 

        if ((state.gps_yaw_configured == true) && (now - _last_yaw_changed_ms > timeout_dur_ms)) {
        // we have lost GPS yaw (value did not update for past timeout_dur_ms second)
            //state.have_gps_yaw = false;
            static uint32_t msg_printed_time = 0;
            if (enable_timeout_checks && (msg_printed_time == 0 || (now - msg_printed_time > 3000))) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING,"Switch to AltHold: GPSyaw timeout");
                msg_printed_time = now;
            }

            if (enable_timeout_failsafe && (fs_msg_timeout_dur_ms > 0) && (now - _last_yaw_changed_ms > fs_msg_timeout_dur_ms)) {
                yaw_fs_trigger = true; // trigger RTL
            }
            //return false;
        }

        if (enable_timeout_failsafe && _add_pos_delta && (fs_status_timeout_dur_ms > 0) && (now - _last_gps_status_as_five_ms > fs_status_timeout_dur_ms)) {
        // GPS status reduced from 5 to 4 and therefore, timeout check is being performed
            gps_status_fs_trigger = true; // trigger RTL
        }

        // handling Failsafe priority (therefore, prioritizes Landing over RTL mode)
        if (pos_fs_trigger) {
            gps_fs_trigger = 4;
        } else if (vel_fs_trigger) {
            gps_fs_trigger = 3;
        } else if (yaw_fs_trigger) {
            gps_fs_trigger = 2;
        } else if (gps_status_fs_trigger) {
            gps_fs_trigger = 1;
        } else {
            gps_fs_trigger = 0;
        }
    }

    // GPS data checks (status updated every 1second)
    if ((state.gps_yaw_configured == true) && (now - _last_yaw_changed_ms > 3000)) {
        // No proper GPS yaw update for past 3 seconds
        gps_data_is_good = false;
    } else {
        gps_data_is_good = true;
    }
    
    // special case for fixing low output rate of ALLYSTAR GPS modules
 /* const int32_t dt_ms = now - _last_fix_ms;
    if (labs(dt_ms - gps._rate_ms[state.instance]) > 50 &&
        get_type() == AP_GPS::GPS_TYPE_ALLYSTAR) {
        nmea_printf(port, "$PHD,06,42,UUUUTTTT,BB,0,%u,55,0,%u,0,0,0",
                    1000U/gps._rate_ms[state.instance],
                    gps._rate_ms[state.instance]);
    } */

    _last_fix_ms = now;

    _last_GGA_ms = 1;
    _last_RMC_ms = 1;
    return true;
}

// Processes a just-completed term
// Returns true if new sentence has just passed checksum test and is validated
bool AP_GPS_NMEA::_term_complete()
{
    uint32_t now = AP_HAL::millis();

    // handle the last term in a message
    if (_is_checksum_term) {
        _sentence_done = true;
        uint8_t nibble_high = 0;
        uint8_t nibble_low  = 0;
        uint8_t _dead_reckoning = 0;
        if (!hex_to_uint8(_term[0], nibble_high) || !hex_to_uint8(_term[1], nibble_low)) {
            return false;
        }
        const uint8_t checksum = (nibble_high << 4u) | nibble_low;
        if (checksum == _parity) {
            if (_gps_data_good) {
                switch (_sentence_type) {
                case _GPS_SENTENCE_RMC:
                    _last_RMC_ms = now;
                    // time                   = _new_time;
                    // date                   = _new_date;
                    // state.location.lat     = _new_latitude;
                    // state.location.lng     = _new_longitude;
                    state.ground_speed     = _new_speed*0.01f;
                    state.ground_course    = wrap_360(_new_course*0.01f);
                    make_gps_time(_new_date, _new_time * 10);
                    set_uart_timestamp(_sentence_length);
                    state.last_gps_time_ms = now;
                    // if (!_have_gps_vel) {
                    //     fill_3d_velocity();
                    // }
                    break;
                case _GPS_SENTENCE_GGA:
                    _last_GGA_ms = now;
                    _last_pos_lat = state.location.lat;
                    _last_pos_lng = state.location.lng;
                    _last_pos_alt = state.location.alt;
                    _last_gps_status = state.status;
                    make_gps_time(_new_date, _new_time * 10);
                    set_uart_timestamp(_sentence_length);
                    state.last_gps_time_ms = now;
                    // updating
                    // state.location.alt  = _new_altitude;
                    // state.location.lat  = _new_latitude;
                    // state.location.lng  = _new_longitude;
                    state.location.orig_lat = _new_latitude;
                    state.location.orig_lng = _new_longitude;
                    state.location.orig_alt = _new_altitude; 
                    state.num_sats      = _new_satellite_count;
                    state.hdop          = _new_hdop;
                    state.have_xyz_position = true;
                    switch(_new_quality_indicator) {
                    case 0: // Fix not available or invalid
                        state.status = AP_GPS::NO_FIX;
                        break;
                    case 1: // GPS SPS Mode, fix valid
                        state.status = AP_GPS::GPS_OK_FIX_3D;
                        break;
                    case 2: // Differential GPS, SPS Mode, fix valid
                        state.status = AP_GPS::GPS_OK_FIX_3D_DGPS;
                        break;
                    case 3: // GPS PPS Mode, fix valid
                        state.status = AP_GPS::GPS_OK_FIX_3D;
                        break;
                    case 4: // Real Time Kinematic. System used in RTK mode with fixed integers
                    case 15: // K827 GNSS PPP-converged
                        state.status = AP_GPS::GPS_OK_FIX_3D_RTK_FIXED;
                        break;
                    case 5: // Float RTK. Satellite system used in RTK mode, floating integers
                    case 16: // K827 GNSS PPP-converging
                        state.status = AP_GPS::GPS_OK_FIX_3D_RTK_FLOAT;
                        break;
                    case 6: // Estimated (dead reckoning) Mode
                        _dead_reckoning = 1;
                        state.status = AP_GPS::GPS_OK_FIX_3D_DGPS; // handled same as in DGPS mode
                        break;
                    default://to maintain compatibility with MAV_GPS_INPUT and others
                        state.status = AP_GPS::GPS_OK_FIX_3D;
                        break;
                    }
                    dead_reckoning_mode = _dead_reckoning;

                    if (!is_equal(state.location.orig_lat,_last_pos_lat) || !is_equal(state.location.orig_lng,_last_pos_lng) || !is_equal(state.location.orig_alt,_last_pos_alt)) {
                        // Position has changed since last GGA message
                        _last_pos_changed_ms = now;
                    }
                    if (state.status >= 5) {
                        // GPS status has changed since last GGA message
                        _last_gps_status_as_five_ms = now;
                    }
                    // To prevent GPS status/accuracy change (5 to 4) from causing sudden position jumps
                    if ((_last_gps_status >= 5) && (state.status == 4 || state.status == 3)) {
                        state.location.delta_lat = _new_latitude  - _last_pos_lat;
                        state.location.delta_lng = _new_longitude - _last_pos_lng;
                        state.location.delta_alt = _new_altitude  - _last_pos_alt;
                        _add_pos_delta = true;
                    } else if (state.status >= 5) {
                        state.location.delta_lat = 0;
                        state.location.delta_lng = 0;
                        state.location.delta_alt = 0;
                        _add_pos_delta = false;
                    }
                    // decaying delta addition to zero (after a delay)
                    if (_add_pos_delta && enable_status_shift_decay) {
                        const uint32_t delay_to_decay_millisec = 5000;  // delay before decay starts
                        const uint32_t decay_time_millisec = 10000;     // decay period
                        if ((now - _last_gps_status_as_five_ms) >= delay_to_decay_millisec) {
                            uint32_t _last_gps_status_as_five_ms_mod = _last_gps_status_as_five_ms + delay_to_decay_millisec;
                            if ((now - _last_gps_status_as_five_ms_mod) <= decay_time_millisec) {
                                // decays exponetially
                                float factor = 1 - MIN(MAX(0.0f, (float)(now - _last_gps_status_as_five_ms_mod)/decay_time_millisec), 1.0f);
                                state.location.delta_lat *= factor;
                                state.location.delta_lng *= factor;
                                state.location.delta_alt *= factor;
                            } else {
                                // completed decaying
                                state.location.delta_lat = 0;
                                state.location.delta_lng = 0;
                                state.location.delta_alt = 0;
                            }
                        }
                    }

                    gps_baro_fallback_process(now, _new_altitude, _new_latitude, _last_pos_lat, _new_longitude, _last_pos_lng);
                    gps_baro_fallback.last_updated_gps_at_ms = now;

                    // Update the final altitude values
                    state.location.lat = _new_latitude  - state.location.delta_lat;
                    state.location.lng = _new_longitude - state.location.delta_lng;
                    state.location.alt = _new_altitude  - state.location.delta_alt;
                    break;
                case _GPS_SENTENCE_VTG:
                    _last_VTG_ms = now;
                    state.ground_speed  = _new_speed*0.01f;
                    state.ground_course = wrap_360(_new_course*0.01f);
                    if (!_have_gps_vel) {
                        fill_3d_velocity();
                    }
                    // VTG has no fix indicator, can't change fix status
                    break;
                case _GPS_SENTENCE_HDT:
                case _GPS_SENTENCE_THS:
                    hdt_heading = _new_gps_yaw*0.01f;
                    if (enable_BD922_mode <= 1 || (enable_BD922_mode == 2 && state.ekf_heading_initialized)) {
                        if(_have_gps_yaw){
                            if (wrap_360(hdt_heading) >= 0) {
                                _last_gps_yaw = state.gps_yaw;
                                // updating
                                state.gps_yaw = wrap_360(hdt_heading - (float)heading_offset);
                                state.have_gps_yaw = true;
                                state.gps_yaw_time_ms = now;
                                _last_Heading_ms = now;
                            }
                            if (!is_equal(state.gps_yaw,_last_gps_yaw)) {
                                // heading has changed since last HDT/THS message
                                _last_yaw_changed_ms = now;
                            }
                        }
                        // remember that we are setup to provide yaw. With
                        // a NMEA GPS we can only tell if the GPS is
                        // configured to provide yaw when it first sends a
                        // HDT sentence.
                        state.gps_yaw_configured = true;
                    }
                    _have_gps_yaw = false;
                    break;
                case _GPS_SENTENCE_PBN:
                case _GPS_SENTENCE_RAWDATA:
                case _GPS_SENTENCE_VEL:
                case _GPS_SENTENCE_KSXT:
                    if(_have_gps_vel){
                        _last_vel_x = state.velocity.x;
                        _last_vel_y = state.velocity.y;
                        _last_vel_z = state.velocity.z;
                        // updating
                        state.velocity.x = _vel_x; // North velocity
                        state.velocity.y = _vel_y; // East velocity
                        state.velocity.z = _vel_z; // Down velocity
                        state.have_vertical_velocity = true;
                        _last_VEL_ms = now;
                    }
                    if (!is_equal(state.velocity.x,_last_vel_x) || !is_equal(state.velocity.y,_last_vel_y) || !is_equal(state.velocity.z,_last_vel_z)) {
                        // velocity has changed since last velocity message
                        _last_vel_changed_ms = now;
                    }
                    break;
                case _GPS_SENTENCE_GST:
                    have_error_info = (_have_error_info == 4);
                    if (have_error_info) {
                        heading_error = (float)_heading_err;
                        latitude_error = (float)_latitude_err;
                        longitude_error = (float)_longitude_err;
                        altitude_error = (float)_altitude_err;
                        _last_err_info_ms = now;
                        enable_posstatus_logging = true;
                    }
                    break;
                case _GPS_SENTENCE_GNS:
                    have_constellation_status = _have_constellation_fix_status;
                    if (have_constellation_status) {
                        memcpy(constellation_status, _constellation_fix_status, sizeof(_constellation_fix_status));
                        _last_constellation_status_ms = now;
                        enable_posstatus_logging = true;
                    }    
                    break;
                case _GPS_SENTENCE_YBM:
                    if (strlen(_serial_no) > 0) {
                        snprintf(state.board_serial_num, sizeof(state.board_serial_num), "K827-%s", _serial_no);
                        _serial_no_updated = true;
                        _model_no_updated = true;
                    }
                    ybm_vel_n = _vel_x;
                    ybm_vel_e = _vel_y;
                    ybm_vel_d = -_vel_z; // YBM message contains Down velocity, unlike other messages which contain Up velocity. Hence, negated.
                    ybm_heading = wrap_360((_new_gps_yaw*0.01f) - (float)heading_offset);
                    _have_gps_yaw = false;
                    _have_gps_vel = false;
                    break;
                case _GPS_SENTENCE_TYPE_GSOF:
                    if (gsof_msg_num[15] && strlen(_serial_no) > 0) {
                        snprintf(state.board_serial_num, sizeof(state.board_serial_num), "BD992-%s", _serial_no);
                        _serial_no_updated = true;
                        _model_no_updated = true;
                    }
                    if (gsof_msg_num[27] && ((enable_BD922_mode == 3) || (enable_BD922_mode == 2 && !state.ekf_heading_initialized))) {
                        if ((wrap_360((float)g_heading) >= 0) && (g_calculation_mode == 3) && (now - _last_bad_yaw_calc > 5000) && ((g_attitude_flag & 0x04) == 4)) {
                            _last_gps_yaw = state.gps_yaw;
                            // updating
                            state.gps_yaw = wrap_360((float)g_heading - (float)heading_offset);
                            state.gps_yaw_time_ms = now;
                            state.have_gps_yaw = true;
                            state.gps_yaw_configured = true;
                            _last_Heading_ms = now;
                            _have_gps_yaw = false;
                            if (!is_equal(state.gps_yaw,_last_gps_yaw)) {
                                // heading has changed since last GSOF-27 message
                                _last_yaw_changed_ms = now;
                            }
                        } else if (g_calculation_mode < 3) { // calcmode should require (status) persistence to validate the Heading value
                            _last_bad_yaw_calc = now;
                        }
                    }
                    break;

                // case _GPS_SENTENCE_PHD:
                //     if (_phd.msg_id == 12) {
                //         state.velocity.x = _phd.fields[0] * 0.01;
                //         state.velocity.y = _phd.fields[1] * 0.01;
                //         state.velocity.z = _phd.fields[2] * 0.01;
                //         state.have_vertical_velocity = true;
                //         _last_PHD_12_ms = now;
                //     } else if (_phd.msg_id == 26) {
                //         state.horizontal_accuracy = MAX(_phd.fields[0],_phd.fields[1]) * 0.001;
                //         state.have_horizontal_accuracy = true;
                //         state.vertical_accuracy = _phd.fields[2] * 0.001;
                //         state.have_vertical_accuracy = true;
                //         state.speed_accuracy = MAX(_phd.fields[3],_phd.fields[4]) * 0.001;
                //         state.have_speed_accuracy = true;
                //         _last_PHD_26_ms = now;
                //     }
                }
            } else {
                switch (_sentence_type) {
                case _GPS_SENTENCE_RMC:
                case _GPS_SENTENCE_GGA:
                    // Only these sentences give us information about
                    // fix status.
                    state.status = AP_GPS::NO_FIX;
                    break;
                case _GPS_SENTENCE_THS:
                    state.have_gps_yaw = false;
                    break;
                }
            }
            // see if we got a good message
            return _have_new_message();
        }
        // we got a bad message, ignore it
        return false;
    }

    // the first term determines the sentence type
    if (_term_number == 0) {
        /*
          special case for $PHD message
         */
     /* if (strcmp(_term, "PHD") == 0) {
            _sentence_type = _GPS_SENTENCE_PHD;
            return false;
        } */
        /*
          The first two letters of the NMEA term are the talker
          ID. The most common is 'GP' but there are a bunch of others
          that are valid. We accept any two characters here.
         */
        if (_term[0] < 'A' || _term[0] > 'Z' ||
            _term[1] < 'A' || _term[1] > 'Z') {
            _sentence_type = _GPS_SENTENCE_OTHER;
            return false;
        }
        const char *term_type = &_term[2];
        if (strcmp(term_type, "RMC") == 0) {
            _sentence_type = _GPS_SENTENCE_RMC;
        } else if (strcmp(term_type, "GGA") == 0) {
            _sentence_type = _GPS_SENTENCE_GGA;
        } else if (strcmp(term_type, "HDT") == 0) {
            _sentence_type = _GPS_SENTENCE_HDT;
            _gps_data_good = true;
        } else if (strcmp(term_type, "THS") == 0) {
            _sentence_type = _GPS_SENTENCE_THS;
        } else if (strcmp(term_type, "VTG") == 0) {
            _sentence_type = _GPS_SENTENCE_VTG;
            // VTG may not contain a data qualifier, presume the solution is good
            // unless it tells us otherwise.
            _gps_data_good = true;
        } else if (strcmp(term_type, "GST") == 0) {
            _gps_data_good = true;
            _sentence_type = _GPS_SENTENCE_GST;
            _have_error_info = 0;
        } else if (strcmp(term_type, "GNS") == 0) {
            _gps_data_good = true;
            _sentence_type = _GPS_SENTENCE_GNS;
        } else if (strcmp(term_type, "SHR") == 0) {
            _gps_data_good = true;
            _sentence_type = _GPS_SENTENCE_TYPE_SHR;
        } else if (strcmp(term_type, "XT") == 0) {
            _gps_data_good = true;
            have_k827_stations_info = true;
            _sentence_type = _GPS_SENTENCE_KSXT;
            vel_multiplier = 1000.0f / 3600.0f; // km/h to m/s
            if (!_serial_no_updated && !_model_no_updated) {
                snprintf(state.board_serial_num, sizeof(state.board_serial_num), "K827");
            }
        } else if (strcmp(term_type, "YBM") == 0) {
            ybm_enabled = true;
            _gps_data_good = true;
            _sentence_type = _GPS_SENTENCE_YBM;
            vel_multiplier = 1.0f;              // already in m/s
            if (!_serial_no_updated && !_model_no_updated) {
                snprintf(state.board_serial_num, sizeof(state.board_serial_num), "K827");
            }
        } else if (strcmp(term_type, "SRTS") == 0) {
            _gps_data_good = true;
            have_k827_stations_info = true;
            _sentence_type = _GPS_SENTENCE_SYSRTS;
            if (!_serial_no_updated && !_model_no_updated) {
                snprintf(state.board_serial_num, sizeof(state.board_serial_num), "K827");
            }
        } else if (strcmp(term_type, "STPOSA") == 0) {
            _gps_data_good = true;
            have_k827_raw_gnss_posinfo = true;            
            _sentence_type = _GPS_SENTENCE_BESTPOS;
        } else if (strcmp(term_type, "STVELA") == 0) {
            _gps_data_good = true;
            have_k827_raw_gnss_velinfo = true;
            _sentence_type = _GPS_SENTENCE_BESTVEL;
        } else {
            _sentence_type = _GPS_SENTENCE_OTHER;
        }
        return false;
    }

    // the first term determines the sentence type
    if (_term_number == 1 && _sentence_type == _GPS_SENTENCE_TYPE_SHR) {
        if (_term[0] < 'A' || _term[0] > 'Z') {
            _sentence_type = _GPS_SENTENCE_OTHER;
            return false;
        }
        const char *term_type = &_term[0];
        if (strcmp(term_type, "VEL") == 0) {
            _sentence_type = _GPS_SENTENCE_VEL;
            vel_multiplier = 1.0f;              // already in m/s
            if (!_serial_no_updated && !_model_no_updated) {
                snprintf(state.board_serial_num, sizeof(state.board_serial_num), "MBTwo");
            }
        } else if (strcmp(term_type, "PBN") == 0) {
            _sentence_type = _GPS_SENTENCE_PBN;
        } else {
            _sentence_type = _GPS_SENTENCE_OTHER;
        }
        return false;
    }

    // 32 = RMC, 64 = GGA, 96 = VTG, 128 = HDT, 160 = THS
    if (_sentence_type != _GPS_SENTENCE_OTHER && _term[0]) {
        switch (_sentence_type + _term_number) {
        // operational status
        //
        case _GPS_SENTENCE_RMC + 2: // validity (RMC)
            _gps_data_good = _term[0] == 'A';
            break;
        case _GPS_SENTENCE_GGA + 6: // Fix data (GGA)
            // _gps_data_good = _term[0] > '0';
            // modified for handling multiple digits (earlier, it could process only 1 digit)
            _new_quality_indicator = 0;
            for (uint8_t i = 0; i < _term_offset; i++) {
                _new_quality_indicator += ((_term[i] - '0') * pow(10, _term_offset-1 - i));
            }
            _gps_data_good = _new_quality_indicator > 0;
            break;
        case _GPS_SENTENCE_THS + 2: // validity (THS)
            _gps_data_good = _term[0] == 'A';
            break;
        case _GPS_SENTENCE_VTG + 9: // validity (VTG) (we may not see this field)
            _gps_data_good = _term[0] != 'N';
            break;
        case _GPS_SENTENCE_GGA + 7: // satellite count (GGA)
            _new_satellite_count = atol(_term);
            break;
        case _GPS_SENTENCE_GGA + 8: // HDOP (GGA)
            _new_hdop = (uint16_t)_parse_decimal_100(_term);
            break;
        case _GPS_SENTENCE_GGA + 14: // Station ID (GGA)
            gga_station_id = (uint16_t)atol(_term);
            break;

        // time and date
        //
        case _GPS_SENTENCE_RMC + 1: // Time (RMC)
        case _GPS_SENTENCE_GGA + 1: // Time (GGA)
            _new_time = _parse_decimal_100(_term);
            break;
        case _GPS_SENTENCE_RMC + 9: // Date (GPRMC)
            _new_date = atol(_term);
            break;

        // Board Serial no. and Antenna status
        //
        case _GPS_SENTENCE_YBM + 1: // K827 board Serial number
            _serial_no[0] = '\0'; // emptying the char arrays
            if (strlen(_term) > 0) {
                memcpy(_serial_no, _term, sizeof(_term));
            }
            break;

        // location
        //
        case _GPS_SENTENCE_RMC + 3: // Latitude
        case _GPS_SENTENCE_GGA + 2:
        case _GPS_SENTENCE_GNS + 2:
            _new_latitude = _parse_degrees();
            break;
        case _GPS_SENTENCE_RMC + 4: // N/S
        case _GPS_SENTENCE_GGA + 3:
        case _GPS_SENTENCE_GNS + 3:
            if (_term[0] == 'S')
                _new_latitude = -_new_latitude;
            break;
        case _GPS_SENTENCE_RMC + 5: // Longitude
        case _GPS_SENTENCE_GGA + 4:
        case _GPS_SENTENCE_GNS + 4:
            _new_longitude = _parse_degrees();
            break;
        case _GPS_SENTENCE_RMC + 6: // E/W
        case _GPS_SENTENCE_GGA + 5:
        case _GPS_SENTENCE_GNS + 5:
            if (_term[0] == 'W')
                _new_longitude = -_new_longitude;
            break;
        case _GPS_SENTENCE_GGA + 9: // Altitude (GPGGA)
        case _GPS_SENTENCE_GNS + 9: // Altitude (GPGNS)
            _new_altitude = _parse_decimal_100(_term);
            break;

        // course and speed
        //
        case _GPS_SENTENCE_RMC + 7: // Ground-Speed (GPRMC)
        case _GPS_SENTENCE_VTG + 5: // Ground-Speed (VTG)
            _new_speed = (_parse_decimal_100(_term) * 514) / 1000;       // knots-> m/sec, approximiates * 0.514
            break;
        case _GPS_SENTENCE_YBM + 11: // Ground-Speed (YBM)
            ybm_vel_ground = atof(_term);
            break;
        case _GPS_SENTENCE_HDT + 1: // Course (HDT)
        case _GPS_SENTENCE_THS + 1: // Course (THS)
        case _GPS_SENTENCE_YBM + 6: // Heading (YBM)
            _have_gps_yaw = sizeof(_term) > 0 ? true : false;
            if(_have_gps_yaw){
                _new_gps_yaw = _parse_decimal_100(_term);
            }
            break;
        case _GPS_SENTENCE_RMC + 8: // Course (GPRMC)
        case _GPS_SENTENCE_VTG + 1: // Course (VTG)
            _new_course = _parse_decimal_100(_term);
            break;

        // Antenna and other statuses from K827 GNSS
        //
        case _GPS_SENTENCE_KSXT + 10:   // Position quality
            position_quality = atol(_term);
            break;
        case _GPS_SENTENCE_KSXT + 11:   // Heading quality
            heading_quality = atol(_term);
            break;
        case _GPS_SENTENCE_KSXT + 12:   // Rover station solution satellites
            rover_solution_sats = atol(_term);
            break;
        case _GPS_SENTENCE_KSXT + 13:   // Base station solution satellites
            base_solution_sats = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 4:  // CPU utilization (%)
            cpu_utilization = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 5:  // CPU temperature (deg. Celsius)
            cpu_temperature = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 8:  // Base SNR quality (>80 is good)
        case _GPS_SENTENCE_KSXT + 20:
            base_snr_quality = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 13: // Rover SNR quality (>80 is good)
        case _GPS_SENTENCE_KSXT + 21:
            rover_snr_quality = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 7:  // Base SNR value (in dB)
            base_snr_value = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 9:  // Base Antenna status
            base_antenna_status = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 11: // Base station tracked satellites
            base_tracked_sats = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 12: // Rover SNR value (in dB)
            rover_snr_value = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 14: // Rover Antenna status
            rover_antenna_status = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 16: // Rover station tracked satellites
            rover_tracked_sats = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 25:  // INS/IMU initialization status (0 - Disabled, 1 - Enabled, 2 - Initialised, 3 - Calibrated)
            imu_status = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 26: // System time available
            sys_time_available = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 27: // VCXO crystal oscillator value
            vcxo_oscillator_value = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 28: // Rover obstruction rate
            rover_obstruction_percentage = atol(_term);
            break;
        case _GPS_SENTENCE_SYSRTS + 29: // Base obstruction rate
            base_obstruction_percentage = atol(_term);
            break;
        case _GPS_SENTENCE_YBM + 18:    // Satellites tracked
            ybm_sats_tracked = atol(_term);
            break;
        case _GPS_SENTENCE_YBM + 21:    // Baseline length (m)
            ybm_baseline_length = atof(_term);
            break;
        case _GPS_SENTENCE_YBM + 22:    // Satellites used
            ybm_sats_sol_used = atol(_term);
            break;

        // Speed NED components
        //
        case _GPS_SENTENCE_VEL + 4: // Easting Velocity
        case _GPS_SENTENCE_KSXT + 17:
        case _GPS_SENTENCE_YBM + 9:
            _have_gps_vel = sizeof(_term) > 0 ? true : false;
            if(_have_gps_vel){
                _vel_y = atof(_term) * vel_multiplier;
            }
            break;
        case _GPS_SENTENCE_VEL + 5: // Northin Velocity
        case _GPS_SENTENCE_KSXT + 18:
        case _GPS_SENTENCE_YBM + 8:
            _have_gps_vel = sizeof(_term) > 0 ? true : false;
            if(_have_gps_vel){
                _vel_x = atof(_term) * vel_multiplier;
            }
            break;
        case _GPS_SENTENCE_VEL + 6: // Up Velocity
        case _GPS_SENTENCE_KSXT + 19:
        case _GPS_SENTENCE_YBM + 10:  // Actually, YBM message contains Down velocity, but that is handled in the _term_complete() section
            _have_gps_vel = sizeof(_term) > 0 ? true : false;
            if(_have_gps_vel){
                _vel_z = -1*atof(_term) * vel_multiplier;
            }
            break;

        // Constellation and convergence status info
        //
        case _GPS_SENTENCE_GST + 5:
            _have_data = sizeof(_term) > 0 ? true : false;
            if(_have_data) {
                _have_error_info++;
                _heading_err = atof(_term);
            }
            break;
        case _GPS_SENTENCE_GST + 6:
            _have_data = sizeof(_term) > 0 ? true : false;
            if(_have_data) {
                _have_error_info++;
                _latitude_err = atof(_term);
            }
            break;
        case _GPS_SENTENCE_GST + 7:
            _have_data = sizeof(_term) > 0 ? true : false;
            if(_have_data) {
                _have_error_info++;
                _longitude_err = atof(_term);
            }
            break;
        case _GPS_SENTENCE_GST + 8:
            _have_data = sizeof(_term) > 0 ? true : false;
            if(_have_data) {
                _have_error_info++;
                _altitude_err = atof(_term);
            }
            break;
        case _GPS_SENTENCE_GNS + 6:
            _have_data = sizeof(_term) > 0 ? true : false;
            if(_have_data) {
                bool valid = false;

                // resetting data only after 5seconds (until then status from multiple satellites will be appended, rather than overwriting)
                if (now - _last_constellation_status_ms > 5000)
                    memcpy(_constellation_fix_status, _rst_fix_status, sizeof(_rst_fix_status));

                for (uint8_t i = 0; i < _term_offset; i++) {
                    int8_t val = -1;
                    switch(_term[i]) // Statuses are from Trimble GNS messages
                    {
                        case 'N': // No fix. Satellite system not used in position fix, or fix not valid
                            val = 0;
                            break;
                        case 'E': // Estimated (dead reckoning) mode
                            val = 1;
                            break;
                        case 'A': // Autonomous. Satellite system used in non-differential mode in position fix
                            val = 2;
                            break;
                        case 'D': // Differential (including all OmniSTAR services). Satellite system used in differential mode in position fix
                            val = 3;
                            break;
                        case 'P': // Precise. Satellite system used in precision mode. Precision mode is defined as: no deliberate degradation (such as Selective Availability) and higher resolution code (P-code) is used to compute position fix
                            val = 4;
                            break;
                        case 'R': // Real-Time Kinematic. Satellite system used in RTK mode with fixed integers
                            val = 5;
                            break;
                        case 'F': // Float RTK. Satellite system used in real-time kinematic mode with floating integers
                            val = 6;
                            break;                      
                    }
                    _constellation_fix_status[i] = val;
                    valid |= (val >= 0);
                }
                _have_constellation_fix_status = valid;
            }
            break;

     /* case _GPS_SENTENCE_PHD + 1: // PHD class
            _phd.msg_class = atol(_term);
            break;
        case _GPS_SENTENCE_PHD + 2: // PHD message
            _phd.msg_id = atol(_term);
            if (_phd.msg_class == 1 && (_phd.msg_id == 12 || _phd.msg_id == 26)) {
                // we only support $PHD messages 1/12 and 1/26
                _gps_data_good = true;
            }
            break;
        case _GPS_SENTENCE_PHD + 5: // PHD message, itow
            _phd.itow = strtoul(_term, nullptr, 10);
            break;
        case _GPS_SENTENCE_PHD + 6 ... _GPS_SENTENCE_PHD + 11: // PHD message, fields
            _phd.fields[_term_number-6] = atol(_term);
            break; */
        }
    }

    return false;
}

/*
  detect a NMEA GPS. Adds one byte, and returns true if the stream
  matches a NMEA string
 */
bool
AP_GPS_NMEA::_detect(struct NMEA_detect_state &state, uint8_t data)
{
	switch (state.step) {
	case 0:
		state.ck = 0;
		if ('$' == data) {
			state.step++;
		}
		break;
	case 1:
		if ('*' == data) {
			state.step++;
		} else {
			state.ck ^= data;
		}
		break;
	case 2:
		if (hexdigit(state.ck>>4) == data) {
			state.step++;
		} else {
			state.step = 0;
		}
		break;
	case 3:
		if (hexdigit(state.ck&0xF) == data) {
            state.step = 0;
			return true;
		}
		state.step = 0;
		break;
    }
    return false;
}

// decode function for GSOF for 64-bit unsigned integer data
void AP_GPS_NMEA::gsof_decode(uint8_t pos, uint8_t length, uint64_t &out)
{
    out = 0;
    for (uint8_t k = 0; k < length; k++) {
        out = (out << 8u) | Packet_message_bytes[pos+k];
    }
    return;
}

// decode function for GSOF for 8-bit unsigned integer data
void AP_GPS_NMEA::gsof_decode(uint8_t pos, uint8_t length, uint8_t &out)
{
    uint64_t uint_out = 0;
    gsof_decode(pos, length, uint_out);

    out = 0;
    if (length == 1) {
        out = (uint8_t)uint_out;
    }
    return;
}

// decode function for GSOF for 16-bit unsigned integer data
void AP_GPS_NMEA::gsof_decode(uint8_t pos, uint8_t length, uint16_t &out)
{
    uint64_t uint_out = 0;
    gsof_decode(pos, length, uint_out);

    out = 0;
    if (length == 2) {
        out = (uint16_t)uint_out;
    }
    return;
}

// decode function for GSOF for 8-bit signed integer data
void AP_GPS_NMEA::gsof_decode(uint8_t pos, uint8_t length, int8_t &out)
{
    uint64_t uint_out = 0;
    gsof_decode(pos, length, uint_out);

    out = 0;
    if (length == 1) {
        out = (int8_t)uint_out;
    }
    return;
}

// decode function for GSOF for 16-bit signed integer data
void AP_GPS_NMEA::gsof_decode(uint8_t pos, uint8_t length, int16_t &out)
{
    uint64_t uint_out = 0;
    gsof_decode(pos, length, uint_out);

    out = 0;
    if (length == 2) {
        out = (int16_t)uint_out;
    }
    return;
}

// decode function for GSOF for float data
void AP_GPS_NMEA::gsof_decode(uint8_t pos, uint8_t length, float &out)
{
    uint64_t uint_out = 0;
    gsof_decode(pos, length, uint_out);

    out = 0.0f;
    if (length == 4) {
        float temp = 0.0f;
        memcpy(&temp, &uint_out, sizeof(float));
        out = temp;
    } else if (length == 8) {
        double temp = 0.0f;
        memcpy(&temp, &uint_out, sizeof(double));
        out = (float)temp;
    }
    return;
}

// decode function for GSOF for double data
void AP_GPS_NMEA::gsof_decode(uint8_t pos, uint8_t length, double &out)
{
    uint64_t uint_out = 0;
    gsof_decode(pos, length, uint_out);

    out = 0.0f;
    if (length == 8) {
        double temp = 0.0f;
        memcpy(&temp, &uint_out, sizeof(double));
        out = temp;
    }
    return;
}

// Function to add elapsed days to the given date
void AP_GPS_NMEA::get_date_from(uint8_t &day, uint8_t &month, uint16_t &year, int elapsedDays) {
    while (elapsedDays > 0) {
        uint8_t daysInCurrentMonth = daysInMonth(month, year);
        if (elapsedDays + day <= daysInCurrentMonth) {
            day += elapsedDays;
            break;
        } else {
            elapsedDays -= (daysInCurrentMonth - day + 1);
            day = 1;
            if (month == 12) {
                month = 1;
                year++;
            } else {
                month++;
            }
        }
    }
}

// Function to get the number of days in a month for a given year
uint8_t AP_GPS_NMEA::daysInMonth(uint8_t month, uint16_t year) {
    switch(month) {
        case 1: case 3: case 5: case 7: case 8: case 10: case 12:
            return 31;
        case 4: case 6: case 9: case 11:
            return 30;
        case 2:
            return isLeapYear(year) ? 29 : 28;
        default:
            return 0;
    }
}

// Function to check if a year is a leap year
bool AP_GPS_NMEA::isLeapYear(int year) {
    return (year % 4 == 0 && year % 100 != 0) || (year % 400 == 0);
}

// GPS - Baro Alt fallback logic processing
void AP_GPS_NMEA::gps_baro_fallback_process(uint32_t now, int32_t new_altitude, int32_t new_latitude, int32_t prev_lat, int32_t new_longitude, int32_t prev_lng)
{
    // ========== COMPREHENSIVE STATE RESET WHEN NOT ALLOWED ==========
    if (!gps_baro_fallback.allowed) {
        gps_baro_fallback.in_fallback = false;
        gps_baro_fallback.exit_condition_active = false;
        gps_baro_fallback.guided_mode_switched = false;
        gps_baro_fallback.failsafe_mode_triggered = false;
        gps_baro_fallback.pos_glitch_detected = false;
        gps_baro_fallback.should_restore_mode = false;
        gps_baro_fallback.offset_sample_count = 0;
        gps_baro_fallback.offset_sample_index = 0;
        state.location.delta_alt = 0;
        gps_baro_fallback.detected_pos_change_rate = 0.0f;
        gps_baro_fallback.detected_alt_change_rate = 0.0f;
        gps_baro_fallback.smoothed_rate_difference = 0.0f;
        gps_baro_fallback.condition_inactive_wait_counter = 0;
        gps_baro_fallback.recovered_from_fallback = false;
        gps_baro_fallback.in_recovery_validation = false;
        gps_baro_fallback.recovery_validation_start_ms = 0;
        gps_baro_fallback.in_recovery_wait = false;
        gps_baro_fallback.recovery_wait_start_ms = 0;
        gps_baro_fallback.glitch_type = GLITCH_NONE;
        gps_baro_fallback.fallback_alt_gps_offset_min = 0;
        gps_baro_fallback.fallback_alt_gps_offset_avg = 0;
        gps_baro_fallback.fallback_alt_gps_offset_max = 0;
        gps_baro_fallback.fallback_alt_gps_offset_counter = 0;
        gps_baro_fallback.should_reset_ekf = true;
        gps_baro_fallback.baro_gps_offset = new_altitude - gps_baro_fallback.baro_alt_cm; // Initialize offset with current GPS altitude
        gps_baro_fallback.prev_altitude = new_altitude;
        return;
    }

    // fallback_mode = 0: Skip fallback logic
    if (gps_baro_fallback.fallback_mode == 0) {
        return;
    }

    // Fallback variables setup:
    uint32_t time_diff_ms = (gps_baro_fallback.last_updated_gps_at_ms > 0) ? (now - gps_baro_fallback.last_updated_gps_at_ms) : 0;

    // // Initialize smoothing on first run
    // if (!gps_baro_fallback.baro_smoothing_initialized) {
    //     gps_baro_fallback.smoothed_baro_alt_cm = gps_baro_fallback.baro_alt_cm;
    //     gps_baro_fallback.prev_smoothed_baro_alt_cm = gps_baro_fallback.baro_alt_cm;
    //     gps_baro_fallback.baro_smoothing_initialized = true;
    // }

    // // Apply exponential smoothing to baro altitude
    // gps_baro_fallback.smoothed_baro_alt_cm = (int32_t)(gps_baro_fallback.filt_alpha * gps_baro_fallback.baro_alt_cm + 
    //                                                     (1.0f - gps_baro_fallback.filt_alpha) * gps_baro_fallback.smoothed_baro_alt_cm);

    // Check for re-entry debounce for new glitch detection
    bool debounce_active = false;
    if (gps_baro_fallback.last_exit_ms > 0 && (now - gps_baro_fallback.last_exit_ms) < gps_baro_fallback.reentry_debounce_ms) {
        debounce_active = true;
    }

    int32_t current_offset = new_altitude - gps_baro_fallback.baro_alt_cm;
    // Calculate offset between GPS and Baro (when valid: Always update offset with recent data and when not in fallback)
    if (!gps_baro_fallback.in_fallback && (gps_baro_fallback.offset_sample_index < GPS_BARO_OFFSET_SAMPLES) && 
        (time_diff_ms > 0 && time_diff_ms <= 500)) {       
        // Store in circular buffer
        gps_baro_fallback.offset_samples[gps_baro_fallback.offset_sample_index] = current_offset;
        gps_baro_fallback.offset_sample_index = (gps_baro_fallback.offset_sample_index + 1) % GPS_BARO_OFFSET_SAMPLES;
        
        if (gps_baro_fallback.offset_sample_count < GPS_BARO_OFFSET_SAMPLES) {
            gps_baro_fallback.offset_sample_count++;
        }
        
        // Calculate average offset
        if (gps_baro_fallback.offset_sample_count > 0) {
            int64_t sum = 0;
            for (uint8_t i = 0; i < gps_baro_fallback.offset_sample_count; i++) {
                sum += gps_baro_fallback.offset_samples[i];
            }
            gps_baro_fallback.baro_gps_offset = (int32_t)(sum / gps_baro_fallback.offset_sample_count);
        }

        // reset vars required for exit criteria check
        gps_baro_fallback.fallback_alt_gps_offset_min = 0;
        gps_baro_fallback.fallback_alt_gps_offset_avg = 0;
        gps_baro_fallback.fallback_alt_gps_offset_max = 0;
        gps_baro_fallback.fallback_alt_gps_offset_counter = 0;

    } else if (gps_baro_fallback.in_fallback) {
        if (gps_baro_fallback.offset_sample_count == 0) {
            gps_baro_fallback.baro_gps_offset = gps_baro_fallback.prev_altitude - gps_baro_fallback.baro_alt_cm;
            gps_baro_fallback.fallback_alt = gps_baro_fallback.baro_alt_cm + gps_baro_fallback.baro_gps_offset;
        }

        // getting average value of offset during fallback for ~10 seconds
        int32_t min = gps_baro_fallback.fallback_alt_gps_offset_min;
        int32_t avg = gps_baro_fallback.fallback_alt_gps_offset_avg;
        int32_t max = gps_baro_fallback.fallback_alt_gps_offset_max;
        uint8_t k = gps_baro_fallback.fallback_alt_gps_offset_counter;

        avg = (k * avg + current_offset) / (k + 1);
        if (k == 0) {
            min = avg;
            max = avg;
        } else {
            if (avg < min) {
                min = avg;
            } else if (avg > max) {
                max = avg;
            }
        }
        k = (k + 1) % 255; // Always increment counter (counts till 255 = ~25 seconds, then resets)

        gps_baro_fallback.fallback_alt_gps_offset_min = min;
        gps_baro_fallback.fallback_alt_gps_offset_avg = avg;
        gps_baro_fallback.fallback_alt_gps_offset_max = max;
        gps_baro_fallback.fallback_alt_gps_offset_counter = k;
    }

    // Calculate altitude-rate difference for recovery checks (always run)
    if (time_diff_ms > 50 && time_diff_ms <= 500) {
        int32_t baro_diff_cm = gps_baro_fallback.smoothed_baro_alt_cm - gps_baro_fallback.prev_smoothed_baro_alt_cm;
        float baro_rate = (float)baro_diff_cm * 1000.0f / (float)time_diff_ms;
        
        int32_t gps_diff_cm = new_altitude - gps_baro_fallback.prev_altitude;
        float gps_rate = (float)gps_diff_cm * 1000.0f / (float)time_diff_ms;

        float baro_alpha = gps_baro_fallback.filt_alpha * 0.5f;
        if (now - gps_baro_fallback.fallback_start_ms <= 500) {
            baro_alpha = gps_baro_fallback.filt_alpha * 2;
        }
        baro_alpha = constrain_float(baro_alpha, 0.1f, 0.9f);

        float current_rate_diff = gps_rate - baro_rate;
        gps_baro_fallback.smoothed_rate_difference = baro_alpha * current_rate_diff + (1 - baro_alpha) * gps_baro_fallback.smoothed_rate_difference;
    }

    // Position glitch detection - runs regardless of fallback state
    if (!gps_baro_fallback.pos_glitch_detected) {
        if (!debounce_active && time_diff_ms > 50 && time_diff_ms <= 500) {
            // Calculate position change rate
            float pos_change_cm = distance_m(new_latitude, prev_lat, new_longitude, prev_lng) * 100.0f;
            gps_baro_fallback.detected_pos_change_rate = pos_change_cm * 1000.0f / (float)time_diff_ms;
            
            if (fabsf(gps_baro_fallback.detected_pos_change_rate) > gps_baro_fallback.allowed_pos_change_cm_per_sec) {
                // Position glitch detected
                gps_baro_fallback.glitch_type = GLITCH_POSITION;
                gps_baro_fallback.pos_glitch_detected = true;               
                
                // Clear altitude recovery states when switching to position glitch
                gps_baro_fallback.exit_condition_active = false;
                gps_baro_fallback.exit_condition_start_ms = 0;
                gps_baro_fallback.condition_inactive_wait_counter = 0;
                
                // Switch to ALTHOLD if not already
                if (gps_baro_fallback.current_flight_mode != ALTHOLD_MODE) {                   
                    uint8_t mode_to_set = ALTHOLD_MODE;
                    uint8_t reason = GPS_GLITCH_REASON;
                    bool spray_status = false;

                    if (set_mode(mode_to_set, reason, spray_status)) {
                        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "GPS Pos fail (%.1fm/s), triggering Emergency", gps_baro_fallback.detected_pos_change_rate / 100.0f);
                        gcs().send_error_code("0x3602", "GPS Pos fail (%.1fm/s), triggering Emergency", gps_baro_fallback.detected_pos_change_rate / 100.0f);
                    }
                } else {
                    // Already in ALTHOLD
                    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "GPS Pos fail (%.1fm/s), stay in Emergency", gps_baro_fallback.detected_pos_change_rate / 100.0f);
                    gcs().send_error_code("0x3603", "GPS Pos fail (%.1fm/s), stay in Emergency", gps_baro_fallback.detected_pos_change_rate / 100.0f);
                }
                
                // Enter fallback mode
                if (!gps_baro_fallback.in_fallback) {
                    gps_baro_fallback.fallback_alt = gps_baro_fallback.baro_alt_cm + gps_baro_fallback.baro_gps_offset;
                    gps_baro_fallback.in_fallback = true;
                }

                // Mode 1: Recovery enabled
                // Mode 2: Recovery disabled (permanent ALTHOLD)
                gps_baro_fallback.should_restore_mode = (gps_baro_fallback.fallback_mode == 1);
                gps_baro_fallback.previous_flight_mode = GUIDED_MODE; // always recover to GUIDED mode

                // Reset fallback states when a position-glitch is detected, even if a altitude-glitch happened before
                // so that recovery starts afresh
                gps_baro_fallback.failsafe_mode_triggered = true;  // Set failsafe flag
                gps_baro_fallback.guided_mode_switched = true;
                gps_baro_fallback.fallback_start_ms = now;
                gps_baro_fallback.fallback_entry_count++;

                gps_baro_fallback.in_recovery_validation = false;
                gps_baro_fallback.recovery_validation_start_ms = 0;
                gps_baro_fallback.in_recovery_wait = false;
                gps_baro_fallback.recovered_from_fallback = false;
            }
        }
    }

    // Altitude Glitch detection - when not in fallback already
    if (!gps_baro_fallback.in_fallback) {
        // Calculate altitude change rate
        if (!debounce_active && time_diff_ms > 50 && time_diff_ms <= 500) {
            int32_t alt_diff_cm = new_altitude - gps_baro_fallback.prev_altitude;
            gps_baro_fallback.detected_alt_change_rate = (float)alt_diff_cm * 1000.0f / (float)time_diff_ms;
            
            if (fabsf(gps_baro_fallback.detected_alt_change_rate) > gps_baro_fallback.allowed_alt_change_cm_per_sec) {
                // Handle fallback re-entry after recovery
                if (gps_baro_fallback.recovered_from_fallback) {
                    // Incorporate the persistent delta_alt into the offset calculation
                    gps_baro_fallback.baro_gps_offset -= state.location.delta_alt;
                    state.location.delta_alt = 0;  // Reset delta
                    gps_baro_fallback.fallback_alt = gps_baro_fallback.baro_alt_cm + gps_baro_fallback.baro_gps_offset;
                }

                gps_baro_fallback.glitch_type = GLITCH_ALTITUDE;
                gps_baro_fallback.pos_glitch_detected = false;
                
                // Enter fallback mode
                gps_baro_fallback.fallback_alt = gps_baro_fallback.baro_alt_cm + gps_baro_fallback.baro_gps_offset;
                gps_baro_fallback.in_fallback = true;
                gps_baro_fallback.fallback_start_ms = now;
                gps_baro_fallback.failsafe_mode_triggered = false;
                gps_baro_fallback.fallback_entry_count++;

                gps_baro_fallback.exit_condition_active = false;
                gps_baro_fallback.exit_condition_start_ms = 0;

                gps_baro_fallback.in_recovery_validation = false;
                gps_baro_fallback.recovery_validation_start_ms = 0;
                gps_baro_fallback.in_recovery_wait = false;
                gps_baro_fallback.recovered_from_fallback = false;
                gps_baro_fallback.condition_inactive_wait_counter = 0;

                gps_baro_fallback.guided_mode_switched = (gps_baro_fallback.guided_mode_delay_ms > 1) ? false : true;

                // Record mode to restore
                if (gps_baro_fallback.current_flight_mode != ALTHOLD_MODE) {
                    gps_baro_fallback.previous_flight_mode = gps_baro_fallback.current_flight_mode;
                    gps_baro_fallback.should_restore_mode = true;
                } else {
                    // Already in ALTHOLD, restoration not required
                    gps_baro_fallback.should_restore_mode = false;
                    gps_baro_fallback.previous_flight_mode = ALTHOLD_MODE;                 
                }

                // No mode change for altitude-only glitch
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS Alt fail (%.1fm/s), BARO fallback", gps_baro_fallback.detected_alt_change_rate / 100.0f);
                gcs().send_error_code("0x1609", "GPS Alt fail (%.1fm/s), BARO fallback", gps_baro_fallback.detected_alt_change_rate / 100.0f);
            }
        }
        
    } else { // in fallback
        
        // Calculate fallback altitude
        gps_baro_fallback.fallback_alt = gps_baro_fallback.baro_alt_cm + gps_baro_fallback.baro_gps_offset;

                
        // ========== TWO RECOVERY PATHS ==========================================================
        // ===== PATH 1: POSITION GLITCH - 30s VALIDATION + 5s WAIT (IN FALLBACK MODE 1 ONLY) =====
        // ===== PATH 2: ALTITUDE GLITCH - THRESHOLD + PERSISTENCE (SILENT RECOVERY) ==============


        // PATH 1: POSITION GLITCH recovery (disabled as of now) !?
        if (false && gps_baro_fallback.glitch_type == GLITCH_POSITION && gps_baro_fallback.fallback_mode == 1 && gps_baro_fallback.should_reset_ekf) {

            // Check if should start validation
            if (!gps_baro_fallback.in_recovery_validation && !gps_baro_fallback.in_recovery_wait) {
                if (gps.validate_gps_recovery(state.instance)) {
                    gps_baro_fallback.in_recovery_validation = true;
                    gps_baro_fallback.recovery_validation_start_ms = now;
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS Pos fail: Recovery validation started");
                }
            }
            
            // Monitor validation period
            if (gps_baro_fallback.in_recovery_validation && !gps_baro_fallback.in_recovery_wait) {
                uint32_t validation_duration = now - gps_baro_fallback.recovery_validation_start_ms;
                
                // Re-validate continuously during 30 seconds
                if (!gps.validate_gps_recovery(state.instance)) {
                    // Failed validation - restart
                    gps_baro_fallback.in_recovery_validation = false;
                    gps_baro_fallback.recovery_validation_start_ms = 0;
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS Pos fail: Recovery validation failed, restarting");
                } else if (validation_duration >= 30000) {
                    // VALIDATION PASSED FOR 30 SECONDS - Start 5s wait but stay in fallback
                    gps_baro_fallback.in_recovery_validation = false;
                    gps_baro_fallback.in_recovery_wait = true;
                    gps_baro_fallback.recovery_wait_start_ms = now;
                    
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS Pos fail: Validation passed, starting recovery");
                    
                    // RECOVERY SEQUENCE START
                    if (gps_baro_fallback.current_flight_mode == ALTHOLD_MODE) {
                        // TODO: Reset EKF with current GPS data
                         // wont resetHeightDatum & state.location below have the delta_alt corrected alt which will result in resetting the EKF with incorrect value!?
                        // Example: AP::ahrs().resetHeightDatum();
                        // Example: AP::ahrs().setOrigin(state.location);
                        
                        // TODO: Reset z-controller altitude target
                        // Example: copter->pos_control->set_alt_target_from_climb_rate(0, false, true);
                        
                        // Clear delta_alt and mark recovery
                        state.location.delta_alt = 0;
                        gps_baro_fallback.recovered_from_fallback = true; // need to review this state variables effect of true for Pos glitch recovery !?
                        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS Pos fail: EKF reset complete, waiting 5s");
                    } else { // Unexpected mode, abort recovery
                        gps_baro_fallback.in_recovery_wait = false;
                        gps_baro_fallback.in_recovery_validation = false;
                        gps_baro_fallback.recovery_wait_start_ms = 0;
                        gps_baro_fallback.should_reset_ekf = false;
                        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GPS Pos fail: Unexpected mode, aborting recovery");
                    }
                }
            }
            
            // CHECK 5-SECOND WAIT (Still in fallback, with GPS validation)
            if (gps_baro_fallback.in_recovery_wait) {

                // Continue GPS validation during wait period
                if (!gps.validate_gps_recovery(state.instance)) {
                    // GPS validation failed during wait - abort recovery
                    gps_baro_fallback.in_recovery_wait = false;
                    gps_baro_fallback.recovery_wait_start_ms = 0;
                    gps_baro_fallback.recovered_from_fallback = false;
                    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GPS Pos fail: Validation failed during wait, aborting recovery");
                } else if ((now - gps_baro_fallback.recovery_wait_start_ms) >= 5000) {
                    gps_baro_fallback.in_fallback = false;
                    
                    // force GUIDED mode with spray_status = false
                    uint8_t mode_to_set = GUIDED_MODE;
                    uint8_t reason = GPS_Z_GLITCH_RECOVERY_REASON;
                    bool spray_status = false;
                    
                    if (set_mode(mode_to_set, reason, spray_status)) {
                        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS Pos fail: GUIDED mode set, recovery complete");
                    }
                    
                    // Clear all recovery flags
                    gps_baro_fallback.in_recovery_wait = false;
                    gps_baro_fallback.should_restore_mode = false;
                    gps_baro_fallback.guided_mode_switched = false;
                    gps_baro_fallback.glitch_type = GLITCH_NONE;
                    gps_baro_fallback.pos_glitch_detected = false;
                    gps_baro_fallback.recovered_from_fallback = false;
                    gps_baro_fallback.last_exit_ms = now;
                }
            }
        }

        // PATH 2: ALTITUDE GLITCH recovery
        else if (gps_baro_fallback.glitch_type == GLITCH_ALTITUDE) {
            
            // Check exit condition (GPS altitude recovery)
            if ((gps_baro_fallback.fallback_alt_gps_offset_counter >= 100) && 
                (abs(gps_baro_fallback.fallback_alt_gps_offset_avg - gps_baro_fallback.fallback_alt_gps_offset_min) <= gps_baro_fallback.exit_alt_diff_threshold_cm / 2) &&
                (abs(gps_baro_fallback.fallback_alt_gps_offset_avg - gps_baro_fallback.fallback_alt_gps_offset_max) <= gps_baro_fallback.exit_alt_diff_threshold_cm / 2)) {

                // Exit condition is met - validate rate during persistence
                gps_baro_fallback.condition_inactive_wait_counter = 0;
                
                if (!gps_baro_fallback.exit_condition_active) {
                    // First time condition is met - start persistence timer
                    gps_baro_fallback.exit_condition_active = true;
                    gps_baro_fallback.exit_condition_start_ms = now;
                } else {
                    // During persistence check - validate GPS rate is also stable
                    bool rate_validation_passed = true;
                    // do rate_validation_passed check only if max_rate_diff_exit_cm_per_sec > 0
                    if ((gps_baro_fallback.max_rate_diff_exit_cm_per_sec != 0) && (time_diff_ms > 50 && time_diff_ms <= 500)) {
                        if (fabsf(gps_baro_fallback.smoothed_rate_difference) > gps_baro_fallback.max_rate_diff_exit_cm_per_sec) {
                            rate_validation_passed = false;
                        }
                    }

                    if (!rate_validation_passed) {
                        // Rate validation failed - reset persistence timer
                        gps_baro_fallback.exit_condition_active = false;
                        gps_baro_fallback.exit_condition_start_ms = 0;
                    } else {
                        // Check if condition has persisted long enough with stable rate
                        if ((now - gps_baro_fallback.exit_condition_start_ms) >= gps_baro_fallback.exit_persistence_ms) {
                            // Exit condition has persisted with stable rate - exit fallback mode silently
                            gps_baro_fallback.in_fallback = false;
                            gps_baro_fallback.exit_condition_active = false;
                            gps_baro_fallback.exit_condition_start_ms = 0;
                            gps_baro_fallback.fallback_start_ms = 0;
                            gps_baro_fallback.last_exit_ms = now;
                            
                            // Retain delta_alt for smooth transition
                            gps_baro_fallback.recovered_from_fallback = true;
                            gps_baro_fallback.glitch_type = GLITCH_NONE;
                            
                            // Restore mode if in GUIDED and not timed out
                            if (gps_baro_fallback.should_restore_mode && gps_baro_fallback.guided_mode_switched && 
                                !gps_baro_fallback.failsafe_mode_triggered && (gps_baro_fallback.current_flight_mode == GUIDED_MODE)) {
                                
                                // Recovery happened before timeout - restore previous mode
                                set_mode((uint8_t)gps_baro_fallback.previous_flight_mode, (uint8_t)GPS_Z_GLITCH_RECOVERY_REASON, false);
                                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS Alt recovered, continuing");
                                gcs().send_error_code("0x1607", "GPS Alt recovered, continuing");
                                gps_baro_fallback.should_restore_mode = false;
                            } else {
                                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS Alt recovered, exiting fallback");
                                gcs().send_error_code("0x1608", "GPS Alt recovered, exiting fallback");
                            }
                        }
                    }
                }
            } else {
                // Exit condition is NOT met - reset persistence timer if it was active
                if (gps_baro_fallback.exit_condition_active) {
                    gps_baro_fallback.condition_inactive_wait_counter++;

                    // wait for 3 samples before resetting the counter (to prevent minor glitches from restting the whole counter)
                    if (gps_baro_fallback.condition_inactive_wait_counter >= 3) {
                        gps_baro_fallback.exit_condition_active = false;
                        gps_baro_fallback.exit_condition_start_ms = 0;
                        gps_baro_fallback.condition_inactive_wait_counter = 0;
                    }
                }
            }
        }
    }
    
    // ========== FOR ALTITUDE GLITCH: CHECK CONDITIONS AND SWITCH TO ALTHOLD/GUIDED MODE ==========
    // Controlled by alt_recovery_max_wait_ms parameter (if > 0) for ALTHOLD and by guided_mode_delay_ms parameter (if > 0) for GUIDED
    // if recovery happens within this time, then have to cancel this whole thing !?
    if (gps_baro_fallback.glitch_type == GLITCH_ALTITUDE && (!gps_baro_fallback.failsafe_mode_triggered || !gps_baro_fallback.guided_mode_switched)) {
        uint32_t fallback_duration_ms = now - gps_baro_fallback.fallback_start_ms;

        // when not in ALTHOLD mode during Alt glitch, check whether any mode change happened (by Pilot)
        if (gps_baro_fallback.should_restore_mode) {
            if (gps_baro_fallback.current_flight_mode != gps_baro_fallback.previous_flight_mode) {
                // previous_flight_mode has the flight mode recorded when glitch happened, 
                // so if current_flight_mode does not match with that then do not restore or switch to any failure fallback modes
                if (gps_baro_fallback.current_flight_mode != GUIDED_MODE || !gps_baro_fallback.guided_mode_switched) {
                    // to avoid mode restoration cancellation due to GUIDED mode switch caused by guided_mode_delay_ms parameter setup > 0
                    gps_baro_fallback.guided_mode_switched = true;
                    gps_baro_fallback.failsafe_mode_triggered = true;
                    gps_baro_fallback.should_restore_mode = false;
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS Alt fail: mode change detected, canceling mode switch and restoration");
                    gcs().send_error_code("0x160A", "GPS Alt fail: mode change detected, canceling mode switch and restoration");
                }
            }
        }

        // Prioritizing ALTHOLD switch over GUIDED mode switch
        if (!gps_baro_fallback.failsafe_mode_triggered && (gps_baro_fallback.alt_recovery_max_wait_ms > 1) && 
            (fallback_duration_ms >= gps_baro_fallback.alt_recovery_max_wait_ms)) {
            gps_baro_fallback.guided_mode_switched = true;
            gps_baro_fallback.failsafe_mode_triggered = true;
            gps_baro_fallback.should_restore_mode = false;  // Cancel mode restoration on timeout

            if (gps_baro_fallback.current_flight_mode != ALTHOLD_MODE) {
                // Trigger ALTHOLD mode               
                uint8_t mode_to_set = ALTHOLD_MODE;
                uint8_t reason = GPS_Z_GLITCH_REASON;
                bool spray_status = false;
                
                if (set_mode(mode_to_set, reason, spray_status)) {
                    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "GPS Alt recovery timeout, triggering Emergency");
                    gcs().send_error_code("0x3604", "GPS Alt recovery timeout, triggering Emergency");
                }
            } else {
                // Already in ALTHOLD
                GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "GPS Alt fail, stay in Emergency");
                gcs().send_error_code("0x3605", "GPS Alt fail, stay in Emergency");
            }
        }

        if (!gps_baro_fallback.guided_mode_switched && (gps_baro_fallback.guided_mode_delay_ms > 1) && 
            (fallback_duration_ms >= gps_baro_fallback.guided_mode_delay_ms) && !gps_baro_fallback.exit_condition_active) {
            gps_baro_fallback.guided_mode_switched = true;

            if (gps_baro_fallback.current_flight_mode != GUIDED_MODE) {
                // Trigger GUIDED mode
                uint8_t mode_to_set = GUIDED_MODE;
                uint8_t reason = GPS_Z_GLITCH_REASON;
                bool spray_status = false;
                
                if (set_mode(mode_to_set, reason, spray_status)) {
                    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GPS Alt stand by: switching to GUIDED");
                    gcs().send_error_code("0x1606", "GPS Alt stand by: switching to GUIDED");
                }
            }
        }
    }

    // Apply altitude correction using delta_alt (instead of modifying new_altitude)
    if (gps_baro_fallback.in_fallback) {
        // Adjust delta so final result uses fallback altitude
        state.location.delta_alt = new_altitude - gps_baro_fallback.fallback_alt;
    } else if (gps_baro_fallback.recovered_from_fallback) {
        // retain the the delta_alt between new_altitude & gps_baro_fallback.fallback_alt at the time of recovery
    } else {
        // Reset delta_alt when not in fallback
        state.location.delta_alt = 0;
    }

    // Update derived logging parameters
    bool in_debounce = debounce_active && !gps_baro_fallback.in_fallback;
    
    gps_baro_fallback.fallback_status = (gps_baro_fallback.in_fallback << 0) |                  // Bit 0: In fallback
                                        (gps_baro_fallback.pos_glitch_detected << 1) |          // Bit 1: Position glitch detected
                                        (gps_baro_fallback.exit_condition_active << 2) |        // Bit 2: Exit condition is active
                                        (gps_baro_fallback.guided_mode_switched << 3) |         // Bit 3: Switched to Guided mode
                                        (gps_baro_fallback.failsafe_mode_triggered << 4) |      // Bit 4: Switched to AltHold mode
                                        (gps_baro_fallback.recovered_from_fallback << 5) |      // Bit 5: Recovered from fallback
                                        (in_debounce << 6) |                                    // Bit 6: Debounce active
                                        (gps_baro_fallback.in_recovery_validation << 7);        // Bit 7: In recovery validation
    
    gps_baro_fallback.fallback_duration = gps_baro_fallback.in_fallback ? 
                                            (now - gps_baro_fallback.fallback_start_ms) : 0;

    gps_baro_fallback.exit_duration = gps_baro_fallback.exit_condition_active ? 
                                        (now - gps_baro_fallback.exit_condition_start_ms) : 0;

    // Log the difference between original GPS and fallback altitude (using original new_altitude)
    gps_baro_fallback.alt_diff = gps_baro_fallback.in_fallback ? 
                                    (new_altitude - gps_baro_fallback.fallback_alt) : 0;

    // update values required for next iteration
    gps_baro_fallback.prev_smoothed_baro_alt_cm = gps_baro_fallback.smoothed_baro_alt_cm;
    gps_baro_fallback.prev_altitude = new_altitude;
    gps_baro_fallback.last_updated_gps_at_ms = now;
}

bool AP_GPS_NMEA::set_mode(uint8_t mode, uint8_t reason, bool spray_status) {
    if ((mode < ALTHOLD_MODE) || (mode > LOITER_MODE)) {
        mode = ALTHOLD_MODE;
    }
    mode_changed = false;
    mode_change_requested = true;

    change_mode_to = mode;
    mode_reason = reason;
    spray_on_off = spray_status;
    
    return true;  // Always succeeds in requesting mode change
}

float AP_GPS_NMEA::distance_m(int32_t _lat1, int32_t _lat2, int32_t _lon1, int32_t _lon2) {
    const double R = 6371.0; // Earth's radius in km
    
    double lat1 = (double)_lat1 / 1e7;
    double lat2 = (double)_lat2 / 1e7;
    double lon1 = (double)_lon1 / 1e7;
    double lon2 = (double)_lon2 / 1e7;

    // Convert to radians
    double lat1_rad = lat1 * M_PI / 180.0;
    double lat2_rad = lat2 * M_PI / 180.0;
    double dlon_rad = (lon2 - lon1) * M_PI / 180.0;
    double dlat_rad = (lat2 - lat1) * M_PI / 180.0;
    
    // Simple approximation
    double x = dlon_rad * cos((lat1_rad + lat2_rad) / 2.0);
    double y = dlat_rad;
    
    return R * sqrt(x * x + y * y) * 1000;
}