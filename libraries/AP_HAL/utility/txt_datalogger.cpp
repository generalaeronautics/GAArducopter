// Copyright (C) 2024 General Aeronautics Pvt. Ltd.
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <GCS_MAVLink/GCS_MAVLink.h>
#include <GCS_MAVLink/GCS.h>
#include "txt_datalogger.h"
#include <stdio.h>
#include <type_traits>

extern const AP_HAL::HAL& hal;

#define FUNCTOR_BIND_MEMBER_LOC(func, rettype, ...) \
    Functor<rettype, ## __VA_ARGS__>::bind<std::remove_reference<decltype(*this)>::type, func>(this)


int TXTLogger::create_thread(uint16_t txtlog_id, uint16_t log_rate_ms, char* name) {
    if (txtlog_id > 9) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Textlogger_id %u changed to 0", txtlog_id);
        txtlog_id = 0;
    }
    if (asprintf(&tname, "txtlog_%02u", txtlog_id) > 0 && !thread_alive) {
        hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER_LOC(&TXTLogger::logging_loop, void), tname, 2224, AP_HAL::Scheduler::PRIORITY_IO, 0);
        log_interval_ms = log_rate_ms;
        logger_id = txtlog_id;
        if (asprintf(&log_metadata, "%s", name)) { /* do nothing */ };
        thread_alive = true;
        return 1;
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Could not create logger thread - txtlog_%02u", txtlog_id);
    }
    return 0;
}

void TXTLogger::write_buf(const uint8_t *data, uint32_t len) {
    if (thread_alive) {
        buf.write(data, len);
    }
}

// logging loop, needs to be static to allow for re-alloc of GPS backends
void TXTLogger::logging_loop(void)
{
    _log_dir = AP::logger().get_log_directory(0);

    while (thread_alive) {
        hal.scheduler->delay(log_interval_ms);
        static uint32_t lognum;
        static uint8_t printed = 0;
        static uint32_t armed_time = 0;
        AP_Motors *motors = AP_Motors::get_singleton();

        uint32_t time_now = AP_HAL::millis();
        if (motors->armed() && armed_time == 0) {
            armed_time = time_now;
        }

        bool clear_armed_print = printed == 2 && !motors->armed();
        bool three_seconds_past_arming = (armed_time != 0) && ((time_now - armed_time)/1e3 > 3);
        bool armed_print = (printed == 0 || printed == 1) && motors->armed() && three_seconds_past_arming;

        if (clear_armed_print) {
            printed = 1; 
            armed_time = 0;
        }

        if ((time_now >= 20000 && printed == 0) || armed_print) { // print once 20s after boot-up and later, print every time the vehicle is armed
            if (logging_fd != -1) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s%u: txtlogger logging in %s", log_metadata, logger_id, raw_log_name);
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s%u: txtlogger disabled", log_metadata, logger_id);
            }
            printed = armed_print ? 2 : 1;
        }
        
        if (logging_fd == -1) {
            char fname[] = "tlgN_XXXXX_raw.log";
            char *fnamepath = {};
            bool append_ok = false;
            fname[3] = '0' + logger_id;
            if (lognum == 0) {
                for (lognum=1; lognum<100000; lognum++) {
                    struct stat st;
                    hal.util->snprintf(&fname[5], 14, "%05u_raw.log", lognum);
                    if (_log_dir != nullptr) {
                        append_ok = asprintf(&fnamepath, "%s/%s", _log_dir, fname) == -1 ? false : true;
                    } else {
                        append_ok = false;
                    }
                    fnamepath = append_ok ? fnamepath : fname;
                    if (AP::FS().stat(fnamepath, &st) != 0) {
                        char *tmp = nullptr;
                        raw_log_name = (asprintf(&tmp, "%s", fname) != -1) ? (char*)tmp : (char*)"--";
                        break;
                    }
                }
            }

            logging_fd = AP::FS().open(fnamepath, O_WRONLY|O_CREAT|O_APPEND);
        }
        if (logging_fd != -1) {
            uint32_t n = 0;
            const uint8_t *p;

            struct {
                uint32_t start = 0x00007b00U;       // '  { '
                uint32_t time_sec;                  // time (seconds part)
                uint32_t time_millisec;             // time (milliseconds part)
                uint32_t separator = 0x003a3a00U;   // ' :: '
                uint32_t n;                         // no. of characters
                uint32_t end = 0x0a0d7d00U;         // ' } \n'
            } header;

            header.time_sec = (uint32_t)(time_now/1000);
            header.time_millisec = (uint8_t)((time_now - header.time_sec*1000)/10);

            header.time_sec = buf_convert(num_to_char(header.time_sec));
            header.time_millisec = buf_convert(0x2e000030U | ((num_to_char(header.time_millisec) << 16) >> 8));
            header.n = buf_convert(num_to_char(n));

            if ((p = buf.readptr(n)) != nullptr && n != 0) {
                header.n = buf_convert(num_to_char(n));

                // short writes are unlikely and are ignored (only FS full errors)
                AP::FS().write(logging_fd, (const uint8_t *)&header, sizeof(header));
                AP::FS().write(logging_fd, p, n);
                buf.advance(n);
                AP::FS().fsync(logging_fd);
                last_written_time_ms = time_now;

            } else if (time_now - last_written_time_ms >= (2*log_interval_ms)) {
                // short writes are unlikely and are ignored (only FS full errors)
                AP::FS().write(logging_fd, (const uint8_t *)&header, sizeof(header));
                AP::FS().fsync(logging_fd);
                last_written_time_ms = time_now;
            }
        }
    }
}
