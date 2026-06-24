// Copyright (C) 2023 General Aeronautics Pvt. Ltd.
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

#include "RingBuffer.h"


class TXTLogger {
public:
    int create_thread(uint16_t txtlog_id, uint16_t log_rate_ms = 500, char* name = ((char*)"tlg"));
    void write_buf(const uint8_t *data, uint32_t len);

protected:

private:
    void logging_loop(void);

    char* tname = nullptr;          // thread name
    char* _log_dir = nullptr;       // logging directory
    char* raw_log_name = nullptr;   // the txt log name
    char* log_metadata = nullptr;   // stores the type of sensor (GPS, RFND, etc) data being logged

    uint16_t log_interval_ms;       // logger interval between file writes

    bool thread_alive = false;      // thread status
    uint32_t last_written_time_ms;  // last written to file time

    uint16_t logger_id = -1;
    int logging_fd = -1;

    ByteBuffer buf{16000};          // buffer where the data is stored before writing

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
};
