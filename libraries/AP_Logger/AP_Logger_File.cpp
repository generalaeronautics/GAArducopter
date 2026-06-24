// Modified by General Aeronautics Pvt. Ltd.
// Date: 2025-11-29

/* 
   AP_Logger logging - file oriented variant

   This uses posix file IO to create log files called logs/NN.bin in the
   given directory

   SD Card Rates on PixHawk:
    - deletion rate seems to be ~50 files/second.
    - stat seems to be ~150/second
    - readdir loop of 511 entry directory ~62,000 microseconds
 */

#include <AP_HAL/AP_HAL.h>
#include <AP_Filesystem/AP_Filesystem.h>

#include "AP_Logger_File.h"

#if HAL_LOGGING_FILESYSTEM_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_InternalError/AP_InternalError.h>
#include <AP_RTC/AP_RTC.h>

#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS.h>
#include <stdio.h>


extern const AP_HAL::HAL& hal;

#define LOGGER_PAGE_SIZE 1024UL

#define MB_to_B 1000000
#define B_to_MB 0.000001

// time between tries to open log
#define LOGGER_FILE_REOPEN_MS 5000

/*
  constructor
 */
AP_Logger_File::AP_Logger_File(AP_Logger &front,
                               LoggerMessageWriter_DFLogStart *writer,
                               const char *log_directory) :
    AP_Logger_Backend(front, writer),
    _log_directory(log_directory)
{
    df_stats_clear();
}


void AP_Logger_File::ensure_log_directory_exists()
{
    int ret;
    struct stat st;

    EXPECT_DELAY_MS(3000);
    ret = AP::FS().stat(_log_directory, &st);
    if (ret == -1) {
        ret = AP::FS().mkdir(_log_directory);
    }
    if (ret == -1 && errno != EEXIST) {
        printf("Failed to create log directory %s : %s\n", _log_directory, strerror(errno));
    }
}

void AP_Logger_File::Init()
{
    // determine and limit file backend buffersize
    uint32_t bufsize = _front._params.file_bufsize;
    bufsize *= 1024;

    const uint32_t desired_bufsize = bufsize;

    // If we can't allocate the full size, try to reduce it until we can allocate it
    while (!_writebuf.set_size(bufsize) && bufsize >= _writebuf_chunk) {
        bufsize *= 0.9;
    }
    if (bufsize >= _writebuf_chunk && bufsize != desired_bufsize) {
        hal.console->printf("AP_Logger: reduced buffer %u/%u\n", (unsigned)bufsize, (unsigned)desired_bufsize);
    }

    if (!_writebuf.get_size()) {
        hal.console->printf("Out of memory for logging\n");
        return;
    }

    hal.console->printf("AP_Logger_File: buffer size=%u\n", (unsigned)bufsize);

    _initialised = true;

    const char* custom_dir = hal.util->get_custom_log_directory();
    if (custom_dir != nullptr){
        _log_directory = custom_dir;
    }

    Prep_MinSpace();
}

bool AP_Logger_File::file_exists(const char *filename) const
{
    struct stat st;
    EXPECT_DELAY_MS(3000);
    if (AP::FS().stat(filename, &st) == -1) {
        // hopefully errno==ENOENT.  If some error occurs it is
        // probably better to assume this file exists.
        return false;
    }
    return true;
}

bool AP_Logger_File::log_exists(const uint16_t lognum) const
{
    char *filename = _log_file_name(lognum);
    if (filename == nullptr) {
        return false; // ?!
    }
    bool ret = file_exists(filename);
    free(filename);
    return ret;
}

void AP_Logger_File::periodic_1Hz()
{
    AP_Logger_Backend::periodic_1Hz();

    if (_initialised &&
        _write_fd == -1 && _read_fd == -1 &&
        erase.log_num == 0 &&
        erase.was_logging) {
        // restart logging after an erase if needed
        erase.was_logging = false;
        // setup to open the log in the backend thread
        start_new_log_pending = true;
    }
    
    if (_initialised &&
        !start_new_log_pending &&
        _write_fd == -1 && _read_fd == -1 &&
        logging_enabled() &&
        !recent_open_error()) {
        // setup to open the log in the backend thread
        start_new_log_pending = true;
    }

    if (!io_thread_alive()) {
        if (io_thread_warning_decimation_counter == 0 && _initialised) {
            // log IO thread health
            static uint32_t last_io_health_log_ms = 0;
            if (AP_HAL::millis() - last_io_health_log_ms > 5000) {
                gcs().send_text(MAV_SEVERITY_CRITICAL, "Logger: stuck thread (%s) %0.1fs", last_io_operation, (AP_HAL::millis() - _io_timer_heartbeat)/1000.0f);
                gcs().send_error_code("0x3E00", "Logger: stuck thread (%s) %0.1fs", last_io_operation, (AP_HAL::millis() - _io_timer_heartbeat)/1000.0f);
                last_io_health_log_ms = AP_HAL::millis();
            }
        }
        if (io_thread_warning_decimation_counter++ > 30) {
            io_thread_warning_decimation_counter = 0;
        }
    }

    if (logging_enabled() && !WritesOK() && (AP_HAL::millis() - _last_write_ms > 10000)) {
        not_writing_warning_counter++;
        if (not_writing_warning_counter % 15 == 0) {
            // notify every 15 seconds, if file write did not happen for the past 10 seconds
            static uint32_t last_notified_ms = 0;
            if ((AP_HAL::millis() - last_notified_ms) >= 5000) {
                gcs().send_text(MAV_SEVERITY_CRITICAL, "Logger: data not getting logged");
                gcs().send_error_code("0x3E01", "Logger: data not getting logged");
                last_notified_ms = AP_HAL::millis();
            }
        }
    }
}

void AP_Logger_File::periodic_fullrate()
{
    AP_Logger_Backend::push_log_blocks();
}

uint32_t AP_Logger_File::bufferspace_available()
{
    const uint32_t space = _writebuf.space();
    const uint32_t crit = critical_message_reserved_space(_writebuf.get_size());

    return (space > crit) ? space - crit : 0;
}

bool AP_Logger_File::recent_open_error(void) const
{
    if (_open_error_ms == 0) {
        return false;
    }
    return AP_HAL::millis() - _open_error_ms < LOGGER_FILE_REOPEN_MS;
}

// return true for CardInserted() if we successfully initialized
bool AP_Logger_File::CardInserted(void) const
{
    return _initialised && !recent_open_error();
}

// returns the amount of disk space available in _log_directory (in bytes)
// returns -1 on error
int64_t AP_Logger_File::disk_space_avail()
{
    return AP::FS().disk_free(_log_directory);
}

// returns the total amount of disk space (in use + available) in
// _log_directory (in bytes).
// returns -1 on error
int64_t AP_Logger_File::disk_space()
{
    return AP::FS().disk_space(_log_directory);
}

// find_oldest_log - find oldest log in _log_directory
// returns 0 if no log was found
uint16_t AP_Logger_File::find_oldest_log()
{
    if (_cached_oldest_log != 0) {
        return _cached_oldest_log;
    }

    uint16_t last_log_num = find_last_log();
    if (last_log_num == 0) {
        return 0;
    }

    uint16_t current_oldest_log = 0; // 0 is invalid

    // We could count up to find_last_log(), but if people start
    // relying on the min_avail_space_percent feature we could end up
    // doing a *lot* of asprintf()s and stat()s
    EXPECT_DELAY_MS(3000);
    auto *d = AP::FS().opendir(_log_directory);
    if (d == nullptr) {
        // SD card may have died?  On linux someone may have rm-rf-d
        return 0;
    }

    // we only remove files which look like xxx.BIN
    EXPECT_DELAY_MS(3000);
    for (struct dirent *de=AP::FS().readdir(d); de; de=AP::FS().readdir(d)) {
        EXPECT_DELAY_MS(3000);
        uint8_t length = strlen(de->d_name);
        if (length < 5) {
            // not long enough for \d+[.]BIN
            continue;
        }
        if (strncmp(&de->d_name[length-4], ".BIN", 4)) {
            // doesn't end in .BIN
            continue;
        }

        uint16_t thisnum = strtoul(de->d_name, nullptr, 10);
        if (thisnum > MAX_LOG_FILES) {
            // ignore files above our official maximum...
            continue;
        }
        if (current_oldest_log == 0) {
            current_oldest_log = thisnum;
        } else {
            if (current_oldest_log <= last_log_num) {
                if (thisnum > last_log_num) {
                    current_oldest_log = thisnum;
                } else if (thisnum < current_oldest_log) {
                    current_oldest_log = thisnum;
                }
            } else { // current_oldest_log > last_log_num
                if (thisnum > last_log_num) {
                    if (thisnum < current_oldest_log) {
                        current_oldest_log = thisnum;
                    }
                }
            }
        }
    }
    AP::FS().closedir(d);
    _cached_oldest_log = current_oldest_log;

    return current_oldest_log;
}

// find_oldest_log - find oldest log
// returns 0 if no log was found
uint16_t AP_Logger_File::consecutive_oldest_log(bool update_list)
{
    if (_cached_consecutive_oldest_log != 0 && !update_list) {
        return _cached_consecutive_oldest_log;
    }

    uint16_t last_log_num = find_last_log();
    uint16_t num_of_logs = get_num_logs();
    if (last_log_num == 0) {
        return 0;
    }

    if (num_of_logs > last_log_num) {
        _cached_consecutive_oldest_log = MAX_LOG_FILES - (num_of_logs - last_log_num) + 1;
    } else {
        _cached_consecutive_oldest_log = last_log_num - num_of_logs + 1;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "NUM_LOGS = %i, LAST_LOG = %i", num_of_logs, last_log_num);

    return _cached_consecutive_oldest_log;
}

void AP_Logger_File::Prep_MinSpace()
{
    if (hal.util->was_watchdog_reset()) {
        // don't clear space if watchdog reset, it takes too long
        return;
    }

    if (!CardInserted()) {
        return;
    }

    const uint16_t first_log_to_remove = find_oldest_log();
    if (first_log_to_remove == 0) {
        // no files to remove
        return;
    }

    const int64_t target_free = (int64_t)_front._params.min_MB_free * MB_to_B;

    uint16_t log_to_remove = first_log_to_remove;

    uint16_t count = 0;
    do {
        int64_t avail = disk_space_avail();
        if (avail == -1) {
            break;
        }
        if (avail >= target_free) {
            break;
        }
        if (count++ > MAX_LOG_FILES+10) {
            // *way* too many deletions going on here.  Possible internal error.
            INTERNAL_ERROR(AP_InternalError::error_t::logger_too_many_deletions);
            break;
        }
        char *filename_to_remove = _log_file_name(log_to_remove);
        if (filename_to_remove == nullptr) {
            INTERNAL_ERROR(AP_InternalError::error_t::logger_bad_getfilename);
            break;
        }
        if (file_exists(filename_to_remove)) {
            hal.console->printf("Removing (%s) for minimum-space requirements (%.0fMB < %.0fMB)\n",
                                filename_to_remove, (double)avail*B_to_MB, (double)target_free*B_to_MB);
            EXPECT_DELAY_MS(2000);
            if (AP::FS().unlink(filename_to_remove) == -1) {
                _cached_oldest_log = 0;
                hal.console->printf("Failed to remove %s: %s\n", filename_to_remove, strerror(errno));
                free(filename_to_remove);
                if (errno == ENOENT) {
                    // corruption - should always have a continuous
                    // sequence of files...  however, there may be still
                    // files out there, so keep going.
                } else {
                    break;
                }
            } else {
                free(filename_to_remove);
            }
        }
        log_to_remove++;
        if (log_to_remove > MAX_LOG_FILES) {
            log_to_remove = 1;
        }
    } while (log_to_remove != first_log_to_remove);
}

/*
  construct a log file name given a log number. 
  The number in the log filename will *not* be zero-padded.
  Note: Caller must free.
 */
char *AP_Logger_File::_log_file_name_short(const uint16_t log_num) const
{
    char *buf = nullptr;
    if (asprintf(&buf, "%s/%u.BIN", _log_directory, (unsigned)log_num) == -1) {
        return nullptr;
    }
    return buf;
}

/*
  construct a log file name given a log number.
  The number in the log filename will be zero-padded.
  Note: Caller must free.
 */
char *AP_Logger_File::_log_file_name_long(const uint16_t log_num) const
{
    char *buf = nullptr;
    if (asprintf(&buf, "%s/%08u.BIN", _log_directory, (unsigned)log_num) == -1) {
        return nullptr;
    }
    return buf;
}

/*
  return a log filename appropriate for the supplied log_num if a
  filename exists with the short (not-zero-padded name) then it is the
  appropirate name, otherwise the long (zero-padded) version is.
  Note: Caller must free.
 */
char *AP_Logger_File::_log_file_name(const uint16_t log_num) const
{
    char *filename = _log_file_name_short(log_num);
    if (filename == nullptr) {
        return nullptr;
    }
    if (file_exists(filename)) {
        return filename;
    }
    free(filename);
    return _log_file_name_long(log_num);
}

/*
  return path name of the lastlog.txt marker file
  Note: Caller must free.
 */
char *AP_Logger_File::_lastlog_file_name(void) const
{
    char *buf = nullptr;
    if (asprintf(&buf, "%s/LASTLOG.TXT", _log_directory) == -1) {
        return nullptr;
    }
    return buf;
}


// remove all log files
void AP_Logger_File::EraseAll()
{
    if (hal.util->get_soft_armed()) {
        // do not want to do any filesystem operations while we are e.g. flying
        return;
    }
    if (!_initialised) {
        return;
    }

    erase.was_logging = (_write_fd != -1);
    stop_logging();

    erase.log_num = 1;
}

bool AP_Logger_File::WritesOK() const
{
    if (_write_fd == -1) {
        return false;
    }
    if (recent_open_error()) {
        return false;
    }
    return true;
}


bool AP_Logger_File::StartNewLogOK() const
{
    if (recent_open_error()) {
        return false;
    }
#if !APM_BUILD_TYPE(APM_BUILD_Replay)
    if (hal.scheduler->in_main_thread()) {
        return false;
    }
#endif
    return AP_Logger_Backend::StartNewLogOK();
}

/* Write a block of data at current offset */
bool AP_Logger_File::_WritePrioritisedBlock(const void *pBuffer, uint16_t size, bool is_critical)
{
    WITH_SEMAPHORE(semaphore);

    if (! WriteBlockCheckStartupMessages()) {
        _dropped++;
        return false;
    }

#if APM_BUILD_TYPE(APM_BUILD_Replay)
    if (AP::FS().write(_write_fd, pBuffer, size) != size) {
        AP_HAL::panic("Short write");
    }
    return true;
#endif


    uint32_t space = _writebuf.space();

    if (_writing_startup_messages &&
        _startup_messagewriter->fmt_done()) {
        // the state machine has called us, and it has finished
        // writing format messages out.  It can always get back to us
        // with more messages later, so let's leave room for other
        // things:
        const uint32_t now = AP_HAL::millis();
        const bool must_dribble = (now - last_messagewrite_message_sent) > 100;
        if (!must_dribble &&
            space < non_messagewriter_message_reserved_space(_writebuf.get_size())) {
            // this message isn't dropped, it will be sent again...
            return false;
        }
        last_messagewrite_message_sent = now;
    } else {
        // we reserve some amount of space for critical messages:
        if (!is_critical && space < critical_message_reserved_space(_writebuf.get_size())) {
            _dropped++;
            return false;
        }
    }

    // if no room for entire message - drop it:
    if (space < size) {
        _dropped++;
        return false;
    }

    _writebuf.write((uint8_t*)pBuffer, size);
    df_stats_gather(size, _writebuf.space());
    return true;
}

/*
  find the highest log number
 */
uint16_t AP_Logger_File::find_last_log()
{
    unsigned ret = 0;
    char *fname = _lastlog_file_name();
    if (fname == nullptr) {
        return ret;
    }
    EXPECT_DELAY_MS(3000);
    FileData *fd = AP::FS().load_file(fname);
    free(fname);
    if (fd != nullptr) {
        ret = strtol((const char *)fd->data, nullptr, 10);
        delete fd;
    }
    return ret;
}

uint32_t AP_Logger_File::_get_log_size(const uint16_t log_num)
{
    char *fname = _log_file_name(log_num);
    if (fname == nullptr) {
        return 0;
    }
    if (_write_fd != -1 && write_fd_semaphore.take_nonblocking()) {
        if (_write_filename != nullptr && strcmp(_write_filename, fname) == 0) {
            // it is the file we are currently writing
            free(fname);
            write_fd_semaphore.give();
            return _write_offset;
        }
        write_fd_semaphore.give();
    }
    struct stat st;
    EXPECT_DELAY_MS(3000);
    if (AP::FS().stat(fname, &st) != 0) {
        if (_open_error_ms == 0) {
            printf("Unable to fetch Log File Size (%s): %s\n", fname, strerror(errno));
        }
        free(fname);
        return 0;
    }
    free(fname);
    return st.st_size;
}

uint32_t AP_Logger_File::_get_log_time(const uint16_t log_num)
{
    char *fname = _log_file_name(log_num);
    if (fname == nullptr) {
        return 0;
    }
    if (_write_fd != -1 && write_fd_semaphore.take_nonblocking()) {
        if (_write_filename != nullptr && strcmp(_write_filename, fname) == 0) {
            // it is the file we are currently writing
            free(fname);
            write_fd_semaphore.give();
            uint64_t utc_usec;
            if (!AP::rtc().get_utc_usec(utc_usec)) {
                return 0;
            }
            return utc_usec / 1000000U;
        }
        write_fd_semaphore.give();
    }
    struct stat st;
    EXPECT_DELAY_MS(3000);
    if (AP::FS().stat(fname, &st) != 0) {
        free(fname);
        return 0;
    }
    free(fname);
    return st.st_mtime;
}

/*
  find the number of pages in a log
 */
void AP_Logger_File::get_log_boundaries(const uint16_t list_entry, uint32_t & start_page, uint32_t & end_page)
{
    const uint16_t log_num = log_num_from_list_entry(list_entry);
    if (log_num == 0) {
        // that failed - probably no logs
        start_page = 0;
        end_page = 0;
        return;
    }

    start_page = 0;
    end_page = _get_log_size(log_num) / LOGGER_PAGE_SIZE;
}

/*
  retrieve data from a log file
 */
int16_t AP_Logger_File::get_log_data(const uint16_t list_entry, const uint16_t page, const uint32_t offset, const uint16_t len, uint8_t *data)
{
    if (!_initialised || recent_open_error()) {
        return -1;
    }

    const uint16_t log_num = log_num_from_list_entry(list_entry);
    if (log_num == 0) {
        // that failed - probably no logs
        return -1;
    }

    if (_read_fd != -1 && log_num != _read_fd_log_num) {
        AP::FS().close(_read_fd);
        _read_fd = -1;
    }
    if (_read_fd == -1) {
        char *fname = _log_file_name(log_num);
        if (fname == nullptr) {
            return -1;
        }
        stop_logging();
        EXPECT_DELAY_MS(3000);
        _read_fd = AP::FS().open(fname, O_RDONLY);
        if (_read_fd == -1) {
            _open_error_ms = AP_HAL::millis();
            int saved_errno = errno;
            ::printf("Log read open fail for %s - %s\n",
                     fname, strerror(saved_errno));
            hal.console->printf("Log read open fail for %s - %s\n",
                                fname, strerror(saved_errno));
            free(fname);
            return -1;            
        }
        free(fname);
        _read_offset = 0;
        _read_fd_log_num = log_num;
    }
    uint32_t ofs = page * (uint32_t)LOGGER_PAGE_SIZE + offset;

    if (ofs != _read_offset) {
        if (AP::FS().lseek(_read_fd, ofs, SEEK_SET) == (off_t)-1) {
            AP::FS().close(_read_fd);
            _read_fd = -1;
            return -1;
        }
        _read_offset = ofs;
    }
    int16_t ret = (int16_t)AP::FS().read(_read_fd, data, len);
    if (ret > 0) {
        _read_offset += ret;
    }
    return ret;
}

/*
  find size and date of a log
 */
void AP_Logger_File::get_log_info(const uint16_t list_entry, uint32_t &size, uint32_t &time_utc)
{
    static uint16_t prev_list_entry = 0;
    static bool print_state = true;

    if (print_state && (prev_list_entry == list_entry)) {
        print_state = false;
    } else if (prev_list_entry != list_entry) {
        print_state = true;
        prev_list_entry = list_entry;
    }

    uint16_t log_num = log_num_from_list_entry(list_entry, print_state);
    if (log_num == 0) {
        // that failed - probably no logs
        size = 0;
        time_utc = 0;
        return;
    }

    size = _get_log_size(log_num);
    time_utc = _get_log_time(log_num);
}


/*
  find mission_id, size and date_time of a log and then, notify CC
 */
void AP_Logger_File::ga_send_log_info(const uint16_t list_entry, uint8_t info_type)
{
    uint16_t log_num = log_num_from_list_entry(list_entry, true);
    if (log_num == 0) {
        // that failed - probably no logs
        return;
    }

    char *info_string = nullptr;
    char *info_type_string = nullptr;

    bool no_log_file = false;
    if (!log_exists(log_num)) {
        no_log_file = true;
        if (asprintf(&info_string, "ERROR:log_id=%u is invalid",  list_entry) == -1) {
            //
        }
    }

    char *fname = nullptr;
    if (asprintf(&fname, "%s/%08u.TXT", _log_directory, (unsigned)log_num) == -1) {
        return; 
    }
    if (fname == nullptr) {
        return;
    }

    switch (info_type) 
    {
        case 1: {// mission_id
            if (asprintf(&info_type_string, "%s", "FCS_LOG_INFO_MIS_ID") == -1) {
                return;
            }
            if (no_log_file) {
                break;
            }
            EXPECT_DELAY_MS(3000);
            FileData *fd = AP::FS().load_file(fname);
            free(fname);
            if (fd != nullptr) {
                char file_content[MISSION_ID_INFO_LENGTH-1];
                file_content[MISSION_ID_INFO_LENGTH-2] = '\0';
                memcpy(file_content, (const char *)fd->data, MISSION_ID_INFO_LENGTH-2);

                if (asprintf(&info_string, "%03u:%s", list_entry, file_content) == -1) {
                    delete fd;
                    return;
                }
                delete fd;
            } else {
                if (asprintf(&info_string, "%03u:%08u", list_entry, (unsigned)log_num) == -1) {
                    delete fd;
                    return;
                }
            }
            break;
        }
        case 2: // log_size
            if (asprintf(&info_type_string, "%s", "FCS_LOG_INFO_SIZE") == -1) {
                return;
            }
            if (no_log_file) {
                break;
            }
            if (asprintf(&info_string, "%03u:%0.3f_MB", list_entry, (float)(_get_log_size(log_num)/1024/1024)) == -1) {
                return;
            }
            break;

        case 3: {// log_time
            if (asprintf(&info_type_string, "%s", "FCS_LOG_INFO_TIME") == -1) {
                return;
            }
            if (no_log_file) {
                break;
            }

            // Indian Standard Time (GMT+5:30) offset
            const time_t ist_offset_time_sec = (5*60+30)*60;

            const time_t time_sec = _get_log_time(log_num)+ist_offset_time_sec;
            struct tm* tm = gmtime(&time_sec);
            
            // format time string
            char tstring[7];
            snprintf(tstring, sizeof(tstring), "%02u%02u%02u", tm->tm_hour, tm->tm_min, tm->tm_sec);

            // format date string
            char dstring[9];
            snprintf(dstring, sizeof(dstring), "%04u%02u%02u", (tm->tm_year % 100)+2000, tm->tm_mon+1, tm->tm_mday);

            if (asprintf(&info_string, "%03u:%s_%s_IST", list_entry, dstring, tstring) == -1) {
                return;
            }
            break;
        }
        default:
            break;
    }

    if (info_type_string != nullptr && info_string != nullptr) {
        gcs().notify_cc_that((char*)info_type_string, info_string);
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Notify CC: %s : %s", info_type_string, info_string);
    }
}


/*
  get the number of logs - note that the log numbers must be consecutive
 */
uint16_t AP_Logger_File::get_num_logs()
{
    uint16_t ret = 0;
    uint16_t high = find_last_log();
    uint16_t i;
    for (i=high; i>0; i--) {
        if (! log_exists(i)) {
            break;
        }
        ret++;
    }
    if (i == 0) {
        for (i=MAX_LOG_FILES; i>high; i--) {
            if (! log_exists(i)) {
                break;
            }
            ret++;
        }
    }
    return ret;
}

/*
  stop logging
 */
void AP_Logger_File::stop_logging(void)
{
    // best-case effort to avoid annoying the IO thread
    const bool have_sem = write_fd_semaphore.take(hal.util->get_soft_armed()?1:20);
    if (_write_fd != -1) {
        int fd = _write_fd;
        _write_fd = -1;
        AP::FS().close(fd);
    }
    if (have_sem) {
        write_fd_semaphore.give();
    }
}

/*
  does start_new_log in the logger thread
 */
void AP_Logger_File::PrepForArming_start_logging()
{
    if (logging_started()) {
        return;
    }

    uint32_t start_ms = AP_HAL::millis();
    const uint32_t open_limit_ms = 1000;

    /*
      log open happens in the io_timer thread. We allow for a maximum
      of 1s to complete the open
     */
    start_new_log_pending = true;
    EXPECT_DELAY_MS(1000);
    while (AP_HAL::millis() - start_ms < open_limit_ms) {
        if (logging_started()) {
            break;
        }
#if !APM_BUILD_TYPE(APM_BUILD_Replay) && !defined(HAL_BUILD_AP_PERIPH)
        // keep the EKF ticking over
        AP::ahrs().update();
#endif
        hal.scheduler->delay(1);
    }
}

/*
  start writing to a new log file
 */
void AP_Logger_File::start_new_log(void)
{
    const bool open_error_ms_was_zero = (_open_error_ms == 0);
    uint16_t log_num = _latest_log_num;

    char *logname_fullpath = nullptr;
    char* logname = nullptr;

    if (_file_rename_status == 1) { // Renaming the log file
        if (custom_log_name == nullptr) {
            return;
        }

        static uint8_t sortienum;
        if (sortienum == 0) {
            for (sortienum = 1; sortienum < 100; sortienum++) {
                struct stat st;
                if (asprintf(&logname, "%s_S%02u", custom_log_name, sortienum) == -1) {
                    return;
                }
                if (asprintf(&logname_fullpath, "%s/%s.BIN", _log_directory, logname) == -1) {
                    return;
                }
                last_io_operation = "01 check_same_fname";
                if (AP::FS().stat(logname_fullpath, &st) != 0) {
                    break;
                }
            }
        }
        last_io_operation = "";
        _old_write_fd = _write_fd;
        _old_filename = _write_filename;
        _write_filename = logname_fullpath;

        last_io_operation = "02 log_rename";
        if (AP::FS().rename(_old_filename, _write_filename) == -1) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "log rename errored");
            return;
        } else {
            last_io_operation = "03 open_renamed_log";
            _write_fd = AP::FS().open(_write_filename, O_WRONLY|O_APPEND);
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "log renamed: %u -> %s", _latest_log_num, logname);
        }
        last_io_operation = "";

    } else { // Creating a new log file
        last_io_operation = "04 find_last_log";
        log_num = find_last_log();
        last_io_operation = "";

        if (recent_open_error()) {
            // we have previously failed to open a file - don't try again
            // to prevent us trying to open files while in flight
            return;
        }

        if (erase.log_num != 0) {
            // don't start a new log while erasing, but record that we
            // want to start logging when erase finished
            erase.was_logging = true;
            return;
        }
        
        // set _open_error here to avoid infinite recursion.  Simply
        // writing a prioritised block may try to open a log - which means
        // if anything in the start_new_log path does a gcs().send_text()
        // (for example), you will end up recursing if we don't take
        // precautions.  We will reset _open_error if we actually manage
        // to open the log...
        _open_error_ms = AP_HAL::millis();

        stop_logging();

        start_new_log_reset_variables();

        if (_read_fd != -1) {
            AP::FS().close(_read_fd);
            _read_fd = -1;
        }

        last_io_operation = "05 space_check";
        if (disk_space_avail() < _free_space_min_avail && disk_space() > 0) {
            hal.console->printf("Out of space for logging\n");
            return;
        }
        last_io_operation = "";
     
        // re-use empty logs if possible
        last_io_operation = "06 reuse_logs";
        if (_get_log_size(log_num) > 0 || log_num == 0) {
            log_num++;
        }
        if (log_num > MAX_LOG_FILES) {
            log_num = 1;
        }
        if (!write_fd_semaphore.take(1)) {
            return;
        }
        if (_write_filename) {
            free(_write_filename);
            _write_filename = nullptr;        
        }
        last_io_operation = "07 log_file_name";
        _write_filename = _log_file_name(log_num);
        last_io_operation = "";

        if (_write_filename == nullptr) {
            write_fd_semaphore.give();
            return;
        }

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
        // remember if we had utc time when we opened the file
        uint64_t utc_usec;
        _need_rtc_update = !AP::rtc().get_utc_usec(utc_usec);
#endif

        // create the log directory if need be
        last_io_operation = "08 dir_check";
        ensure_log_directory_exists();

        last_io_operation = "09 open_file";
        EXPECT_DELAY_MS(3000);
        _write_fd = AP::FS().open(_write_filename, O_WRONLY|O_CREAT|O_TRUNC);

        // delete the existing TXT file (if available) once the BIN file is created
        last_io_operation = "10 unlink_txt_file";
        char* _txtfilename = _write_filename;
        _txtfilename[strlen(_txtfilename)-3] = 'T';
        _txtfilename[strlen(_txtfilename)-2] = 'X';
        _txtfilename[strlen(_txtfilename)-1] = 'T';
        if (file_exists(_txtfilename)) {
            AP::FS().unlink(_txtfilename);
            free(_txtfilename);
        }
        last_io_operation = "";

        _cached_oldest_log = 0;
        _latest_log_num = log_num;

        _open_error_ms = 0;
        _write_offset = 0;
        _writebuf.clear();

        write_fd_semaphore.give();
    }
   
    if (_write_fd == -1) {
        write_fd_semaphore.give();
        int saved_errno = errno;
        if (open_error_ms_was_zero) {
            ::printf("Log open fail for %s - %s\n",
                    _write_filename, strerror(saved_errno));
            hal.console->printf("Log open fail for %s - %s\n",
                                _write_filename, strerror(saved_errno));
        }
        return;
    }

    _file_rename_status = _file_rename_status == 1 ? 2 : 0;
    _last_write_ms = AP_HAL::millis();

    // now update lastlog.txt with the new log number
    char *fname = _lastlog_file_name();

    EXPECT_DELAY_MS(3000);
    last_io_operation = "11 open_lastlog_txt";
    int fd = AP::FS().open(fname, O_WRONLY|O_CREAT);
    free(fname);
    if (fd == -1) {
        _open_error_ms = AP_HAL::millis();
        return;
    }
    last_io_operation = "";

    char buf[30];
    _file_rename_status == 2 ? snprintf(buf, sizeof(buf), "%u\r\n%s <- %u\r\n", (unsigned)_latest_log_num-1, (char*)logname, (unsigned)_latest_log_num) : snprintf(buf, sizeof(buf), "%u\r\n", (unsigned)log_num);
    const ssize_t to_write = strlen(buf);
    last_io_operation = "12 lastlog_txt_write";
    const ssize_t written = AP::FS().write(fd, buf, to_write);
    AP::FS().close(fd);
    last_io_operation = "";

    if (written < to_write) {
        _open_error_ms = AP_HAL::millis();
        return;
    }

    if (_file_rename_status == 2) {
        gcs().notify_cc_that((char*)"FCS_LOG_NAME", logname);
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Notify CC: FCS_LOG_NAME : %s", logname);
    }

    return;
}

/*
  Storing the [Mission ID] info of "current_log_file.BIN" in the "current_log_file.TXT" file
 */
void AP_Logger_File::write_mission_id_info_to_file(void)
{
    char *loginfo_file_fullpath = nullptr;
    bool _failed_process = false;
    
    if (asprintf(&loginfo_file_fullpath, "%s/%08u.TXT", _log_directory, (unsigned)_latest_log_num) == -1) {
        _failed_process = true;
    }

    EXPECT_DELAY_MS(1000);
    last_io_operation = "13 open_mis_id_file";
    int fd = AP::FS().open(loginfo_file_fullpath, O_WRONLY|O_CREAT);
    last_io_operation = "";
    free(loginfo_file_fullpath);
    if (fd == -1) {
        _failed_process = true;
    }

    char buf[100];
    uint32_t recurrent_index = set_recurrent_mission_id_index(custom_log_name);
    if (recurrent_index == 0) {
        _failed_process = true;
    }
    
    if (!_failed_process) {
        // custom_log_name is the mission_id
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        snprintf(buf, sizeof(buf), "%s_S%05u\r\n", custom_log_name, recurrent_index);
#else
        snprintf(buf, sizeof(buf), "%s_S%05lu\r\n", custom_log_name, recurrent_index);
#endif
        const ssize_t to_write = strlen(buf);
        const ssize_t written = AP::FS().write(fd, buf, to_write);
        AP::FS().close(fd);

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        snprintf(mission_string, sizeof(mission_string), "%s_S%05u", custom_log_name, recurrent_index);
#else
        snprintf(mission_string, sizeof(mission_string), "%s_S%05lu", custom_log_name, recurrent_index);
#endif
        if (written < to_write) {
            _open_error_ms = AP_HAL::millis();
            _failed_process = true;
        }

        if (!_failed_process) {
            _file_rename_status = 3;
            
            char *log_map_info = nullptr;
            if (asprintf(&log_map_info, "%u:%s", (unsigned)_latest_log_num, custom_log_name) == -1) {
                // asprintf errored
            } else {
                gcs().notify_cc_that((char*)"FCS_LOG_MAP", log_map_info);
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Notify CC: FCS_LOG_MAP : %s", log_map_info);
            }
        }
    }
    
    if (_failed_process) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Failed writing mission_ID to TXT file");
    }
    return;
}

/*
  read all TXT file contents to check for recurrency of requested mission_id
*/
uint16_t AP_Logger_File::set_recurrent_mission_id_index(char *mission_id)
{
    // as of now, stopping the function here (to prevent time/execution overheads due to I/O process)
    return 1;

    if (mission_id == nullptr) {
        return 0;
    }
    if (mission_id_index > 0) {
        return mission_id_index;
    }

    uint16_t index_no = 0;
    last_io_operation = "14 get_last_log";
    uint16_t log_no = MAX(0, (_write_fd == -1) ? find_last_log() : _latest_log_num-1);

    last_io_operation = "15 get_rep_mis_id";
    uint16_t iter_num = 0;
    while (log_no > 0) {
        uint16_t log_num = log_no--;

        // looking for the recurrency of the requested mission_id only in the last 5 files
        if (iter_num++ > 5) {
            break; 
        }

        char *fname = nullptr;
        if (asprintf(&fname, "%s/%08u.TXT", _log_directory, log_num) == -1) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Error: TXT file path");
            continue;
        }

        if (fname != nullptr) {
            last_io_operation = "16 mis_id_file_exists";
            if (file_exists(fname)) {
                EXPECT_DELAY_MS(3000);
                last_io_operation = "17 mis_id_load_file";
                FileData *fd = AP::FS().load_file(fname);
                if (fd != nullptr) {
                    const char *contents = (const char *)fd->data;
                    if (strlen(contents) == MISSION_ID_INFO_LENGTH) {
                        char sub_content[5];
                        if (strncmp(contents, mission_id, MISSION_ID_LENGTH)==0) {
                            memcpy(sub_content, &contents[MISSION_ID_LENGTH+2], MISSION_ID_INDEX_LENGTH);
                            if (sub_content != nullptr) {
                                uint16_t index_no_in_file = (uint16_t)strtol(sub_content, NULL, 10);
                                if (index_no_in_file != 0) {
                                    if (index_no_in_file > index_no) {
                                        index_no = index_no_in_file;
                                    }
                                }
                            }
                        }
                    }
                    delete fd;
                }
                free(fname);
            }
        }
    }
    last_io_operation = "";
    mission_id_index = index_no + 1;
    return mission_id_index;
}


#if CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX
void AP_Logger_File::flush(void)
#if APM_BUILD_TYPE(APM_BUILD_Replay) || APM_BUILD_TYPE(APM_BUILD_UNKNOWN)
{
    uint32_t tnow = AP_HAL::millis();
    while (_write_fd != -1 && _initialised && !recent_open_error() && _writebuf.available()) {
        // convince the IO timer that it really is OK to write out
        // less than _writebuf_chunk bytes:
        if (tnow > 2001) { // avoid resetting _last_write_time to 0
            _last_write_time = tnow - 2001;
        }
        io_timer();
    }
    if (write_fd_semaphore.take(1)) {
        if (_write_fd != -1) {
            ::fsync(_write_fd);
        }
        write_fd_semaphore.give();
    } else {
        INTERNAL_ERROR(AP_InternalError::error_t::logger_flushing_without_sem);
    }
}
#else
{
    // flush is for replay and examples only
}
#endif // APM_BUILD_TYPE(APM_BUILD_Replay) || APM_BUILD_TYPE(APM_BUILD_UNKNOWN)
#endif

void AP_Logger_File::io_timer(void)
{
    uint32_t tnow = AP_HAL::millis();
    _io_timer_heartbeat = tnow;

    static uint32_t last_updated_sdcard_status_ms = 0;
    const uint16_t check_interval_ms = 60000;
    if (!hal.util->get_soft_armed() && ((tnow - last_updated_sdcard_status_ms) > check_interval_ms || last_updated_sdcard_status_ms == 0)) {
        memset(&sdstring[0], 0, sizeof(sdstring));
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        uint8_t str_written = hal.util->snprintf(sdstring, sizeof(sdstring), "%u/%u MB is free", (uint32_t)(disk_space_avail()/1048576), (uint32_t)(disk_space()/1048576));
#else
        uint8_t str_written = hal.util->snprintf(sdstring, sizeof(sdstring), "%lu/%lu MB is free", (uint32_t)(disk_space_avail()/1048576), (uint32_t)(disk_space()/1048576));
#endif

        if (custom_log_name != nullptr && mission_id_index == 0) {
            str_written = str_written && set_recurrent_mission_id_index(custom_log_name);
        }

        if (str_written > 0) {
            last_updated_sdcard_status_ms = tnow;
            sdstring_updated = true;
        } else {
            // to retry 3 seconds from now
            last_updated_sdcard_status_ms = tnow >= (check_interval_ms - 3000) ? tnow - (check_interval_ms - 3000) : 1;
        }
    }

    if (start_new_log_pending) {
        start_new_log();
        start_new_log_pending = false;
    }

    if (erase.log_num != 0) {
        // continue erase
        last_io_operation = "18 erasing_files";
        erase_next();
        last_io_operation = "";
        return;
    }

    if (_write_fd == -1 || !_initialised || recent_open_error()) {
        return;
    }

    uint32_t nbytes = _writebuf.available();
    if (nbytes == 0) {
        return;
    }
    if (nbytes < _writebuf_chunk && 
        tnow - _last_write_time < 2000UL) {
        // write in _writebuf_chunk-sized chunks, but always write at
        // least once per 2 seconds if data is available
        return;
    }
    if (tnow - _free_space_last_check_time > _free_space_check_interval) {
        _free_space_last_check_time = tnow;
        last_io_operation = "19 disk_space_avail";
        if (disk_space_avail() < _free_space_min_avail && disk_space() > 0) {
            hal.console->printf("Out of space for logging\n");
            stop_logging();
            _open_error_ms = AP_HAL::millis(); // prevent logging starting again for 5s
            last_io_operation = "";
            return;
        }
        last_io_operation = "";
    }

    _last_write_time = tnow;
    if (nbytes > _writebuf_chunk) {
        // be kind to the filesystem layer
        nbytes = _writebuf_chunk;
    }

    uint32_t size;
    const uint8_t *head = _writebuf.readptr(size);
    nbytes = MIN(nbytes, size);

    // try to align writes on a 512 byte boundary to avoid filesystem reads
    if ((nbytes + _write_offset) % 512 != 0) {
        uint32_t ofs = (nbytes + _write_offset) % 512;
        if (ofs < nbytes) {
            nbytes -= ofs;
        }
    }

    last_io_operation = "20 write";
    if (!write_fd_semaphore.take(1)) {
        return;
    }
    if (_write_fd == -1) {
        write_fd_semaphore.give();
        return;
    }
    ssize_t nwritten = AP::FS().write(_write_fd, head, nbytes);
    last_io_operation = "";
    if (nwritten <= 0) {
        if ((tnow - _last_write_ms)/1000U > unsigned(_front._params.file_timeout)) {
            // if we can't write for LOG_FILE_TIMEOUT seconds we give up and close
            // the file. This allows us to cope with temporary write
            // failures caused by directory listing
            last_io_operation = "21 close";
            AP::FS().close(_write_fd);
            last_io_operation = "";
            _write_fd = -1;
            printf("Failed to write to File: %s\n", strerror(errno));
        }
        _last_write_failed = true;
    } else {
        _last_write_failed = false;
        _last_write_ms = tnow;
        _write_offset += nwritten;
        _writebuf.advance(nwritten);
        /*
          the best strategy for minimizing corruption on microSD cards
          seems to be to write in 4k chunks and fsync the file on each
          chunk, ensuring the directory entry is updated after each
          write.
         */
#if CONFIG_HAL_BOARD != HAL_BOARD_SITL && CONFIG_HAL_BOARD_SUBTYPE != HAL_BOARD_SUBTYPE_LINUX_NONE
        last_io_operation = "22 fsync";
        AP::FS().fsync(_write_fd);
        last_io_operation = "";
#endif

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
        // ChibiOS does not update mtime on writes, so if we opened
        // without knowing the time we should update it later
        if (_need_rtc_update) {
            uint64_t utc_usec;
            if (AP::rtc().get_utc_usec(utc_usec)) {
                last_io_operation = "23 set_file_mtime";
                AP::FS().set_mtime(_write_filename, utc_usec/(1000U*1000U));
                _need_rtc_update = false;
                last_io_operation = "";
            }
        }
#endif
    }

    write_fd_semaphore.give();

    if (custom_log_name != nullptr && _file_rename_status == 0) {
        if (rename_logfile && enable_renaming_logfile) {
            _file_rename_status = 1;
            start_new_log(); // calling the renaming section of start_new_log()
        } else {
            write_mission_id_info_to_file();
        }
    }

    // Display both the MISSION_ID & CC_VERSION, 5 seconds after arming the vehicle
    //  - custom_log_name is the mission_id
    //  - request for CC_VERSION, the reply message/value will automatically be displayed
    const uint8_t  display_every_n_seconds = 10;
    const uint8_t  display_n_times = 1;

    // format date_time string, Date & Time of log in UTC
    char dtstring[25];
    bool valid_year = false;
    const time_t ist_offset_time_sec = (5*60+30)*60; // Indian Standard Time (GMT+5:30) offset
    const time_t time_sec_utc = _get_log_time(find_last_log());
    const time_t time_sec = time_sec_utc+ist_offset_time_sec;
    if (gcs().aptime.last_sent_time_ms == 0) {
        struct tm* tm = gmtime(&time_sec_utc);
        snprintf(gcs().aptime.dtstring, sizeof(gcs().aptime.dtstring), "%04u-%02u-%02u %02u:%02u:%02u", (tm->tm_year % 100)+2000, tm->tm_mon+1, tm->tm_mday, tm->tm_hour, tm->tm_min, tm->tm_sec);
        gcs().aptime.valid_year = ((tm->tm_year % 100) >= 24) && ((tm->tm_year % 100) <= 51);
        gcs().aptime.time_updated = true;
        gcs().aptime.last_updated_at_time_ms = tnow;
    }
    struct tm* tm = gmtime(&time_sec);
    snprintf(dtstring, sizeof(dtstring), "%04u/%02u/%02u %02u:%02u:%02u IST", (tm->tm_year % 100)+2000, tm->tm_mon+1, tm->tm_mday, tm->tm_hour, tm->tm_min, tm->tm_sec);
    valid_year = ((tm->tm_year % 100) >= 24) && ((tm->tm_year % 100) <= 51);

    static uint16_t count = 0;
    if (hal.util->get_soft_armed() && (tnow > (hal.util->get_last_armed_change()+5000UL))) {
        if (count < (display_n_times*display_every_n_seconds*10)) { // *10 because this function is called at 10Hz
            if (count%(display_every_n_seconds*10) == 0) {
                if (custom_log_name != nullptr && _file_rename_status == 3) {
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "MID = %s", custom_log_name);
                } else {
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "No MISSION_ID");
                }

                if (valid_year) {
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Log timestamp = %s", dtstring);
                } else {
                    AP::rtc().allow_utc_usec_from_MAV = true;
                    gcs().request_cc_for((char*)"CC_UTC");
                    hal.scheduler->delay(10);
                }

                if (_initialised && sdstring_updated) {
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SDCard status = %s", sdstring);
                } else {
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SDCard status unknown");
                }

                if (strlen(AP::gps().board_serial_num(0)) != 0) { // checking only for GNSS first instance
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GNSS = %s", AP::gps().board_serial_num(0));
                } else {
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GNSS = Unknown");
                }

                if (strlen(AP::gps().rtx_subs(0)) != 0) { // checking only for GNSS first instance
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s", AP::gps().rtx_subs(0));
                }

                gcs().request_cc_for("CC_VERSION");
                hal.scheduler->delay(10);
                gcs().request_app_for("APP_VERSION");
                hal.scheduler->delay(10);
                gcs().request_cc_for("DRONE_ID");
                hal.scheduler->delay(10);
                gcs().request_cc_for("UUID");
                hal.scheduler->delay(10);
                gcs().request_cc_for("BATT_NAME");
                hal.scheduler->delay(10);
                gcs().request_cc_for("BATT_ID");
                hal.scheduler->delay(10);
                gcs().request_cc_for("AVB_ID");
                hal.scheduler->delay(10);
            }
            count++;
        }
    } else if (!hal.util->get_soft_armed()) {
        count = 0;
    }
}

bool AP_Logger_File::io_thread_alive() const
{
    if (!hal.scheduler->is_system_initialized()) {
        // the system has long pauses during initialisation, assume still OK
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Scheduler: Not initialised");
        gcs().send_error_code("0x3001", "Scheduler: Not initialised");
        return true;
    }
    // if the io thread hasn't had a heartbeat in a while then it is
    // considered dead. 15 seconds is enough time for a sdcard remount.
    uint32_t timeout_ms = 15000;
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && !defined(HAL_BUILD_AP_PERIPH)
    // the IO thread is working with hardware - writing to a physical
    // disk.  Unfortunately these hardware devices do not obey our
    // SITL speedup options, so we allow for it here.
    SITL::SITL *sitl = AP::sitl();
    if (sitl != nullptr) {
        timeout_ms *= sitl->speedup;
    }
#endif
    return (AP_HAL::millis() - _io_timer_heartbeat) < timeout_ms;
}

bool AP_Logger_File::logging_failed() const
{
    uint32_t tnow_ms = AP_HAL::millis();
    static uint32_t last_shown_ms = 0;
    if ((tnow_ms - last_shown_ms) > 300000 && !hal.util->get_soft_armed() && (tnow_ms > (hal.util->get_last_armed_change()+30000UL))) {
        if (sdstring_updated) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SDCard status = %s", sdstring);
            last_shown_ms = tnow_ms;
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SDCard status unknown");
        }
        if (strlen(AP::gps().board_serial_num(0)) != 0) { // checking only for GNSS first instance
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GNSS = %s", AP::gps().board_serial_num(0));
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GNSS = Unknown");
        }
        if (strlen(AP::gps().rtx_subs(0)) != 0) { // checking only for GNSS first instance
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s", AP::gps().rtx_subs(0));
        }
        if (custom_log_name != nullptr) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "MID = %s", custom_log_name);
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "No MISSION_ID");
        }
        gcs().request_cc_for("CC_VERSION");
        hal.scheduler->delay(5);
        gcs().request_app_for("APP_VERSION");
        hal.scheduler->delay(5);
        gcs().request_cc_for("DRONE_ID");
        hal.scheduler->delay(5);
        gcs().request_cc_for("UUID");
        hal.scheduler->delay(5);
    }

    static uint8_t counter[4];
    const uint8_t counter_limit = 200;
    if (!_initialised) {
        if (++counter[0] > counter_limit) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Logger: not initialised %s", last_io_operation);
            gcs().send_error_code("0x3002", "Logger: not initialised %s", last_io_operation);
        }
        return true;
    }
    counter[0] = 0;
    if (recent_open_error()) {
        if (++counter[1] > counter_limit) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Logger: open error %s", last_io_operation);
            gcs().send_error_code("0x3E02", "Logger: open error %s", last_io_operation);
        }
        return true;
    }
    counter[1] = 0;
    if (!io_thread_alive()) {
        // No heartbeat in a second.  IO thread is dead?! Very Not Good.
        if ((tnow_ms - _io_timer_heartbeat) >= 20000) {
            // Print IO thread is dead only after 20 seconds of inactivity
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Logger: IO thread dead %s", last_io_operation);
            gcs().send_error_code("0x3E03", "Logger: IO thread dead %s", last_io_operation);
        }
        if (++counter[2] > counter_limit) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Logger: IO thread dead (%u) %s", (uint8_t)((tnow_ms - _io_timer_heartbeat)/1000), last_io_operation);
            gcs().send_error_code("0x3E04", "Logger: IO thread dead (%u) %s", (uint8_t)((tnow_ms - _io_timer_heartbeat)/1000), last_io_operation);
        }
        return true;
    }
    counter[2] = 0;
    if (_last_write_failed) {
        if (++counter[3] > counter_limit) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Logger: write failed %s", last_io_operation);
            gcs().send_error_code("0x3E05", "Logger: write failed %s", last_io_operation);
        }
        return true;
    }
    counter[3] = 0;

    return false;
}

/*
  erase another file in async erase operation
 */
void AP_Logger_File::erase_next(void)
{
    char *fname = _log_file_name(erase.log_num);
    if (fname == nullptr) {
        erase.log_num = 0;
        return;
    }

    AP::FS().unlink(fname);
    free(fname);

    erase_other_files_next(3);
    erase.log_num++;
    if (erase.log_num <= MAX_LOG_FILES) {
        return;
    }
    
    fname = _lastlog_file_name();
    if (fname != nullptr) {
        AP::FS().unlink(fname);
        free(fname);
    }

    _cached_oldest_log = 0;

    erase_other_files_next(-1);
    erase.log_num = 0;
}

/*
  erase another file in async erase operation
 */
void AP_Logger_File::erase_other_files_next(int iter_times)
{
    static uint32_t gps_log_num = 0;
    static uint32_t tlg_log_num = 0;

    if (iter_times == -1) {
        gps_log_num = 0;
        tlg_log_num = 0;
        return;
    }

    // deleting respective TXT file
    char *txtfname = nullptr;  
    if (asprintf(&txtfname, "%s/%08u.TXT", _log_directory, (unsigned)erase.log_num) == -1) {
        return; 
    }
    if (txtfname == nullptr) {
        return;
    }
    if (file_exists(txtfname)) {
        AP::FS().unlink(txtfname);
    }
    free(txtfname);

    // deleting gps raw logs sequentially
    for(int i = 0; i < iter_times; i++) {
        gps_log_num++;
        char *gpsfname = nullptr;
        if (asprintf(&gpsfname, "%s/gps1_%05u_raw.log", _log_directory, (unsigned)gps_log_num) == -1) {
            return; 
        }
        if (gpsfname == nullptr) {
            return;
        }
        if (file_exists(gpsfname)) {
            AP::FS().unlink(gpsfname);
        }
        free(gpsfname);

        tlg_log_num++;
        for(int id = 0; id < 10; id++) {
            char *tlgfname = nullptr;
            if (asprintf(&tlgfname, "%s/tlg%01u_%05u_raw.log", _log_directory, (unsigned)id, (unsigned)tlg_log_num) == -1) {
                return; 
            }
            if (tlgfname == nullptr) {
                return;
            }
            if (file_exists(tlgfname)) {
                AP::FS().unlink(tlgfname);
            }
            free(tlgfname);
        }
    }
    return;
}

#endif // HAL_LOGGING_FILESYSTEM_ENABLED

