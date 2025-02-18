#include "Copter.h"

#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
#include <ch.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_CANManager/AP_SLCANIface.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <AP_HAL_ChibiOS/UARTDriver.h>
#include <cstdio>
#include <sys/stat.h>

#define READ_BUFF_SIZE 24
#define RESP_BUF_SIZE 12

AP_HAL::UARTDriver *ptr;
#define HAL_BOARD_LOG_DIRECTORY "/APM/LOGS"
#define RENAME_LOG_FILES 0
#define VALID_LOG_FILE_MIN_SIZE_MB 15.1
#define MAX_INVALID_LOG_FILE_COUNT 25 

const char *lastLog = "/APM/LOGS/LASTLOG.TXT";
static THD_WORKING_AREA(sdCardReaderThread, 1024);
static void cardReaderThread(void *arg);
static int16_t nFileMax = -1;

extern "C" {
void can_printf(const char *fmt, ...);
}

static bool file_exists(const char *filename, struct stat &st)
{
    EXPECT_DELAY_MS(3000);
    if (AP::FS().stat(filename, &st) == -1) {
        // hopefully errno==ENOENT.  If some error occurs it is
        // probably better to assume this file exists.
        return false;
    }
    return true;
}

static THD_FUNCTION(cardReaderThread, arg) {
    int fd = -1;
    static uint8_t writeBuff[RESP_BUF_SIZE];
    int nFileNo = 0;
    char *pEnd;
    static char oldFile[24];
    static char oldTXTFile[24];

    fd = AP::FS().open(lastLog, O_RDWR);
    if (fd < -1) {
        printf("Failed to open the logfile\r\n");
    }
    int nsz = AP::FS().read(fd, writeBuff, RESP_BUF_SIZE);
    AP::FS().fsync(fd);
    if (nsz < 0) {
        printf("Not able to read file\r\n");
    }
    nFileNo = strtol((const char*)writeBuff, &pEnd, 10);
    memset(writeBuff, 0, sizeof(writeBuff));
    printf("File Number = %d\r\n", nFileNo);
	AP::FS().close(fd);

    if (nFileNo >= nFileMax) {
        // deleting the older files, and keeping only the latest (nFileMax-1) no. of files
        uint16_t invalid_logs_counter = 0;
        bool force_delete = false;
        for (uint16_t n = (nFileNo-nFileMax+1); n >= 1; n--) {	
			memset(oldFile, 0, sizeof(oldFile));
            memset(oldTXTFile, 0, sizeof(oldTXTFile));

            snprintf(oldFile, sizeof(oldFile), "%s/%08u.", HAL_BOARD_LOG_DIRECTORY, n);
            memcpy(oldTXTFile, oldFile, sizeof(oldTXTFile));
            
			strcat(oldFile, "BIN");
            strcat(oldTXTFile, "TXT");

            struct stat st;   
            bool run_section = true;
            if (file_exists(oldFile, st)) {
                if (!force_delete) {
                    float file_size_mb = ((float)(st.st_size)) / 1024.0 / 1024.0;
                    if (file_size_mb <= VALID_LOG_FILE_MIN_SIZE_MB) {
                        invalid_logs_counter++;
                        force_delete = invalid_logs_counter >= MAX_INVALID_LOG_FILE_COUNT;
                        run_section = force_delete;
                    }
                }

                if (run_section) {
                    AP::FS().unlink(oldFile);
                    chThdSleepMilliseconds(1);
                }
            }
            if (run_section && file_exists(oldTXTFile, st)) {
                AP::FS().unlink(oldTXTFile);
                chThdSleepMilliseconds(1);
            }
		}
        chThdSleepMilliseconds(200);


#if RENAME_LOG_FILES
        // Renaming the files in-order, starting from 1
        static char newFile[24];
        static char newTXTFile[24];
		uint8_t file_no = 1;
        for (uint16_t n = (nFileNo-nFileMax+2); n <= nFileNo; n++) {
            memset(newFile, 0, sizeof(newFile));
            memset(oldFile, 0, sizeof(oldFile));
            memset(newTXTFile, 0, sizeof(newTXTFile));
            memset(oldTXTFile, 0, sizeof(oldTXTFile));

            snprintf(oldFile, sizeof(oldFile), "%s/%08u.", HAL_BOARD_LOG_DIRECTORY, n);
            snprintf(newFile, sizeof(newFile), "%s/%08u.", HAL_BOARD_LOG_DIRECTORY, file_no);
            memcpy(oldTXTFile, oldFile, sizeof(oldTXTFile));
            memcpy(newTXTFile, newFile, sizeof(newTXTFile));
            
			strcat(oldFile, "BIN");
			strcat(newFile, "BIN");
            strcat(oldTXTFile, "TXT");
            strcat(newTXTFile, "TXT");

            if (file_exists(oldFile)) {
                AP::FS().rename(oldFile, newFile);
                chThdSleepMilliseconds(1);
                if (file_exists(oldTXTFile)) {
                    AP::FS().rename(oldTXTFile, newTXTFile);
                    chThdSleepMilliseconds(1);
                }
                printf("New File & Old File = %s : %s\r\n", newFile, oldFile);                        
            }
            file_no++;
            chThdSleepMilliseconds(1);
        }

        printf("Resetting the file number in LASTLOG.TXT\r\n");
		fd = AP::FS().open(lastLog, O_WRONLY|O_CREAT);
		char lastLogFile[30];
		snprintf(lastLogFile, sizeof(lastLogFile), "%u\r\n", (file_no-1));
		AP::FS().write(fd, lastLogFile, strlen(lastLogFile));
        AP::FS().close(fd);
#endif
    }

    // struct dirent *de;
    // auto *d = AP::FS().opendir(HAL_BOARD_LOG_DIRECTORY);
    // while (true) {
    //     chThdSleepMilliseconds(50);
    //     for (de = AP::FS().readdir(d); de; de = AP::FS().readdir(d)) {
    //         printf("Filename = %s\r\n", (char*)de->d_name);
    //     }
    //     chThdSleepMilliseconds(200);
    // }
}
#endif

#ifdef USERHOOK_INIT
void Copter::userhook_init() {
    // put your initialisation code here
    // this will be called once at start-up    
#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
    nFileMax = g2.log_rotation_num;
    if (nFileMax >= 10) {
        thread_t *tp = chThdCreateStatic(sdCardReaderThread,
                                        sizeof(sdCardReaderThread),
                                        NORMALPRIO,
                                        cardReaderThread,
                                        NULL);
        tp = tp;
    }
#endif
}
#endif

#ifdef USERHOOK_FASTLOOP
void Copter::userhook_FastLoop() {
    // put your 100Hz code here
}
#endif

#ifdef USERHOOK_50HZLOOP
void Copter::userhook_50Hz() {
    // put your 50Hz code here
}
#endif

#ifdef USERHOOK_MEDIUMLOOP
void Copter::userhook_MediumLoop() {
    // put your 10Hz code here
}
#endif

#ifdef USERHOOK_SLOWLOOP
void Copter::userhook_SlowLoop() {
    // put your 3.3Hz code here
}
#endif

#ifdef USERHOOK_SUPERSLOWLOOP
void Copter::userhook_SuperSlowLoop() {
    // put your 1Hz code here
}
#endif

#ifdef USERHOOK_AUXSWITCH
void Copter::userhook_auxSwitch1(uint8_t ch_flag) {
    // put your aux switch #1 handler here (CHx_OPT = 47)
}

void Copter::userhook_auxSwitch2(uint8_t ch_flag) {
    // put your aux switch #2 handler here (CHx_OPT = 48)
}

void Copter::userhook_auxSwitch3(uint8_t ch_flag) {
    // put your aux switch #3 handler here (CHx_OPT = 49)
}
#endif
