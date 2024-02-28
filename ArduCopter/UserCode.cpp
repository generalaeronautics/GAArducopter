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
const char *lastLog = "/APM/LOGS/LASTLOG.TXT";
static THD_WORKING_AREA(sdCardReaderThread, 1024);
static void cardReaderThread(void *arg);
static int8_t nFileMax = -1;

extern "C" {
void can_printf(const char *fmt, ...);
}

char* itoa(int val, int base){
    static char buf[32] = {0};
    int i = 30;
    for(; val && i; --i, val /= base)
        buf[i] = "0123456789abcdef"[val % base];
    return &buf[i+1];
}

static bool file_exists(const char *filename)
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

static THD_FUNCTION(cardReaderThread, arg) {
    struct dirent *de;
    int fd = -1;
    static uint8_t writeBuff[RESP_BUF_SIZE];
    int n;
    int nFileNo = 0;
    char *pEnd;
    static char oldFile[24];
    static char newFile[24];
    static char oldTXTFile[24];
    static char newTXTFile[24];    
    auto *d = AP::FS().opendir(HAL_BOARD_LOG_DIRECTORY);
    fd = AP::FS().open(lastLog, O_RDWR);
    if (fd < -1) {
        printf("Failed to open the logfile\r\n");
    }
    n = AP::FS().read(fd, writeBuff, RESP_BUF_SIZE);
    AP::FS().fsync(fd);
    if (n < 0) {
        printf("Not able to read file\r\n");
    }
    nFileNo = strtol((const char*)writeBuff, &pEnd, 10);
    printf("File Number = %d\r\n", nFileNo);
	AP::FS().close(fd);

    if (nFileNo >= nFileMax)
     {
        for (n = 1; n <= (nFileNo-nFileMax+1); n++) {	
			memset(oldFile, 0, sizeof(oldFile));
            memset(oldTXTFile, 0, sizeof(oldFile));
			if (n < 10) {
				strcpy(oldFile, "/APM/LOGS/0000000");
			} else if (n < 100) {
				strcpy(oldFile, "/APM/LOGS/000000");
			} else {
				strcpy(oldFile, "/APM/LOGS/00000");
			}			
			strcat(oldFile, itoa(n, 10));
            memcpy(oldTXTFile, oldFile, sizeof(oldTXTFile));
            strcat(oldTXTFile, ".TXT");
			strcat(oldFile, ".BIN");

			AP::FS().unlink(oldFile);
            if (file_exists(oldTXTFile)) {
                AP::FS().unlink(oldTXTFile);
            }
		}

        chThdSleepMilliseconds(200);
        chThdSleepMilliseconds(1);
		uint file_no = 1;
        for (n = (nFileNo-nFileMax+2); n <= nFileNo; n++) {
            memset(newFile, 0, sizeof(newFile));
            memset(oldFile, 0, sizeof(oldFile));
            memset(newTXTFile, 0, sizeof(newFile));
            memset(oldTXTFile, 0, sizeof(oldFile));            
            if (n >= 10) {
                if (file_no < 10) {
                    strcpy(newFile, "/APM/LOGS/0000000");
                } else {
                    strcpy(newFile, "/APM/LOGS/000000");
                }
                strcat(newFile, itoa(file_no, 10));
                //strcat(newFile, ".BIN");

                if (n >= 100) {
                    strcpy(oldFile, "/APM/LOGS/00000");
                } else {
                    strcpy(oldFile, "/APM/LOGS/000000");
                }
                strcat(oldFile, itoa(n, 10));
                //strcat(oldFile, ".BIN");
            } else {
                strcpy(newFile, "/APM/LOGS/0000000");
                strcat(newFile, itoa(file_no, 10));
                //strcat(newFile, ".BIN");
                strcpy(oldFile, "/APM/LOGS/0000000");
                strcat(oldFile, itoa(n, 10));
                //strcat(oldFile, ".BIN");
            }
            
            memcpy(oldTXTFile, oldFile, sizeof(oldTXTFile));
            strcat(oldTXTFile, ".TXT");
            strcat(oldFile, ".BIN");

            if (file_exists(oldTXTFile)) {
                memcpy(newTXTFile, newFile, sizeof(newTXTFile));
                strcat(newTXTFile, ".TXT");
                AP::FS().rename(oldTXTFile, newTXTFile);
            }
            strcat(newFile, ".BIN");
            AP::FS().rename(oldFile, newFile);

            printf("New File & Old File = %s : %s\r\n", newFile, oldFile);                        
            chThdSleepMilliseconds(1);
			file_no++;
        }

        printf("Resetting the file number\r\n");
        memset(writeBuff, 0, sizeof(writeBuff));

		fd = AP::FS().open(lastLog, O_WRONLY|O_CREAT);
		char lastLogFile[30];
		snprintf(lastLogFile, sizeof(lastLogFile), "%u\r\n", (file_no-1));
		AP::FS().write(fd, lastLogFile, strlen(lastLogFile));
        AP::FS().close(fd);
    }

    while (true) {
        chThdSleepMilliseconds(50);
        for (de = AP::FS().readdir(d); de; de = AP::FS().readdir(d)) {
            printf("Filename = %s\r\n", (char*)de->d_name);
        }
        chThdSleepMilliseconds(200);
    }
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
