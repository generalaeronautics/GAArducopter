#include <ch.h>
#include "Copter.h"
#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_CANManager/AP_SLCANIface.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <AP_HAL_ChibiOS/UARTDriver.h>
#include <cstdio>


#define READ_BUFF_SIZE 24
#define RESP_BUF_SIZE 12



AP_HAL::UARTDriver *ptr;
#define HAL_BOARD_LOG_DIRECTORY "/APM/LOGS"
const char *lastLog = "/APM/LOGS/LASTLOG.TXT";
//char absPath[20];
static THD_WORKING_AREA(sdCardReaderThread, 1024 );
static void cardReaderThread(void *arg);

//#include "AP_Filesystem.h"
extern "C" {
void can_printf(const char *fmt, ...);
}

#ifdef USERHOOK_INIT
void Copter::userhook_init()
{
    thread_t *tp = chThdCreateStatic(sdCardReaderThread,
                                   sizeof(sdCardReaderThread),
                                   NORMALPRIO,          /* Initial priority.    */
                                   cardReaderThread,    /* Thread function.     */
                                   NULL);
    tp = tp;
    
}
#endif

#ifdef USERHOOK_FASTLOOP
void Copter::userhook_FastLoop()
{
    // put your 100Hz code here
}
#endif

#ifdef USERHOOK_50HZLOOP
void Copter::userhook_50Hz()
{
    // put your 50Hz code here
}
#endif

#ifdef USERHOOK_MEDIUMLOOP
void Copter::userhook_MediumLoop()
{
    // put your 10Hz code here
}
#endif

#ifdef USERHOOK_SLOWLOOP
void Copter::userhook_SlowLoop()
{
    // put your 3.3Hz code here
}
#endif

#ifdef USERHOOK_SUPERSLOWLOOP
void Copter::userhook_SuperSlowLoop()
{
    // put your 1Hz code here
}
#endif

/*uint32_t cobsEncode(const void *data, uint32_t length, uint8_t *buffer)
{
	assert(data && buffer);

	uint8_t *encode = buffer; // Encoded byte pointer
	uint8_t *codep = encode++; // Output code pointer
	uint8_t code = 1; // Code value

	for (const uint8_t *byte = (const uint8_t *)data; length--; ++byte)
	{
		if (*byte) // Byte not zero, write it
			*encode++ = *byte, ++code;

		if (!*byte || code == 0xff) // Input is zero or block completed, restart
		{
			*codep = code, code = 1, codep = encode;
			if (!*byte || length)
				++encode;
		}
	}
	*codep = code; // Write final code value

	return (uint32_t)(encode - buffer);
}
*/

char* itoa(int val, int base){

    static char buf[32] = {0};

    int i = 30;

    for(; val && i ; --i, val /= base)

        buf[i] = "0123456789abcdef"[val % base];

    return &buf[i+1];

}

static THD_FUNCTION(cardReaderThread, arg) 
{
    //static uint64_t nSize = 0;
    
    //auto *uart = hal.serial(6);
	//int nRet = -1;
	struct dirent *de;
	int fd = -1;
	static uint8_t writeBuff[RESP_BUF_SIZE];
	int n;
	int nFileNo = 0;
	char *pEnd;
	static char oldFile[24];
	static char newFile[24];
	
	

	auto *d = AP::FS().opendir( HAL_BOARD_LOG_DIRECTORY );
	
	fd = AP::FS().open(lastLog, O_RDWR);

	if( fd < -1 )
	{
		printf("Failed to open the logfile\r\n");
	}

	n = AP::FS().read(fd, writeBuff, RESP_BUF_SIZE );
								//printf("n =%ld\r\n", n );
								AP::FS().fsync(fd);
	
	
	if( n < 0 )
	{
		printf("Not able to read file\r\n");
	}

	nFileNo = strtol( (const char*)writeBuff, &pEnd, 10);

	printf("File Number =%d\r\n", nFileNo );
	AP::FS().close(fd);
	if( nFileNo >= 50)
	{
		fd = AP::FS().unlink("/APM/LOGS/00000001.BIN");
		chThdSleepMilliseconds(200);
		// this is time to rename all the log files
		//AP::FS().rename("/APM/LOGS/00000002.BIN", "/APM/LOGS/00000001.BIN" );
		chThdSleepMilliseconds(1);
		for(n=2; n <= 50; n++)
		{
			memset(newFile, 0, sizeof(newFile) );
			memset(oldFile, 0, sizeof(oldFile) );

			if(n >= 10 )
			{
				//sprintf(newFile, "/APM/LOGS/000000%d.BIN", n-1 );
				strcpy(newFile, "/APM/LOGS/000000");
				if( (n-1) < 10 )
				{
					strcpy(newFile, "/APM/LOGS/0000000");
				}
				strcat(newFile, itoa(n-1, 10));
				strcat(newFile, ".BIN");
				strcpy(oldFile, "/APM/LOGS/000000");
				strcat(oldFile, itoa(n, 10));
				strcat(oldFile, ".BIN");
			}
			else
			{
				strcpy(newFile, "/APM/LOGS/0000000");
				strcat(newFile, itoa(n-1, 10));
				strcat(newFile, ".BIN");
				strcpy(oldFile, "/APM/LOGS/0000000");
				strcat(oldFile, itoa(n, 10));
				strcat(oldFile, ".BIN");
			}
			printf("New File  & Old File =%s : %s\r\n", newFile, oldFile);
			AP::FS().rename(oldFile, newFile );
			chThdSleepMilliseconds(1);
		}


		printf("Resetting the file number\r\n");
		memset(writeBuff, 0, sizeof(writeBuff) );
		// delete the file first
		fd = AP::FS().unlink("/APM/LOGS/00000050.BIN");

		if( fd < 0 )
		{
			printf("Failed to delete the file =%d\r\n", fd);
		}
		else
		{
			printf("Deleted the file\r\n");
		}
		
	}
	
	
 
    while (true) 
    {
        chThdSleepMilliseconds(50);
        //uart->write(cData, 24 );                                                                   
        // wait for the command from CC
		//memset(readBuff, 0, sizeof(readBuff) ); 
		
		//nRet = uart->read(readBuff, READ_BUFF_SIZE);

		for(de = AP::FS().readdir(d); de; de = AP::FS().readdir(d) )
		{
			printf("Filename =%s\r\n", (char*)de->d_name  );

		}
		chThdSleepMilliseconds(200);
		{
			
		}
		


    }
}

#ifdef USERHOOK_AUXSWITCH
void Copter::userhook_auxSwitch1(uint8_t ch_flag)
{
    // put your aux switch #1 handler here (CHx_OPT = 47)
}

void Copter::userhook_auxSwitch2(uint8_t ch_flag)
{
    // put your aux switch #2 handler here (CHx_OPT = 48)
}

void Copter::userhook_auxSwitch3(uint8_t ch_flag)
{
    // put your aux switch #3 handler here (CHx_OPT = 49)
}
#endif
