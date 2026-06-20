/*
 * Storage.c
 *
 *  Created on: Jun 20, 2026
 *      Author: Black Mambi
 */


#include "Storage.h"
  // gives you FATFS, FIL, FRESULT, f_mount, f_open, etc.
#include <stdio.h>
#include <string.h>

#define STORAGE_FILENAME   "write.txt"

static FATFS fs;
static bool mount_success = false;

bool storage_init(void)
{
    mount_success = false;

    printf("Initializing SD card...\r\n");

    FRESULT res = f_mount(&fs, "", 1);

    switch (res)
    {
        case FR_OK:
            printf("SD Status: OK (Operation successful)\r\n");
            mount_success = true;
            break;

        case FR_INT_ERR:
            printf("SD Error: Internal error / Assertion failed\r\n");
            break;

        case FR_INVALID_DRIVE:
            printf("SD Error: Invalid drive number\r\n");
            break;

        case FR_NOT_READY:
            printf("SD Error: Drive not ready (card not inserted/init failed)\r\n");
            break;

        default:
            printf("SD Error: Unknown error code = %d\r\n", res);
            break;
    }

    return mount_success;
}

bool storage_write_data(const char *data)
{
    if (data == NULL || data[0] == '\0')
    {
        return false;
    }

    if (!mount_success)
    {
        printf("Storage mount failed or not mounted! Try again\r\n");
        return false;
    }

    bool write_success = false;
    FIL file;

    FRESULT res = f_open(&file, STORAGE_FILENAME, FA_OPEN_ALWAYS | FA_WRITE);
    if (res != FR_OK)
    {
        printf("Failed to open file for writing, err=%d\r\n", res);
        return false;
    }

    /* move to end of file so we always append */
    f_lseek(&file, f_size(&file));

    char line[128];
    int len = snprintf(line, sizeof(line), "<%s>\r\n", data);

    UINT bw = 0;
    res = f_write(&file, line, (UINT)len, &bw);

    if (res == FR_OK && bw == (UINT)len)
    {
        printf("File written, bytes=%u, Data=%s", bw,line);
        write_success = true;
    }
    else
    {
        printf("Write failed, res=%d, bytes=%u\r\n", res, bw);
    }

    f_close(&file);
    return write_success;
}
