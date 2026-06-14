#ifndef _sdspi_h_
#define _sdspi_h_

#include <string.h>
#include <sys/unistd.h>
#include <sys/stat.h>
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include "esp_log.h"

#define EXAMPLE_MAX_CHAR_SIZE 64

#define MOUNT_POINT "/sdcard" // π“‘ÿµ„√˚≥∆

esp_err_t sdcard_init(void);
esp_err_t sdcard_write_txt(const char *filename, const char *content);
esp_err_t sdcard_read_txt(const char *filename, char *buffer, size_t buf_size);
// void sdcard_deinit(void);
sdmmc_card_t *get_sd_card_handle(void);
void sdcard_GPStask(uint8_t *uart_buffer, char *utc_time, char *Lat, char *Lon, char *Speed,
                    char *Speed_raw, char *utc_day);
void sdcard_AK09911Ctask(char *MagX, char *MagY, char *MagZ);
void sdcard_AS5600task(char *ANGLE);
void sdcard_MPU6050task(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                        int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ);

#endif