#ifndef _GPS_h_
#define _GPS_h_

#include "driver/uart.h"
#include "driver/gpio.h"
#include <stdio.h>
#include <esp_log.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void GPS_init(void);
void GPS_Read_Data(uint8_t *utc_time, uint8_t *Lat, uint8_t *Lon, uint8_t *Speed, uint8_t *Speed_raw, uint8_t *utc_day,
                   char *Data_Status, char *N_OR_S, char *W_OR_E);

#endif