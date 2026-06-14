#include "driver/uart.h"
#include "driver/gpio.h"
#include <stdio.h>
#include <esp_log.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <ctype.h>
#include <string.h>
#include "sdspi.h"

// char utc_time[14] = {0}, Lat[15], Lon[15], Speed[10], Speed_raw[10], utc_day[10] = {0};

void GPS_init(void)
{
    static uint8_t GPS_Init_buffer[64];
    const char *init_cmd = "$PCAS02,100*1E\r\n";
    strcpy((char *)GPS_Init_buffer, init_cmd);
    int cmd_len = strlen((char *)GPS_Init_buffer);
    uart_write_bytes(UART_NUM_2, GPS_Init_buffer, cmd_len);
    init_cmd = "$PCAS03,0,0,0,0,1,0,0,0,0,0,,,0,0*03\r\n";
    strcpy((char *)GPS_Init_buffer, init_cmd);
    cmd_len = strlen((char *)GPS_Init_buffer);
    uart_write_bytes(UART_NUM_2, GPS_Init_buffer, cmd_len);
}

void GPS_Read_Data(char *utc_time, char *Lat, char *Lon, char *Speed, char *Speed_raw, char *utc_day,
                   char *Data_Status, char *N_OR_S, char *W_OR_E)
{
    uint8_t uart_buffer[1024];
    int rec = uart_read_bytes(UART_NUM_2, uart_buffer, 1024, pdMS_TO_TICKS(50));
    if (rec && uart_buffer[0] == '$' && uart_buffer[3] == 'R' && uart_buffer[4] == 'M' && uart_buffer[5] == 'C')
    {
        int i = 7;
        while (uart_buffer[i] != ',' && i < rec)
        {
            utc_time[i - 7] = uart_buffer[i];
            i++;
        }
        i++;
        if (uart_buffer[i] != ',' && i < rec)
        {
            *Data_Status = uart_buffer[i];
            i++;
        }
        i++;
        int8_t Lat_sign = 0;
        while (uart_buffer[i] != ',' && i < rec)
        {
            Lat[Lat_sign] = uart_buffer[i];
            i++;
            Lat_sign++;
        }
        Lat[Lat_sign] = '\0';
        i++;
        if (uart_buffer[i] != ',' && i < rec)
        {
            *N_OR_S = uart_buffer[i];
            i++;
        }
        i++;
        int8_t Lon_sign = 0;
        while (uart_buffer[i] != ',' && i < rec)
        {
            Lon[Lon_sign] = uart_buffer[i];
            i++;
            Lon_sign++;
        }
        Lon[Lon_sign] = '\0';
        i++;
        if (uart_buffer[i] != ',' && i < rec)
        {
            *W_OR_E = uart_buffer[i];
            i++;
        }
        i++;
        int8_t Speed_sign = 0;
        while (uart_buffer[i] != ',' && i < rec)
        {
            Speed[Speed_sign] = uart_buffer[i];
            i++;
            Speed_sign++;
        }
        Speed[Speed_sign] = '\0';
        i++;
        int8_t Speed_raw_sign = 0;
        while (uart_buffer[i] != ',' && i < rec)
        {
            Speed_raw[Speed_raw_sign] = uart_buffer[i];
            i++;
            Speed_raw_sign++;
        }
        Speed_raw[Speed_raw_sign] = '\0';
        i++;
        int8_t utc_day_sign = 0;
        while (uart_buffer[i] != ',' && i < rec)
        {
            utc_day[utc_day_sign] = uart_buffer[i];
            i++;
            utc_day_sign++;
        }
        // utc_day[utc_day_sign] = NULL;
        // ESP_LOGI("Data", "bytes1: %s", &uart_buffer[7]);
        // ESP_LOGI("Data", "bytes2: %s", utc_time);
        // ESP_LOGI("Data", "Data_Status: %c", Data_Status);
        // ESP_LOGI("Data", "Lat: %s", Lat);
        // ESP_LOGI("Data", "N_OR_S: %c", N_OR_S);
        // ESP_LOGI("Data", "Lon: %s", Lon);
        // ESP_LOGI("Data", "W_OR_E: %c", W_OR_E);
        // ESP_LOGI("Data", "Speed: %s", Speed);
        // ESP_LOGI("Data", "Speed_raw: %s", Speed_raw);
        // ESP_LOGI("Data", "Utc_day: %s", utc_day);
        sdcard_GPStask(uart_buffer, utc_time, Lat, Lon, Speed,
                       Speed_raw, utc_day);
    }
}
