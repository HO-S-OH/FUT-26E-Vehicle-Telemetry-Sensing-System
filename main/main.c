#include <stdio.h>
#include <esp_log.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "driver/gpio.h"
#include <ctype.h>
#include "rom/ets_sys.h"

#include "TWAI.h"
#include "sdspi.h"

#include "AK09911C.h"

#include "AS5600.h"

#include "ADCNTC.h"

#include "serial.h"
#include "driver/uart.h"
#include "GPS.h"

// IIC头文件
#include "iic.h"
#include "MPU6050.h"

#include "CD74HC4067PWR.h"

#include "SUSADC.h"

// char Begin_write_buffer[32] = {0};

// void Init_task(void *param)
// {
//     IIC_Init(GPIO_NUM_17, GPIO_NUM_18);
//     // uart_init();
//     while (1)
//     {
//         vTaskDelay(pdMS_TO_TICKS(1000));
//     }
//     // vTaskDelete(NULL); // 删除当前任务，合法退出
// }

// 串口任务
// void Uart_Task(void *param)
// {
//     uart_init();
//     static uint8_t uart_buffer[1024];

//     while (1)
//     {
//         int rec = uart_read_bytes(UART_NUM_2, uart_buffer, 1024, pdMS_TO_TICKS(50));
//         if (rec)
//         {
//             // uart_write_bytes(UART_NUM_2, uart_buffer, rec);
//             ESP_LOGI("Data", "bytes: %s", uart_buffer);
//         }
//         vTaskDelay(pdMS_TO_TICKS(100));
//     }
// }

// 串口任务
// char utc_time[14] = {0}, Lat[15], Lon[15], Speed[10], Speed_raw[10], utc_day[10] = {0};

// void GPS_Task(void *param)
// {
//     uart_init();

//     static uint8_t GPS_Init_buffer[64];
//     const char *init_cmd = "$PCAS02,100*1E\r\n"; // 加\r\n适配仪表换行
//     strcpy((char *)GPS_Init_buffer, init_cmd);   // 转换为char*避免类型警告

//     //  正确获取指令实际长度（而非数组总长度）
//     int cmd_len = strlen((char *)GPS_Init_buffer);
//     uart_write_bytes(UART_NUM_2, GPS_Init_buffer, cmd_len);

//     init_cmd = "$PCAS03,0,0,0,0,1,0,0,0,0,0,,,0,0*03\r\n"; // 加\r\n适配仪表换行
//     strcpy((char *)GPS_Init_buffer, init_cmd);             // 转换为char*避免类型警告

//     //  正确获取指令实际长度（而非数组总长度）
//     cmd_len = strlen((char *)GPS_Init_buffer);
//     uart_write_bytes(UART_NUM_2, GPS_Init_buffer, cmd_len);
//     static uint8_t uart_buffer[1024];

//     char Data_Status = 0, N_OR_S = 0, W_OR_E = 0;

//     while (1)
//     {
//         int rec = uart_read_bytes(UART_NUM_2, uart_buffer, 1024, pdMS_TO_TICKS(50));
//         if (rec && uart_buffer[0] == '$' && uart_buffer[3] == 'R' && uart_buffer[4] == 'M' && uart_buffer[5] == 'C')
//         {
//             int i = 7;
//             while (uart_buffer[i] != ',' && i < rec)
//             {
//                 utc_time[i - 7] = uart_buffer[i];
//                 i++;
//             }
//             i++;
//             if (uart_buffer[i] != ',' && i < rec)
//             {
//                 Data_Status = uart_buffer[i];
//                 i++;
//             }
//             i++;
//             int8_t Lat_sign = 0;
//             while (uart_buffer[i] != ',' && i < rec)
//             {
//                 Lat[Lat_sign] = uart_buffer[i];
//                 i++;
//                 Lat_sign++;
//             }
//             Lat[Lat_sign] = NULL;
//             i++;
//             if (uart_buffer[i] != ',' && i < rec)
//             {
//                 N_OR_S = uart_buffer[i];
//                 i++;
//             }
//             i++;
//             int8_t Lon_sign = 0;
//             while (uart_buffer[i] != ',' && i < rec)
//             {
//                 Lon[Lon_sign] = uart_buffer[i];
//                 i++;
//                 Lon_sign++;
//             }
//             Lon[Lon_sign] = NULL;
//             i++;
//             if (uart_buffer[i] != ',' && i < rec)
//             {
//                 W_OR_E = uart_buffer[i];
//                 i++;
//             }
//             i++;
//             int8_t Speed_sign = 0;
//             while (uart_buffer[i] != ',' && i < rec)
//             {
//                 Speed[Speed_sign] = uart_buffer[i];
//                 i++;
//                 Speed_sign++;
//             }
//             Speed[Speed_sign] = NULL;
//             i++;
//             int8_t Speed_raw_sign = 0;
//             while (uart_buffer[i] != ',' && i < rec)
//             {
//                 Speed_raw[Speed_raw_sign] = uart_buffer[i];
//                 i++;
//                 Speed_raw_sign++;
//             }
//             Speed_raw[Speed_raw_sign] = NULL;
//             i++;
//             int8_t utc_day_sign = 0;
//             while (uart_buffer[i] != ',' && i < rec)
//             {
//                 utc_day[utc_day_sign] = uart_buffer[i];
//                 i++;
//                 utc_day_sign++;
//             }
//             utc_day[utc_day_sign] = NULL;
//             // ESP_LOGI("Data", "bytes1: %s", &uart_buffer[7]);
//             // ESP_LOGI("Data", "bytes2: %s", utc_time);
//             // ESP_LOGI("Data", "Data_Status: %c", Data_Status);
//             // ESP_LOGI("Data", "Lat: %s", Lat);
//             // ESP_LOGI("Data", "N_OR_S: %c", N_OR_S);
//             // ESP_LOGI("Data", "Lon: %s", Lon);
//             // ESP_LOGI("Data", "W_OR_E: %c", W_OR_E);
//             // ESP_LOGI("Data", "Speed: %s", Speed);
//             // ESP_LOGI("Data", "Speed_raw: %s", Speed_raw);
//             // ESP_LOGI("Data", "Utc_day: %s", utc_day);
//             sdcard_GPStask(uart_buffer, (char *)utc_time, (char *)Lat, (char *)Lon, (char *)Speed,
//                            (char *)Speed_raw, (char *)utc_day);
//         }
//         vTaskDelay(pdMS_TO_TICKS(50));
//     }
// }

// int NUM1 = 0, NUM2 = 0;
// // // 中断函数
// static void IRAM_ATTR gpio_isr_handler1(void *arg)
// {
//     NUM1++;
// }

// static void IRAM_ATTR gpio_isr_handler2(void *arg)
// {
//     NUM2++;
// }

// void Sdcardtask(void *param)
// {
//     ESP_LOGI("Sdcardtask", "=== App start ==="); // 确认app_main执行
//     char read_buffer[EXAMPLE_MAX_CHAR_SIZE] = {0};
//     esp_err_t ret;

//     // 1. 初始化SD卡
//     ret = sdcard_init();
//     if (ret != ESP_OK)
//     {
//         ESP_LOGE("Sdcardtask", "SD card init failed");
//         return;
//     }

//     // 2. 准备写入内容（安全处理SD卡名称）
//     char hello_content[EXAMPLE_MAX_CHAR_SIZE];

//     // 获取SD卡句柄（避免直接访问全局变量）
//     sdmmc_card_t *s_card = get_sd_card_handle();
//     if (s_card != NULL)
//     {
//         // 检查SD卡名称是否有效（数组内容而非地址）
//         int has_valid_char = 0;
//         for (int i = 0; i < sizeof(s_card->cid.name); i++)
//         {
//             if (s_card->cid.name[i] != '\0' && s_card->cid.name[i] != ' ')
//             {
//                 has_valid_char = 1;
//                 break;
//             }
//         }
//     }

//     const char *begin_file = MOUNT_POINT "/begin.txt";
//     uint16_t SDcard_timer = 0;
//     sdcard_read_txt(begin_file, read_buffer, sizeof(read_buffer));
//     ESP_LOGI("sdcard", "ReadData: %s", read_buffer);
//     SDcard_timer = (uint16_t)atoi(read_buffer);
//     SDcard_timer++;
//     snprintf(Begin_write_buffer, sizeof(Begin_write_buffer), "%u\n", SDcard_timer);
//     FILE *f = fopen(begin_file, "w");
//     fprintf(f, "%s", Begin_write_buffer);
//     fclose(f);

//     // const char *GPS_star_file = MOUNT_POINT "/GPS.txt";
//     // sdcard_write_txt(GPS_star_file, "-----------------------------\n");
//     // sdcard_write_txt(GPS_star_file, "Start Number:");
//     // sdcard_write_txt(GPS_star_file, (char *)Begin_write_buffer);
//     // sdcard_write_txt(GPS_star_file, "\n-----------------------------\n");
//     // ESP_LOGI("GPS", "Start Number: %s", Begin_write_buffer);

//     // const char *AK09911C_star_file = MOUNT_POINT "/AK09911C.txt";
//     // sdcard_write_txt(AK09911C_star_file, "-----------------------------\n");
//     // sdcard_write_txt(AK09911C_star_file, "Start Number:");
//     // sdcard_write_txt(AK09911C_star_file, (char *)Begin_write_buffer);
//     // sdcard_write_txt(AK09911C_star_file, "\n");
//     // sdcard_write_txt(AK09911C_star_file, "-----------------------------\n");
//     // ESP_LOGI("AK09911C", "Start Number: %s", Begin_write_buffer);

//     // const char *AS5600_star_file = MOUNT_POINT "/AS5600.txt";
//     // sdcard_write_txt(AS5600_star_file, "-----------------------------\n");
//     // sdcard_write_txt(AS5600_star_file, "Start Number:");
//     // sdcard_write_txt(AS5600_star_file, (char *)Begin_write_buffer);
//     // sdcard_write_txt(AS5600_star_file, "\n");
//     // sdcard_write_txt(AS5600_star_file, "-----------------------------\n");
//     // ESP_LOGI("AS5600", "Start Number: %s", Begin_write_buffer);

//     // const char *MPU6050_star_file = MOUNT_POINT "/MPU6050.txt";
//     // sdcard_write_txt(MPU6050_star_file, "-----------------------------\n");
//     // sdcard_write_txt(MPU6050_star_file, "Start Number:");
//     // sdcard_write_txt(MPU6050_star_file, (char *)Begin_write_buffer);
//     // sdcard_write_txt(MPU6050_star_file, "\n");
//     // sdcard_write_txt(MPU6050_star_file, "-----------------------------\n");
//     // ESP_LOGI("MPU6050", "Start Number: %s", Begin_write_buffer);
//     vTaskDelete(NULL);
// }

// void Adctask(void *param)
// {
//     adc_basic_init(); // 初始化ADC

//     while (1)
//     {
//         uint16_t raw = adc_get_data_raw();
//         // const char *adc_file = MOUNT_POINT "/adc.txt";
//         // char ADCdata[20];
//         // // sdcard_write_txt(adc_file, "UTC Time: ");
//         // // sdcard_write_txt(adc_file, (char *)utc_time);
//         // // sdcard_write_txt(adc_file, (char *)utc_day);
//         // sdcard_write_txt(adc_file, "\n-----------------------------\n");
//         // snprintf(ADCdata, sizeof(ADCdata), "\n%u", raw);
//         // sdcard_write_txt(adc_file, ADCdata);
//         // sdcard_write_txt(adc_file, "\n");
//         ESP_LOGI("main", "Current raw: %d", raw);
//         vTaskDelay(pdMS_TO_TICKS(1000));
//     }
// }

// void SUADC_Task(void *param)
// {
//     susadc_basic_init(); // 初始化ADC

//     while (1)
//     {
//         uint16_t raw = susadc_get_data_raw(1);
//         // const char *adc_file = MOUNT_POINT "/adc.txt";
//         // char ADCdata[20];
//         // // sdcard_write_txt(adc_file, "UTC Time: ");
//         // // sdcard_write_txt(adc_file, (char *)utc_time);
//         // // sdcard_write_txt(adc_file, (char *)utc_day);
//         // sdcard_write_txt(adc_file, "\n-----------------------------\n");
//         // snprintf(ADCdata, sizeof(ADCdata), "\n%u", raw);
//         // sdcard_write_txt(adc_file, ADCdata);
//         // sdcard_write_txt(adc_file, "\n");
//         ESP_LOGI("main", "Current raw: %d", raw);
//         vTaskDelay(pdMS_TO_TICKS(1000));
//     }
// }

// void AK09911C_Task(void *param)
// {
//     AK09911C_Init();
//     AK09911C_config();
//     ESP_LOGI("AK09911C", "Initialization complete");
//     // const char *AK09911C_file = MOUNT_POINT "/AK09911C.txt";
//     uint8_t data;
//     AK09911C_Read_word(AK09911C_ST1, &data);
//     // char buffer[32];
//     ESP_LOGI("Data", "Data: %02X", data);
//     while (1)
//     {
//         int16_t MagX, MagY, MagZ;
//         AK09911C_Read_Ifo(&MagX, &MagY, &MagZ);
//         // sdcard_write_txt(AK09911C_file, "UTC Time: ");
//         // sdcard_write_txt(AK09911C_file, (char *)utc_time);
//         // sdcard_write_txt(AK09911C_file, (char *)utc_day);
//         // sdcard_write_txt(AK09911C_file, "\n-----------------------------\n");
//         // sdcard_write_txt(AK09911C_file, "MagX: ");
//         // sprintf(buffer, "%d", MagX);
//         // sdcard_write_txt(AK09911C_file, buffer);
//         // sdcard_write_txt(AK09911C_file, "\nMagY: ");
//         // sprintf(buffer, "%d", MagY);
//         // sdcard_write_txt(AK09911C_file, buffer);
//         // sdcard_write_txt(AK09911C_file, "\nMagZ: ");
//         // sprintf(buffer, "%d", MagZ);
//         // sdcard_write_txt(AK09911C_file, buffer);
//         // sdcard_write_txt(AK09911C_file, "\n-----------------------------\n");
//         ESP_LOGI("MagX", "MagX: %d", MagX);
//         ESP_LOGI("MagY", "MagY: %d", MagY);
//         ESP_LOGI("MagZ", "MagZ: %d", MagZ);
//         vTaskDelay(pdMS_TO_TICKS(50));
//     }
// }

// void AS5600_Task(void *param)
// {
//     AS5600_Init();
//     AS5600_config();
//     const char *AS5600_file = MOUNT_POINT "/AS5600.txt";
//     char buffer[32];
//     while (1)
//     {
//         int16_t ANGLE = -1;
//         ANGLE = AS5600_Read_Raw_Angle();
//         // sdcard_write_txt(AS5600_file, "UTC Time: ");
//         // sdcard_write_txt(AS5600_file, (char *)utc_time);
//         // sdcard_write_txt(AS5600_file, (char *)utc_day);
//         // sdcard_write_txt(AS5600_file, "\n-----------------------------\n");
//         // sdcard_write_txt(AS5600_file, "ANGLE: ");
//         // sprintf(buffer, "%d", ANGLE);
//         // sdcard_write_txt(AS5600_file, buffer);
//         // sdcard_write_txt(AS5600_file, "\n-----------------------------\n");
//         ESP_LOGI("ANGLE", "ANGLE: %d", ANGLE);
//         vTaskDelay(pdMS_TO_TICKS(50));
//     }
// }

// void MPU6050_Task(void *param)
// {
//     MPU6050_Init();
//     MPU6050_config();
//     // const char *MPU6050_file = MOUNT_POINT "/MPU6050.txt";
//     // char buffer[32];
//     while (1)
//     {
//         int16_t AccX = -1, AccY = -1, AccZ = -1, GyroX = -1, GyroY = -1, GyroZ = -1;
//         MPU6050_Read_Ifo(&AccX, &AccY, &AccZ,
//                          &GyroX, &GyroY, &GyroZ);
//         //     sdcard_write_txt(MPU6050_file, "UTC Time: ");
//         //     sdcard_write_txt(MPU6050_file, (char *)utc_time);
//         //     sdcard_write_txt(MPU6050_file, (char *)utc_day);
//         //     sdcard_write_txt(MPU6050_file, "\n-----------------------------\n");
//         //     sdcard_write_txt(MPU6050_file, "AccX: ");
//         //     sprintf(buffer, "%d", AccX);
//         //     sdcard_write_txt(MPU6050_file, buffer);
//         //     sdcard_write_txt(MPU6050_file, "\nAccY: ");
//         //     sprintf(buffer, "%d", AccY);
//         //     sdcard_write_txt(MPU6050_file, buffer);
//         //     sdcard_write_txt(MPU6050_file, "\nAccZ: ");
//         //     sprintf(buffer, "%d", AccZ);
//         //     sdcard_write_txt(MPU6050_file, buffer);
//         //     sdcard_write_txt(MPU6050_file, "\nGyroX: ");
//         //     sprintf(buffer, "%d", GyroX);
//         //     sdcard_write_txt(MPU6050_file, buffer);
//         //     sdcard_write_txt(MPU6050_file, "\nGyroY: ");
//         //     sprintf(buffer, "%d", GyroY);
//         //     sdcard_write_txt(MPU6050_file, buffer);
//         //     sdcard_write_txt(MPU6050_file, "\nGyroZ: ");
//         //     sprintf(buffer, "%d", GyroZ);
//         //     sdcard_write_txt(MPU6050_file, buffer);
//         //     sdcard_write_txt(MPU6050_file, "\n-----------------------------\n");

//         // sdcard_MPU6050task(&AccX, &AccY, &AccZ,
//         //                    &GyroX, &GyroY, &GyroZ);
//         ESP_LOGI("AccX", "AccX: %d", AccX);
//         ESP_LOGI("AccY", "AccY: %d", AccY);
//         ESP_LOGI("AccZ", "AccZ: %d", AccZ);
//         ESP_LOGI("GyroX", "GyroX: %d", GyroX);
//         ESP_LOGI("GyroY", "GyroY: %d", GyroY);
//         ESP_LOGI("GyroZ", "GyroZ: %d", GyroZ);
//         vTaskDelay(pdMS_TO_TICKS(50));
//     }
// }

// #define HX711_SCK_GPIO GPIO_NUM_1 // 时钟
// #define HX711_DT_GPIO GPIO_NUM_2  // 数据

// void hx711_init(void)
// {
//     // SCK -> 输出
//     gpio_config_t sck_conf = {
//         .pin_bit_mask = (1ULL << HX711_SCK_GPIO),
//         .mode = GPIO_MODE_OUTPUT,
//         .pull_up_en = GPIO_PULLUP_DISABLE,
//         .pull_down_en = GPIO_PULLDOWN_DISABLE,
//         .intr_type = GPIO_INTR_DISABLE,
//     };
//     gpio_config(&sck_conf);

//     // DT -> 输入(上拉)
//     gpio_config_t dt_conf = {
//         .pin_bit_mask = (1ULL << HX711_DT_GPIO),
//         .mode = GPIO_MODE_INPUT,
//         .pull_up_en = GPIO_PULLUP_ENABLE,
//         .pull_down_en = GPIO_PULLDOWN_DISABLE,
//         .intr_type = GPIO_INTR_DISABLE,
//     };
//     gpio_config(&dt_conf);

//     // 初始电平
//     gpio_set_level(HX711_SCK_GPIO, 0);
// }
// long hx711_read(void)
// {
//     long data = 0;
//     uint8_t i;

//     while (gpio_get_level(HX711_DT_GPIO) == 1)
//         ;

//     for (i = 0; i < 24; i++)
//     {
//         gpio_set_level(HX711_SCK_GPIO, 1);
//         ets_delay_us(2); // 延时加宽
//         data <<= 1;
//         gpio_set_level(HX711_SCK_GPIO, 0);
//         ets_delay_us(2);
//         if (gpio_get_level(HX711_DT_GPIO) == 1)
//             data++;
//     }

//     // ==============================
//     // 强制 3 个脉冲 = 锁死 A通道 增益128
//     // 这是最稳、不会错的模式
//     // ==============================
//     for (int j = 0; j < 3; j++)
//     {
//         gpio_set_level(HX711_SCK_GPIO, 1);
//         ets_delay_us(2);
//         gpio_set_level(HX711_SCK_GPIO, 0);
//         ets_delay_us(2);
//     }

//     if (data & 0x800000)
//         data |= 0xFF000000;

//     return data;
// }

void app_main(void)
{
    // adc_basic_init(); // 初始化ADC
    // ESP_LOGI("main", "Current raw");
    // CD74HC4067PWR_Init();
    // CD74HC4067PWR_Channel_Select(1, 4);
    // ESP_LOGI("main", "Current raw");

    // while (1)
    // {
    //     uint16_t raw = adc_get_data_raw();
    //     ESP_LOGI("main", "Current raw: %d", raw);
    //     vTaskDelay(pdMS_TO_TICKS(100));
    // }
    // hx711_init();
    // vTaskDelay(pdMS_TO_TICKS(200));
    // printf("HX711 init!\n");

    // while (1)
    // {
    //     long val = hx711_read();
    //     printf("data = %ld\n", val);
    //     vTaskDelay(pdMS_TO_TICKS(100));
    // }

    // ESP_LOGI("main", "App Main Start");
    // TWAI_Init();
    // while (1)
    // {

    //     // uint32_t can_id = 0x0CFFC7EF;
    //     // uint8_t can_data[] = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77};
    //     // uint8_t data_len = sizeof(can_data);

    //     // TWAI_Send_Message(can_id, can_data, data_len);
    //     // ESP_LOGI("main", "%lu", can_id);
    //     TWAI_Receive_Message();
    //     vTaskDelay(pdMS_TO_TICKS(100));
    // }

    // IIC_Init(GPIO_NUM_17, GPIO_NUM_18);

    // 初始化任务
    // xTaskCreatePinnedToCore(Init_task, "Inittask", 4096, NULL, 5, NULL, 1);
    //  sd卡任务
    // xTaskCreatePinnedToCore(Sdcardtask, "Sdcardtask", 4096, NULL, 3, NULL, 1);
    // ADC任务
    // xTaskCreatePinnedToCore(Adctask, "Adctask", 4096, NULL, 3, NULL, 1);
    //  GPS解析代码
    // xTaskCreatePinnedToCore(GPS_Task, "GPS_Task", 4096, NULL, 3, NULL, 1);
    //  AK09911C测试代码
    // xTaskCreatePinnedToCore(AK09911C_Task, "AK09911C_Task", 4096, NULL, 3, NULL, 1);
    //  AS5600测试代码
    // xTaskCreatePinnedToCore(AS5600_Task, "AS5600_Task", 4096, NULL, 3, NULL, 1);
    //  MPU6050测试代码
    // xTaskCreatePinnedToCore(MPU6050_Task, "MPU6050_Task", 4096, NULL, 3, NULL, 1);
    // xTaskCreatePinnedToCore(SUADC_Task, "SUADC_Task", 4096, NULL, 3, NULL, 1);

    // while (1)
    // {
    //     ESP_LOGI("main", "App Main Running");
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    // }

    // uart_init();
    // static uint8_t uart_buffer[1024];

    // gpio_config_t int_cofig =
    //     {
    //         .intr_type = GPIO_INTR_NEGEDGE,
    //         .mode = GPIO_MODE_INPUT,
    //         .pin_bit_mask = (1ULL << GPIO_NUM_15) | (1ULL << GPIO_NUM_16),
    //         .pull_down_en = GPIO_PULLDOWN_DISABLE,
    //         .pull_up_en = GPIO_PULLUP_ENABLE,
    //     };
    // gpio_config(&int_cofig);
    // gpio_install_isr_service(0);
    // gpio_isr_handler_add(GPIO_NUM_15, gpio_isr_handler1, NULL);
    // gpio_isr_handler_add(GPIO_NUM_16, gpio_isr_handler2, NULL);

    // while (1)
    // {
    //     ESP_LOGI("NUM1", "%d", NUM1);
    //     ESP_LOGI("NUM2", "%d", NUM2);
    //     vTaskDelay(pdMS_TO_TICKS(1000));
    // }

    // gpio_config_t io_conf = {
    //     .pin_bit_mask = (1ULL << GPIO_NUM_7 | 1ULL << GPIO_NUM_6),
    //     .mode = GPIO_MODE_OUTPUT,
    //     .pull_up_en = GPIO_PULLUP_DISABLE,
    //     .pull_down_en = GPIO_PULLDOWN_DISABLE,
    //     .intr_type = GPIO_INTR_DISABLE,
    // };
    // gpio_config(&io_conf);

    // gpio_set_drive_capability(GPIO_NUM_17, GPIO_DRIVE_CAP_3);

    // gpio_set_level(GPIO_NUM_7, 1);
    // gpio_set_level(GPIO_NUM_6, 1);
    // gpio_set_level(GPIO_NUM_17, 1);
    // gpio_set_level(GPIO_NUM_18, 1);

    // 串口测试代码
    // xTaskCreatePinnedToCore(Uart_Task, "Uart_Task", 4096, NULL, 3, NULL, 1);
}
