#ifndef _AK09911C_H_
#define _AK09911C_H_

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

esp_err_t AK09911C_Init(void);                             // IIC初始化
esp_err_t AK09911C_Writer_word(uint8_t reg, uint8_t data); // IIC写入2字节数据
esp_err_t AK09911C_Read_word(uint8_t reg, uint8_t *data);  // IIC读取2字节数据
esp_err_t AK09911C_config(void);

uint8_t AK09911C_Read_Ifo(int16_t *MagX, int16_t *MagY, int16_t *MagZ);

#define AK09911C_CNTL1 0x30 // 核心配置寄存器
                            // 00000 (0x00) → 掉电模式（低功耗，默认）
                            // 00001 (0x01) → 单次测量（测一次后回到掉电）
                            // 00010 (0x02) → 连续测量 1（10Hz）
                            // 00100 (0x04) → 连续测量 2（20Hz）
                            // 00110 (0x06) → 连续测量 3（100Hz，常用）
                            // 01000 (0x08) → 连续测量 4（200Hz）
                            // 10000 (0x10) → 自检模式（验证传感器是否正常）

#define AK09911C_ST1 0x10 // 数据就绪位
#define AK09911C_HXL 0x11 // X 轴磁数据低字节
#define AK09911C_HXH 0x12 // X 轴磁数据高字节
#define AK09911C_HYL 0x13 // Y 轴磁数据低字节
#define AK09911C_HYH 0x14 // Y 轴磁数据高字节
#define AK09911C_HZL 0x15 // Z 轴磁数据低字节
#define AK09911C_HZH 0x16 // Z 轴磁数据高字节
#define AK09911C_ST2 0x18 // 状态寄存器

#define AK09911C_CNTL2 0x31 // 控制2寄存器
#define AK09911C_CNTL3 0x32 // 软复位

#endif