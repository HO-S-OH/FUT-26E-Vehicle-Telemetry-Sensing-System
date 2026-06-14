#ifndef _AS5600_H_
#define _AS5600_H_

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

esp_err_t AS5600_Init(void);                             // IIC初始化
esp_err_t AS5600_Writer_word(uint8_t reg, uint8_t data); // IIC写入2字节数据
esp_err_t AS5600_Read_word(uint8_t reg, uint8_t *data);  // IIC读取2字节数据
esp_err_t AS5600_config(void);
uint16_t AS5600_Read_Raw_Angle(void); // 读取原始角度值，范围0-4095，对应0-360度
float AS5600_Read_Angle_Degree(void); // 读取角度值，单位为度，范围0-360度

#define AS5600_ZMCO 0x00 // 零位位置写入次数
#define AS5600_ZPOS 0x01 // 零位位置（12 位）
#define AS5600_MPOS 0x03 // 最大位置（12 位）
#define AS5600_MANG 0x05 // 最大角度（12 位）
#define AS5600_CONF 0x07 // 配置寄存器

#define AS5600_STATUS 0x0B        // 状态寄存器
#define AS5600_RAW_ANGLE_MSB 0x0C // 原始角度高8位寄存器
#define AS5600_RAW_ANGLE_LSB 0x0D // 原始角度低8位寄存器
#define AS5600_ANGLE_MSB 0x0E     // 补偿后角度高8位寄存器
#define AS5600_ANGLE_LSB 0x0F     // 补偿后角度低8位寄存器
#define AS5600_AGC 0x1A           // 自动增益控制
#define AS5600_MAGNITUDE 0x1B     // 磁场强度

#endif