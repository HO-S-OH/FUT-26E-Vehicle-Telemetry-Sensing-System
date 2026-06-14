#ifndef _MPU9250_H_
#define _MPU9250_H_

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <esp_log.h>

esp_err_t MPU9250_Init(gpio_num_t sda, gpio_num_t scl);   // IIC初始化
esp_err_t MPU9250_Writer_word(uint8_t reg, uint8_t data); // IIC写入2字节数据
esp_err_t MPU9250_Read_word(uint8_t reg, uint8_t *data);  // IIC读取2字节数据
esp_err_t MPU9250_config(void);
void MPU9250_Read_Ifo(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                      int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ);
void AK8963_Read_Ifo(int16_t *MX, int16_t *MY, int16_t *MZ);

#define MPU9250_SMPLRT_DIV 0x19   // 采样率分频寄存器，用于设置数据采样率
#define MPU9250_CONFIG 0x1A       // 配置寄存器，用于设置数字低通滤波器（DLPF）
#define MPU9250_GYRO_CONFIG 0x1B  // 陀螺仪配置寄存器，用于设置陀螺仪的量程范围。
#define MPU9250_ACCEL_CONFIG 0x1C // 加速度计配置寄存器，用于设置加速度计的量程范围。
#define MPU9250_ACCEL_XOUT_H 0x3B // 加速度计数据寄存器
#define MPU9250_ACCEL_XOUT_L 0x3C // 加速度计数据寄存器
#define MPU9250_ACCEL_YOUT_H 0x3D // 加速度计数据寄存器
#define MPU9250_ACCEL_YOUT_L 0x3E // 加速度计数据寄存器
#define MPU9250_ACCEL_ZOUT_H 0x3F // 加速度计数据寄存器
#define MPU9250_ACCEL_ZOUT_L 0x40 // 加速度计数据寄存器
#define MPU9250_TEMP_OUT_H 0x41   // 温度数据寄存器
#define MPU9250_TEMP_OUT_L 0x42   // 温度数据寄存器
#define MPU9250_GYRO_XOUT_H 0x43  // 陀螺仪数据寄存器
#define MPU9250_GYRO_XOUT_L 0x44  // 陀螺仪数据寄存器
#define MPU9250_GYRO_YOUT_H 0x45  // 陀螺仪数据寄存器
#define MPU9250_GYRO_YOUT_L 0x46  // 陀螺仪数据寄存器
#define MPU9250_GYRO_ZOUT_H 0x47  // 陀螺仪数据寄存器
#define MPU9250_GYRO_ZOUT_L 0x48  // 陀螺仪数据寄存器
#define MPU9250_PWR_MGMT_1 0x6B   // 电源管理寄存器，用于设备复位和时钟源设置
#define MPU9250_PWR_MGMT_2 0x6C   // 电源管理寄存器，用于设备睡眠模式控制
#define MPU9250_WHO_AM_I 0x75     // 设备标识寄存器

#define MPU9250_USER_CTRL 0x6A     // 用户控制寄存器
#define MPU9250_I2C_MST_CTRL 0x24  // I2C主模式控制寄存器
#define MPU9250_I2C_MST_ADDR 0x25  // 从设备地址寄存器
#define MPU9250_I2C_MST_REG 0x26   // 从设备寄存器地址
#define MPU9250_EXT_SENS_DATA 0x49 // 外部传感器数据起始地址
// AK8963常量
#define AK8963_ADDR 0x0C
#define AK8963_WIA 0x00
#define AK8963_CNTL1 0x0A

#endif