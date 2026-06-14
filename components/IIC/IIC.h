#ifndef _IIC_
#define _IIC_

#include "driver/i2c_master.h"

esp_err_t IIC_Init(gpio_num_t sda, gpio_num_t scl);    // IIC初始化
esp_err_t IIC_Writer_word(uint8_t reg, uint16_t data); // IIC写入2字节数据
esp_err_t IIC_Read_word(uint8_t reg, uint16_t *data);  // IIC读取2字节数据

#endif