#include "IIC.h"

#define MPU6050_ADDR 0xD0

i2c_master_bus_handle_t i2c_bus_handle = NULL;
i2c_master_dev_handle_t i2c_dev_handle = NULL;

// 初始化I2C和MPU6050
esp_err_t IIC_Init(gpio_num_t sda, gpio_num_t scl) // 定义SDA与SCL的GPIO口
{
    // 初始化I2C总线
    i2c_master_bus_config_t bus_config =
        {
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .sda_io_num = sda,
            .scl_io_num = scl,
            .glitch_ignore_cnt = 7, // 7位地址
            .i2c_port = -1,
            .flags = {
                .enable_internal_pullup = 1, // 启用内部上拉电阻
            },
        };

    return i2c_new_master_bus(&bus_config, &i2c_bus_handle);
}

esp_err_t IIC_Writer_word(uint8_t reg, uint16_t data) // reg是读取相应寄存器的地址
{
    uint8_t write_buf[3];
    write_buf[0] = reg;
    write_buf[1] = data;
    write_buf[2] = (data >> 8) & 0xff;
    return i2c_master_transmit(i2c_dev_handle, write_buf, 3, 500); // 输出2字节
}

esp_err_t IIC_Read_word(uint8_t reg, uint16_t *data) // reg是读取相应寄存器的地址，data是得到的数据，给个地址即可
{
    uint8_t addr[1];
    addr[0] = reg;
    return i2c_master_transmit_receive(i2c_dev_handle, addr, 1, (uint8_t *)data, 2, 500); // 读取2字节
}