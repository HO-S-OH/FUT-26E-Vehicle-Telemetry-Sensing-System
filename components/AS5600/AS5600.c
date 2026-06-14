#include "AS5600.h"

#define AS5600_ADDR 0x36

extern i2c_master_bus_handle_t i2c_bus_handle;
static i2c_master_dev_handle_t AS5600_dev_handle = NULL;

// 初始化I2C和AS5600
esp_err_t AS5600_Init(void) // 定义SDA与SCL的GPIO口
{
    // // 初始化I2C总线
    // i2c_master_bus_config_t bus_config =
    //     {
    //         .clk_source = I2C_CLK_SRC_DEFAULT,
    //         .sda_io_num = sda,
    //         .scl_io_num = scl,
    //         .glitch_ignore_cnt = 7, // 7位地址
    //         .i2c_port = -1,
    //         .flags =
    //             {
    //                 .enable_internal_pullup = GPIO_PULLUP_ENABLE,
    //                 // 若 I2C 通信速率较高（如 > 100kHz，即快速模式），内部上拉电阻驱动力不足，需在 SDA 和 SCL 引脚外接 4.7kΩ~10kΩ 的上拉电阻到 VCC。
    //             }};
    // i2c_new_master_bus(&bus_config, &AS5600_bus_handle);

    i2c_device_config_t dev_config =
        {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = AS5600_ADDR,
            .scl_speed_hz = 100000, // 时钟频率100KHz
        };

    return i2c_master_bus_add_device(i2c_bus_handle, &dev_config, &AS5600_dev_handle);
}

esp_err_t AS5600_Writer_word(uint8_t reg, uint8_t data) // reg是读取相应寄存器的地址
{
    uint8_t write_buf[2];
    write_buf[0] = reg;
    write_buf[1] = data;
    return i2c_master_transmit(AS5600_dev_handle, write_buf, 2, 500); // 输出1字节
}

esp_err_t AS5600_Read_word(uint8_t reg, uint8_t *data) // reg是读取相应寄存器的地址，data是得到的数据，给个地址即可
{
    uint8_t addr[1];
    addr[0] = reg;
    return i2c_master_transmit_receive(AS5600_dev_handle, addr, 1, (uint8_t *)data, 1, 500); // 读取2字节
}

esp_err_t AS5600_config(void)
{
    esp_err_t ret;
    do
    {
        ret = AS5600_Writer_word(0X07, 0x9C);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    do
    {
        ret = AS5600_Writer_word(0X08, 0x00);

        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    return ret;
}

uint16_t AS5600_Read_Raw_Angle(void)
{
    uint8_t DataH, DataL;
    AS5600_Read_word(AS5600_ANGLE_MSB, &DataH);
    AS5600_Read_word(AS5600_ANGLE_LSB, &DataL);
    return (DataH << 8) | DataL;
}

float AS5600_Read_Angle_Degree(void)
{
    uint16_t raw_angle = AS5600_Read_Raw_Angle();
    return (raw_angle * 360.0) / 4096.0; // 将12位原始角度转换为度数
}