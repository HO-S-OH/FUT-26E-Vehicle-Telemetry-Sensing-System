#include "AK09911C.h"
#include <esp_log.h>

#define AK09911C_ADDR 0x0C

extern i2c_master_bus_handle_t i2c_bus_handle;
static i2c_master_dev_handle_t AK09911C_dev_handle = NULL;

// 初始化I2C和AS5600
esp_err_t AK09911C_Init(void) // 定义SDA与SCL的GPIO口
{
    // 初始化I2C总线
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
    // i2c_new_master_bus(&bus_config, &i2c_bus_handle);

    i2c_device_config_t dev_config =
        {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = AK09911C_ADDR,
            .scl_speed_hz = 100000, // 时钟频率100KHz
        };

    return i2c_master_bus_add_device(i2c_bus_handle, &dev_config, &AK09911C_dev_handle);
}

esp_err_t AK09911C_Writer_word(uint8_t reg, uint8_t data) // reg是读取相应寄存器的地址
{
    uint8_t write_buf[2];
    write_buf[0] = reg;
    write_buf[1] = data;
    return i2c_master_transmit(AK09911C_dev_handle, write_buf, 2, 500); // 输出1字节
}

esp_err_t AK09911C_Read_word(uint8_t reg, uint8_t *data) // reg是读取相应寄存器的地址，data是得到的数据，给个地址即可
{
    uint8_t addr[1];
    addr[0] = reg;
    return i2c_master_transmit_receive(AK09911C_dev_handle, addr, 1, (uint8_t *)data, 1, 500); // 读取2字节
}

esp_err_t AK09911C_config(void)
{
    esp_err_t ret;
    do
    {
        ret = AK09911C_Writer_word(AK09911C_CNTL3, 0X01);
        ESP_LOGI("AK09911C", "Initialization complete6");
        vTaskDelay(pdMS_TO_TICKS(200));
    } while (ret != ESP_OK);
    ESP_LOGI("AK09911C", "Initialization complete2");
    do
    {
        ret = AK09911C_Writer_word(AK09911C_CNTL2, 0x06);
        vTaskDelay(pdMS_TO_TICKS(200));
    } while (ret != ESP_OK);
    ESP_LOGI("AK09911C", "Initialization complete4");
    return ret;
}

uint8_t AK09911C_Read_Ifo(int16_t *MagX, int16_t *MagY, int16_t *MagZ)
{
    uint8_t DataH, DataL, ST2_Num;

    AK09911C_Read_word(AK09911C_HXH, &DataH);
    AK09911C_Read_word(AK09911C_HXL, &DataL);
    *MagX = (DataH << 8) | DataL;

    AK09911C_Read_word(AK09911C_HYH, &DataH);
    AK09911C_Read_word(AK09911C_HYL, &DataL);
    *MagY = (DataH << 8) | DataL;

    AK09911C_Read_word(AK09911C_HZH, &DataH);
    AK09911C_Read_word(AK09911C_HZL, &DataL);
    *MagZ = (DataH << 8) | DataL;

    AK09911C_Read_word(AK09911C_ST2, &ST2_Num);
    return ST2_Num;
}