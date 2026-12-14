#include "IIC.h"
#include "esp_log.h"

#define MPU6050_ADDR 0xD0

static const char *TAG = "IIC";

// 调试输出总开关：0=关闭，1=打开读写日志
#define IIC_DEBUG_PRINT_ENABLE 0

i2c_master_bus_handle_t i2c_bus_handle = NULL;
i2c_master_dev_handle_t i2c_dev_handle = NULL;

// 初始化I2C和MPU6050
esp_err_t IIC_Init(gpio_num_t sda, gpio_num_t scl) // 定义SDA与SCL的GPIO口
{
#if IIC_DEBUG_PRINT_ENABLE
    ESP_LOGI(TAG, "init bus: SDA=GPIO%d SCL=GPIO%d", (int)sda, (int)scl);
#endif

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

    esp_err_t err = i2c_new_master_bus(&bus_config, &i2c_bus_handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "i2c_new_master_bus failed: %s", esp_err_to_name(err));
        return err;
    }

    // 注意：通用i2c_dev_handle未在此创建，IIC_Writer_word/IIC_Read_word需先有设备挂到总线上
#if IIC_DEBUG_PRINT_ENABLE
    ESP_LOGI(TAG, "bus ready");
#endif
    return ESP_OK;
}

esp_err_t IIC_Writer_word(uint8_t reg, uint16_t data) // reg是读取相应寄存器的地址
{
    if (i2c_dev_handle == NULL)
    {
        ESP_LOGE(TAG, "write reg=0x%02X: no device on bus (i2c_dev_handle is NULL)", reg);
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t write_buf[3];
    write_buf[0] = reg;
    write_buf[1] = data;
    write_buf[2] = (data >> 8) & 0xff;
    esp_err_t err = i2c_master_transmit(i2c_dev_handle, write_buf, 3, 500); // 输出2字节
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "write reg=0x%02X data=0x%04X failed: %s", reg, data, esp_err_to_name(err));
        return err;
    }
#if IIC_DEBUG_PRINT_ENABLE
    ESP_LOGI(TAG, "write reg=0x%02X data=0x%04X", reg, data);
#endif
    return ESP_OK;
}

esp_err_t IIC_Read_word(uint8_t reg, uint16_t *data) // reg是读取相应寄存器的地址，data是得到的数据，给个地址即可
{
    if (i2c_dev_handle == NULL)
    {
        ESP_LOGE(TAG, "read reg=0x%02X: no device on bus (i2c_dev_handle is NULL)", reg);
        return ESP_ERR_INVALID_STATE;
    }
    if (data == NULL)
    {
        ESP_LOGE(TAG, "read reg=0x%02X: data pointer is NULL", reg);
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t addr[1];
    addr[0] = reg;
    esp_err_t err = i2c_master_transmit_receive(i2c_dev_handle, addr, 1, (uint8_t *)data, 2, 500); // 读取2字节
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "read reg=0x%02X failed: %s", reg, esp_err_to_name(err));
        return err;
    }
#if IIC_DEBUG_PRINT_ENABLE
    ESP_LOGI(TAG, "read reg=0x%02X data=0x%04X", reg, *data);
#endif
    return ESP_OK;
}