#include <stddef.h>
#include "AK09911C.h"
#include <esp_log.h>

#define AK09911C_ADDR 0x0C

extern i2c_master_bus_handle_t i2c_bus_handle;
static i2c_master_dev_handle_t AK09911C_dev_handle = NULL;

// ---------- I2C读取调试输出 ----------
// 总开关：0=关闭，1=打开读写日志
#define IIC_DEBUG_PRINT_ENABLE 0
// 打印节流：每N次读取打印1条，1表示每次读都打印。
// AK09911C_Task按20Hz读取，逐次打印约1.6KB/s，115200波特率可承受，所以默认1。
#define IIC_DEBUG_PRINT_EVERY_N 1

static uint32_t s_dbg_read_cnt = 0;

static bool AK09911C_Dbg_Should_Print(void)
{
    if (!IIC_DEBUG_PRINT_ENABLE)
    {
        return false;
    }
    if (IIC_DEBUG_PRINT_EVERY_N <= 1)
    {
        return true;
    }
    return (++s_dbg_read_cnt % IIC_DEBUG_PRINT_EVERY_N) == 0;
}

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
    esp_err_t err = i2c_master_transmit(AK09911C_dev_handle, write_buf, 2, 500); // 输出1字节
    if (err != ESP_OK)
    {
        ESP_LOGE("AK09911C", "write reg=0x%02X data=0x%02X failed: %s", reg, data, esp_err_to_name(err));
    }
    else
    {
#if IIC_DEBUG_PRINT_ENABLE
        ESP_LOGI("AK09911C", "write reg=0x%02X data=0x%02X", reg, data);
#endif
    }
    return err;
}

esp_err_t AK09911C_Read_word(uint8_t reg, uint8_t *data) // reg是读取相应寄存器的地址，data是得到的数据，给个地址即可
{
    uint8_t addr[1];
    addr[0] = reg;
    esp_err_t err = i2c_master_transmit_receive(AK09911C_dev_handle, addr, 1, (uint8_t *)data, 1, 500); // 读取2字节
    if (err != ESP_OK)
    {
        ESP_LOGE("AK09911C", "read reg=0x%02X failed: %s", reg, esp_err_to_name(err));
    }
    else
    {
#if IIC_DEBUG_PRINT_ENABLE
        ESP_LOGI("AK09911C", "read reg=0x%02X -> 0x%02X", reg, *data);
#endif
    }
    return err;
}

esp_err_t AK09911C_config(void)
{
    // 寄存器配置表{寄存器, 值}：
    // CNTL3=0x01: 软复位
    // CNTL2=0x06: 连续测量模式3(100Hz)
    static const uint8_t regs[] = {AK09911C_CNTL3, AK09911C_CNTL2};
    static const uint8_t vals[] = {0x01, 0x06};
    esp_err_t ret = ESP_OK;

    for (size_t i = 0; i < sizeof(regs); i++)
    {
        // 限次重试：芯片未接/焊接不良时不再像旧代码那样无限阻塞app_main
        int tries = 0;
        do
        {
            ret = AK09911C_Writer_word(regs[i], vals[i]);
            if (ret != ESP_OK)
            {
                vTaskDelay(pdMS_TO_TICKS(200));
            }
        } while (ret != ESP_OK && ++tries < 10);
        if (ret != ESP_OK)
        {
            ESP_LOGE("AK09911C", "config reg 0x%02X failed, chip not connected?", regs[i]);
            return ret;
        }
        vTaskDelay(pdMS_TO_TICKS(50)); // 软复位后等待芯片内部复位完成，再写下一寄存器
    }
    return ret;
}

uint8_t AK09911C_Read_Ifo(int16_t *MagX, int16_t *MagY, int16_t *MagZ)
{
    // 一次I2C事务连读9字节(0x10 ST1 ~ 0x18 ST2)：
    // ST1, HXL, HXH, HYL, HYH, HZL, HZH, 0x17(保留), ST2
    // 避免逐字节读(7次事务)在数据更新瞬间造成高低字节错位(撕读)
    uint8_t buf[9];
    uint8_t reg = AK09911C_ST1;
    esp_err_t err = i2c_master_transmit_receive(AK09911C_dev_handle, &reg, 1, buf, sizeof(buf), 500);
    if (err != ESP_OK)
    {
        if (AK09911C_Dbg_Should_Print())
        {
            ESP_LOGE("AK09911C", "read 0x%02X x9 failed: %s", AK09911C_ST1, esp_err_to_name(err));
        }
        return 0;
    }
    *MagX = (int16_t)((buf[2] << 8) | buf[1]); // HXH:HXL
    *MagY = (int16_t)((buf[4] << 8) | buf[3]); // HYH:HYL
    *MagZ = (int16_t)((buf[6] << 8) | buf[5]); // HZH:HZL
    if (AK09911C_Dbg_Should_Print())
    {
        ESP_LOGI("AK09911C", "read 0x%02X x9: ST1=0x%02X x=%d y=%d z=%d ST2=0x%02X",
                 AK09911C_ST1, buf[0], *MagX, *MagY, *MagZ, buf[8]);
    }
    return buf[8]; // ST2：HOFL溢出标志等
}