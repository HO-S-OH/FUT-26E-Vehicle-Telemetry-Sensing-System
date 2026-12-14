#include <math.h>
#include <stddef.h>
#include "AS5600.h"
#include "esp_log.h"

#define AS5600_ADDR 0x36

extern i2c_master_bus_handle_t i2c_bus_handle;
static i2c_master_dev_handle_t AS5600_dev_handle = NULL;

// ---------- I2C读取调试输出 ----------
// 总开关：0=关闭，1=打开读写日志(实际调试打开：10Hz打印每次读到的角度)
#define IIC_DEBUG_PRINT_ENABLE 1
// 打印节流：每N次读取打印1条，1表示每次读都打印。
// AS5600_Task按100Hz读取，控制台115200波特率下逐次打印会挤满串口、拖慢10ms任务周期，
// 所以默认每10次打印1条(≈10Hz)。需要逐次观察时把下面改成1。
#define IIC_DEBUG_PRINT_EVERY_N 10

static uint32_t s_dbg_read_cnt = 0;

static bool AS5600_Dbg_Should_Print(void)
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
    esp_err_t err = i2c_master_transmit(AS5600_dev_handle, write_buf, 2, 500); // 输出1字节
    if (err != ESP_OK)
    {
        ESP_LOGE("AS5600", "write reg=0x%02X data=0x%02X failed: %s", reg, data, esp_err_to_name(err));
    }
    else
    {
#if IIC_DEBUG_PRINT_ENABLE
        ESP_LOGI("AS5600", "write reg=0x%02X data=0x%02X", reg, data);
#endif
    }
    return err;
}

esp_err_t AS5600_Read_word(uint8_t reg, uint8_t *data) // reg是读取相应寄存器的地址，data是得到的数据，给个地址即可
{
    uint8_t addr[1];
    addr[0] = reg;
    esp_err_t err = i2c_master_transmit_receive(AS5600_dev_handle, addr, 1, (uint8_t *)data, 1, 500); // 读取2字节
    if (err != ESP_OK)
    {
        ESP_LOGE("AS5600", "read reg=0x%02X failed: %s", reg, esp_err_to_name(err));
    }
    else
    {
#if IIC_DEBUG_PRINT_ENABLE
        ESP_LOGI("AS5600", "read reg=0x%02X -> 0x%02X", reg, *data);
#endif
    }
    return err;
}

esp_err_t AS5600_config(void)
{
    // 配置寄存器表{寄存器, 值}：
    // 0x07 CONF=0x9C: 配置寄存器(保留原有配置值不变)
    // 0x08 ABN =0x00: 增量输出分辨率(未使用ABI增量输出，写0即可)
    static const uint8_t regs[] = {0x07, 0x08};
    static const uint8_t vals[] = {0x9C, 0x00};
    esp_err_t ret = ESP_OK;

    for (size_t i = 0; i < sizeof(regs); i++)
    {
        // 限次重试：芯片未接/焊接不良时不再像旧代码那样无限阻塞app_main
        int tries = 0;
        do
        {
            ret = AS5600_Writer_word(regs[i], vals[i]);
            if (ret != ESP_OK)
            {
                vTaskDelay(pdMS_TO_TICKS(150));
            }
        } while (ret != ESP_OK && ++tries < 10);
        if (ret != ESP_OK)
        {
            ESP_LOGE("AS5600", "config reg 0x%02X failed, chip not connected?", regs[i]);
            return ret;
        }
    }
    return ret;
}

uint16_t AS5600_Read_Raw_Angle(void)
{
    // 一次I2C事务连读高/低两个字节(0x0E补偿后角度)，
    // 避免分两次单字节读时角度刚好进位导致高低字节错位(撕读)
    uint8_t buf[2];
    uint8_t reg = AS5600_ANGLE_MSB;
    esp_err_t err = i2c_master_transmit_receive(AS5600_dev_handle, &reg, 1, buf, 2, 500);
    if (err != ESP_OK)
    {
        if (AS5600_Dbg_Should_Print())
        {
            ESP_LOGE("AS5600", "read 0x%02X x2 failed: %s", AS5600_ANGLE_MSB, esp_err_to_name(err));
        }
        return 0;
    }
    uint16_t raw = (uint16_t)((buf[0] << 8) | buf[1]) & 0x0FFF; // 12位有效，高4位为状态位
    if (AS5600_Dbg_Should_Print())
    {
        ESP_LOGI("AS5600", "read 0x%02X x2 -> %u (%.2f deg)", AS5600_ANGLE_MSB, raw,
                 raw * 360.0f / 4096.0f);
    }
    return raw;
}

// ---------- 零位标定预留 ----------
// AS5600的0°位置由磁铁安装方向决定，不一定对应机械零位(如转向中位/南北对分)，
// 标定后把"机械零位对应的传感器读数"换算成度数写入零位偏移即可，
// AS5600_Read_Angle_Degree会自动减去偏移并回绕到[0,360)：
//   标定方法示例：机械摆正后读一次AS5600_Read_Raw_Angle()，换算成度数
//   传给AS5600_Set_Zero_Offset_deg()(可写死在app_main，或存NVS上电恢复)
static float s_zero_offset_deg = 0.0f;

void AS5600_Set_Zero_Offset_deg(float offset_deg)
{
    s_zero_offset_deg = offset_deg;
}

float AS5600_Get_Zero_Offset_deg(void)
{
    return s_zero_offset_deg;
}

float AS5600_Read_Angle_Degree(void)
{
    uint16_t raw_angle = AS5600_Read_Raw_Angle();
    // 12位原始角度转度数：360°/4096LSB ≈ 0.0879°/LSB
    float angle_deg = (raw_angle * 360.0f) / 4096.0f;
    // 减去零位偏移并回绕到[0,360)(AS5600量程为整圈360°)
    angle_deg = fmodf(angle_deg - s_zero_offset_deg, 360.0f);
    if (angle_deg < 0.0f)
    {
        angle_deg += 360.0f;
    }
    return angle_deg;
}