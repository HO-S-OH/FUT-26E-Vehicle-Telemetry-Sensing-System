#include "MPU9250.h"

#define MPU9250_ADDR 0x68

static i2c_master_bus_handle_t MPU9250_bus_handle = NULL;
static i2c_master_dev_handle_t MPU9250_dev_handle = NULL;

// 初始化I2C和MPU9250
esp_err_t MPU9250_Init(gpio_num_t sda, gpio_num_t scl) // 定义SDA与SCL的GPIO口
{
    // 初始化I2C总线
    i2c_master_bus_config_t bus_config =
        {
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .sda_io_num = sda,
            .scl_io_num = scl,
            .glitch_ignore_cnt = 7, // 7位地址
            .i2c_port = -1,
            .flags =
                {
                    .enable_internal_pullup = GPIO_PULLUP_ENABLE,
                    // 若 I2C 通信速率较高（如 > 100kHz，即快速模式），内部上拉电阻驱动力不足，需在 SDA 和 SCL 引脚外接 4.7kΩ~10kΩ 的上拉电阻到 VCC。
                }};
    i2c_new_master_bus(&bus_config, &MPU9250_bus_handle);

    i2c_device_config_t dev_config =
        {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = MPU9250_ADDR,
            .scl_speed_hz = 100000, // 时钟频率100KHz
        };

    return i2c_master_bus_add_device(MPU9250_bus_handle, &dev_config, &MPU9250_dev_handle);
}

esp_err_t MPU9250_Writer_word(uint8_t reg, uint8_t data) // reg是读取相应寄存器的地址
{
    uint8_t write_buf[2];
    write_buf[0] = reg;
    write_buf[1] = data;
    return i2c_master_transmit(MPU9250_dev_handle, write_buf, 2, 500); // 输出1字节
}

esp_err_t MPU9250_Read_word(uint8_t reg, uint8_t *data) // reg是读取相应寄存器的地址，data是得到的数据，给个地址即可
{
    uint8_t addr[1];
    addr[0] = reg;
    return i2c_master_transmit_receive(MPU9250_dev_handle, addr, 1, (uint8_t *)data, 1, 500); // 读取2字节
}

// 从AK8963读取单个寄存器（通过MPU9250中转）
uint8_t readAK8963ViaMPU9250(uint8_t ak8963_reg)
{
    esp_err_t ret;
    uint8_t data = 0;
    uint8_t mst_ctrl = 0;

    // 1. 设置AK8963地址+读指令（带重试）
    do
    {
        ret = MPU9250_Writer_word(MPU9250_I2C_MST_ADDR, AK8963_ADDR | 0x01);
        vTaskDelay(pdMS_TO_TICKS(10)); // 短延时，避免频繁重试
    } while (ret != ESP_OK);

    // 2. 设置要读取的AK8963寄存器地址（带重试）
    do
    {
        ret = MPU9250_Writer_word(MPU9250_I2C_MST_REG, ak8963_reg);
        vTaskDelay(pdMS_TO_TICKS(10));
    } while (ret != ESP_OK);

    // 3. 读取当前I2C_MST_CTRL值（带重试）
    do
    {
        ret = MPU9250_Read_word(MPU9250_I2C_MST_CTRL, &mst_ctrl);
        vTaskDelay(pdMS_TO_TICKS(10));
    } while (ret != ESP_OK);

    // 4. 触发单次读操作（带重试）
    do
    {
        ret = MPU9250_Writer_word(MPU9250_I2C_MST_CTRL, mst_ctrl | 0x80);
        vTaskDelay(pdMS_TO_TICKS(10));
    } while (ret != ESP_OK);

    vTaskDelay(pdMS_TO_TICKS(150));

    // 5. 从MPU9250的EXT_SENS_DATA读取结果（带重试，核心！）
    do
    {
        ret = MPU9250_Read_word(MPU9250_EXT_SENS_DATA, &data);
        vTaskDelay(pdMS_TO_TICKS(10));
    } while (ret != ESP_OK);

    return data;
}
// 向AK8963写入单个寄存器（通过MPU9250中转）
void writeAK8963ViaMPU9250(uint8_t ak8963_reg, uint8_t data)
{
    esp_err_t ret;
    uint8_t mst_ctrl = 0;

    // 1. 设置AK8963地址+写指令（带重试）
    do
    {
        ret = MPU9250_Writer_word(MPU9250_I2C_MST_ADDR, AK8963_ADDR | 0x00);
        vTaskDelay(pdMS_TO_TICKS(10));
    } while (ret != ESP_OK);

    // 2. 设置要写入的AK8963寄存器地址（带重试）
    do
    {
        ret = MPU9250_Writer_word(MPU9250_I2C_MST_REG, ak8963_reg);
        vTaskDelay(pdMS_TO_TICKS(10));
    } while (ret != ESP_OK);

    // 3. 设置要写入的数据（通过MPU9250的I2C_MST_DATA寄存器，带重试）
    do
    {
        ret = MPU9250_Writer_word(0x27, data);
        vTaskDelay(pdMS_TO_TICKS(10));
    } while (ret != ESP_OK);

    // 4. 读取当前I2C_MST_CTRL值（带重试）
    do
    {
        ret = MPU9250_Read_word(MPU9250_I2C_MST_CTRL, &mst_ctrl);
        vTaskDelay(pdMS_TO_TICKS(10));
    } while (ret != ESP_OK);

    // 5. 触发单次写操作（带重试）
    do
    {
        ret = MPU9250_Writer_word(MPU9250_I2C_MST_CTRL, mst_ctrl | 0x80);
        vTaskDelay(pdMS_TO_TICKS(10));
    } while (ret != ESP_OK);

    vTaskDelay(pdMS_TO_TICKS(150));
}

esp_err_t MPU9250_config(void)
{
    esp_err_t ret;
    do
    {
        ret = MPU9250_Writer_word(MPU9250_PWR_MGMT_1, 0x01);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    do
    {
        ret = MPU9250_Writer_word(MPU9250_PWR_MGMT_2, 0x00);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    do
    {
        ret = MPU9250_Writer_word(MPU9250_SMPLRT_DIV, 0x09);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    do
    {
        ret = MPU9250_Writer_word(MPU9250_CONFIG, 0x06);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    do
    {
        ret = MPU9250_Writer_word(MPU9250_GYRO_CONFIG, 0x00);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    do
    {
        ret = MPU9250_Writer_word(MPU9250_ACCEL_CONFIG, 0x00);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    do
    {
        ret = MPU9250_Writer_word(MPU9250_USER_CTRL, 0x20);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    do
    {
        ret = MPU9250_Writer_word(MPU9250_I2C_MST_CTRL, 0x0D);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    vTaskDelay(pdMS_TO_TICKS(500));
    uint8_t ak8963_id = readAK8963ViaMPU9250(AK8963_WIA);
    if (ak8963_id != 0x48)
    {
        ESP_LOGE("AK8963", "AK8963连接失败");
        while (1)
            ;
    }

    writeAK8963ViaMPU9250(AK8963_CNTL1, 0x00); // 先进入断电模式
    vTaskDelay(pdMS_TO_TICKS(150));
    writeAK8963ViaMPU9250(AK8963_CNTL1, 0x16); // 连续测量模式2
    vTaskDelay(pdMS_TO_TICKS(150));
    return ret;
}

void MPU9250_Read_Ifo(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                      int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
    uint8_t DataH, DataL;
    MPU9250_Read_word(MPU9250_ACCEL_XOUT_H, &DataH);
    MPU9250_Read_word(MPU9250_ACCEL_XOUT_L, &DataL);
    *AccX = (DataH << 8) | DataL;

    MPU9250_Read_word(MPU9250_ACCEL_YOUT_H, &DataH);
    MPU9250_Read_word(MPU9250_ACCEL_YOUT_L, &DataL);
    *AccY = (DataH << 8) | DataL;

    MPU9250_Read_word(MPU9250_ACCEL_ZOUT_H, &DataH);
    MPU9250_Read_word(MPU9250_ACCEL_ZOUT_L, &DataL);
    *AccZ = (DataH << 8) | DataL;

    MPU9250_Read_word(MPU9250_GYRO_XOUT_H, &DataH);
    MPU9250_Read_word(MPU9250_GYRO_XOUT_L, &DataL);
    *GyroX = (DataH << 8) | DataL;

    MPU9250_Read_word(MPU9250_GYRO_YOUT_H, &DataH);
    MPU9250_Read_word(MPU9250_GYRO_YOUT_L, &DataL);
    *GyroY = (DataH << 8) | DataL;

    MPU9250_Read_word(MPU9250_GYRO_ZOUT_H, &DataH);
    MPU9250_Read_word(MPU9250_GYRO_ZOUT_L, &DataL);
    *GyroZ = (DataH << 8) | DataL;
}

void AK8963_Read_Ifo(int16_t *MX, int16_t *MY, int16_t *MZ)
{
    uint8_t DataH, DataL;
    MPU9250_Read_word(0x49, &DataH);
    MPU9250_Read_word(0x4A, &DataL);
    *MX = (DataH << 8) | DataL;
    MPU9250_Read_word(0x4B, &DataH);
    MPU9250_Read_word(0x4C, &DataL);
    *MY = (DataH << 8) | DataL;

    MPU9250_Read_word(0x4D, &DataH);
    MPU9250_Read_word(0x4E, &DataL);
    *MZ = (DataH << 8) | DataL;
}