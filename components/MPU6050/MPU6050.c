#include "MPU6050.h"

#define MPU6050_ADDR 0x68

extern i2c_master_bus_handle_t i2c_bus_handle;
static i2c_master_dev_handle_t MPU6050_dev_handle = NULL;

// 初始化I2C和MPU6050
esp_err_t MPU6050_Init(void) // 定义SDA与SCL的GPIO口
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
    // i2c_new_master_bus(&bus_config, &MPU6050_bus_handle);

    i2c_device_config_t dev_config =
        {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = MPU6050_ADDR,
            .scl_speed_hz = 100000, // 时钟频率100KHz
        };

    return i2c_master_bus_add_device(i2c_bus_handle, &dev_config, &MPU6050_dev_handle);
}

esp_err_t MPU6050_Writer_word(uint8_t reg, uint8_t data) // reg是读取相应寄存器的地址
{
    uint8_t write_buf[2];
    write_buf[0] = reg;
    write_buf[1] = data;
    return i2c_master_transmit(MPU6050_dev_handle, write_buf, 2, 500); // 输出1字节
}

esp_err_t MPU6050_Read_word(uint8_t reg, uint8_t *data) // reg是读取相应寄存器的地址，data是得到的数据，给个地址即可
{
    uint8_t addr[1];
    addr[0] = reg;
    return i2c_master_transmit_receive(MPU6050_dev_handle, addr, 1, (uint8_t *)data, 1, 500); // 读取2字节
}

esp_err_t MPU6050_config(void)
{
    esp_err_t ret;
    do
    {
        ret = MPU6050_Writer_word(MPU6050_PWR_MGMT_1, 0x01);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    do
    {
        ret = MPU6050_Writer_word(MPU6050_PWR_MGMT_2, 0x00);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    do
    {
        ret = MPU6050_Writer_word(MPU6050_SMPLRT_DIV, 0x09);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    do
    {
        ret = MPU6050_Writer_word(MPU6050_CONFIG, 0x06);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    do
    {
        ret = MPU6050_Writer_word(MPU6050_GYRO_CONFIG, 0x00);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    do
    {
        ret = MPU6050_Writer_word(MPU6050_ACCEL_CONFIG, 0x00);
        vTaskDelay(pdMS_TO_TICKS(150));
    } while (ret != ESP_OK);
    return ret;
}

void MPU6050_Read_Ifo(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                      int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
    uint8_t DataH, DataL;
    MPU6050_Read_word(MPU6050_ACCEL_XOUT_H, &DataH);
    MPU6050_Read_word(MPU6050_ACCEL_XOUT_L, &DataL);
    *AccX = (DataH << 8) | DataL;

    MPU6050_Read_word(MPU6050_ACCEL_YOUT_H, &DataH);
    MPU6050_Read_word(MPU6050_ACCEL_YOUT_L, &DataL);
    *AccY = (DataH << 8) | DataL;

    MPU6050_Read_word(MPU6050_ACCEL_ZOUT_H, &DataH);
    MPU6050_Read_word(MPU6050_ACCEL_ZOUT_L, &DataL);
    *AccZ = (DataH << 8) | DataL;

    MPU6050_Read_word(MPU6050_GYRO_XOUT_H, &DataH);
    MPU6050_Read_word(MPU6050_GYRO_XOUT_L, &DataL);
    *GyroX = (DataH << 8) | DataL;

    MPU6050_Read_word(MPU6050_GYRO_YOUT_H, &DataH);
    MPU6050_Read_word(MPU6050_GYRO_YOUT_L, &DataL);
    *GyroY = (DataH << 8) | DataL;

    MPU6050_Read_word(MPU6050_GYRO_ZOUT_H, &DataH);
    MPU6050_Read_word(MPU6050_GYRO_ZOUT_L, &DataL);
    *GyroZ = (DataH << 8) | DataL;
}
