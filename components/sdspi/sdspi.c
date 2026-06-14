#include <string.h>
#include <sys/unistd.h>
#include <sys/stat.h>
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include "esp_log.h"

/*
 slot_config.d1 = GPIO_NUM_1;
slot_config.d0 = GPIO_NUM_2;
slot_config.clk = GPIO_NUM_42;
slot_config.cmd = GPIO_NUM_41;
slot_config.d3 = GPIO_NUM_40;
slot_config.d2 = GPIO_NUM_39;
*/
// 宏定义（和主函数保持一致）
#define EXAMPLE_MAX_CHAR_SIZE 64
static const char *TAG = "SDCard";
#define MOUNT_POINT "/sdcard" // 挂载点名称

// 全局变量：保存SD卡信息（供跨函数使用）
static sdmmc_card_t *s_card = NULL;

/**
 * @brief 初始化SD卡并挂载文件系统
 * @return ESP_OK:成功 其他:失败
 */
esp_err_t sdcard_init(void)
{
    esp_err_t ret;
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = true,   // 挂载失败时格式化
        .max_files = 5,                   // 最大可打开文件数
        .allocation_unit_size = 16 * 1024 // 格式化分配单元大小
    };

    ESP_LOGI(TAG, "Initializing SD card");

    // SDMMC主机配置（默认卡槽1，频率5MHz）
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_1;
    host.flags = SDMMC_HOST_FLAG_4BIT;
    host.max_freq_khz = 5000; // 保留你原有的5MHz配置

    // SDMMC卡槽配置（默认引脚，启用内部上拉）
    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_config.width = 4;                                // 4线模式
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP; // 启用内部上拉

    slot_config.d1 = GPIO_NUM_39;
    slot_config.d0 = GPIO_NUM_40;
    slot_config.clk = GPIO_NUM_41;
    slot_config.cmd = GPIO_NUM_42;
    slot_config.d3 = GPIO_NUM_2;
    slot_config.d2 = GPIO_NUM_1;

    // 挂载文件系统：先赋值给局部变量，避免全局变量空指针
    sdmmc_card_t *card = NULL;
    ESP_LOGI(TAG, "Mounting filesystem to %s", MOUNT_POINT);
    ret = esp_vfs_fat_sdmmc_mount(MOUNT_POINT, &host, &slot_config, &mount_config, &card);

    if (ret != ESP_OK)
    {
        if (ret == ESP_FAIL)
        {
            ESP_LOGE(TAG, "Failed to mount filesystem");
        }
        else
        {
            ESP_LOGE(TAG, "Failed to initialize SD card (%s). Check pull-up resistors!", esp_err_to_name(ret));
        }
        return ret;
    }

    // 安全赋值全局变量
    s_card = card;
    ESP_LOGI(TAG, "Filesystem mounted successfully");
    sdmmc_card_print_info(stdout, s_card); // 用有效指针打印SD卡信息

    return ESP_OK;
}

/**
 * @brief 向SD卡写入TXT文件
 * @param filename 文件名（如："/sdcard/hello.txt"）
 * @param content 要写入的内容
 * @return ESP_OK:成功 其他:失败
 */
esp_err_t sdcard_write_txt(const char *filename, const char *content)
{
    // 检查SD卡是否初始化
    if (s_card == NULL)
    {
        ESP_LOGE(TAG, "SD card not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    // 检查参数有效性
    if (filename == NULL || content == NULL)
    {
        ESP_LOGE(TAG, "Invalid filename or content");
        return ESP_ERR_INVALID_ARG;
    }

    // ESP_LOGI(TAG, "Writing to file: %s", filename);
    FILE *f = fopen(filename, "a+");
    if (f == NULL)
    {
        ESP_LOGE(TAG, "Failed to open file for writing");
        return ESP_FAIL;
    }

    // 写入内容并关闭文件
    fprintf(f, "%s", content);
    fclose(f);
    // ESP_LOGI(TAG, "File written successfully");

    return ESP_OK;
}

/**
 * @brief 从SD卡读取TXT文件（读取第一行）
 * @param filename 文件名（如："/sdcard/hello.txt"）
 * @param buffer 接收内容的缓冲区
 * @param buf_size 缓冲区大小
 * @return ESP_OK:成功 其他:失败
 */
esp_err_t sdcard_read_txt(const char *filename, char *buffer, size_t buf_size)
{
    // 检查SD卡是否初始化
    if (s_card == NULL)
    {
        ESP_LOGE(TAG, "SD card not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    // 检查参数有效性
    if (filename == NULL || buffer == NULL || buf_size == 0)
    {
        ESP_LOGE(TAG, "Invalid parameters");
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGI(TAG, "Reading file: %s", filename);
    FILE *f = fopen(filename, "r");
    if (f == NULL)
    {
        ESP_LOGE(TAG, "Failed to open file for reading");
        return ESP_FAIL;
    }

    // 清空缓冲区并读取第一行
    memset(buffer, 0, buf_size);
    fgets(buffer, buf_size - 1, f); // 留1个字节给结束符
    fclose(f);

    // 去除换行符
    char *newline = strchr(buffer, '\n');
    if (newline)
    {
        *newline = '\0';
    }

    ESP_LOGI(TAG, "Read content: '%s'", buffer);
    return ESP_OK;
}

// /**
//  * @brief 卸载SD卡并释放资源
//  */
// void sdcard_deinit(void)
// {
//     if (s_card != NULL)
//     {
//         esp_vfs_fat_sdmmc_unmount();
//         ESP_LOGI(TAG, "SD card unmounted");
//         s_card = NULL;
//     }
// }

// 对外暴露全局变量（供main.c访问）
sdmmc_card_t *get_sd_card_handle(void)
{
    return s_card;
}

void sdcard_GPStask(char *uart_buffer, char *utc_time, char *Lat, char *Lon, char *Speed,
                    char *Speed_raw, char *utc_day)
{
    const char *GPS_file = MOUNT_POINT "/GPS.txt";
    sdcard_write_txt(GPS_file, "GPS_Read: ");
    sdcard_write_txt(GPS_file, (char *)uart_buffer);
    sdcard_write_txt(GPS_file, "utc_time Day: ");
    sdcard_write_txt(GPS_file, (char *)utc_time);
    sdcard_write_txt(GPS_file, "\nLat: ");
    sdcard_write_txt(GPS_file, (char *)Lat);
    sdcard_write_txt(GPS_file, "\nLon: ");
    sdcard_write_txt(GPS_file, (char *)Lon);
    sdcard_write_txt(GPS_file, "\nSpeed: ");
    sdcard_write_txt(GPS_file, (char *)Speed);
    sdcard_write_txt(GPS_file, "\nSpeed_raw: ");
    sdcard_write_txt(GPS_file, (char *)Speed_raw);
    sdcard_write_txt(GPS_file, "\nUTC Day: ");
    sdcard_write_txt(GPS_file, (char *)utc_day);
    sdcard_write_txt(GPS_file, "\n-----------------------------\n");
}

void sdcard_AK09911Ctask(char *MagX, char *MagY, char *MagZ)
{
    const char *AK09911C_file = MOUNT_POINT "/AK09911C.txt";
    sdcard_write_txt(AK09911C_file, "MagX: ");
    sdcard_write_txt(AK09911C_file, (char *)MagX);
    sdcard_write_txt(AK09911C_file, "\nMagY: ");
    sdcard_write_txt(AK09911C_file, (char *)MagY);
    sdcard_write_txt(AK09911C_file, "\nMagZ: ");
    sdcard_write_txt(AK09911C_file, (char *)MagZ);
    sdcard_write_txt(AK09911C_file, "\n-----------------------------\n");
}

void sdcard_AS5600task(char *ANGLE)
{
    const char *AS5600_file = MOUNT_POINT "/AS5600.txt";
    sdcard_write_txt(AS5600_file, "ANGLE: ");
    sdcard_write_txt(AS5600_file, (char *)ANGLE);
    sdcard_write_txt(AS5600_file, "\n-----------------------------\n");
}

void sdcard_MPU6050task(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                        int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
    const char *MPU6050_file = MOUNT_POINT "/MPU6050.txt";
    sdcard_write_txt(MPU6050_file, "AccX: ");
    sdcard_write_txt(MPU6050_file, (char *)AccX);
    sdcard_write_txt(MPU6050_file, "\nAccY: ");
    sdcard_write_txt(MPU6050_file, (char *)AccY);
    sdcard_write_txt(MPU6050_file, "\nAccZ: ");
    sdcard_write_txt(MPU6050_file, (char *)AccZ);
    sdcard_write_txt(MPU6050_file, "\nGyroX: ");
    sdcard_write_txt(MPU6050_file, (char *)GyroX);
    sdcard_write_txt(MPU6050_file, "\nGyroY: ");
    sdcard_write_txt(MPU6050_file, (char *)GyroY);
    sdcard_write_txt(MPU6050_file, "\nGyroZ: ");
    sdcard_write_txt(MPU6050_file, (char *)GyroZ);
    sdcard_write_txt(MPU6050_file, "\n-----------------------------\n");
}
