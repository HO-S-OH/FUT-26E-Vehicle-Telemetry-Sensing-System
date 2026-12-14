#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "sdspi.h"

// 全局变量：保存SD卡信息（供跨函数使用）
static sdmmc_card_t *s_card = NULL;
static const char *TAG = "SDCard";

/**
 * @brief 初始化SD卡并挂载文件系统
 * @return ESP_OK:成功 其他:失败
 */
esp_err_t sdcard_init(void)
{
    esp_err_t ret;
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,  // 挂载失败绝不格式化(防止清空已有数据)
        .max_files = 16,                  // 最大可打开文件数
        .allocation_unit_size = 16 * 1024 // 格式化分配单元大小
    };

    ESP_LOGI(TAG, "Initializing SD card");

    // SDMMC主机配置（默认卡槽1，频率5MHz）
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_1;
    host.flags = SDMMC_HOST_FLAG_4BIT;
    host.max_freq_khz = 5000;

    // SDMMC卡槽配置（4线模式，启用内部上拉）
    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_config.width = 4;
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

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

    s_card = card;

    ESP_LOGI(TAG, "Filesystem mounted successfully");
    sdmmc_card_print_info(stdout, s_card); // 用有效指针打印SD卡信息

    return ESP_OK;
}

/**
 * @brief 统一的 SD 卡文件读写接口（路径 /sdcard/文件名 在函数内部自动拼接）
 *
 * @param filename 文件名（相对挂载点，不用写 /sdcard）
 * @param mode     读写模式（见 sdcard_file_mode_t）
 * @param data     写：要写入的数据指针；读：接收数据的缓冲区
 * @param len      写：数据字节数；读：缓冲区大小
 * @param out_len  读：实际读到的字节数（不需要时传 NULL）
 * @return ESP_OK 成功；ESP_ERR_INVALID_STATE SD卡未初始化；
 *         ESP_ERR_INVALID_ARG 参数无效；ESP_FAIL 打开或读写文件失败
 */
esp_err_t sdcard_file(const char *filename, sdcard_file_mode_t mode, void *data, size_t len, size_t *out_len)
{
    if (s_card == NULL)
    {
        ESP_LOGE(TAG, "SD card not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    if (filename == NULL || (data == NULL && len > 0) || (mode == SD_FILE_READ && len == 0))
    {
        ESP_LOGE(TAG, "Invalid filename or data");
        return ESP_ERR_INVALID_ARG;
    }

    // 拼接完整路径：/sdcard/文件名
    char path[128];
    int path_len = snprintf(path, sizeof(path), "%s/%s", MOUNT_POINT, filename);
    if (path_len < 0 || (size_t)path_len >= sizeof(path))
    {
        ESP_LOGE(TAG, "File path too long: %s", filename);
        return ESP_ERR_INVALID_ARG;
    }

    // 根据模式选择打开方式
    const char *fmode;
    switch (mode)
    {
    case SD_FILE_READ:         fmode = "rb"; break; // 读取
    case SD_FILE_WRITE_APPEND: fmode = "ab"; break; // 追加写（不存在则创建）
    case SD_FILE_WRITE_TRUNC:  fmode = "wb"; break; // 覆盖写
    default:
        ESP_LOGE(TAG, "Invalid file mode: %d", (int)mode);
        return ESP_ERR_INVALID_ARG;
    }

    FILE *f = fopen(path, fmode);
    if (f == NULL)
    {
        ESP_LOGE(TAG, "Failed to open file: %s (%s)", path, fmode);
        return ESP_FAIL;
    }

    esp_err_t ret = ESP_OK;
    if (mode == SD_FILE_READ)
    {
        size_t n_read = fread(data, 1, len, f);
        if (out_len != NULL)
        {
            *out_len = n_read;
        }
        if (n_read == 0 && ferror(f))
        {
            ret = ESP_FAIL;
        }
    }
    else
    {
        if (fwrite(data, 1, len, f) != len)
        {
            ret = ESP_FAIL;
        }
    }
    fclose(f);
    return ret;
}
