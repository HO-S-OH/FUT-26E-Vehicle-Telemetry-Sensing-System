#ifndef _sdspi_h_
#define _sdspi_h_

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"

#define MOUNT_POINT "/sdcard" // 挂载点名称

// SD卡文件读写模式
typedef enum
{
    SD_FILE_READ = 0,     // 读取文件内容
    SD_FILE_WRITE_APPEND, // 追加写入（文件不存在时自动创建）
    SD_FILE_WRITE_TRUNC,  // 覆盖写入（先清空文件原有内容）
} sdcard_file_mode_t;

/**
 * @brief 初始化SD卡并挂载FAT文件系统
 *
 * app_main上电统一调用一次；挂载成功后其它代码用sdcard_file()读写文件。
 *
 * @return ESP_OK 成功；其它为挂载失败原因
 */
esp_err_t sdcard_init(void);

/**
 * @brief 统一的 SD 卡文件读写接口（别的函数读写 SD 卡只需要调用这一个函数）
 *
 * 文件名只需给相对挂载点的名字（如 "poweron_count.txt"），完整路径 /sdcard/xxx
 * 由函数内部自动拼接，调用者不用再写 MOUNT_POINT "/xxx" 和 fopen/fclose。
 *
 * @param filename 文件名（相对挂载点）
 * @param mode     读写模式（见 sdcard_file_mode_t）
 * @param data     写：要写入的数据指针；读：接收数据的缓冲区
 * @param len      写：数据字节数；读：缓冲区大小
 * @param out_len  读：实际读到的字节数（写或不需要时传 NULL）
 * @return ESP_OK 成功；ESP_ERR_INVALID_STATE SD卡未初始化；
 *         ESP_ERR_INVALID_ARG 参数无效；ESP_FAIL 打开或读写文件失败
 */
esp_err_t sdcard_file(const char *filename, sdcard_file_mode_t mode, void *data, size_t len, size_t *out_len);

#endif
