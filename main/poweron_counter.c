#include <stdio.h>
#include <stdlib.h>
#include "esp_log.h"
#include "sdspi.h"
#include "poweron_counter.h"

static const char *TAG = "PowerOn";

uint32_t poweron_counter_increment(void)
{
    char buf[32] = {0};
    size_t n = 0;

    // 读旧计数值：文件不存在/读取失败时按0处理，本次从1开始
    esp_err_t ret = sdcard_file(POWERON_COUNTER_FILE, SD_FILE_READ, buf, sizeof(buf) - 1, &n);
    uint32_t count = 0;
    if (ret == ESP_OK && n > 0)
    {
        count = (uint32_t)strtoul(buf, NULL, 10);
    }
    else
    {
        ESP_LOGW(TAG, "%s missing or unreadable, start from 1", POWERON_COUNTER_FILE);
    }

    if (count < UINT32_MAX)
    {
        count++;
    }

    int len = snprintf(buf, sizeof(buf), "%lu\n", (unsigned long)count);
    ret = sdcard_file(POWERON_COUNTER_FILE, SD_FILE_WRITE_TRUNC, buf, (size_t)len, NULL);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "write counter failed: %s", esp_err_to_name(ret));
        return 0;
    }

    ESP_LOGI(TAG, "power-on count = %lu", (unsigned long)count);
    return count;
}
