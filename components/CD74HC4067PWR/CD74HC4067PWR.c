#include <stdio.h>
#include "CD74HC4067PWR.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

/**
 * SW1EN=>P7=1，P6=1
 * SW2EN=>P7=0，P6=1
 * SW3EN=>P7=1，P6=0
 */

static SemaphoreHandle_t s_mux_mutex = NULL; // 复用器IO互斥锁(在Init中创建)

void CD74HC4067PWR_Init(void)
{
    gpio_config_t CD74HC4067PWR_conf = {
        .pin_bit_mask = (1ULL << GPIO_NUM_7 | 1ULL << GPIO_NUM_6 | 1ULL << GPIO_NUM_38 | 1ULL << GPIO_NUM_37 | 1ULL << GPIO_NUM_36 | 1ULL << GPIO_NUM_35),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&CD74HC4067PWR_conf);
    // 驱动能力设置为3档(gpio_set_drive_capability只接受单个引脚号，必须逐个引脚设置)
    gpio_set_drive_capability(GPIO_NUM_7, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability(GPIO_NUM_6, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability(GPIO_NUM_38, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability(GPIO_NUM_37, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability(GPIO_NUM_36, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability(GPIO_NUM_35, GPIO_DRIVE_CAP_3);

    gpio_set_level(GPIO_NUM_7, 1);
    gpio_set_level(GPIO_NUM_6, 1);
    gpio_set_level(GPIO_NUM_38, 1);
    gpio_set_level(GPIO_NUM_37, 1);
    gpio_set_level(GPIO_NUM_36, 1);
    gpio_set_level(GPIO_NUM_35, 1);

    // 创建复用器IO互斥锁(多次调用Init时复用同一个锁，不重复创建)
    if (s_mux_mutex == NULL)
    {
        s_mux_mutex = xSemaphoreCreateMutex();
    }
}

int CD74HC4067PWR_Switch_Select(int number)
{
    switch (number)
    {
    case 1:
        gpio_set_level(GPIO_NUM_7, 1);
        gpio_set_level(GPIO_NUM_6, 1);
        return 1;
    case 2:
        gpio_set_level(GPIO_NUM_7, 0);
        gpio_set_level(GPIO_NUM_6, 1);
        return 2;
    case 3:
        gpio_set_level(GPIO_NUM_7, 1);
        gpio_set_level(GPIO_NUM_6, 0);
        return 3;
    default:
        return 0;
    }
}

int CD74HC4067PWR_Channel_Select(int number, int channel)
{
    int ret = CD74HC4067PWR_Switch_Select(number);
    if (ret == 0)
    {
        return -1;
    }
    // bit = (数字 >> n) & 1;
    gpio_set_level(GPIO_NUM_38, !((channel >> 0) & 1)); // s0
    gpio_set_level(GPIO_NUM_37, !((channel >> 1) & 1)); // s1
    gpio_set_level(GPIO_NUM_36, !((channel >> 2) & 1)); // s2
    gpio_set_level(GPIO_NUM_35, !((channel >> 3) & 1)); // s3

    return 0;
}

esp_err_t CD74HC4067PWR_Lock(uint32_t timeout_ms)
{
    if (s_mux_mutex == NULL)
    {
        return ESP_ERR_INVALID_STATE; // Init未调用，锁不存在
    }
    // 等待互斥锁；超时返回ESP_ERR_TIMEOUT，防止持有锁的任务卡死时其他任务永久等待
    if (xSemaphoreTake(s_mux_mutex, pdMS_TO_TICKS(timeout_ms)) != pdTRUE)
    {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

esp_err_t CD74HC4067PWR_Unlock(void)
{
    if (s_mux_mutex == NULL)
    {
        return ESP_ERR_INVALID_STATE; // Init未调用，锁不存在
    }
    xSemaphoreGive(s_mux_mutex);
    return ESP_OK;
}