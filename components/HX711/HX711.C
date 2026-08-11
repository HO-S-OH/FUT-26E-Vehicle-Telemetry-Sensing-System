#include <stdio.h>
#include "HX711.H"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#define HX711_SCK_GPIO GPIO_NUM_1 // 时钟
#define HX711_DT_GPIO GPIO_NUM_2  // 数据

void HX711_Init(void)
{
    // SCK -> 输出
    gpio_config_t sck_conf = {
        .pin_bit_mask = (1ULL << HX711_SCK_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&sck_conf);

    // DT -> 输入(上拉)
    gpio_config_t dt_conf = {
        .pin_bit_mask = (1ULL << HX711_DT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&dt_conf);

    // 初始电平
    gpio_set_level(HX711_SCK_GPIO, 0);
}

long HX711_Read(void)
{
    long data = 0;
    uint8_t i;

    while (gpio_get_level(HX711_DT_GPIO) == 1)
        ;

    for (i = 0; i < 24; i++)
    {
        gpio_set_level(HX711_SCK_GPIO, 1);
        vTaskDelay(2); // 延时加宽
        data <<= 1;
        gpio_set_level(HX711_SCK_GPIO, 0);
        vTaskDelay(2);
        if (gpio_get_level(HX711_DT_GPIO) == 1)
            data++;
    }

    // ==============================
    // 强制 3 个脉冲 = 锁死 A通道 增益128
    // 这是最稳、不会错的模式
    // ==============================
    for (int j = 0; j < 3; j++)
    {
        gpio_set_level(HX711_SCK_GPIO, 1);
        vTaskDelay(2);
        gpio_set_level(HX711_SCK_GPIO, 0);
        vTaskDelay(2);
    }

    if (data & 0x800000)
        data |= 0xFF000000;

    return data;
}