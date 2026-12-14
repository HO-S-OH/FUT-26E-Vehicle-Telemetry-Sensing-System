#include <stdio.h>
#include "HX711.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#define HX711_SCK_GPIO GPIO_NUM_14 // 时钟(原理图：HX711信号线)
#define HX711_DT_GPIO GPIO_NUM_5   // 数据(原理图：SW2/SW3复用器公共输出端)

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
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&dt_conf);

    // 初始电平
    gpio_set_level(HX711_SCK_GPIO, 0);
}

long HX711_Read(void)
{
    // 兼容旧接口：默认超时200ms(约2个10Hz转换周期)
    return HX711_Read_Timeout(200);
}

long HX711_Read_Timeout(uint32_t timeout_ms)
{
    long data = 0;
    uint8_t i;
    // 等待DT变低(HX711新数据就绪)，带超时：
    // 未接传感器的通道DT永远不拉低，无超时会永久阻塞并卡住复用器互斥锁
    // (用FreeRTOS滴答计时，unsigned相减自动处理溢出；分辨率10ms，对百毫秒级超时足够)
    TickType_t start = xTaskGetTickCount();
    while (gpio_get_level(HX711_DT_GPIO) == 1)
    {
        if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(timeout_ms))
        {
            ESP_LOGW("HX711", "read timeout: DT not ready (sensor not connected?)");
            return 0; // 超时返回0，调用方把0视为无效数据
        }
    }

    for (i = 0; i < 24; i++)
    {
        gpio_set_level(HX711_SCK_GPIO, 1);
        esp_rom_delay_us(1); // SCK高电平 >=0.2us
        data <<= 1;
        // ? SCK高电平期间读取DT数据位
        if (gpio_get_level(HX711_DT_GPIO))
        {
            data |= 1;
        }
        gpio_set_level(HX711_SCK_GPIO, 0);
        esp_rom_delay_us(1);
    }

    // 3个脉冲，选择通道A 增益128
    for (int j = 0; j < 3; j++)
    {
        gpio_set_level(HX711_SCK_GPIO, 1);
        esp_rom_delay_us(1);
        gpio_set_level(HX711_SCK_GPIO, 0);
        esp_rom_delay_us(1);
    }

    // 24bit补码符号扩展到32bit long
    if (data & 0x800000)
    {
        data |= 0xFF000000;
    }
    return data;
}