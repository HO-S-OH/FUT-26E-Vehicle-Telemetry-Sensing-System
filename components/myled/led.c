#include "led.h"
#include "driver/gpio.h"
#include "driver/ledc.h"

void led_flash_init(void)
{
    gpio_config_t led_cfg =
        {
            .pin_bit_mask = (1 << GPIO_NUM_15),
            .mode = GPIO_MODE_OUTPUT,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
    gpio_config(&led_cfg);
}

void led_breath_init(void) // PWM初始化
{
    // 定时器初始化
    ledc_timer_config_t ledc_timer =
        {
            .clk_cfg = LEDC_AUTO_CLK,             // 自适应时钟源
            .speed_mode = LEDC_LOW_SPEED_MODE,    // 速度模式
            .timer_num = LEDC_TIMER_0,            // 定时器编号
            .duty_resolution = LEDC_TIMER_12_BIT, // 占空比分辨率
            .freq_hz = 5000,                      // PWM频率
        };
    ledc_timer_config(&ledc_timer);

    // 初始化PWM通道
    ledc_channel_config_t ledc_channel =
        {
            .channel = LEDC_CHANNEL_0, // PWM通道
            .duty = 0,
            .gpio_num = GPIO_NUM_15,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .timer_sel = LEDC_TIMER_0,
        };
    ledc_channel_config(&ledc_channel);
    // 渐变
    ledc_fade_func_install(0);
}
