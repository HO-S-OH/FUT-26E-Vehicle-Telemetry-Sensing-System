#include <stdio.h>
#include "CD74HC4067PWR.h"
#include "driver/gpio.h"

/**
 * SW1EN=>P7=1£¬P6=1
 * SW2EN=>P7=0£¬P6=1
 * SW3EN=>P7=1£¬P6=0
 */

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
    gpio_set_drive_capability(GPIO_NUM_7 | 1ULL << GPIO_NUM_6 | 1ULL << GPIO_NUM_38 | 1ULL << GPIO_NUM_37 | 1ULL << GPIO_NUM_36 | 1ULL << GPIO_NUM_35, GPIO_DRIVE_CAP_3);

    gpio_set_level(GPIO_NUM_7, 1);
    gpio_set_level(GPIO_NUM_6, 1);
    gpio_set_level(GPIO_NUM_38, 1);
    gpio_set_level(GPIO_NUM_37, 1);
    gpio_set_level(GPIO_NUM_36, 1);
    gpio_set_level(GPIO_NUM_35, 1);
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
    // bit = (Êý×Ö >> n) & 1;
    gpio_set_level(GPIO_NUM_38, !((channel >> 0) & 1)); // s0
    gpio_set_level(GPIO_NUM_37, !((channel >> 1) & 1)); // s1
    gpio_set_level(GPIO_NUM_36, !((channel >> 2) & 1)); // s2
    gpio_set_level(GPIO_NUM_35, !((channel >> 3) & 1)); // s3

    return 0;
}