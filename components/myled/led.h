#ifndef _LED_
#define _LED_

#include "driver/gpio.h"
#include "driver/ledc.h"

void led_flash_init(void);
void led_breath_init(void);

#endif