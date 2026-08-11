#ifndef _CD74HC4067PWR_H_
#define _CD74HC4067PWR_H_

#include "driver/gpio.h"
#include <esp_log.h>

void CD74HC4067PWR_Init(void);
int CD74HC4067PWR_Switch_Select(int channel);
int CD74HC4067PWR_Channel_Select(int number, int channel);

#endif