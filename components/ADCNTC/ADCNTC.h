#ifndef _ADCNTC_H_
#define _ADCNTC_H_

#include <stdint.h>

void adc_basic_init(void);

uint16_t adc_get_data_raw(void);

// 复用器切换通道后的稳定采样(内部延时+丢弃第一拍)，调用前必须先切换好复用器通道
uint16_t adc_read_stable(void);

#endif
