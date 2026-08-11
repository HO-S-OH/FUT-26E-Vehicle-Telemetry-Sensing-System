#ifndef _SUSADC_H_
#define _SUSADC_H_

#include <stdint.h>

void susadc_basic_init(void);

uint16_t susadc_get_data_raw(int a);

#endif
