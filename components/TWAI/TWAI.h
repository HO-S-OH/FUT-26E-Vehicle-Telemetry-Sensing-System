#ifndef _TWAI_H_
#define _TWAI_H_

#include "esp_err.h"
#include "driver/twai.h"

esp_err_t TWAI_Init(void);
void TWAI_Send_Message(uint32_t id, uint8_t *data, uint8_t data_len);
void TWAI_Receive_Message(void);

#endif
