#ifndef _CD74HC4067PWR_H_
#define _CD74HC4067PWR_H_

#include <stdint.h>
#include "driver/gpio.h"
#include <esp_log.h>
#include "esp_err.h"

void CD74HC4067PWR_Init(void);
int CD74HC4067PWR_Switch_Select(int channel);
int CD74HC4067PWR_Channel_Select(int number, int channel);

/**
 * @brief 互斥锁：多个任务共用同一组复用器IO(GPIO7/GPIO6 + GPIO38/37/36/35)时，
 *        "切换通道 + 读取传感器"必须整体加锁，防止读取期间通道被其他任务切换
 * @param timeout_ms 最大等待时间(毫秒)，超时返回ESP_ERR_TIMEOUT
 * @return ESP_OK 成功；ESP_ERR_INVALID_STATE 锁未创建(Init未调用)；ESP_ERR_TIMEOUT 超时
 */
esp_err_t CD74HC4067PWR_Lock(uint32_t timeout_ms);

/**
 * @brief 释放互斥锁(与Lock配对使用)
 * @return ESP_OK 成功；ESP_ERR_INVALID_STATE 锁未创建(Init未调用)
 */
esp_err_t CD74HC4067PWR_Unlock(void);

#endif