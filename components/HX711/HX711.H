#ifndef _HX711_H_
#define _HX711_H_

#include <stdint.h>

void HX711_Init(void);
long HX711_Read(void);
/**
 * @brief 带超时的HX711读取：未接传感器的通道DT永远不拉低，
 *        无超时版本会永久阻塞(并卡住复用器互斥锁)
 * @param timeout_ms 等待数据就绪的超时时间(毫秒)，建议>=2个转换周期
 * @return 24位补码数据；超时返回0(调用方把0视为无效数据)
 */
long HX711_Read_Timeout(uint32_t timeout_ms);

#endif
