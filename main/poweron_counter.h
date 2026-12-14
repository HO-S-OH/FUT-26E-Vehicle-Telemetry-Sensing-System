#ifndef _POWERON_COUNTER_H_
#define _POWERON_COUNTER_H_

#include <stdint.h>

// 上电计数文件名（相对SD卡挂载点 /sdcard）
#define POWERON_COUNTER_FILE "poweron_count.txt"

/**
 * @brief 上电计数+1并写回SD卡
 *
 * 每次低压上电(ESP32启动)调用一次：
 *   - 读 /sdcard/poweron_count.txt 里的十进制计数，+1 后覆盖写回；
 *   - 文件不存在或内容无法解析时，本次从 1 开始；
 *   - SD卡未挂载/读写失败时只打日志，不影响其它功能。
 *
 * @return 本次上电后的计数值；失败返回 0
 */
uint32_t poweron_counter_increment(void);

#endif
