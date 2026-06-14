#include "Serial.h"
#include "driver/uart.h"
#include "driver/gpio.h"

#define BUF_SIZE 1024

void uart_init(void)
{

    // 1. 配置串口参数
    uart_config_t uart_config = {
        .baud_rate = 9600,                     // 设置波特率
        .data_bits = UART_DATA_8_BITS,         // 设置数据位为 8 位
        .parity = UART_PARITY_DISABLE,         // 不使用校验位
        .stop_bits = UART_STOP_BITS_1,         // 使用一个停止位
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, // 禁用硬件流控
        .source_clk = UART_SCLK_DEFAULT,       // 使用默认时钟源
    };

    // 2. 应用串口配置
    uart_param_config(UART_NUM_2, &uart_config);

    // 3. 设置 TX、RX 引脚（此处使用 GPIO4 为 TX，GPIO5 为 RX）
    uart_set_pin(UART_NUM_2, GPIO_NUM_5, GPIO_NUM_6, -1, -1);

    // 4. 安装串口驱动
    uart_driver_install(UART_NUM_2, 1024, 1024, 0, NULL, 0);
}