#include <string.h> // strlen()：HC12_Send_String发送长度
#include "Serial.h"
#include "driver/uart.h"
#include "driver/gpio.h"

#define BUF_SIZE 1024

// UART1：HC-12无线串口模块(GPIO10=TX -> HC-12的RX，GPIO11=RX <- HC-12的TX)，
// 固定9600(HC-12模块本身也要用AT指令配成9600：AT+B9600)
void HC12_UART_Init(void)
{
    if (uart_is_driver_installed(UART_NUM_1))
    {
        return;
    }

    uart_config_t uart_config = {
        .baud_rate = 9600,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_param_config(UART_NUM_1, &uart_config);

    // uart_set_pin参数顺序为(端口, TX, RX, RTS, CTS)：第2个参数是TX，第3个是RX
    uart_set_pin(UART_NUM_1, GPIO_NUM_10 /*TX*/, GPIO_NUM_11 /*RX*/, -1, -1);

    // RX缓冲256(HC-12当前只发不收)；TX缓冲BUF_SIZE，一批遥测文字约100字节
    uart_driver_install(UART_NUM_1, 256, BUF_SIZE, 0, NULL, 0);
}

// 通过UART1(GPIO10 TX)发送文字，经HC-12无线串口模块发出
void HC12_Send_String(const char *str)
{
    if (str != NULL)
    {
        uart_write_bytes(UART_NUM_1, str, strlen(str));
    }
}
