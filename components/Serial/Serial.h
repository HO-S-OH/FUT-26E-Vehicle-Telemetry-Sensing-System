#ifndef _Serial_H_
#define _Serial_H_

// UART1初始化(HC-12无线模块专用)：TX=GPIO10，RX=GPIO11，9600
void HC12_UART_Init(void);

// 通过UART1(GPIO10 TX)发送文字，经HC-12无线串口模块发出
void HC12_Send_String(const char *str);

#endif
