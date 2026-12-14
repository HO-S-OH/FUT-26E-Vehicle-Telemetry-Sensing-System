#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include "TJC.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// TJC(淘晶驰)USART HMI协议：每条指令以3个0xff结尾(C里0xFF/0xff同一字节值，统一写小写)
static const char TJC_CMD_END[3] = {0xff, 0xff, 0xff};

// 屏幕波特率兼容握手(依据淘晶驰资料中心 baud/bauds 变量说明)：
// 屏幕当前速率无非三种可能：115200(program.s已改) / 38400(program.s旧值) /
// 9600(出厂默认，program.s没写baud)。逐个候选速率发送"baud=115200"：
// 速率对上的那遍被屏幕正确解析并把当前波特率切到115200，另外两遍是乱码，
// 屏幕按无效指令丢弃。最后UART2固定在TJC_UART_BAUD(115200)。
// 说明：baud=只改当前波特率、不写flash(每次上电都要握手一次)；想省掉握手就
// 在屏幕program.s的page指令之前写 baud=115200 并重新下载工程。
void TJC_Baud_Handshake(void)
{
    static const char cmd[] = "baud=115200\xff\xff\xff";
    static const uint32_t candidates[] = {115200, 38400, 9600};
    for (size_t c = 0; c < sizeof(candidates) / sizeof(candidates[0]); c++)
    {
        uart_set_baudrate(UART_NUM_2, candidates[c]);
        for (int i = 0; i < 3; i++)
        {
            uart_write_bytes(UART_NUM_2, cmd, sizeof(cmd) - 1);
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        vTaskDelay(pdMS_TO_TICKS(100)); // 等屏幕完成波特率切换
    }
    uart_set_baudrate(UART_NUM_2, TJC_UART_BAUD);
}

// UART2：GPIO12=TX(接屏幕RX)，GPIO13=RX(接屏幕TX)，由TJC独占
void TJC_Init(void)
{
    // 驱动已装好则直接复用，只统一速率；
    // 当前工程里没有其它地方安装UART2，正常都会走下面的完整初始化
    if (uart_is_driver_installed(UART_NUM_2))
    {
        uart_set_baudrate(UART_NUM_2, TJC_UART_BAUD);
        return;
    }

    uart_config_t uart_config = {
        .baud_rate = TJC_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_param_config(UART_NUM_2, &uart_config);

    // TX=GPIO12，RX=GPIO13(屏幕的RX接ESP32的TX、屏幕TX接ESP32的RX)
    uart_set_pin(UART_NUM_2, GPIO_NUM_12 /*TX*/, GPIO_NUM_13 /*RX*/, -1, -1);

    // RX缓冲1024(屏幕回传/上电特征码用)；TX缓冲TJC_TX_BUF_SIZE。
    // 注意uart_driver_install参数顺序：第2个是RX缓冲，第3个才是TX缓冲
    uart_driver_install(UART_NUM_2, 1024, TJC_TX_BUF_SIZE, 0, NULL, 0);
}

// 通用追加：comp + 赋值符号 + 已格式化内容 + 0xFF×3结尾
// quoted=1：内容加双引号(txt文本赋值必须，如 t0.txt="abc")；
// quoted=0：直接拼接(val/x/y等数字属性不加引号——TJC官方格式为 n0.val=50，
//   带引号的数字部分固件会解析失败，务必保持不带引号)
static int TJC_Append_Assign(char *buf, size_t buf_size, const char *comp,
                             const char *assign_suffix, const char *value, int quoted)
{
    if (buf == NULL || comp == NULL || value == NULL || buf_size == 0)
    {
        return 0;
    }

    // 整条指令长度 = 组件名 + 赋值符号(如 .val=) + 内容(+可选引号×2) + 0xFF×3 + 结束符
    size_t need = strlen(comp) + strlen(assign_suffix) + strlen(value) +
                  (quoted ? 2u : 0u) + sizeof(TJC_CMD_END) + 1;
    size_t used = strlen(buf);
    if (used + need > buf_size)
    {
        return 0; // 放不下：整条丢弃，不产生半条指令
    }

    if (quoted)
    {
        used += (size_t)sprintf(buf + used, "%s%s\"%s\"", comp, assign_suffix, value);
    }
    else
    {
        used += (size_t)sprintf(buf + used, "%s%s%s", comp, assign_suffix, value);
    }
    memcpy(buf + used, TJC_CMD_END, sizeof(TJC_CMD_END));
    used += sizeof(TJC_CMD_END);
    buf[used] = '\0';
    return (int)used;
}

int TJC_Append_Cmd(char *buf, size_t buf_size, const char *cmd)
{
    if (buf == NULL || cmd == NULL || buf_size == 0)
    {
        return 0;
    }
    size_t need = strlen(cmd) + sizeof(TJC_CMD_END) + 1;
    size_t used = strlen(buf);
    if (used + need > buf_size)
    {
        return 0;
    }
    memcpy(buf + used, cmd, strlen(cmd));
    used += strlen(cmd);
    memcpy(buf + used, TJC_CMD_END, sizeof(TJC_CMD_END));
    used += sizeof(TJC_CMD_END);
    buf[used] = '\0';
    return (int)used;
}

int TJC_Append_Attr(char *buf, size_t buf_size, const char *comp, const char *attr, int32_t val)
{
    char suffix[16];
    char value[16];
    if (attr == NULL || snprintf(suffix, sizeof(suffix), ".%s=", attr) < 0 ||
        snprintf(value, sizeof(value), "%ld", (long)val) < 0)
    {
        return 0;
    }
    return TJC_Append_Assign(buf, buf_size, comp, suffix, value, 0);
}

int TJC_Append_Text(char *buf, size_t buf_size, const char *comp, const char *fmt, ...)
{
    // 内容先格式化到临时区(数值内容最多32字节)，再整体追加，避免半条指令
    char value[32];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(value, sizeof(value), fmt, args);
    va_end(args);
    if (n < 0)
    {
        return 0;
    }
    return TJC_Append_Assign(buf, buf_size, comp, ".txt=", value, 1);
}

int TJC_Append_Num(char *buf, size_t buf_size, const char *comp, int32_t val)
{
    char value[16];
    int n = snprintf(value, sizeof(value), "%ld", (long)val);
    if (n < 0)
    {
        return 0;
    }
    return TJC_Append_Assign(buf, buf_size, comp, ".val=", value, 0);
}

void TJC_Send_Buf(const char *buf)
{
    if (buf != NULL)
    {
        uart_write_bytes(UART_NUM_2, buf, strlen(buf));
    }
}
