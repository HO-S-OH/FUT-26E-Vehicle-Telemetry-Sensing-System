#include "driver/twai.h"
#include "TWAI.h"
// #include "esp_driver_twai/esp_twai_onchip.h"

esp_err_t TWAI_Init(void)
{
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_20, GPIO_NUM_19, TWAI_MODE_NORMAL);
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_250KBITS();
    // twai_filter_config_t f_config = {
    //     .acceptance_code = 0x0CFFC6EF << 3,
    //     .acceptance_mask = 0x0FFFFEFF << 3,
    //     .single_filter = true};
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    twai_driver_install(&g_config, &t_config, &f_config);
    twai_start();
    return ESP_OK;
}
void TWAI_Send_Message(uint32_t id, uint8_t *data, uint8_t data_len)
{
    twai_message_t message = {
        .extd = 1,                   // 扩展帧格式
        .rtr = 0,                    // 数据帧
        .identifier = id,            // 传入的报文ID
        .data_length_code = data_len // 传入的数据长度
    };

    // 拷贝发送数据
    if (data != NULL && data_len > 0)
    {
        for (int i = 0; i < data_len; i++)
        {
            message.data[i] = data[i];
        }
    }

    // 发送报文
    twai_transmit(&message, pdMS_TO_TICKS(1000));
}

void TWAI_Receive_Message(void)
{
    twai_message_t message;
    // 等待接收报文（10秒超时）
    if (twai_receive(&message, pdMS_TO_TICKS(10000)) != ESP_OK)
    {
        printf("Receive timeout/failed\n");
        return;
    }

    printf("Received CAN Message ID: 0x%08lX (%lu)\n", message.identifier, message.identifier);
    // 打印数据（仅数据帧）
    if (!message.rtr)
    {
        for (int i = 0; i < message.data_length_code; i++)
        {
            printf("Data byte %d = 0x%02X\n", i, message.data[i]);
        }
    }
}