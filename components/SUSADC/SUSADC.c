#include "sdkconfig.h"
#include <string.h>
#include <stdio.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#define TAG "susadc"

/*
GPIO32  ADC1_CH4
GPIO33  ADC1_CH5
GPIO34  ADC1_CH6
GPIO35  ADC1_CH7
GPIO1  ADC1_CH0
GPIO2  ADC1_CH1
GPIO38  ADC1_CH2
GPIO39  ADC1_CH3
*/
#define ADC_CHANNEL1 ADC_CHANNEL_4        // ADC转换通道(ADC1有8个通道，对应gpio32 - gpio39)实际有一些出入
#define ADC_CHANNEL2 ADC_CHANNEL_5        // ADC转换通道(ADC1有8个通道，对应gpio32 - gpio39)实际有一些出入
static volatile int s_latest_adc_raw = 0; // 最新ADC原始值（12位：0-4095）

// ADC操作句柄
static adc_oneshot_unit_handle_t s_adc_handle = NULL;

uint16_t susadc_get_data_raw(int a);

void susadc_basic_init(void)
{
    // 1. 初始化ADC1单次采样单元
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_2,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc_handle));

    // 2. 配置ADC通道参数（12位分辨率+12dB衰减）
    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_12, // 12位分辨率（0-4095）
        .atten = ADC_ATTEN_DB_12,    // 12dB衰减，扩大测量范围
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, ADC_CHANNEL1, &chan_cfg));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, ADC_CHANNEL2, &chan_cfg));
}

uint16_t susadc_get_data_raw(int a)
{
    if (a == 1)
    {
        adc_oneshot_read(s_adc_handle, ADC_CHANNEL1, &s_latest_adc_raw);
    }
    else if (a == 2)
    {
        adc_oneshot_read(s_adc_handle, ADC_CHANNEL2, &s_latest_adc_raw);
    }
    else
    {
        ESP_LOGE(TAG, "Invalid channel number");
        return -1; // 返回一个错误值，表示无效的通道号
    }
    return s_latest_adc_raw;
}