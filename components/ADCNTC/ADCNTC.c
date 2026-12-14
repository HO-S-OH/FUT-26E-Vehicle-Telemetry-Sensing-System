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
#include "esp_rom_sys.h"

#define TAG "adc"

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
#define ADC_SAMPLE_CHANNEL ADC_CHANNEL_3 // ADC转换通道(ADC1有8个通道，对应gpio32 - gpio39)实际有一些出入

static volatile int s_latest_adc_raw = 0; // 最新ADC原始值（12位：0-4095）

// ADC操作句柄
static adc_oneshot_unit_handle_t s_adc_handle = NULL;

uint16_t adc_get_data_raw(void);

void adc_basic_init(void)
{
    // 1. 初始化ADC1单次采样单元
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1, // 选择ADC1（避免与WiFi冲突）
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc_handle));

    // 2. 配置ADC通道参数（12位分辨率+12dB衰减）
    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_12, // 12位分辨率（0-4095）
        .atten = ADC_ATTEN_DB_12,    // 12dB衰减，扩大测量范围
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, ADC_SAMPLE_CHANNEL, &chan_cfg));
}

uint16_t adc_get_data_raw(void)
{
    adc_oneshot_read(s_adc_handle, ADC_SAMPLE_CHANNEL, &s_latest_adc_raw);

    return s_latest_adc_raw;
}

// 复用器通道切换后的稳定采样：先延时等复用器输出建立(4067开关本身~10ns，
// 但高阻源如NTC分压节点需要充电时间，50us留足余量)，再丢弃第一次采样，
// 返回第二次采样值——避免读到上一通道的残压/串扰值
uint16_t adc_read_stable(void)
{
    esp_rom_delay_us(50);                                       // 切换建立时间
    adc_oneshot_read(s_adc_handle, ADC_SAMPLE_CHANNEL, &s_latest_adc_raw); // 丢弃第一拍
    adc_oneshot_read(s_adc_handle, ADC_SAMPLE_CHANNEL, &s_latest_adc_raw);
    return s_latest_adc_raw;
}