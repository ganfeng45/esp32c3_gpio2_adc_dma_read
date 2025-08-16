/*
 * ESP32-C3 ADC DMA 采集示例
 * 使用GPIO2 (ADC1_CHANNEL_2) 进行单通道ADC采集
 */

#include <string.h>
#include <stdio.h>
#include "sdkconfig.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/adc.h"

#define TIMES              256
#define GET_UNIT(x)        ((x>>3) & 0x1)

// ESP32-C3 ADC配置
#define ADC_RESULT_BYTE                 4
#define ADC_CONV_LIMIT_EN               0
#define ADC_OUTPUT_TYPE                 ADC_DIGI_OUTPUT_FORMAT_TYPE2
#define ADC_CONV_MODE                   ADC_CONV_SINGLE_UNIT_1

// 使用GPIO2 (ADC1_CHANNEL_2) - 单通道采集
static uint16_t adc1_chan_mask = BIT(2);
static uint16_t adc2_chan_mask = 0;
static adc_channel_t channel[1] = {ADC1_CHANNEL_2};

static const char *TAG = "ADC DMA";

static void continuous_adc_init(uint16_t adc1_chan_mask, uint16_t adc2_chan_mask, adc_channel_t *channel, uint8_t channel_num)
{
    adc_digi_init_config_t adc_dma_config = {
        .max_store_buf_size = 1024,
        .conv_num_each_intr = TIMES,
        .adc1_chan_mask = adc1_chan_mask,
        .adc2_chan_mask = adc2_chan_mask,
    };
    ESP_ERROR_CHECK(adc_digi_initialize(&adc_dma_config));

    adc_digi_configuration_t dig_cfg = {
        .conv_limit_en = ADC_CONV_LIMIT_EN,
        .conv_limit_num = 250,
        .sample_freq_hz = 20 * 1000,
        .conv_mode = ADC_CONV_MODE,
        .format = ADC_OUTPUT_TYPE,
    };

    adc_digi_pattern_config_t adc_pattern[SOC_ADC_PATT_LEN_MAX] = {0};
    dig_cfg.pattern_num = channel_num;
    for (int i = 0; i < channel_num; i++) {
        uint8_t unit = GET_UNIT(channel[i]);
        uint8_t ch = channel[i] & 0x7;
        adc_pattern[i].atten = ADC_ATTEN_DB_11;  // 0-3100mV范围
        adc_pattern[i].channel = ch;
        adc_pattern[i].unit = unit;
        adc_pattern[i].bit_width = SOC_ADC_DIGI_MAX_BITWIDTH;

        ESP_LOGI(TAG, "ADC配置 - 通道: %d, 单元: %d, 衰减: %d", ch, unit, adc_pattern[i].atten);
    }
    dig_cfg.adc_pattern = adc_pattern;
    ESP_ERROR_CHECK(adc_digi_controller_configure(&dig_cfg));
}

static bool check_valid_data(const adc_digi_output_data_t *data)
{
    int unit = data->type2.unit;
    if (unit >= ADC_UNIT_2) {
        return false;
    }
    if (data->type2.channel >= SOC_ADC_CHANNEL_NUM(unit)) {
        return false;
    }
    return true;
}

void app_main(void)
{
    esp_err_t ret;
    uint32_t ret_num = 0;
    uint8_t result[TIMES] = {0};
    memset(result, 0xcc, TIMES);

    ESP_LOGI(TAG, "启动ESP32-C3 ADC DMA采集 - GPIO2");
    continuous_adc_init(adc1_chan_mask, adc2_chan_mask, channel, sizeof(channel) / sizeof(adc_channel_t));
    adc_digi_start();

    while(1) {
        ret = adc_digi_read_bytes(result, TIMES, &ret_num, ADC_MAX_DELAY);
        if (ret == ESP_OK || ret == ESP_ERR_INVALID_STATE) {
            // 计算平均值
            uint32_t sum = 0;
            uint32_t valid_count = 0;
            
            for (int i = 0; i < ret_num; i += ADC_RESULT_BYTE) {
                adc_digi_output_data_t *p = (void*)&result[i];
                if (check_valid_data(p)) {
                    sum += p->type2.data;
                    valid_count++;
                }
            }
            
            // 计算并显示平均值
            if (valid_count > 0) {
                uint32_t avg_adc = sum / valid_count;
                float avg_voltage = (float)avg_adc / 4095.0f * 3.1f;  // 转换为电压(V)
                
                ESP_LOGI(TAG, "GPIO2电压: %.3fV (ADC: %d, 样本数: %d)", 
                         avg_voltage, avg_adc, valid_count);
            }
            
            vTaskDelay(1);
        } else if (ret == ESP_ERR_TIMEOUT) {
            ESP_LOGW(TAG, "ADC读取超时");
            vTaskDelay(1000);
        }
    }

    adc_digi_stop();
    ret = adc_digi_deinitialize();
    assert(ret == ESP_OK);
}
