/**
 * @file    track.c
 * @author  Hecate
 * @brief   5路光电管循迹传感器 (ADC1+ADC2 oneshot 同步采样 + 施密特数字化)
 * @date    20260602
 */
#include "track.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"

static const char *TAG = "track";

/* ADC1 oneshot: GPIO 33/32/35/34 | ADC2 oneshot: GPIO 27
 * 全部在控制循环(2ms)内同步读取, raw 12bit计数(0~4095), 统一量纲 */
static adc_oneshot_unit_handle_t adc1Handle;
static adc_oneshot_unit_handle_t adc2Handle;

/* 通道映射表: 物理顺序 ch0~ch4. unit 存 handle 的地址,
 * 运行时解引用以拿到 init 后才有效的句柄, 实现采样/配置表驱动 */
typedef struct {
    adc_oneshot_unit_handle_t *unit;
    adc_channel_t              channel;
} TrackChannelMap;

static const TrackChannelMap channelMap[TRACK_CHANNEL_COUNT] = {
    {&adc2Handle, ADC_CHANNEL_7},  /* ch0: GPIO 27 */
    {&adc1Handle, ADC_CHANNEL_5},  /* ch1: GPIO 33 */
    {&adc1Handle, ADC_CHANNEL_4},  /* ch2: GPIO 32 */
    {&adc1Handle, ADC_CHANNEL_7},  /* ch3: GPIO 35 */
    {&adc1Handle, ADC_CHANNEL_6},  /* ch4: GPIO 34 */
};

void trackInit(void)
{
    /* 创建 ADC1 / ADC2 oneshot 单元 (通道配置依赖句柄, 须先建好) */
    adc_oneshot_unit_init_cfg_t unit1Cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit1Cfg, &adc1Handle));

    adc_oneshot_unit_init_cfg_t unit2Cfg = {
        .unit_id = ADC_UNIT_2,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit2Cfg, &adc2Handle));

    /* 按映射表统一配置 5 路通道 (相同 atten/bitwidth) */
    adc_oneshot_chan_cfg_t chCfg = {
        .atten = TRACK_ADC_ATTEN,
        .bitwidth = TRACK_ADC_BITWIDTH,
    };
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        ESP_ERROR_CHECK(adc_oneshot_config_channel(*channelMap[i].unit,
                                                   channelMap[i].channel, &chCfg));
    }

    ESP_LOGI(TAG, "init: 5ch oneshot, raw 12bit counts");
}

void trackSensorInit(TrackSensor *sensor)
{
    static const float schmittUpper[TRACK_CHANNEL_COUNT] = {
        SCHMITT_U0, SCHMITT_U1, SCHMITT_U2, SCHMITT_U3, SCHMITT_U4,
    };
    static const float schmittLower[TRACK_CHANNEL_COUNT] = {
        SCHMITT_L0, SCHMITT_L1, SCHMITT_L2, SCHMITT_L3, SCHMITT_L4,
    };

    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        schmittInit(&sensor->ch[i], schmittUpper[i], schmittLower[i], 0);
        sensor->state[i] = 0;
    }
    ESP_LOGI(TAG, "schmitt per-ch: U=%.0f/%.0f/%.0f/%.0f/%.0f L=%.0f/%.0f/%.0f/%.0f/%.0f",
             schmittUpper[0], schmittUpper[1], schmittUpper[2],
             schmittUpper[3], schmittUpper[4],
             schmittLower[0], schmittLower[1], schmittLower[2],
             schmittLower[3], schmittLower[4]);
}

void trackSensorProcess(TrackSensor *sensor, const uint16_t values[TRACK_CHANNEL_COUNT])
{
    sensor->bits = 0;
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        schmittProcess(&sensor->ch[i], (float)values[i]);
        sensor->state[i] = sensor->ch[i].outputState;
        sensor->bits |= (uint8_t)(sensor->state[i] ? 1 : 0) << (TRACK_CHANNEL_COUNT - 1 - i);
    }
}

void trackReadAll(uint16_t values[TRACK_CHANNEL_COUNT])
{
    int raw = 0;
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        adc_oneshot_read(*channelMap[i].unit, channelMap[i].channel, &raw);
        values[i] = (uint16_t)raw;
    }
}
