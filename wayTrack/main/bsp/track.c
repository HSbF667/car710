/**
 * @file    track.c
 * @author  Hecate
 * @brief   五路循迹光电采样与迟滞数字化
 * @date    20260602
 */
#include "track.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "esp_log.h"

static const char *TAG = "track";

static adc_oneshot_unit_handle_t adc1Handle;
static adc_oneshot_unit_handle_t adc2Handle;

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

static const float upperThreshold[TRACK_CHANNEL_COUNT] = {
    SCHMITT_U0, SCHMITT_U1, SCHMITT_U2, SCHMITT_U3, SCHMITT_U4,
};

static const float lowerThreshold[TRACK_CHANNEL_COUNT] = {
    SCHMITT_L0, SCHMITT_L1, SCHMITT_L2, SCHMITT_L3, SCHMITT_L4,
};

static void configAllChannels(void)
{
    adc_oneshot_chan_cfg_t chCfg = {
        .atten = TRACK_ADC_ATTEN,
        .bitwidth = TRACK_ADC_BITWIDTH,
    };

    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        ESP_ERROR_CHECK(adc_oneshot_config_channel(*channelMap[i].unit,
                                                   channelMap[i].channel, &chCfg));
    }
}

static uint16_t readOneChannel(int index, uint16_t fallback)
{
    int raw = 0;
    esp_err_t err = adc_oneshot_read(*channelMap[index].unit, channelMap[index].channel, &raw);

    return err == ESP_OK ? (uint16_t)raw : fallback;
}

void trackInit(void)
{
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

    configAllChannels();

    ESP_LOGI(TAG, "init: 5ch oneshot, raw 12bit counts");
}

void trackSensorInit(TrackSensor *sensor)
{
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        schmittInit(&sensor->ch[i], upperThreshold[i], lowerThreshold[i], 0);
        sensor->state[i] = 0;
    }
    ESP_LOGI(TAG, "schmitt per-ch: U=%.0f/%.0f/%.0f/%.0f/%.0f L=%.0f/%.0f/%.0f/%.0f/%.0f",
             upperThreshold[0], upperThreshold[1], upperThreshold[2],
             upperThreshold[3], upperThreshold[4],
             lowerThreshold[0], lowerThreshold[1], lowerThreshold[2],
             lowerThreshold[3], lowerThreshold[4]);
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
    static uint16_t lastValues[TRACK_CHANNEL_COUNT];

    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        values[i] = readOneChannel(i, lastValues[i]);
        lastValues[i] = values[i];
    }
}
