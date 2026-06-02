#include "track.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"

static const char *TAG = "track";

/* ADC1 oneshot: GPIO 33,32,35,34 | ADC2 oneshot: GPIO 27
 * 全部在控制循环(2ms)内同步读取, raw 12bit计数(0~4095), 统一量纲 */
static adc_oneshot_unit_handle_t adc1Handle;
static adc_oneshot_unit_handle_t adc2Handle;

void trackInit(void)
{
    /* ─── ADC1 oneshot (GPIO 33/32/35/34) ─── */
    adc_oneshot_unit_init_cfg_t unit1Cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit1Cfg, &adc1Handle));

    adc_oneshot_chan_cfg_t chCfg = {
        .atten = TRACK_ADC_ATTEN,
        .bitwidth = TRACK_ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1Handle, ADC_CHANNEL_5, &chCfg));  /* GPIO 33 */
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1Handle, ADC_CHANNEL_4, &chCfg));  /* GPIO 32 */
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1Handle, ADC_CHANNEL_7, &chCfg));  /* GPIO 35 */
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1Handle, ADC_CHANNEL_6, &chCfg));  /* GPIO 34 */

    /* ─── ADC2 oneshot (GPIO 27) ─── */
    adc_oneshot_unit_init_cfg_t unit2Cfg = {
        .unit_id = ADC_UNIT_2,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit2Cfg, &adc2Handle));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc2Handle, ADC_CHANNEL_7, &chCfg));  /* GPIO 27 */

    ESP_LOGI(TAG, "init: 5ch oneshot, raw 12bit counts");
}

void trackSensorInit(TrackSensor *sensor)
{
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        schmittInit(&sensor->ch[i], SCHMITT_UPPER, SCHMITT_LOWER, 0);
        sensor->state[i] = 0;
    }
    ESP_LOGI(TAG, "schmitt init: upper=%.0f lower=%.0f (raw)", SCHMITT_UPPER, SCHMITT_LOWER);
}

void trackSensorProcess(TrackSensor *sensor, const uint16_t values[TRACK_CHANNEL_COUNT])
{
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        schmittProcess(&sensor->ch[i], (float)values[i]);
        sensor->state[i] = sensor->ch[i].outputState;
    }
}

void trackReadAll(uint16_t values[TRACK_CHANNEL_COUNT])
{
    int raw = 0;
    adc_oneshot_read(adc2Handle, ADC_CHANNEL_7, &raw); values[0] = (uint16_t)raw;  /* GPIO 27 */
    adc_oneshot_read(adc1Handle, ADC_CHANNEL_5, &raw); values[1] = (uint16_t)raw;  /* GPIO 33 */
    adc_oneshot_read(adc1Handle, ADC_CHANNEL_4, &raw); values[2] = (uint16_t)raw;  /* GPIO 32 */
    adc_oneshot_read(adc1Handle, ADC_CHANNEL_7, &raw); values[3] = (uint16_t)raw;  /* GPIO 35 */
    adc_oneshot_read(adc1Handle, ADC_CHANNEL_6, &raw); values[4] = (uint16_t)raw;  /* GPIO 34 */
}

int16_t trackCalcError(const uint16_t values[TRACK_CHANNEL_COUNT])
{
    /* 待Hecate填入: 加权平均/插值算法计算位置误差 */
    int16_t error = 0;
    return error;
}

bool trackOnLine(const uint16_t values[TRACK_CHANNEL_COUNT], uint16_t threshold)
{
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        if (values[i] > threshold) return true;
    }
    return false;
}
