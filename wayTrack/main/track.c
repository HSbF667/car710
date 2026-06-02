#include "track.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

static const char *TAG = "track";

typedef struct {
    adc_unit_t unit;
    adc_channel_t channel;
} trackChInfo_t;

static const trackChInfo_t trackChMap[TRACK_CHANNEL_COUNT] = {
    {ADC_UNIT_2, ADC_CHANNEL_7},  /* GPIO 27 */
    {ADC_UNIT_1, ADC_CHANNEL_5},  /* GPIO 33 */
    {ADC_UNIT_1, ADC_CHANNEL_4},  /* GPIO 32 */
    {ADC_UNIT_1, ADC_CHANNEL_7},  /* GPIO 35 */
    {ADC_UNIT_1, ADC_CHANNEL_6},  /* GPIO 34 */
};

static adc_oneshot_unit_handle_t adcHandle[2];
static adc_cali_handle_t caliHandle[2];
static bool caliValid[2];

void trackInit(void)
{
    adc_oneshot_unit_init_cfg_t unitCfg = {
        .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };

    unitCfg.unit_id = ADC_UNIT_1;
    adc_oneshot_new_unit(&unitCfg, &adcHandle[0]);

    unitCfg.unit_id = ADC_UNIT_2;
    adc_oneshot_new_unit(&unitCfg, &adcHandle[1]);

    adc_oneshot_chan_cfg_t chCfg = {
        .atten = TRACK_ADC_ATTEN,
        .bitwidth = TRACK_ADC_BITWIDTH,
    };
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        int u = trackChMap[i].unit == ADC_UNIT_2 ? 1 : 0;
        adc_oneshot_config_channel(adcHandle[u], trackChMap[i].channel, &chCfg);
    }

    adc_cali_line_fitting_config_t caliCfg = {
        .atten = TRACK_ADC_ATTEN,
        .bitwidth = TRACK_ADC_BITWIDTH,
    };

    caliCfg.unit_id = ADC_UNIT_1;
    caliValid[0] = (adc_cali_create_scheme_line_fitting(&caliCfg, &caliHandle[0]) == ESP_OK);

    caliCfg.unit_id = ADC_UNIT_2;
    caliValid[1] = (adc_cali_create_scheme_line_fitting(&caliCfg, &caliHandle[1]) == ESP_OK);

    ESP_LOGI(TAG, "init done, cali: ADC1=%d ADC2=%d", caliValid[0], caliValid[1]);
}

void trackSensorInit(TrackSensor *sensor)
{
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        schmittInit(&sensor->ch[i], SCHMITT_UPPER, SCHMITT_LOWER, 0);
        sensor->state[i] = 0;
    }
    ESP_LOGI(TAG, "schmitt init: upper=%.0f lower=%.0f", SCHMITT_UPPER, SCHMITT_LOWER);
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
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        int u = trackChMap[i].unit == ADC_UNIT_2 ? 1 : 0;
        int raw = 0;
        adc_oneshot_read(adcHandle[u], trackChMap[i].channel, &raw);
        if (caliValid[u]) {
            adc_cali_raw_to_voltage(caliHandle[u], raw, &raw);
        }
        values[i] = (uint16_t)raw;
    }
}

int16_t trackCalcError(const uint16_t values[TRACK_CHANNEL_COUNT])
{
    /* 待Hecate填入: 加权平均/插值算法计算位置误差 */
    /* 返回值范围: TRACK_ERROR_MIN ~ TRACK_ERROR_MAX, 0=居中 */
    int16_t error = 0;
    /* TODO: Hecate在此实现误差算法 */
    return error;
}

bool trackOnLine(const uint16_t values[TRACK_CHANNEL_COUNT], uint16_t threshold)
{
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        if (values[i] > threshold) {
            return true;
        }
    }
    return false;
}
