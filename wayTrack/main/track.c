#include "track.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

static const char *TAG = "track";

static adc_oneshot_unit_handle_t adcHandle;
static adc_cali_handle_t caliHandle;
static bool calibrated;

static const adc_channel_t trackAdcCh[TRACK_CHANNEL_COUNT] = {
    ADC_CHANNEL_0,  /* GPIO 27 */
    ADC_CHANNEL_5,  /* GPIO 33 */
    ADC_CHANNEL_4,  /* GPIO 32 */
    ADC_CHANNEL_7,  /* GPIO 35 */
    ADC_CHANNEL_6,  /* GPIO 34 */
};

void trackInit(void)
{
    adc_oneshot_unit_init_cfg_t unitCfg = {
        .unit_id = TRACK_ADC_UNIT,
        .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    adc_oneshot_new_unit(&unitCfg, &adcHandle);

    adc_oneshot_chan_cfg_t chCfg = {
        .atten = TRACK_ADC_ATTEN,
        .bitwidth = TRACK_ADC_BITWIDTH,
    };
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        adc_oneshot_config_channel(adcHandle, trackAdcCh[i], &chCfg);
    }

    calibrated = false;
    adc_cali_line_fitting_config_t caliCfg = {
        .unit_id = TRACK_ADC_UNIT,
        .atten = TRACK_ADC_ATTEN,
        .bitwidth = TRACK_ADC_BITWIDTH,
    };
    if (adc_cali_create_scheme_line_fitting(&caliCfg, &caliHandle) == ESP_OK) {
        calibrated = true;
    }

    ESP_LOGI(TAG, "init done, %d channels, cali=%d", TRACK_CHANNEL_COUNT, calibrated);
}

void trackReadAll(uint16_t values[TRACK_CHANNEL_COUNT])
{
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        int raw = 0;
        adc_oneshot_read(adcHandle, trackAdcCh[i], &raw);
        if (calibrated) {
            adc_cali_raw_to_voltage(caliHandle, raw, (int *)&raw);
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
