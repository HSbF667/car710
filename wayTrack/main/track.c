#include "track.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "driver/gpio.h"

static const char *TAG = "track";

static adc_oneshot_unit_handle_t adcHandle;
static const int trackGpio[TRACK_CHANNEL_COUNT] = {
    TRACK_PIN_1, TRACK_PIN_2, TRACK_PIN_3, TRACK_PIN_4, TRACK_PIN_5
};

void trackInit(void)
{
    /* 待Hecate填入: 初始化各引脚为模拟输入, 校准ADC */
    adc_oneshot_unit_init_cfg_t unitCfg = {
        .unit_id = TRACK_ADC_UNIT,
        .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    adc_oneshot_new_unit(&unitCfg, &adcHandle);

    adc_oneshot_chan_cfg_t chCfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        adc_oneshot_config_channel(adcHandle, trackGpio[i] - 27, &chCfg);
    }

    ESP_LOGI(TAG, "init done, %d channels", TRACK_CHANNEL_COUNT);
}

void trackReadAll(uint16_t values[TRACK_CHANNEL_COUNT])
{
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        int raw = 0;
        adc_oneshot_read(adcHandle, trackGpio[i] - 27, &raw);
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
