#include "track.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_continuous.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "track";

/* ADC1 DMA连续: GPIO 33,32,35,34 */
static adc_continuous_handle_t adcContHandle;

/* ADC2 oneshot: GPIO 27 */
static adc_oneshot_unit_handle_t adc2Handle;
static adc_cali_handle_t adc2Cali;
static bool adc2Calibrated;

#define CONT_FRAME_SIZE  40    /* 每2ms约40帧 (4ch×40=160 samples) */

void trackInit(void)
{
    /* ─── ADC1 连续DMA模式 ─── */
    adc_continuous_handle_cfg_t contCfg = {
        .max_store_buf_size = 1024,
        .conv_frame_size = CONT_FRAME_SIZE,
    };
    adc_continuous_new_handle(&contCfg, &adcContHandle);

    adc_continuous_config_t adcCfg = {
        .sample_freq_hz = 20 * 1000,
        .conv_mode = ADC_CONV_SINGLE_UNIT_1,
        .format = ADC_DIGI_OUTPUT_FORMAT_TYPE1,
        .pattern_num = 4,
    };
    adc_digi_pattern_config_t pat = {
        .atten = TRACK_ADC_ATTEN,
        .bit_width = TRACK_ADC_BITWIDTH,
    };

    pat.channel = ADC_CHANNEL_5; adcCfg.adc_pattern[0] = pat;  /* GPIO 33 */
    pat.channel = ADC_CHANNEL_4; adcCfg.adc_pattern[1] = pat;  /* GPIO 32 */
    pat.channel = ADC_CHANNEL_7; adcCfg.adc_pattern[2] = pat;  /* GPIO 35 */
    pat.channel = ADC_CHANNEL_6; adcCfg.adc_pattern[3] = pat;  /* GPIO 34 */

    adc_continuous_config(adcContHandle, &adcCfg);
    adc_continuous_start(adcContHandle);

    /* ─── ADC2 oneshot (GPIO 27) ─── */
    adc_oneshot_unit_init_cfg_t unit2Cfg = {
        .unit_id = ADC_UNIT_2,
        .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    adc_oneshot_new_unit(&unit2Cfg, &adc2Handle);

    adc_oneshot_chan_cfg_t ch2Cfg = {
        .atten = TRACK_ADC_ATTEN,
        .bitwidth = TRACK_ADC_BITWIDTH,
    };
    adc_oneshot_config_channel(adc2Handle, ADC_CHANNEL_7, &ch2Cfg);

    adc_cali_line_fitting_config_t caliCfg = {
        .unit_id = ADC_UNIT_2,
        .atten = TRACK_ADC_ATTEN,
        .bitwidth = TRACK_ADC_BITWIDTH,
    };
    adc2Calibrated = (adc_cali_create_scheme_line_fitting(&caliCfg, &adc2Cali) == ESP_OK);

    ESP_LOGI(TAG, "init: ADC1=continuous DMA, ADC2=oneshot, cali=%d", adc2Calibrated);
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
    uint8_t buf[1024];
    uint32_t bytesRead = 0;
    adc_continuous_read(adcContHandle, buf, sizeof(buf), &bytesRead, 0);

    /* 一帧=4ch×2B=8B, 解析后取平均 */
    int frameCount = bytesRead / (4 * 2);
    int sum[4] = {0};

    for (int f = 0; f < frameCount; f++) {
        uint16_t *frame = (uint16_t *)(buf + f * 8);
        sum[0] += frame[0] & 0xFFF;
        sum[1] += frame[1] & 0xFFF;
        sum[2] += frame[2] & 0xFFF;
        sum[3] += frame[3] & 0xFFF;
    }

    values[1] = frameCount ? (uint16_t)(sum[0] / frameCount) : 0;  /* GPIO 33 */
    values[2] = frameCount ? (uint16_t)(sum[1] / frameCount) : 0;  /* GPIO 32 */
    values[3] = frameCount ? (uint16_t)(sum[2] / frameCount) : 0;  /* GPIO 35 */
    values[4] = frameCount ? (uint16_t)(sum[3] / frameCount) : 0;  /* GPIO 34 */

    /* ADC2 oneshot: GPIO 27 */
    int raw = 0;
    adc_oneshot_read(adc2Handle, ADC_CHANNEL_7, &raw);
    values[0] = adc2Calibrated
        ? (adc_cali_raw_to_voltage(adc2Cali, raw, &raw), (uint16_t)raw)
        : (uint16_t)raw;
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
