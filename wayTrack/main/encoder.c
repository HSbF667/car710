#include "encoder.h"
#include "driver/pulse_cnt.h"
#include "esp_log.h"

static const char *TAG = "encoder";

static pcnt_unit_handle_t pcntUnitA, pcntUnitB;
static int lastA, lastB;

void encoderInit(void)
{
    pcnt_unit_config_t unitCfg = {
        .low_limit = INT16_MIN,
        .high_limit = INT16_MAX,
        .intr_priority = 0,
        .flags = { .accum_count = 0 },
    };

    pcnt_new_unit(&unitCfg, &pcntUnitA);
    pcnt_new_unit(&unitCfg, &pcntUnitB);

    pcnt_chan_config_t chCfgA = {
        .edge_gpio_num = ENC_A_A,
        .level_gpio_num = ENC_A_B,
        .flags = { .invert_edge_input = 0, .invert_level_input = 0, .io_loop_back = 0 },
    };
    pcnt_channel_handle_t chA;
    pcnt_new_channel(pcntUnitA, &chCfgA, &chA);
    pcnt_channel_set_edge_action(chA, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD);
    pcnt_channel_set_level_action(chA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    pcnt_chan_config_t chCfgB = {
        .edge_gpio_num = ENC_B_A,
        .level_gpio_num = ENC_B_B,
        .flags = { .invert_edge_input = 0, .invert_level_input = 0, .io_loop_back = 0 },
    };
    pcnt_channel_handle_t chB;
    pcnt_new_channel(pcntUnitB, &chCfgB, &chB);
    pcnt_channel_set_edge_action(chB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD);
    pcnt_channel_set_level_action(chB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    pcnt_unit_enable(pcntUnitA);
    pcnt_unit_enable(pcntUnitB);
    pcnt_unit_start(pcntUnitA);
    pcnt_unit_start(pcntUnitB);

    int raw = 0;
    pcnt_unit_get_count(pcntUnitA, &raw);
    lastA = (int16_t)raw;
    pcnt_unit_get_count(pcntUnitB, &raw);
    lastB = (int16_t)raw;

    ESP_LOGI(TAG, "init done, diff mode");
}

void encoderReadDelta(int16_t *left, int16_t *right)
{
    int raw = 0;

    pcnt_unit_get_count(pcntUnitA, &raw);
    *right = -(int16_t)((uint16_t)raw - (uint16_t)lastA);
    lastA = raw;

    pcnt_unit_get_count(pcntUnitB, &raw);
    *left  =  (int16_t)((uint16_t)raw - (uint16_t)lastB);
    lastB = raw;
}
