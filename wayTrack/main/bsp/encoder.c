/**
 * @file    encoder.c
 * @author  Hecate
 * @brief   正交编码器测速 (双 PCNT 单元, 右轮取反对齐电机前进方向)
 * @date    20260602
 */
#include "encoder.h"
#include "driver/pulse_cnt.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "encoder";

static pcnt_unit_handle_t pcntUnitA, pcntUnitB;

void encoderInit(void)
{
    gpio_config_t ioCfg = {
        .pin_bit_mask = (1ULL << ENC_A_A) | (1ULL << ENC_A_B) |
                        (1ULL << ENC_B_A) | (1ULL << ENC_B_B),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&ioCfg);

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
    pcnt_unit_clear_count(pcntUnitA);
    pcnt_unit_clear_count(pcntUnitB);
    pcnt_unit_start(pcntUnitA);
    pcnt_unit_start(pcntUnitB);

    ESP_LOGI(TAG, "init done");
}

void encoderReadAndClear(int16_t *left, int16_t *right)
{
    int pulseA = 0, pulseB = 0;
    pcnt_unit_get_count(pcntUnitA, &pulseA);
    pcnt_unit_get_count(pcntUnitB, &pulseB);
    pcnt_unit_clear_count(pcntUnitA);
    pcnt_unit_clear_count(pcntUnitB);
    *right = -(int16_t)pulseA;
    *left  =  (int16_t)pulseB;
}
