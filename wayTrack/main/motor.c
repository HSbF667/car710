#include "motor.h"
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "motor";

static int maxDuty;

void motorInit(void)
{
    ledc_timer_config_t timerCfg = {
        .speed_mode = MOTOR_LEDC_MODE,
        .duty_resolution = MOTOR_LEDC_DUTY_RES,
        .timer_num = MOTOR_LEDC_TIMER,
        .freq_hz = MOTOR_LEDC_FREQ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&timerCfg);

    maxDuty = (1 << MOTOR_LEDC_DUTY_RES) - 1;

    ledc_channel_config_t chCfg = {
        .speed_mode = MOTOR_LEDC_MODE,
        .timer_sel = MOTOR_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };

    chCfg.gpio_num = MOTOR_A_IN1;
    chCfg.channel = LEDC_CHANNEL_0;
    ledc_channel_config(&chCfg);

    chCfg.gpio_num = MOTOR_A_IN2;
    chCfg.channel = LEDC_CHANNEL_1;
    ledc_channel_config(&chCfg);

    chCfg.gpio_num = MOTOR_B_IN1;
    chCfg.channel = LEDC_CHANNEL_2;
    ledc_channel_config(&chCfg);

    chCfg.gpio_num = MOTOR_B_IN2;
    chCfg.channel = LEDC_CHANNEL_3;
    ledc_channel_config(&chCfg);

    ESP_LOGI(TAG, "init done, maxDuty=%d", maxDuty);
}

static void motorSetChannel(ledc_channel_t chIn1, ledc_channel_t chIn2, int16_t duty)
{
    int absDuty = range(absVal(duty), 0, maxDuty);
    ledc_set_duty(MOTOR_LEDC_MODE, chIn1, duty > 0 ? absDuty : 0);
    ledc_update_duty(MOTOR_LEDC_MODE, chIn1);
    ledc_set_duty(MOTOR_LEDC_MODE, chIn2, duty < 0 ? absDuty : 0);
    ledc_update_duty(MOTOR_LEDC_MODE, chIn2);
}

void motorSet(int16_t left, int16_t right)
{
    motorSetChannel(LEDC_CHANNEL_2, LEDC_CHANNEL_3, left);   /* B = 左 */
    motorSetChannel(LEDC_CHANNEL_0, LEDC_CHANNEL_1, right);  /* A = 右 */
}

void motorStop(void)
{
    motorSet(0, 0);
    ESP_LOGI(TAG, "stop");
}
