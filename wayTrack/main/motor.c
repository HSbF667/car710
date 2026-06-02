#include "motor.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "motor";

static int maxDuty;

typedef struct {
    int pinDir;         /* IN1: 方向 GPIO */
    int pinPwm;         /* IN2: 速度 LEDC */
    ledc_channel_t ch;  /* LEDC 通道 */
} motorInfo_t;

static const motorInfo_t motorInfo[2] = {
    {MOTOR_A_IN1, MOTOR_A_IN2, LEDC_CHANNEL_0},  /* 电机A (右) */
    {MOTOR_B_IN1, MOTOR_B_IN2, LEDC_CHANNEL_1},  /* 电机B (左) */
};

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

    for (int i = 0; i < 2; i++) {
        gpio_set_direction(motorInfo[i].pinDir, GPIO_MODE_OUTPUT);
        gpio_set_level(motorInfo[i].pinDir, 0);

        ledc_channel_config_t chCfg = {
            .gpio_num = motorInfo[i].pinPwm,
            .speed_mode = MOTOR_LEDC_MODE,
            .channel = motorInfo[i].ch,
            .timer_sel = MOTOR_LEDC_TIMER,
            .duty = 0,
            .hpoint = 0,
        };
        ledc_channel_config(&chCfg);
    }

    ESP_LOGI(TAG, "init done, 1-dir+1-pwm, maxDuty=%d", maxDuty);
}

static void motorSetOne(const motorInfo_t *m, int16_t duty)
{
    int absDuty = range(absVal(duty), 0, maxDuty);
    gpio_set_level(m->pinDir, duty > 0 ? 1 : 0);
    ledc_set_duty(MOTOR_LEDC_MODE, m->ch, absDuty);
    ledc_update_duty(MOTOR_LEDC_MODE, m->ch);
}

void motorSet(int16_t left, int16_t right)
{
    motorSetOne(&motorInfo[1], left);   /* B = 左 */
    motorSetOne(&motorInfo[0], right);  /* A = 右 */
}

void motorStop(void)
{
    motorSet(0, 0);
    ESP_LOGI(TAG, "stop");
}
