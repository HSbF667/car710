/**
 * @file    motor.c
 * @author  Hecate
 * @brief   AT8236 双路PWM电机驱动 (4路LEDC, 反逻辑调速, 旋向翻转吸收机械镜像)
 * @date    20260602
 */
#include "motor.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "motor";

static int maxDuty;

/* 4路H桥引脚, 用于上电安全锁存 */
static const int motorPins[4] = {
    MOTOR_A_IN1, MOTOR_A_IN2, MOTOR_B_IN1, MOTOR_B_IN2,
};

void motorSafeLock(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 0,
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    for (int i = 0; i < 4; i++)
        cfg.pin_bit_mask |= (1ULL << motorPins[i]);
    gpio_config(&cfg);

    for (int i = 0; i < 4; i++)
        gpio_set_level(motorPins[i], 0);
}

typedef struct {
    int in1;
    int in2;
    ledc_channel_t chIn1;
    ledc_channel_t chIn2;
    int invert;
} motorInfo_t;

static const motorInfo_t motorInfo[2] = {
    {MOTOR_A_IN1, MOTOR_A_IN2, LEDC_CHANNEL_0, LEDC_CHANNEL_1, MOTOR_A_INVERT},  /* 电机A (右) */
    {MOTOR_B_IN1, MOTOR_B_IN2, LEDC_CHANNEL_2, LEDC_CHANNEL_3, MOTOR_B_INVERT},  /* 电机B (左) */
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

    ledc_channel_config_t chCfg = {
        .speed_mode = MOTOR_LEDC_MODE,
        .timer_sel = MOTOR_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };

    for (int i = 0; i < 2; i++) {
        chCfg.gpio_num = motorInfo[i].in1;
        chCfg.channel = motorInfo[i].chIn1;
        ledc_channel_config(&chCfg);

        chCfg.gpio_num = motorInfo[i].in2;
        chCfg.channel = motorInfo[i].chIn2;
        ledc_channel_config(&chCfg);
    }

    ESP_LOGI(TAG, "init done, 4ch LEDC, maxDuty=%d", maxDuty);
}

static void motorSetOne(const motorInfo_t *m, int16_t duty)
{
    if (m->invert) {
        duty = -duty;
    }
    int percent = range(absVal(duty), 0, MOTOR_DUTY_MAX);
    int pwmValue = maxDuty - (percent * maxDuty / 100);

    if (duty > 0) {
        /* 前进: IN1=反逻辑PWM, IN2=恒高 */
        ledc_set_duty(MOTOR_LEDC_MODE, m->chIn1, pwmValue);
        ledc_update_duty(MOTOR_LEDC_MODE, m->chIn1);
        ledc_set_duty(MOTOR_LEDC_MODE, m->chIn2, maxDuty);
        ledc_update_duty(MOTOR_LEDC_MODE, m->chIn2);
    } else if (duty < 0) {
        /* 后退: IN1=恒高, IN2=反逻辑PWM */
        ledc_set_duty(MOTOR_LEDC_MODE, m->chIn1, maxDuty);
        ledc_update_duty(MOTOR_LEDC_MODE, m->chIn1);
        ledc_set_duty(MOTOR_LEDC_MODE, m->chIn2, pwmValue);
        ledc_update_duty(MOTOR_LEDC_MODE, m->chIn2);
    } else {
        /* 停止: 两路拉低 */
        ledc_set_duty(MOTOR_LEDC_MODE, m->chIn1, 0);
        ledc_update_duty(MOTOR_LEDC_MODE, m->chIn1);
        ledc_set_duty(MOTOR_LEDC_MODE, m->chIn2, 0);
        ledc_update_duty(MOTOR_LEDC_MODE, m->chIn2);
    }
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
