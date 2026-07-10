/**
 * @file    main.c
 * @author  Hecate
 * @brief   应用入口: 安全锁存、控制初始化、任务启动
 * @date    20260602
 */
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "commonDef.h"
#include "motor.h"
#include "controlLoop.h"

static void ledSetDuty(uint32_t duty)
{
    ledc_set_duty(MOTOR_LEDC_MODE, LED_LEDC_CH, duty);
    ledc_update_duty(MOTOR_LEDC_MODE, LED_LEDC_CH);
}

static void ledBreatheTask(void *arg)
{
    const uint32_t maxDuty = (1 << MOTOR_LEDC_DUTY_RES) - 1;
    const float phaseStep = 0.02f;
    float phase = 0.0f;

    ledc_channel_config_t ledChCfg = {
        .gpio_num = LED_GPIO,
        .speed_mode = MOTOR_LEDC_MODE,
        .channel = LED_LEDC_CH,
        .timer_sel = MOTOR_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    ledc_channel_config(&ledChCfg);

    while (1) {
        uint32_t duty = (uint32_t)((sinf(phase) + 1.0f) / 2.0f * maxDuty);
        ledSetDuty(duty);

        phase += phaseStep;
        if (phase > 2.0f * M_PI) {
            phase -= 2.0f * M_PI;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void controlTask(void *arg)
{
    const TickType_t period = pdMS_TO_TICKS(2);
    TickType_t lastWake = xTaskGetTickCount();

    while (1) {
        controlProcess();
        vTaskDelayUntil(&lastWake, period);
    }
}

void app_main(void)
{
    motorSafeLock();

    controlInit();

    xTaskCreate(ledBreatheTask, "ledBreathe", 2048, NULL, 5, NULL);
    xTaskCreate(controlTask, "control", 4096, NULL, 10, NULL);
}
