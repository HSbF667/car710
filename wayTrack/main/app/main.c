/**
 * @file    main.c
 * @author  Hecate
 * @brief   应用入口 (上电安全锁存 → 控制初始化 → 创建控制/呼吸灯任务)
 * @date    20260602
 */
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "commonDef.h"
#include "motor.h"
#include "controlLoop.h"

static const char *TAG = "main";

static void ledBreatheTask(void *arg)
{
    uint32_t maxDuty = (1 << MOTOR_LEDC_DUTY_RES) - 1;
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
        ledc_set_duty(MOTOR_LEDC_MODE, LED_LEDC_CH, duty);
        ledc_update_duty(MOTOR_LEDC_MODE, LED_LEDC_CH);
        phase += 0.02f;
        if (phase > 2.0f * M_PI) {
            phase -= 2.0f * M_PI;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void controlTask(void *arg)
{
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(2);

    while (1) {
        controlProcess();
        vTaskDelayUntil(&lastWake, period);
    }
}

void app_main(void)
{
    motorSafeLock();

    ESP_LOGI(TAG, "wayTrack starting");

    controlInit();

    xTaskCreate(ledBreatheTask, "ledBreathe", 2048, NULL, 5, NULL);
    xTaskCreate(controlTask, "control", 4096, NULL, 10, NULL);
}
