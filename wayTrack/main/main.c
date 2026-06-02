#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "esp_log.h"

#define MOTOR_A_IN1     15
#define MOTOR_A_IN2     13
#define MOTOR_B_IN1     25
#define MOTOR_B_IN2     14
#define LED_GPIO        22

#define LEDC_TIMER      LEDC_TIMER_0
#define LEDC_MODE       LEDC_LOW_SPEED_MODE
#define LEDC_DUTY_RES   LEDC_TIMER_10_BIT
#define LEDC_FREQ       5000
#define LEDC_LED_CH     LEDC_CHANNEL_4

static const char *TAG = "motor";

static void led_breathe_task(void *arg)
{
    uint32_t max_duty = (1 << LEDC_DUTY_RES) - 1;
    float phase = 0.0f;

    while (1) {
        uint32_t duty = (uint32_t)((sinf(phase) + 1.0f) / 2.0f * max_duty);
        ledc_set_duty(LEDC_MODE, LEDC_LED_CH, duty);
        ledc_update_duty(LEDC_MODE, LEDC_LED_CH);
        phase += 0.02f;
        if (phase > 2.0f * M_PI) {
            phase -= 2.0f * M_PI;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

typedef struct {
    int in1;
    int in2;
    ledc_channel_t ch_in1;
    ledc_channel_t ch_in2;
} motor_t;

static motor_t motor_a = {
    .in1 = MOTOR_A_IN1,
    .in2 = MOTOR_A_IN2,
    .ch_in1 = LEDC_CHANNEL_0,
    .ch_in2 = LEDC_CHANNEL_1,
};

static motor_t motor_b = {
    .in1 = MOTOR_B_IN1,
    .in2 = MOTOR_B_IN2,
    .ch_in1 = LEDC_CHANNEL_2,
    .ch_in2 = LEDC_CHANNEL_3,
};

static void motor_init(motor_t *m)
{
    ledc_channel_config_t ch_cfg = {
        .speed_mode = LEDC_MODE,
        .timer_sel = LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };

    ch_cfg.gpio_num = m->in1;
    ch_cfg.channel = m->ch_in1;
    ledc_channel_config(&ch_cfg);

    ch_cfg.gpio_num = m->in2;
    ch_cfg.channel = m->ch_in2;
    ledc_channel_config(&ch_cfg);
}

static void motor_set(motor_t *m, int duty)
{
    ledc_set_duty(LEDC_MODE, m->ch_in1, duty > 0 ? duty : 0);
    ledc_update_duty(LEDC_MODE, m->ch_in1);
    ledc_set_duty(LEDC_MODE, m->ch_in2, duty < 0 ? -duty : 0);
    ledc_update_duty(LEDC_MODE, m->ch_in2);
}

static void motor_stop(motor_t *m)
{
    ledc_set_duty(LEDC_MODE, m->ch_in1, 0);
    ledc_update_duty(LEDC_MODE, m->ch_in1);
    ledc_set_duty(LEDC_MODE, m->ch_in2, 0);
    ledc_update_duty(LEDC_MODE, m->ch_in2);
}

void app_main(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_MODE,
        .duty_resolution = LEDC_DUTY_RES,
        .timer_num = LEDC_TIMER,
        .freq_hz = LEDC_FREQ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&timer_cfg);

    motor_init(&motor_a);
    motor_init(&motor_b);

    ledc_channel_config_t led_ch_cfg = {
        .gpio_num = LED_GPIO,
        .speed_mode = LEDC_MODE,
        .channel = LEDC_LED_CH,
        .timer_sel = LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    ledc_channel_config(&led_ch_cfg);

    xTaskCreate(led_breathe_task, "led_breathe", 2048, NULL, 5, NULL);

    int max_duty = (1 << LEDC_DUTY_RES) - 1;
    int speed = max_duty / 10;
    int forward = 1;

    ESP_LOGI(TAG, "start, duty=%d/%d", speed, max_duty);

    while (1) {
        ESP_LOGI(TAG, "%s", forward ? "forward" : "reverse");
        motor_set(&motor_a, forward ? speed : -speed);
        motor_set(&motor_b, forward ? speed : -speed);
        vTaskDelay(pdMS_TO_TICKS(5000));

        motor_stop(&motor_a);
        motor_stop(&motor_b);
        forward = !forward;
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
