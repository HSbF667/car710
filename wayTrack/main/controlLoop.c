#include "controlLoop.h"
#include "track.h"
#include "motor.h"
#include "debug.h"
#include "esp_log.h"

static const char *TAG = "control";

static uint16_t trackValues[TRACK_CHANNEL_COUNT];
static uint32_t tick;

static const int motorDuty = (1 << MOTOR_LEDC_DUTY_RES) * 15 / 100;  /* 15% */
static const int halfCycleTicks = 500;  /* 500 × 10ms = 5s */

void controlInit(void)
{
    trackInit();
    motorInit();
    debugInit();
    tick = 0;
    ESP_LOGI(TAG, "init done, motor test duty=%d/1023", motorDuty);
}

void controlProcess(void)
{
    trackReadAll(trackValues);

    /* JustFloat 发送 ADC 原始值 */
    if (++tick % DEBUG_SEND_INTERVAL == 0) {
        float jfData[TRACK_CHANNEL_COUNT];
        for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
            jfData[i] = (float)trackValues[i];
        }
        debugSendFrame(jfData, TRACK_CHANNEL_COUNT);
    }

    /* 电机测试: 5s正转 → 5s反转 */
    int phase = tick % (halfCycleTicks * 2);
    int forward = (phase < halfCycleTicks) ? 1 : -1;
    motorSet(motorDuty * forward, motorDuty * forward);

    /* 待Hecate填入: trackCalcError + PID */
}
