#include "controlLoop.h"
#include "track.h"
#include "motor.h"
#include "debug.h"
#include "esp_log.h"

static const char *TAG = "control";

static uint16_t trackValues[TRACK_CHANNEL_COUNT];

void controlInit(void)
{
    trackInit();
    motorInit();
    debugInit();
    ESP_LOGI(TAG, "init done");
}

void controlProcess(void)
{
    trackReadAll(trackValues);

    int16_t error = trackCalcError(trackValues);

    /* 待Hecate填入: PID控制器 */
    int maxDuty = (1 << MOTOR_LEDC_DUTY_RES) - 1;
    int16_t baseSpeed = maxDuty / 10;
    int16_t leftSpeed  = baseSpeed - error / 10;
    int16_t rightSpeed = baseSpeed + error / 10;

    motorSet(leftSpeed, rightSpeed);

    /* 待Hecate填入: debug帧输出 */
}
