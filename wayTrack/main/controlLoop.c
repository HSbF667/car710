#include "controlLoop.h"
#include "track.h"
#include "motor.h"
#include "encoder.h"
#include "debug.h"
#include "lowPassFilter.h"
#include "PID.h"
#include "esp_log.h"

static const char *TAG = "control";

#if MOTOR_LEFT_ENABLE
static PID pidLeft;
#endif
#if MOTOR_RIGHT_ENABLE
static PID pidRight;
#endif

static TrackSensor sensor;
static uint16_t trackValues[TRACK_CHANNEL_COUNT];
static LowPassFilterData lpfLeft, lpfRight;
static int16_t prevLeft, prevRight;
static uint32_t startupTick;

void controlInit(void)
{
    trackInit();
    trackSensorInit(&sensor);
    motorInit();
    encoderInit();
    debugInit();
    motorStop();

#if MOTOR_LEFT_ENABLE
    pidInit(&pidLeft, 0, 0.0f, PID_LEFT_KP, PID_LEFT_KI, PID_LEFT_KD);
#endif
#if MOTOR_RIGHT_ENABLE
    pidInit(&pidRight, 0, 0.0f, PID_RIGHT_KP, PID_RIGHT_KI, PID_RIGHT_KD);
#endif

    lowPassFilterInit(&lpfLeft, ENC_LPF_ALPHA);
    lowPassFilterInit(&lpfRight, ENC_LPF_ALPHA);
    prevLeft = 0;
    prevRight = 0;
    startupTick = 0;

    ESP_LOGI(TAG, "init done, track debug mode");
}

void controlProcess(void)
{
    trackReadAll(trackValues);
    trackSensorProcess(&sensor, trackValues);

    int16_t left = 0, right = 0;
    encoderReadAndClear(&left, &right);

    left  = absVal(left  - prevLeft)  > ENC_SPIKE_LIMIT ? prevLeft  : (prevLeft  = left);
    right = absVal(right - prevRight) > ENC_SPIKE_LIMIT ? prevRight : (prevRight = right);

    lowPassFilter(&lpfLeft, (float)left);
    lowPassFilter(&lpfRight, (float)right);

    startupTick++;
    int16_t leftDuty = 0, rightDuty = 0;

#if MOTOR_LEFT_ENABLE
    if (startupTick >= CTRL_STARTUP_DELAY) {
        pidProcess(&pidLeft, lpfLeft.filteredValue);
        pidLeft.controlValue = range(pidLeft.controlValue, -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX);
        leftDuty = (int16_t)pidLeft.controlValue;
    }
#endif
#if MOTOR_RIGHT_ENABLE
    if (startupTick >= CTRL_STARTUP_DELAY) {
        pidProcess(&pidRight, lpfRight.filteredValue);
        pidRight.controlValue = range(pidRight.controlValue, -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX);
        rightDuty = -(int16_t)pidRight.controlValue;
    }
#endif

    motorSet(leftDuty, rightDuty);

    float jfData[10];
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++) {
        jfData[i]      = (float)trackValues[i];  /* 原始ADC值 */
        jfData[i + 5]  = (float)sensor.state[i]; /* 施密特数字量 */
    }
    debugSendFrame(jfData, 10);

    /* 待Hecate填入: 循迹PID + 差速控制 */
}

void controlSetSpeed(float leftTarget, float rightTarget)
{
#if MOTOR_LEFT_ENABLE
    pidSetTarget(&pidLeft, leftTarget);
#endif
#if MOTOR_RIGHT_ENABLE
    pidSetTarget(&pidRight, rightTarget);
#endif
}
