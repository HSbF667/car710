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

static LowPassFilterData lpfLeft, lpfRight;
static int16_t prevLeft, prevRight;
static uint32_t startupTick;
static bool ctrlActive;

void controlInit(void)
{
    trackInit();
    motorInit();
    encoderInit();
    debugInit();
    motorStop();

#if MOTOR_LEFT_ENABLE
    pidInit(&pidLeft, 0, PID_LEFT_TARGET, PID_LEFT_KP, PID_LEFT_KI, PID_LEFT_KD);
#endif
#if MOTOR_RIGHT_ENABLE
    pidInit(&pidRight, 0, PID_RIGHT_TARGET, PID_RIGHT_KP, PID_RIGHT_KI, PID_RIGHT_KD);
#endif

    lowPassFilterInit(&lpfLeft, ENC_LPF_ALPHA);
    lowPassFilterInit(&lpfRight, ENC_LPF_ALPHA);
    prevLeft = 0;
    prevRight = 0;
    startupTick = 0;
    ctrlActive = false;

    ESP_LOGI(TAG, "init done, delay %dms, L=%d R=%d",
             CTRL_STARTUP_DELAY * 2, MOTOR_LEFT_ENABLE, MOTOR_RIGHT_ENABLE);
}

void controlProcess(void)
{
    int16_t left = 0, right = 0;
    encoderReadAndClear(&left, &right);

    if (absVal(left - prevLeft) > ENC_SPIKE_LIMIT) {
        left = prevLeft;
    } else {
        prevLeft = left;
    }
    if (absVal(right - prevRight) > ENC_SPIKE_LIMIT) {
        right = prevRight;
    } else {
        prevRight = right;
    }

    lowPassFilter(&lpfLeft, (float)left);
    lowPassFilter(&lpfRight, (float)right);

    float leftSpeed = lpfLeft.filteredValue;
    float rightSpeed = lpfRight.filteredValue;

    int16_t leftDuty = 0, rightDuty = 0;

    ctrlActive = (++startupTick >= CTRL_STARTUP_DELAY);

    if (ctrlActive) {
#if MOTOR_LEFT_ENABLE
        pidProcess(&pidLeft, leftSpeed);
        pidLeft.controlValue = range(pidLeft.controlValue, -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX);
        leftDuty = (int16_t)pidLeft.controlValue;
#endif
#if MOTOR_RIGHT_ENABLE
        pidProcess(&pidRight, rightSpeed);
        pidRight.controlValue = range(pidRight.controlValue, -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX);
        rightDuty = -(int16_t)pidRight.controlValue;
#endif
    }

    motorSet(leftDuty, rightDuty);

    float jfData[4];
    jfData[0] = leftSpeed;
    jfData[1] = leftDuty;
    jfData[2] = rightSpeed;
    jfData[3] = rightDuty;
    debugSendFrame(jfData, 4);

    /* 待Hecate填入: trackCalcError + 循迹PID */
}
