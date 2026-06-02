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

static uint16_t trackValues[TRACK_CHANNEL_COUNT];
static LowPassFilterData lpfLeft, lpfRight;
static int16_t prevLeft, prevRight;
static uint32_t startupTick;

void controlInit(void)
{
    trackInit();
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
    int16_t error = trackCalcError(trackValues);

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

    float jfData[8];
    jfData[0] = (float)trackValues[0];
    jfData[1] = (float)trackValues[1];
    jfData[2] = (float)trackValues[2];
    jfData[3] = (float)trackValues[3];
    jfData[4] = (float)trackValues[4];
    jfData[5] = (float)error;
    jfData[6] = lpfLeft.filteredValue;
    jfData[7] = lpfRight.filteredValue;
    debugSendFrame(jfData, 8);

    /* 待Hecate填入: 循迹PID + 差速控制 */
}
