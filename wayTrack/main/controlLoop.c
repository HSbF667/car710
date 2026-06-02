#include "controlLoop.h"
#include "track.h"
#include "motor.h"
#include "encoder.h"
#include "debug.h"
#include "lowPassFilter.h"
#include "PID.h"
#include "esp_log.h"

static const char *TAG = "control";

static PID pidLeft;
static LowPassFilterData lpfLeft, lpfRight;
static int16_t prevLeft, prevRight;

void controlInit(void)
{
    trackInit();
    motorInit();
    encoderInit();
    debugInit();
    motorStop();

    pidInit(&pidLeft, 0, PID_LEFT_TARGET, PID_LEFT_KP, PID_LEFT_KI, PID_LEFT_KD);

    lowPassFilterInit(&lpfLeft, ENC_LPF_ALPHA);
    lowPassFilterInit(&lpfRight, ENC_LPF_ALPHA);
    prevLeft = 0;
    prevRight = 0;

    ESP_LOGI(TAG, "init done, PID closed-loop, 2ms");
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

    /* 增量式PID, 仅左轮闭环 */
    pidProcess(&pidLeft, leftSpeed);

    int maxDuty = (1 << MOTOR_LEDC_DUTY_RES) - 1;
    int16_t leftDuty = (int16_t)range(pidLeft.controlValue, -maxDuty, maxDuty);
    motorSet(leftDuty, 0);

    float jfData[3];
    jfData[0] = leftSpeed;
    jfData[1] = pidLeft.controlValue;
    jfData[2] = rightSpeed;
    debugSendFrame(jfData, 3);

    /* 待Hecate填入: trackCalcError + 右轮PID */
}
