#include "controlLoop.h"
#include "track.h"
#include "motor.h"
#include "encoder.h"
#include "debug.h"
#include "esp_log.h"

static const char *TAG = "control";

static int16_t prevLeft, prevRight;

void controlInit(void)
{
    trackInit();
    motorInit();
    encoderInit();
    debugInit();
    motorStop();
    prevLeft = 0;
    prevRight = 0;
    ESP_LOGI(TAG, "init done, encoder test 2ms");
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

    float jfData[2];
    jfData[0] = (float)left;
    jfData[1] = (float)right;
    debugSendFrame(jfData, 2);

    /* 待Hecate填入: trackCalcError + PID + motorSet */
}
