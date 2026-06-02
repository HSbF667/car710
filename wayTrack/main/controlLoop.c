#include "controlLoop.h"
#include "track.h"
#include "motor.h"
#include "encoder.h"
#include "debug.h"
#include "lowPassFilter.h"
#include "esp_log.h"

static const char *TAG = "control";

static LowPassFilterData lpfLeft, lpfRight;
static int16_t prevLeft, prevRight;

void controlInit(void)
{
    trackInit();
    motorInit();
    encoderInit();
    debugInit();
    motorStop();

    lowPassFilterInit(&lpfLeft, ENC_LPF_ALPHA);
    lowPassFilterInit(&lpfRight, ENC_LPF_ALPHA);
    prevLeft = 0;
    prevRight = 0;

    ESP_LOGI(TAG, "init done, encoder+LPF 2ms");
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

    float jfData[2];
    jfData[0] = lpfLeft.filteredValue;
    jfData[1] = lpfRight.filteredValue;
    debugSendFrame(jfData, 2);

    /* 待Hecate填入: trackCalcError + PID + motorSet */
}
