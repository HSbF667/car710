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

/* 丢线方向: 全0时用最后一次有值侧决定转向 */
typedef enum {
    TRACK_SIDE_NONE  = 0,
    TRACK_SIDE_LEFT  = 1,
    TRACK_SIDE_RIGHT = 2,
} TrackSide;
static TrackSide s_lastSide;
static uint8_t   s_prevBits;   /* 上一帧非零状态, 用于全零时判断丢线强度 */

/* 光电管5位状态 → 差速值. 位图: [s0][s1][s2][s3][s4] (1=黑/在线) */
static int16_t trackSpeedFromState(const uint8_t state[TRACK_CHANNEL_COUNT])
{
    uint8_t bits = 0;
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++)
        bits |= (uint8_t)(state[i] ? 1 : 0) << (4 - i);

    if (bits != 0) {
        bits & 0x18 ? (s_lastSide = TRACK_SIDE_LEFT)  :
        bits & 0x03 ? (s_lastSide = TRACK_SIDE_RIGHT) :
        (void)0;
        s_prevBits = bits;
    }

    switch (bits) {
        case 0b00100: return TRACK_DIFF_CENTER;
        case 0b01100: return TRACK_DIFF_LEFT_SLIGHT;
        case 0b01000: return TRACK_DIFF_LEFT;
        case 0b10000: return TRACK_DIFF_LEFT_FAR;
        case 0b00110: return TRACK_DIFF_RIGHT_SLIGHT;
        case 0b00010: return TRACK_DIFF_RIGHT;
        case 0b00001: return TRACK_DIFF_RIGHT_FAR;
        case 0b00000: {
            int16_t mag = (s_prevBits == 0b10000 || s_prevBits == 0b00001)
                ? TRACK_DIFF_LOST : TRACK_DIFF_LOST_NEAR;
            return s_lastSide == TRACK_SIDE_LEFT  ? -mag
                 : s_lastSide == TRACK_SIDE_RIGHT ? +mag
                 : 0;
        }
        default: return 0;
    }
}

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

    int16_t diff = trackSpeedFromState(sensor.state);
    int16_t leftDuty  = startupTick >= CTRL_STARTUP_DELAY ? (int16_t)(TRACK_BASE_SPEED + diff / 2) : 0;
    int16_t rightDuty = startupTick >= CTRL_STARTUP_DELAY ? (int16_t)(TRACK_BASE_SPEED - diff / 2) : 0;
    leftDuty  = range(leftDuty,  -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX);
    rightDuty = range(rightDuty, -MOTOR_DUTY_MAX, MOTOR_DUTY_MAX);

    motorSet(leftDuty, rightDuty);

    float jfData[7];
    for (int i = 0; i < TRACK_CHANNEL_COUNT; i++)
        jfData[i] = (float)sensor.state[i];   /* 5路施密特数字量 */
    jfData[5] = (float)leftDuty;              /* 左轮target */
    jfData[6] = (float)rightDuty;             /* 右轮target */
    debugSendFrame(jfData, 7);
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
