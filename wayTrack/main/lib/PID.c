/**
 * @file    PID.c
 * @author  Hecate
 * @brief   通用 PID 控制器实现 (增量式/位置式)
 * @date    20241209
 */
#include "PID.h"
#include <math.h>

static void incrementalPidProcessHandler(PID *obj, float currentValue)
{
    float error = obj->expectedValue - currentValue;
    float deltaError = error - obj->lastError;

    obj->controlValue +=
        obj->kp * deltaError +
        obj->ki * error +
        obj->kd * (deltaError - (obj->lastError - obj->beforeLastError));

    obj->beforeLastError = obj->lastError;
    obj->lastError = error;
}

static void positionalPidHandler(PID *obj, float currentValue)
{
    float error = obj->expectedValue - currentValue;
    obj->integral += error;

    if (obj->integralMax)
    {
        if (obj->integral > obj->integralMax) obj->integral = obj->integralMax;
        else if (obj->integral < -obj->integralMax) obj->integral = -obj->integralMax;
    }
    obj->controlValue =
        obj->kp * error +
        obj->ki * obj->integral +
        obj->kd * (error - obj->lastError);

    obj->lastError = error;
}

void pidInit(PID *obj, float integralMax, float target, float kp, float ki, float kd)
{
    if (integralMax == 0) obj->process = incrementalPidProcessHandler;
    else obj->process = positionalPidHandler;

    obj->expectedValue = target;
    obj->kp = kp;
    obj->ki = ki;
    obj->kd = kd;

    if (ki != 0.0f && integralMax != 0.0f) obj->integralMax = fabsf(integralMax / ki);
    else obj->integralMax = 0.0f;

    obj->lastError = 0;
    obj->beforeLastError = 0;
    obj->integral = 0;
    obj->controlValue = 0;
}

inline void pidProcess(PID *obj, float currentValue)
{
    obj->process(obj, currentValue);
}

void pidSetTarget(PID *obj, float target)
{
    obj->expectedValue = target;
}
