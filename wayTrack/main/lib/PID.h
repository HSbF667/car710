/**
 * @file    PID.h
 * @author  Hecate
 * @brief   通用 PID 控制器 (增量式/位置式, 函数指针运行时分派)
 * @date    20241209
 */
#ifndef WAYTRACK_PID_H_
#define WAYTRACK_PID_H_

typedef struct PID
{
    float expectedValue;
    float lastError;
    float beforeLastError;
    float integral;
    float kp, ki, kd;
    float controlValue;
    float integralMax;
    void (*process)(struct PID *, float);
} PID;

void pidInit(PID *obj, float integralMax, float target, float kp, float ki, float kd);

void pidProcess(PID *obj, float currentValue);

void pidSetTarget(PID *obj, float target);

#endif /* WAYTRACK_PID_H_ */
