/*
 * PID.h
 *
 * Created: 20241209
 * Author: Hecate
 */
#ifndef CODE_PID_H_
#define CODE_PID_H_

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

#endif /* CODE_PID_H_ */
