#ifndef _MOTOR_H_
#define _MOTOR_H_

#include "commonDef.h"
#include <stdint.h>

void motorInit(void);

void motorSet(int16_t left, int16_t right);

void motorStop(void);

#endif /* _MOTOR_H_ */
