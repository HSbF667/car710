#ifndef _ENCODER_H_
#define _ENCODER_H_

#include "commonDef.h"
#include <stdint.h>

void encoderInit(void);

void encoderReadAndClear(int16_t *left, int16_t *right);

#endif /* _ENCODER_H_ */
