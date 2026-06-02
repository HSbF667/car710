/*
 * schmitt.h
 *
 *  Created on: 20250718
 *  Author: Hecate
 */
#ifndef CODE_SCHMITT_H_
#define CODE_SCHMITT_H_

#include <stdint.h>

typedef struct
{
    float upperThreshold;
    float lowerThreshold;
    uint8_t outputState;
    uint8_t lastOutputState;
    float lastInputValue;
} SchmittTrigger;

void schmittInit(SchmittTrigger *obj, float upperThresh, float lowerThresh, uint8_t initState);

void schmittProcess(SchmittTrigger *obj, float inputValue);

void schmittSetThresholds(SchmittTrigger *obj, float upperThresh, float lowerThresh);

#endif /* CODE_SCHMITT_H_ */
