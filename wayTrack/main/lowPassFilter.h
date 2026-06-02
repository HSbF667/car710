/*
 * lowPassFilter.h
 *
 *  Created: 20250319
 *  Author: Hecate
 */
#ifndef _LOWPASSFILTER_H_
#define _LOWPASSFILTER_H_

#include <stdint.h>

typedef struct
{
    float alpha;
    float lastOutput;
    float filteredValue;
    uint8_t firstFlag;
} LowPassFilterData;

void lowPassFilterInit(LowPassFilterData *obj, float alpha);

void lowPassFilter(LowPassFilterData *obj, const float value);

#endif /* _LOWPASSFILTER_H_ */
