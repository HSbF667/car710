#ifndef _TRACK_H_
#define _TRACK_H_

#include "commonDef.h"
#include "schmitt.h"
#include <stdint.h>
#include <stdbool.h>

typedef struct
{
    SchmittTrigger ch[TRACK_CHANNEL_COUNT];
    uint8_t state[TRACK_CHANNEL_COUNT];
} TrackSensor;

void trackInit(void);

void trackSensorInit(TrackSensor *sensor);

void trackSensorProcess(TrackSensor *sensor, const uint16_t values[TRACK_CHANNEL_COUNT]);

void trackReadAll(uint16_t values[TRACK_CHANNEL_COUNT]);

int16_t trackCalcError(const uint16_t values[TRACK_CHANNEL_COUNT]);

bool trackOnLine(const uint16_t values[TRACK_CHANNEL_COUNT], uint16_t threshold);

#endif /* _TRACK_H_ */
