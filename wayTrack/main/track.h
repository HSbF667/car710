#ifndef _TRACK_H_
#define _TRACK_H_

#include "commonDef.h"
#include <stdint.h>
#include <stdbool.h>

void trackInit(void);

void trackReadAll(uint16_t values[TRACK_CHANNEL_COUNT]);

int16_t trackCalcError(const uint16_t values[TRACK_CHANNEL_COUNT]);

bool trackOnLine(const uint16_t values[TRACK_CHANNEL_COUNT], uint16_t threshold);

#endif /* _TRACK_H_ */
