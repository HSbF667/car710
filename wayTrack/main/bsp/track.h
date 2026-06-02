/**
 * @file    track.h
 * @author  Hecate
 * @brief   5路光电管循迹传感器接口 (ADC oneshot 采样 + 施密特数字化)
 * @date    20260602
 */
#ifndef WAYTRACK_TRACK_H_
#define WAYTRACK_TRACK_H_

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

bool trackOnLine(const uint16_t values[TRACK_CHANNEL_COUNT], uint16_t threshold);

#endif /* WAYTRACK_TRACK_H_ */
