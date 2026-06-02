/**
 * @file    controlLoop.h
 * @author  Hecate
 * @brief   循迹控制主循环接口 (传感器→差速→速度PID→电机)
 * @date    20260602
 */
#ifndef WAYTRACK_CONTROL_LOOP_H_
#define WAYTRACK_CONTROL_LOOP_H_

void controlInit(void);

void controlProcess(void);

#endif /* WAYTRACK_CONTROL_LOOP_H_ */
