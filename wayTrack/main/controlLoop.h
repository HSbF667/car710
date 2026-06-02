#ifndef _CONTROL_LOOP_H_
#define _CONTROL_LOOP_H_

void controlInit(void);

void controlProcess(void);

void controlSetSpeed(float leftTarget, float rightTarget);

#endif /* _CONTROL_LOOP_H_ */
