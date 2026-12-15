#ifndef __ATTITUDE_H
#define __ATTITUDE_H

#include "stm32f10x.h"

void  Attitude_Init(void);
void  Attitude_Update(float dt);
float Attitude_GetRoll(void);
float Attitude_GetPitch(void);
float Attitude_GetYaw(void);

#endif
