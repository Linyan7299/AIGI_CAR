#ifndef __NAV_H
#define __NAV_H

#include "stm32f10x.h"

void    Nav_Init(void);
void    Nav_SetTarget(float x_mm, float y_mm);
void    Nav_Stop(void);
uint8_t Nav_IsActive(void);
void    Nav_Update(float x, float y, float yaw,
                   float *vL, float *vR, float dt);

#endif
