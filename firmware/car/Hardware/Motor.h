#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f10x.h"

void Motor_Init(void);
void Motor_SetLeft(int16_t Speed);    /* -100 ~ +100 */
void Motor_SetRight(int16_t Speed);
void Motor_Stop(void);

#endif
