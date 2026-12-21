#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f10x.h"

void Motor_Init(void);
void Motor_SetLeft(int16_t Speed);    /* -100 ~ +100 */
void Motor_SetRight(int16_t Speed);
void Motor_Stop(void);
/* 方向自校准：把某一侧取反，使 +Speed 对应编码器正计数 */
void Motor_SetSign(int8_t left, int8_t right);

#endif
