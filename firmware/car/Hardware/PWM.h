#ifndef __PWM_H
#define __PWM_H

#include "stm32f10x.h"

void PWM_Init(void);
void PWM_SetLeft(uint16_t Compare);    /* 0~100 */
void PWM_SetRight(uint16_t Compare);   /* 0~100 */

#endif
