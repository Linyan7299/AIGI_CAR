#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f10x.h"

void Encoder_Init(void);
int16_t Encoder_GetLeft(void);    /* 读取并清零 */
int16_t Encoder_GetRight(void);

#endif
