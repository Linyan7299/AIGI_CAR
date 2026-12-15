#ifndef __SERIAL2_H
#define __SERIAL2_H

#include "stm32f10x.h"

void    Serial2_Init(uint32_t baud);
void    Serial2_SendByte(uint8_t Byte);
void    Serial2_SendArray(uint8_t *Array, uint16_t Length);
void    Serial2_SendString(char *String);
int16_t Serial2_ReadByte(void);      /* 无数据返回 -1 */

#endif
