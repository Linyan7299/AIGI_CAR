#ifndef __SERIAL2_H
#define __SERIAL2_H

#include "stm32f10x.h"

/*
 * 蓝牙串口（USART2，PA2=TX，PA3=RX）
 *
 * 发送改为环形缓冲区 + TXE 中断，主循环不再等待每一个字节发完。
 * 这样即使 9600 波特率下遥测帧较长，也不会把控制/急停路径卡住。
 */
void     Serial2_Init(uint32_t baud);
void     Serial2_SendByte(uint8_t Byte);              /* 入队，满则丢弃 */
void     Serial2_SendArray(const uint8_t *Array, uint16_t Length);
void     Serial2_SendString(const char *String);
uint16_t Serial2_TxFree(void);                        /* 发送环形缓冲区空余字节数 */
uint8_t  Serial2_SendFrame(const uint8_t *Frame, uint16_t Length); /* 完整帧入队，失败返回 0 */
int16_t  Serial2_ReadByte(void);                      /* 无数据返回 -1 */

#endif
