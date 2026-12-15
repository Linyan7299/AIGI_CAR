#ifndef __MYI2C_H
#define __MYI2C_H

#include "stm32f10x.h"

/*==============================================================
 * 软件 I2C（用两个普通 GPIO 手动打时序）
 * 默认引脚：SCL = PB10，SDA = PB11（与江协 10-3 一致）
 * 想换脚只改 MyI2C.c 顶部 4 个宏，这里不用动
 *==============================================================*/

void    MyI2C_Init(void);        /* 初始化两个引脚为开漏输出，并释放总线 */
void    MyI2C_Start(void);       /* 起始条件：SCL 高电平期间 SDA 由高变低 */
void    MyI2C_Stop(void);        /* 停止条件：SCL 高电平期间 SDA 由低变高 */
void    MyI2C_SendByte(uint8_t Byte);   /* 发 1 字节，高位先行 */
uint8_t MyI2C_ReceiveByte(void);        /* 收 1 字节，高位先行 */
void    MyI2C_SendAck(uint8_t AckBit);  /* 主机发应答：0=ACK，1=NACK */
uint8_t MyI2C_ReceiveAck(void);         /* 主机收应答：0=从机应答，1=从机没应答 */

#endif
