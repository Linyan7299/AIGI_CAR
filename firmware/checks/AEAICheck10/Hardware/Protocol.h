#ifndef __PROTOCOL_H
#define __PROTOCOL_H

#include "stm32f10x.h"

#define FRAME_HEAD0   0xAA
#define FRAME_HEAD1   0x55

#define TYPE_POSE     0x01    /* 上行：x,y(mm) yaw(0.1°) v(mm/s) */
#define TYPE_TARGET   0x02    /* 下行：x,y(mm) */
#define TYPE_STOP     0x03    /* 下行：急停 */
#define TYPE_LED      0x06    /* 下行：LED 亮度 0~100 */

extern volatile uint8_t  g_target_ready;
extern volatile uint8_t  g_stop_flag;
extern int16_t           g_target_x;
extern int16_t           g_target_y;
extern volatile uint8_t  g_led_ready;
extern volatile uint8_t  g_led_duty;

void Protocol_Init(void);
void Protocol_SendPose(int16_t x_mm, int16_t y_mm, int16_t yaw_ddeg, int16_t v_mms);
void Protocol_SendLed(uint8_t duty);
void Protocol_Feed(void);          /* 从 Serial2 取字节并解析，主循环调用 */

#endif
