#ifndef __PROTOCOL_H
#define __PROTOCOL_H

#include "stm32f10x.h"

#define FRAME_HEAD0   0xAA
#define FRAME_HEAD1   0x55

#define TYPE_POSE     0x01    /* 上行：x,y(mm) yaw(0.1°) v(mm/s) */
#define TYPE_TARGET   0x02    /* 下行：x,y(mm) */
#define TYPE_STOP     0x03    /* 下行：急停 */
#define TYPE_DRIVE    0x04    /* 下行：手动遥控 vl,vr(mm/s) */
#define TYPE_SPIN     0x05    /* 下行：原地旋转 angle(deg) */
#define TYPE_STRAIGHT 0x07    /* 下行：直线 dist(mm) @ speed(mm/s) */
#define TYPE_STATUS   0x09    /* 上行：模式/编码器方向/收帧计数/轮速目标 */

extern volatile uint8_t  g_target_ready;
extern volatile uint8_t  g_stop_flag;
extern int16_t           g_target_x;
extern int16_t           g_target_y;
extern volatile uint16_t g_manual_beat;   /* 每收到一帧 DRIVE +1 */
extern int16_t           g_manual_vl;
extern int16_t           g_manual_vr;
extern volatile uint8_t  g_spin_flag;
extern int16_t           g_spin_deg;
extern volatile uint16_t g_rx_frames;    /* 收到的有效帧计数 */
extern volatile uint8_t  g_straight_flag;
extern int16_t           g_straight_dist;
extern int16_t           g_straight_speed;

void Protocol_Init(void);
void Protocol_SendPose(int16_t x_mm, int16_t y_mm, int16_t yaw_ddeg, int16_t v_mms);
void Protocol_SendStatus(uint8_t mode, int8_t sgn_l, int8_t sgn_r, uint8_t flags,
                         uint16_t rx, int16_t tv_l, int16_t tv_r);
void Protocol_Feed(void);          /* 从 Serial2 取字节并解析，主循环调用 */

#endif
