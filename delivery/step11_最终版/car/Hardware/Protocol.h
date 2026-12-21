#ifndef __PROTOCOL_H
#define __PROTOCOL_H

#include "stm32f10x.h"

#define FRAME_HEAD0   0xAA
#define FRAME_HEAD1   0x55

/* 上行（小车 -> 地面站） */
#define TYPE_POSE      0x01    /* 旧版兼容帧 */
#define TYPE_TELEMETRY 0x10    /* 新版完整遥测帧 */
#define PROTOCOL_VERSION 1

/* 下行（地面站 -> 小车） */
#define TYPE_TARGET      0x02  /* x_mm, y_mm, speed_mms */
#define TYPE_STOP        0x03  /* 急停并锁存 */
#define TYPE_STRAIGHT    0x07  /* dist_mm, speed_mms */
#define TYPE_MOVE        0x08  /* v_mms, yaw_rate_dps */
#define TYPE_HEARTBEAT   0x09  /* 心跳 */
#define TYPE_CLEAR_ESTOP 0x0A  /* 解除急停锁存 */

#define PROTO_MAX_PAYLOAD 24
#define PROTO_MAX_FRAME   (PROTO_MAX_PAYLOAD + 5)

/* 命令事件：主循环每轮各消费一次 */
extern volatile uint8_t  g_stop_flag;
extern volatile uint8_t  g_clear_estop_flag;
extern volatile uint8_t  g_move_flag;
extern volatile uint8_t  g_straight_flag;
extern volatile uint8_t  g_target_flag;

extern int16_t           g_move_v_mms;
extern int16_t           g_move_yaw_dps;
extern int16_t           g_straight_dist_mm;
extern int16_t           g_straight_speed_mms;
extern int16_t           g_target_x_mm;
extern int16_t           g_target_y_mm;
extern int16_t           g_target_speed_mms;

/* 最近一次 MOVE 帧、任意有效指令帧的时间（ms） */
extern volatile uint32_t g_move_ms;
extern volatile uint32_t g_any_cmd_ms;

void Protocol_Init(void);
void Protocol_Feed(void);

/* 返回 1 = 完整帧已塞进发送环形缓冲区，0 = 缓冲区空间不足，丢弃该帧 */
uint8_t Protocol_SendTelemetry(int16_t x_mm, int16_t y_mm, int16_t yaw_ddeg,
                               int16_t roll_ddeg, int16_t pitch_ddeg,
                               int16_t speed_mms, int16_t rpm,
                               uint8_t mode, uint8_t flags, uint8_t seq);

/* 旧版 8 字节 POSE 帧，保留兼容 */
void Protocol_SendPose(int16_t x_mm, int16_t y_mm, int16_t yaw_ddeg, int16_t v_mms);

#endif
