#ifndef __ATTITUDE_H
#define __ATTITUDE_H

#include "stm32f10x.h"

/*
 * 姿态解算（互补滤波）
 *   roll / pitch：陀螺积分 + 加速度计重力校正
 *   yaw          ：MPU6050 无磁力计，只能陀螺积分，会慢漂
 *   本工程用 yaw 做航向闭环，靠启动/起步前静止校准压低零偏。
 */
void  Attitude_Init(void);             /* 上电静止校准 + 初始化 roll/pitch */
void  Attitude_Update(float dt);       /* 每 dt 秒调用一次，内部读传感器 */
void  Attitude_CalibrateGyro(void);    /* 阻塞式重校零偏（仅启动/调试使用） */

/* 非阻塞零偏校准：主循环每 5~10ms 调一次 Step，返回 1 表示完成 */
void  Attitude_StartBiasCal(void);
uint8_t Attitude_BiasCalStep(void);

float Attitude_GetRoll(void);
float Attitude_GetPitch(void);
float Attitude_GetYaw(void);
float Attitude_GetYawRate(void);       /* 滤波后的 yaw 角速度，deg/s */
void  Attitude_SetYaw(float y);

void  Attitude_GetRaw(int16_t *ax, int16_t *ay, int16_t *az,
                      int16_t *gx, int16_t *gy, int16_t *gz);
void  Attitude_GetBias(float *bx, float *by, float *bz);
float Attitude_GetAccNorm(void);

#endif
