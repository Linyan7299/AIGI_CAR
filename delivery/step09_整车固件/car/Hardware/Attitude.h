#ifndef __ATTITUDE_H
#define __ATTITUDE_H

#include "stm32f10x.h"

/*==============================================================
 * 姿态解算（互补滤波版）
 *
 * 为什么不用原始陀螺积分？
 *   陀螺对振动、温漂很敏感，积分几分钟就能漂几十度（低频发散）；
 *   加速度计靠重力方向算角度，长期稳定，但一有加速运动就全错（高频噪声大）。
 * 互补滤波就是"取长补短"：
 *   angle = α × (上一拍角度 + 陀螺积分) + (1-α) × 加速度算出的角度
 *   α 越大越信陀螺（平滑、但会漂），α 越小越信加速度（跟手、但抖）
 *   本工程 α = 0.98，时间常数约 0.5s，是手部晃动的常用折中值
 *
 * 注意 yaw：重力在水平面内没有投影，加速度计**无法**校正 yaw，
 *      所以这里 yaw 只能纯陀螺积分，一定会慢慢漂，这是原理决定的，
 *      不是代码写错了。想不漂就得加磁力计（MPU9250/HMC5883）或用 DMP。
 *==============================================================*/

void  Attitude_Init(void);        /* 静止校准陀螺零偏 + 用重力初始化 roll/pitch */
void  Attitude_Update(float dt);  /* dt 单位：秒。内部自己读一次传感器 */
void  Attitude_CalibrateGyro(void); /* 静止时重校陀螺零偏，不动 yaw */

float Attitude_GetRoll(void);     /* 横滚角，单位：度，范围约 ±180 */
float Attitude_GetPitch(void);    /* 俯仰角，单位：度，范围约 ±90  */
float Attitude_GetYaw(void);
void  Attitude_SetYaw(float y);      /* 偏航角，单位：度，范围 ±180，会漂 */

/* 取最近一次用于解算的原始值，方便串口打印/对比 */
void  Attitude_GetRaw(int16_t *ax, int16_t *ay, int16_t *az,
                      int16_t *gx, int16_t *gy, int16_t *gz);

/* 取当前陀螺零偏（单位：LSB），用来判断校准有没有做干净。
 * ±2000°/s 下 16.4 LSB = 1°/s，所以 50 LSB 左右就相当于 3°/s，
 * 一分钟能漂 180°，属于"校准时动了"的典型值 */
void  Attitude_GetBias(float *bx, float *by, float *bz);

/* 加速度模长（单位 g）。静止平放时应该 ≈1.00。
 * 偏离 1.00 很多（比如 0.3 或 2.5），说明传感器数据不可信，先查接线 */
float Attitude_GetAccNorm(void);

#endif
