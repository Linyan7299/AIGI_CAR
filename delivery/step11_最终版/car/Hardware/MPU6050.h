#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f10x.h"

/*==============================================================
 * MPU6050 六轴传感器驱动（软件 I2C 版，对应江协 10-3）
 * 依赖：MyI2C.c/h
 *==============================================================*/

/* 从机地址：7 位地址是 0x68（AD0 接地/悬空）；
 * 左移一位 + 读写位 = 0xD0(写) / 0xD1(读)。
 * 如果 AD0 接 3.3V，地址变成 0x69，这里要改成 0xD2 */
#define MPU6050_ADDRESS   0xD0

/* ---------------- 寄存器地址（查数据手册 Register Map） ---------------- */
#define MPU6050_SMPLRT_DIV    0x19   /* 采样率分频：采样率 = 1k/(1+值) */
#define MPU6050_CONFIG        0x1A   /* 低通滤波 DLPF */
#define MPU6050_GYRO_CONFIG   0x1B   /* 陀螺量程 FS_SEL[4:3] */
#define MPU6050_ACCEL_CONFIG  0x1C   /* 加计量程 AFS_SEL[4:3] */
#define MPU6050_ACCEL_XOUT_H  0x3B   /* 加速度 6 字节 + 温度 2 字节 + 陀螺 6 字节，从这里连续排布 */
#define MPU6050_PWR_MGMT_1    0x6B   /* 电源管理 1：bit6 = SLEEP */
#define MPU6050_PWR_MGMT_2    0x6C   /* 电源管理 2：各轴待机控制 */
#define MPU6050_WHO_AM_I      0x75   /* 身份寄存器，正常读出 0x68 */

/* ---------------- 量程参数组合（学习要求里的"不同参数组合"） ----------------
 * 本工程默认：加速度 ±2g、陀螺 ±2000°/s、DLPF≈42Hz、采样 200Hz
 *   ±2g    -> 16384 LSB/g    分辨力高，姿态解算准；但猛敲会饱和
 *   ±2000  -> 16.4 LSB/(°/s)  转得再快也不溢出；分辨力低
 * 如果你想看"加速度原始值"不那么容易顶到 32767，可临时改 ±8g(0x10)/±16g(0x18)
 * 注意：任务 4 的 DMP 固件默认就是 ±2g + ±2000，所以这里选这套最省事
 *------------------------------------------------------------------*/
#define MPU6050_ACCEL_FS_2G     0x00
#define MPU6050_GYRO_FS_2000    0x18

#define MPU6050_ACCEL_LSB_PER_G   16384.0f   /* ±2g 时的灵敏度 */
#define MPU6050_GYRO_LSB_PER_DPS  16.4f      /* ±2000 时的灵敏度 */

/* ---------------- 对外函数 ---------------- */
uint8_t MPU6050_Init(void);            /* 0=成功，1=WHO_AM_I 读不到（接线/地址问题） */
uint8_t MPU6050_GetID(void);           /* 读 WHO_AM_I */
void    MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                        int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ);   /* 单寄存器逐个读（江协原版） */
void    MPU6050_GetDataBurst(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                             int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ);/* 一次连续读 14 字节（更快） */
int16_t MPU6050_GetTempRaw(void);      /* 温度原始值，换算：T = raw/340 + 36.53 */

#endif
