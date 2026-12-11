#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f10x.h"

#define MPU6050_ADDR      0xD0      /* 0x68 << 1 */

#define MPU6050_SMPLRT_DIV   0x19
#define MPU6050_CONFIG       0x1A
#define MPU6050_GYRO_CONFIG  0x1B
#define MPU6050_ACCEL_CONFIG 0x1C
#define MPU6050_ACCEL_XOUT_H 0x3B
#define MPU6050_PWR_MGMT_1   0x6B
#define MPU6050_WHO_AM_I     0x75

#define MPU6050_GYRO_LSB_PER_DPS   16.4f   /* ±2000°/s */
#define MPU6050_ACCEL_LSB_PER_G    16384.0f /* ±2g */

uint8_t MPU6050_Init(void);
uint8_t MPU6050_GetID(void);
void    MPU6050_GetData(int16_t *ax, int16_t *ay, int16_t *az,
                        int16_t *gx, int16_t *gy, int16_t *gz);
void    MPU6050_GetDataBurst(int16_t *ax, int16_t *ay, int16_t *az,
                             int16_t *gx, int16_t *gy, int16_t *gz);

#endif
