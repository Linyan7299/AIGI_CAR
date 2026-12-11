#include "stm32f10x.h"
#include "MPU6050.h"
#include "Attitude.h"
#include <math.h>
#include "Delay.h"
#include "Common.h"

/**
 * 互补滤波：陀螺积分 + 加速度重力校正，alpha = 0.98
 * yaw 只能积分，会漂，靠编码器差速辅助修正
 */
#define ALPHA     0.98f
#define CALIB_N   100

static float Roll = 0.0f, Pitch = 0.0f, Yaw = 0.0f;
static float BiasX = 0.0f, BiasY = 0.0f, BiasZ = 0.0f;

void Attitude_Init(void)
{
    int32_t sx = 0, sy = 0, sz = 0;
    int16_t ax, ay, az, gx, gy, gz;
    uint16_t i;

    for (i = 0; i < CALIB_N; i++)
    {
        MPU6050_GetDataBurst(&ax, &ay, &az, &gx, &gy, &gz);
        sx += gx;
        sy += gy;
        sz += gz;
        Delay_ms(5);
    }

    BiasX = (float)sx / CALIB_N;
    BiasY = (float)sy / CALIB_N;
    BiasZ = (float)sz / CALIB_N;

    MPU6050_GetDataBurst(&ax, &ay, &az, &gx, &gy, &gz);
    Roll  = atan2f((float)ay, (float)az) * RAD2DEG;
    Pitch = atan2f(-(float)ax,
                   sqrtf((float)ay * (float)ay + (float)az * (float)az)) * RAD2DEG;
    Yaw   = 0.0f;
}

void Attitude_Update(float dt)
{
    int16_t ax, ay, az, gx, gy, gz;
    float gxr, gyr, gzr, roll_acc, pitch_acc;

    MPU6050_GetDataBurst(&ax, &ay, &az, &gx, &gy, &gz);

    if (dt < 0.001f) dt = 0.001f;
    if (dt > 0.05f)  dt = 0.05f;

    gxr = ((float)gx - BiasX) / MPU6050_GYRO_LSB_PER_DPS;
    gyr = ((float)gy - BiasY) / MPU6050_GYRO_LSB_PER_DPS;
    gzr = ((float)gz - BiasZ) / MPU6050_GYRO_LSB_PER_DPS;

    roll_acc  = atan2f((float)ay, (float)az) * RAD2DEG;
    pitch_acc = atan2f(-(float)ax,
                       sqrtf((float)ay * (float)ay + (float)az * (float)az)) * RAD2DEG;

    Roll  = ALPHA * (Roll  + gxr * dt) + (1.0f - ALPHA) * roll_acc;
    Pitch = ALPHA * (Pitch + gyr * dt) + (1.0f - ALPHA) * pitch_acc;

    Yaw += gzr * dt;
    while (Yaw >  180.0f) Yaw -= 360.0f;
    while (Yaw < -180.0f) Yaw += 360.0f;
}

float Attitude_GetRoll(void)  { return Roll;  }
float Attitude_GetPitch(void) { return Pitch; }
float Attitude_GetYaw(void)   { return Yaw;   }
