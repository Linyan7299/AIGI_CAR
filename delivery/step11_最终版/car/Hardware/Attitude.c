#include "stm32f10x.h"
#include "MPU6050.h"
#include "Delay.h"
#include <math.h>

/*==============================================================
 * 姿态解算：最朴素的互补滤波
 *   陀螺积分 + 加速度计重力校正（roll/pitch），alpha = 0.98
 *   yaw 用陀螺向量在重力方向上的投影积分（无磁力计）
 *
 * 本次改动：
 *   1. yaw 归一化改用 fmodf，去掉无界 while 循环
 *   2. 增加 yaw 角速度输出，供转向速率闭环使用
 *   3. 增加非阻塞零偏校准，避免 5m 直行命令时阻塞主循环
 *==============================================================*/

#define RAD_TO_DEG   57.2957795f
#define ALPHA        0.98f
#define CALIB_N      100             /* 上电校准采样次数 */
#define CALIB_N_FAST 50              /* 起步前校准采样次数（约 500ms） */
#define DT_MIN       0.001f
#define DT_MAX       0.05f

#define YAW_SIGN (1.0f)

static float Roll = 0.0f, Pitch = 0.0f, Yaw = 0.0f;
static float YawRate = 0.0f;
static float BiasX = 0.0f, BiasY = 0.0f, BiasZ = 0.0f;
static float AccNorm = 1.0f;
static int16_t RawAx, RawAy, RawAz, RawGx, RawGy, RawGz;

static float GxF = 0.0f, GyF = 0.0f, GzF = 0.0f;
static float AxF = 0.0f, AyF = 0.0f, AzF = 0.0f;
#define GYRO_LPF   0.35f
#define ACC_LPF    0.20f

/* 非阻塞校准累加器 */
static uint16_t CalCount = 0;
static int32_t  CalSx = 0, CalSy = 0, CalSz = 0;

static float Wrap180(float a)
{
    a = fmodf(a + 180.0f, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a - 180.0f;
}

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
    Roll  = atan2f((float)ay, (float)az) * RAD_TO_DEG;
    Pitch = atan2f(-(float)ax,
                   sqrtf((float)ay * (float)ay + (float)az * (float)az)) * RAD_TO_DEG;
    Yaw   = 0.0f;
    YawRate = 0.0f;
    GxF = GyF = GzF = 0.0f;
    AxF = AyF = AzF = 0.0f;
    CalCount = 0;
}

void Attitude_Update(float dt)
{
    float GxRate, GyRate, GzRate;
    float RollAcc, PitchAcc;

    if (dt < 0.0f) dt = 0.0f;

    MPU6050_GetDataBurst(&RawAx, &RawAy, &RawAz, &RawGx, &RawGy, &RawGz);

    if (dt < DT_MIN) dt = DT_MIN;
    if (dt > DT_MAX) dt = DT_MAX;

    GxRate = ((float)RawGx - BiasX) / MPU6050_GYRO_LSB_PER_DPS;
    GyRate = ((float)RawGy - BiasY) / MPU6050_GYRO_LSB_PER_DPS;
    GzRate = ((float)RawGz - BiasZ) / MPU6050_GYRO_LSB_PER_DPS;

    GxF += GYRO_LPF * (GxRate - GxF);  GxRate = GxF;
    GyF += GYRO_LPF * (GyRate - GyF);  GyRate = GyF;
    GzF += GYRO_LPF * (GzRate - GzF);  GzRate = GzF;
    AxF += ACC_LPF * ((float)RawAx - AxF);
    AyF += ACC_LPF * ((float)RawAy - AyF);
    AzF += ACC_LPF * ((float)RawAz - AzF);

    RollAcc  = atan2f(AyF, AzF) * RAD_TO_DEG;
    PitchAcc = atan2f(-AxF, sqrtf(AyF * AyF + AzF * AzF)) * RAD_TO_DEG;

    AccNorm = sqrtf(AxF * AxF + AyF * AyF + AzF * AzF) / MPU6050_ACCEL_LSB_PER_G;

    Roll  = ALPHA * (Roll  + GxRate * dt) + (1.0f - ALPHA) * RollAcc;
    Pitch = ALPHA * (Pitch + GyRate * dt) + (1.0f - ALPHA) * PitchAcc;

    {
        float gmag = sqrtf(AxF * AxF + AyF * AyF + AzF * AzF);
        float yaw_rate;
        if (gmag > 0.2f * MPU6050_ACCEL_LSB_PER_G)
        {
            yaw_rate = (GxRate * AxF + GyRate * AyF + GzRate * AzF) / gmag;
        }
        else
        {
            yaw_rate = GzRate;
        }
        YawRate = YAW_SIGN * yaw_rate;
        Yaw = Wrap180(Yaw + YawRate * dt);
    }
}

void Attitude_CalibrateGyro(void)
{
    int32_t sx = 0, sy = 0, sz = 0;
    int16_t ax, ay, az, gx, gy, gz;
    uint16_t i;

    for (i = 0; i < CALIB_N; i++)
    {
        MPU6050_GetDataBurst(&ax, &ay, &az, &gx, &gy, &gz);
        sx += gx; sy += gy; sz += gz;
        Delay_ms(5);
    }
    BiasX = (float)sx / CALIB_N;
    BiasY = (float)sy / CALIB_N;
    BiasZ = (float)sz / CALIB_N;
    GxF = GyF = GzF = 0.0f;
    YawRate = 0.0f;
}

/*
 * 起步前校准由主循环逐拍调用，不阻塞串口解析和急停。
 * 只更新零偏，不改 yaw；校准结束由调用方重新锁存当前航向。
 */
void Attitude_StartBiasCal(void)
{
    CalCount = 0;
    CalSx = CalSy = CalSz = 0;
}

uint8_t Attitude_BiasCalStep(void)
{
    int16_t ax, ay, az, gx, gy, gz;

    MPU6050_GetDataBurst(&ax, &ay, &az, &gx, &gy, &gz);
    CalSx += gx;
    CalSy += gy;
    CalSz += gz;
    CalCount++;

    if (CalCount >= CALIB_N_FAST)
    {
        BiasX = (float)CalSx / CALIB_N_FAST;
        BiasY = (float)CalSy / CALIB_N_FAST;
        BiasZ = (float)CalSz / CALIB_N_FAST;
        GxF = GyF = GzF = 0.0f;
        YawRate = 0.0f;
        CalCount = 0;
        return 1;
    }
    return 0;
}

float Attitude_GetRoll(void)   { return Roll;   }
float Attitude_GetPitch(void)  { return Pitch;  }
float Attitude_GetYaw(void)    { return Yaw;    }
float Attitude_GetYawRate(void) { return YawRate; }
void  Attitude_SetYaw(float y) { Yaw = Wrap180(y); }

void Attitude_GetRaw(int16_t *ax, int16_t *ay, int16_t *az,
                     int16_t *gx, int16_t *gy, int16_t *gz)
{
    *ax = RawAx; *ay = RawAy; *az = RawAz;
    *gx = RawGx; *gy = RawGy; *gz = RawGz;
}

void Attitude_GetBias(float *bx, float *by, float *bz)
{
    *bx = BiasX; *by = BiasY; *bz = BiasZ;
}

float Attitude_GetAccNorm(void)
{
    return AccNorm;
}
