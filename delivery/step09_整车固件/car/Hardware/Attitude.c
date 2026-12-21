#include "stm32f10x.h"
#include "MPU6050.h"
#include "Delay.h"
#include <math.h>

/*==============================================================
 * 姿态解算（重做版：最朴素的互补滤波，没有任何"聪明"的修正）
 *
 * 这次刻意把东西删干净，只留最能验证的那条路：
 *   陀螺积分 + 加速度计重力校正，α = 0.98
 *
 * 上一版有两个东西把问题搞复杂了，全部移除：
 *   1) ZUPT 静止检测 —— 事后扣积分，一旦判错就把真实转动吃掉
 *   2) 在线零偏跟踪 —— 和 ZUPT 耦合，出错时表现成"角度莫名其妙不动"
 *
 * 唯一保留的保护是 dt 限幅：OLED 刷屏、串口打印都会阻塞几毫秒，
 * 极端情况下 dt 会突然变很大（几十毫秒），乘上角速度会把 yaw 一下
 * 甩出去。这里把 dt 钳在 1ms ~ 50ms 之间。
 *==============================================================*/

#define RAD_TO_DEG   57.2957795f
#define ALPHA        0.98f           /* 越接近 1 越信陀螺，0.98 约 0.5s 时间常数 */
#define CALIB_N      100             /* 上电校准采样次数 */
#define DT_MIN       0.001f          /* 最小积分步长 1ms */
#define DT_MAX       0.05f           /* 最大积分步长 50ms */

/* yaw 角速度不用单一 Z 轴，而是陀螺向量在重力方向上的投影：
   用加速度计（含 pitch/roll）确定“竖直轴”，三个陀螺轴一起参与。
   这样 MPU 平放、倒扣、斜装都能得到正确转向符号。 */
#define YAW_SIGN (1.0f)
static float Roll = 0.0f, Pitch = 0.0f, Yaw = 0.0f;
static float BiasX = 0.0f, BiasY = 0.0f, BiasZ = 0.0f;
static float AccNorm = 1.0f;
static int16_t RawAx, RawAy, RawAz, RawGx, RawGy, RawGz;
/* 一阶低通，抑制电机/底盘振动带来的高频噪声 */
static float GxF = 0.0f, GyF = 0.0f, GzF = 0.0f;
static float AxF = 0.0f, AyF = 0.0f, AzF = 0.0f;
#define GYRO_LPF   0.35f   /* 越小越平滑、响应越慢 */
#define ACC_LPF    0.20f

/*--------------------------------------------------------------
 * 上电校准：模块必须静止
 * 采样 100 次取平均作为陀螺零偏，再用重力算出初始 roll/pitch
 *------------------------------------------------------------*/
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
}

/*--------------------------------------------------------------
 * 每 dt 秒调用一次
 *------------------------------------------------------------*/
void Attitude_Update(float dt)
{
	float GxRate, GyRate, GzRate;
	float RollAcc, PitchAcc;

	/* 1. 读传感器（一次连读 14 字节，6 轴是同一时刻的快照） */
	MPU6050_GetDataBurst(&RawAx, &RawAy, &RawAz, &RawGx, &RawGy, &RawGz);

	/* 2. dt 限幅：防止偶发长阻塞把积分甩飞 */
	if (dt < DT_MIN) { dt = DT_MIN; }
	if (dt > DT_MAX) { dt = DT_MAX; }

	/* 3. 陀螺换算成 °/s（±2000°/s 时 16.4 LSB = 1°/s） */
	GxRate = ((float)RawGx - BiasX) / MPU6050_GYRO_LSB_PER_DPS;
	GyRate = ((float)RawGy - BiasY) / MPU6050_GYRO_LSB_PER_DPS;
	GzRate = ((float)RawGz - BiasZ) / MPU6050_GYRO_LSB_PER_DPS;

	/* 3b. 陀螺低通 + 加速度低通 */
	GxF += GYRO_LPF * (GxRate - GxF);  GxRate = GxF;
	GyF += GYRO_LPF * (GyRate - GyF);  GyRate = GyF;
	GzF += GYRO_LPF * (GzRate - GzF);  GzRate = GzF;
	AxF += ACC_LPF * ((float)RawAx - AxF);
	AyF += ACC_LPF * ((float)RawAy - AyF);
	AzF += ACC_LPF * ((float)RawAz - AzF);

	/* 4. 加速度算重力倾角 */
	RollAcc  = atan2f(AyF, AzF) * RAD_TO_DEG;
	PitchAcc = atan2f(-AxF, sqrtf(AyF * AyF + AzF * AzF)) * RAD_TO_DEG;

	/* 4b. 加速度模长：静止时应该正好 1.000g。
	 *     这个是判断"传感器给的数据是否可信"最快的一个指标——
	 *     接线不良/读到错寄存器时，它会明显偏离 1 */
	AccNorm = sqrtf(AxF * AxF + AyF * AyF + AzF * AzF) / MPU6050_ACCEL_LSB_PER_G;

	/* 5. 互补滤波 */
	Roll  = ALPHA * (Roll  + GxRate * dt) + (1.0f - ALPHA) * RollAcc;
	Pitch = ALPHA * (Pitch + GyRate * dt) + (1.0f - ALPHA) * PitchAcc;

	/* 6. yaw：把三轴角速度投影到重力方向（用 accelerometer 求竖直轴）
	 *    平放时 ghat≈(0,0,1) -> 退化为 GzRate；倒扣时自动反向 */
	{
		float gmag = sqrtf(AxF * AxF + AyF * AyF + AzF * AzF);
		float yaw_rate;
		if (gmag > 0.2f * MPU6050_ACCEL_LSB_PER_G)
		{
			yaw_rate = (GxRate * AxF + GyRate * AyF + GzRate * AzF) / gmag;
		}
		else
		{
			yaw_rate = GzRate;   /* 加速度异常时退回单轴 */
		}
		Yaw += YAW_SIGN * yaw_rate * dt;
	}
	while (Yaw >  180.0f) { Yaw -= 360.0f; }
	while (Yaw < -180.0f) { Yaw += 360.0f; }
}

/* 静止时只重校陀螺零偏，不动 yaw/roll/pitch。
   直线起步前调用，能去掉温度/上电漂移造成的航向偏差。 */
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
}

float Attitude_GetRoll(void)  { return Roll;  }
float Attitude_GetPitch(void) { return Pitch; }
float Attitude_GetYaw(void)   { return Yaw;   }
void  Attitude_SetYaw(float y) { Yaw = y; }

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
