#include "stm32f10x.h"
#include <math.h>
#include "Delay.h"
#include "Millis.h"
#include "Motor.h"
#include "Encoder.h"
#include "MPU6050.h"
#include "Attitude.h"
#include "Serial2.h"
#include "Protocol.h"
#include "PID.h"
#include "Common.h"
#include "Nav.h"
#include "OLED.h"

/**
 * 整车固件：速度环 + 到点导航 + 遥测
 *
 *   电脑点击 → 目标点 → 蓝牙 → Nav 算左右轮目标速度
 *   → 速度环 PID → PWM → 电机
 *   编码器/MPU → 里程与姿态 → 20Hz 回传
 */
#define MM_PER_COUNT   0.1401f      /* 13线×4×28 = 1456 计数/圈，轮径 65mm */
#define STOP_ON_BOOT   1            /* 1 = 上电初始停车，等指令；0 = 立即按上次目标 */

static PID  pidL, pidR;
static float pos_x = 0.0f, pos_y = 0.0f;
static float vL = 0.0f, vR = 0.0f;
static float vLf = 0.0f, vRf = 0.0f;   /* 滤波后的轮速 */
static uint32_t last_ms = 0;
static uint16_t tele_tick = 0, oled_tick = 0;
static uint8_t  manual_active = 0;
static uint16_t last_beat = 0;
static uint32_t last_manual_ms = 0;
static uint8_t  spin_active = 0;
static float    spin_remain = 0.0f;
static float    spin_last_yaw = 0.0f;
static uint32_t spin_ms = 0;
static uint8_t  pivot_active = 0;
static float    pivot_remain = 0.0f;
static float    pivot_last_yaw = 0.0f;
static uint32_t pivot_ms = 0;
static int8_t   facing = 1;      /* +1 当前朝前，-1 当前朝后 */
static uint8_t  pivot_turn = 0;  /* 本次掉头方向(角度) */
static uint8_t  imu_ok = 0;

#define MOTOR_AUTO_CAL   1   /* 1 = 上电短转自检方向 */

int main(void)
{
    int16_t cntL, cntR;
    uint32_t now;
    float dt, yaw, tvL = 0.0f, tvR = 0.0f;

    OLED_Init();
    OLED_ShowString(1, 1, "AEAI CAR");

    imu_ok = (MPU6050_Init() == 0) ? 1 : 0;

    if (imu_ok)
    {
        OLED_ShowString(2, 1, "Calibrating");
        Attitude_Init();
    }
    else
    {
        /* MPU 坏了也要能手动开车，只是没有航向 */
        OLED_ShowString(2, 1, "MPU FAIL");
        Delay_ms(800);
    }

    Motor_Init();
    Encoder_Init();

#if MOTOR_AUTO_CAL
    /* 短转 350ms，看编码器计数方向，反了就取反电机方向。
       这一步车会轻动一下，属正常。 */
    OLED_ShowString(2, 1, "MOTOR CAL");
    Delay_ms(300);
    (void)Encoder_GetLeft();
    (void)Encoder_GetRight();
    Motor_SetLeft(35);
    Motor_SetRight(35);
    Delay_ms(350);
    cntL = Encoder_GetLeft();
    cntR = Encoder_GetRight();
    Motor_Stop();
    Motor_SetSign((cntL < 0) ? -1 : 1, (cntR < 0) ? -1 : 1);
    Delay_ms(250);
#endif
    Serial2_Init(9600);   /* HC-05 出厂默认 9600 */
    Protocol_Init();
    Nav_Init();
    Millis_Init();

    PID_Init(&pidL, 0.7f, 0.15f, 0.0f, 100.0f, 40.0f);
    PID_Init(&pidR, 0.7f, 0.15f, 0.0f, 100.0f, 40.0f);

#if STOP_ON_BOOT
    Motor_Stop();
#endif

    OLED_Clear();
    last_ms = Millis_Get();

    while (1)
    {
        now = Millis_Get();
        dt = (float)(now - last_ms) / 1000.0f;
        if (dt < 0.001f) dt = 0.001f;
        if (dt > 0.05f)  dt = 0.05f;
        last_ms = now;

        /* 1. 轮速 */
        cntL = Encoder_GetLeft();
        cntR = Encoder_GetRight();
        vL = (float)cntL * MM_PER_COUNT / dt;
        vR = (float)cntR * MM_PER_COUNT / dt;
        vLf += 0.3f * (vL - vLf);
        vRf += 0.3f * (vR - vRf);

        /* 2. 姿态 */
        if (imu_ok)
        {
            Attitude_Update(dt);
            yaw = Attitude_GetYaw();
        }
        else
        {
            yaw = 0.0f;
        }

        /* 3. 指令 */
        Protocol_Feed();
        if (g_stop_flag)
        {
            g_stop_flag = 0;
            manual_active = 0;
            spin_active = 0;
            pivot_active = 0;
            Nav_Stop();
            Motor_Stop();
            PID_Reset(&pidL);
            PID_Reset(&pidR);
        }
        if (g_pivot_flag)
        {
            g_pivot_flag = 0;
            manual_active = 0;
            spin_active = 0;
            pivot_active = 0;
            Nav_Stop();
            pivot_active = 1;
            pivot_remain = (float)g_pivot_deg;
            pivot_last_yaw = yaw;
            pivot_ms = now;
        }

        if (g_spin_flag)
        {
            g_spin_flag = 0;
            manual_active = 0;
            Nav_Stop();
            spin_active = 1;
            spin_remain = (float)g_spin_deg;
            spin_last_yaw = yaw;
            spin_ms = now;
        }

        if (g_target_ready)
        {
            g_target_ready = 0;
            manual_active = 0;
            Nav_SetTarget((float)g_target_x, (float)g_target_y);
        }

        /* 手动遥控：收到 DRIVE 帧就进入手动，400ms 没新帧自动停 */
        if (g_manual_beat != last_beat)
        {
            last_beat = g_manual_beat;
            last_manual_ms = now;
            manual_active = 1;
            Nav_Stop();
        }
        if (manual_active && (now - last_manual_ms > 400))
        {
            manual_active = 0;
            Motor_Stop();
            PID_Reset(&pidL);
            PID_Reset(&pidR);
        }

        /* 4. 导航 → 目标轮速 */
        if (pivot_active)
        {
            float d = yaw - pivot_last_yaw;
            float w, wr, v;

            while (d >  180.0f) d -= 360.0f;
            while (d < -180.0f) d += 360.0f;
            pivot_last_yaw = yaw;
            pivot_remain -= d;

            if (fabsf(pivot_remain) < 3.0f || (now - pivot_ms) > 8000)
            {
                pivot_active = 0;
                Motor_Stop();
                PID_Reset(&pidL);
                PID_Reset(&pidR);
                tvL = 0.0f;
                tvR = 0.0f;
            }
            else
            {
                /* 绕万向轮着地点画弧：v = w*L，左右 = v -/+ w*d */
                w  = Clamp_F(3.0f * pivot_remain, -90.0f, 90.0f);
                wr = w * DEG2RAD;
                v  = wr * 140.0f;
                tvL = v - wr * 70.0f;
                tvR = v + wr * 70.0f;
                if (tvL < -380.0f) tvL = -380.0f;
                if (tvL >  380.0f) tvL =  380.0f;
                if (tvR < -380.0f) tvR = -380.0f;
                if (tvR >  380.0f) tvR =  380.0f;
            }
        }
        else if (spin_active)
        {
            float d = yaw - spin_last_yaw;   /* 本拍转过的角度 */
            float us;

            while (d >  180.0f) d -= 360.0f;
            while (d < -180.0f) d += 360.0f;
            spin_last_yaw = yaw;
            spin_remain -= d;                /* 累计，支持 >180° 多圈 */

            if (fabsf(spin_remain) < 3.0f || (now - spin_ms) > 6000)
            {
                spin_active = 0;
                Motor_Stop();
                PID_Reset(&pidL);
                PID_Reset(&pidR);
                tvL = 0.0f;
                tvR = 0.0f;
            }
            else
            {
                us = Clamp_F(4.0f * spin_remain, -260.0f, 260.0f);
                tvL = -us;
                tvR =  us;
            }
        }
        else if (manual_active)
        {
            int8_t dir;
            float mag;

            /* 前进/后退要交替：先绕前端转 180°，再正向行驶 */
            if ((g_manual_vl + g_manual_vr) < 0) dir = -1;
            else                                 dir =  1;

            mag = (fabsf((float)g_manual_vl) + fabsf((float)g_manual_vr)) * 0.5f;

            if (dir != facing && !pivot_active && mag > 40.0f)
            {
                /* 根据当前朝向决定往哪边转，避免总往一边绕 */
                pivot_turn = 180;   /* 始终正向绕，保证两轮不反转 */
                facing     = dir;

                pivot_active  = 1;
                pivot_remain  = (float)pivot_turn;
                pivot_last_yaw = yaw;
                pivot_ms      = now;
                tvL = 0.0f;
                tvR = 0.0f;
            }
            else if (!pivot_active)
            {
                tvL = fabsf((float)g_manual_vl);
                tvR = fabsf((float)g_manual_vr);
            }
        }
        else if (Nav_IsActive())
        {
            Nav_Update(pos_x, pos_y, yaw, &tvL, &tvR, dt);
        }
        else
        {
            tvL = 0.0f;
            tvR = 0.0f;
        }

        /* 5. 速度环：待机（N）直接停，避免编码器噪声让电机抖 */
        if (!pivot_active && !spin_active && !manual_active && !Nav_IsActive())
        {
            Motor_Stop();
            PID_Reset(&pidL);
            PID_Reset(&pidR);
        }
        else
        {
            Motor_SetLeft((int16_t)PID_Update(&pidL, tvL, vLf, dt));
            Motor_SetRight((int16_t)PID_Update(&pidR, tvR, vRf, dt));
        }

        /* 6. 里程推算 */
        pos_x += (vL + vR) * 0.5f * cosf(yaw * DEG2RAD) * dt;
        pos_y += (vL + vR) * 0.5f * sinf(yaw * DEG2RAD) * dt;

        /* 7. 遥测 20Hz */
        tele_tick++;
        if (tele_tick >= 5)
        {
            tele_tick = 0;
            Protocol_SendPose((int16_t)pos_x, (int16_t)pos_y,
                              (int16_t)(yaw * 10.0f),
                              (int16_t)((vL + vR) * 0.5f));
        }

        /* 8. 显示 5Hz */
        oled_tick++;
        if (oled_tick >= 20)
        {
            oled_tick = 0;
            OLED_ShowString(1, 1, "YAW ");
            OLED_ShowSignedNum(1, 5, (int32_t)yaw, 4);
            OLED_ShowChar(1, 12, pivot_active ? 'P' : (spin_active ? 'S' : (manual_active ? 'M' : 'N')));
            OLED_ShowString(2, 1, "VL ");
            OLED_ShowSignedNum(2, 4, (int32_t)vL, 5);
            OLED_ShowString(3, 1, "VR ");
            OLED_ShowSignedNum(3, 4, (int32_t)vR, 5);
            OLED_ShowString(4, 1, "X");
            OLED_ShowSignedNum(4, 2, (int32_t)pos_x, 5);
            OLED_ShowString(4, 8, "Y");
            OLED_ShowSignedNum(4, 9, (int32_t)pos_y, 5);
        }

        Delay_ms(10);
    }
}



