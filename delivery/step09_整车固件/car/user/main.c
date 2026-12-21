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
#define SWAP_LR        0   /* 0=不交换；之前判断左右反是按键锁存造成的，不是接线 */
#define STOP_ON_BOOT   1            /* 1 = 上电初始停车，等指令；0 = 立即按上次目标 */

static PID  pidL, pidR;
static float pos_x = 3000.0f, pos_y = 3000.0f;   /* 场地中心 */
static float vL = 0.0f, vR = 0.0f;
static float vLf = 0.0f, vRf = 0.0f;   /* 滤波后的轮速 */
static uint32_t last_ms = 0;
static uint16_t tele_tick = 0, oled_tick = 0;
static uint8_t  manual_active = 0;
static uint16_t last_beat = 0;
static uint8_t  spin_active = 0;
static float    spin_remain = 0.0f;
static float    spin_last_yaw = 0.0f;
static uint32_t spin_ms = 0;
static uint8_t  imu_ok = 0;
static int8_t   encSgnL = 1, encSgnR = 1;   /* 编码器计数方向修正 */
static uint8_t  enc_cal_ok = 0;              /* 编码器方向是否真的校准到 */
static uint32_t enc_cal_ms = 0;
static uint8_t  was_idle = 1;               /* 上一拍是否待机 */
static uint8_t  manual_hold = 0;            /* W 的航向保持 */
static float    manual_yaw = 0.0f;
static float    manual_dL = 0.0f, manual_dR = 0.0f;
#define MANUAL_KP 2.2f
static uint8_t  straight_active = 0;
static float    straight_yaw = 0.0f;
static float    straight_dis = 0.0f;      /* 已走距离 mm */
static float    straight_dL = 0.0f, straight_dR = 0.0f;  /* 左右轮累计里程 mm */
static float    straight_spd = 250.0f;
static uint32_t straight_ms = 0;
#define STRAIGHT_KP 2.2f

#define MOTOR_AUTO_CAL   1   /* 1 = 上电短转自检方向 */

/* 给两轮 60 PWM 转 300ms，读编码器计数。有计数才说明电机有电，方向可信。
   返回 1=校准成功；0=没读到（电机没供电或被挡住），之后空闲时会重试。 */
static uint8_t Encoder_Calibrate(void)
{
    int16_t cL, cR;
    int32_t sum;
    (void)Encoder_GetLeft();
    (void)Encoder_GetRight();
    Motor_SetLeft(60);
    Motor_SetRight(60);
    Delay_ms(350);
    cL = Encoder_GetLeft();
    cR = Encoder_GetRight();
    Motor_Stop();
#if SWAP_LR
    { int16_t t = cL; cL = cR; cR = t; }
#endif
    sum = (cL < 0 ? -(int32_t)cL : (int32_t)cL)
        + (cR < 0 ? -(int32_t)cR : (int32_t)cR);
    if (sum > 40)
    {
        encSgnL = (cL < 0) ? -1 : 1;
        encSgnR = (cR < 0) ? -1 : 1;
        return 1;
    }
    return 0;
}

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
    OLED_ShowString(2, 1, "MOTOR CAL");
    Delay_ms(300);
    enc_cal_ok = Encoder_Calibrate();
    enc_cal_ms = 0;
    Delay_ms(250);
    if (imu_ok)
    {
        Attitude_CalibrateGyro();   /* 电机自检后再校一次陀螺零偏：传感器已热机 */
        Attitude_SetYaw(0.0f);      /* 地图方向=此时车头 */
    }
#else
    enc_cal_ok = 1;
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
#if SWAP_LR
        { int16_t t = cntL; cntL = cntR; cntR = t; }
#endif
        vL = (float)cntL * (float)encSgnL * MM_PER_COUNT / dt;
        vR = (float)cntR * (float)encSgnR * MM_PER_COUNT / dt;
        /* 待机且几乎不动：编码器噪声清零，避免里程漂移 */
        if (was_idle && fabsf(vL) < 25.0f && fabsf(vR) < 25.0f)
        {
            vL = 0.0f; vR = 0.0f;
        }
        vLf += 0.3f * (vL - vLf);
        vRf += 0.3f * (vR - vRf);

        /* 2. 姿态 */
        if (imu_ok)
        {
            float yaw0 = Attitude_GetYaw();
            Attitude_Update(dt);
            if (was_idle)
            {
                /* 待机：只丢弃 <2°/s 的小漂移，手转车仍能反映到 yaw 上 */
                float dy = Attitude_GetYaw() - yaw0;
                while (dy >  180.0f) dy -= 360.0f;
                while (dy < -180.0f) dy += 360.0f;
                if (fabsf(dy) < 0.02f) { Attitude_SetYaw(yaw0); }
            }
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
            straight_active = 0;
            Nav_Stop();
            Motor_Stop();
            PID_Reset(&pidL);
            PID_Reset(&pidR);
        }

        /* 收到运动指令但编码器方向还没校到（上电时电机没电）：先补校一次 */
        if (!enc_cal_ok && fabsf(vL) < 15.0f && fabsf(vR) < 15.0f &&
            (g_straight_flag || g_spin_flag || g_target_ready ||
             (g_manual_beat != last_beat && (g_manual_vl != 0 || g_manual_vr != 0))))
        {
            enc_cal_ok = Encoder_Calibrate();
            enc_cal_ms = Millis_Get();
            vL = vR = 0.0f; vLf = vRf = 0.0f;
            PID_Reset(&pidL); PID_Reset(&pidR);
            now = Millis_Get();
            last_ms = now;
            dt = 0.001f;
        }

        if (g_straight_flag)
        {
            g_straight_flag = 0;
            manual_active = 0;
            spin_active = 0;
            Nav_Stop();
            if (imu_ok && fabsf(vL) < 15.0f && fabsf(vR) < 15.0f)
            {
                Attitude_CalibrateGyro();   /* 5m 直线前，静止时重校零偏 */
                yaw = Attitude_GetYaw();
                (void)Encoder_GetLeft();
                (void)Encoder_GetRight();
                vL = vR = 0.0f; vLf = vRf = 0.0f;
                now = Millis_Get();
                last_ms = now;
                dt = 0.001f;
            }
            straight_active = 1;
            straight_yaw = yaw;
            straight_dis = 0.0f;
            straight_dL = 0.0f; straight_dR = 0.0f;
            straight_spd = (g_straight_speed > 80) ? (float)g_straight_speed : 250.0f;
            straight_ms = Millis_Get();
        }

        if (g_spin_flag)
        {
            g_spin_flag = 0;
            manual_active = 0;
            straight_active = 0;       /* 手动转圈/原地转接管 */
            Nav_Stop();
            spin_active = 1;
            spin_remain = (float)g_spin_deg;
            spin_last_yaw = yaw;
            spin_ms = now;
        }

        if (g_target_ready)
        {
            g_target_ready = 0;
            /* 直线期间忽略目标 */
            if (!straight_active)
            {
                manual_active = 0;
                Nav_SetTarget((float)g_target_x, (float)g_target_y);
            }
        }

        /* 手动遥控：收到 DRIVE 帧就进入手动，400ms 没新帧自动停 */
        if (g_manual_beat != last_beat)
        {
            last_beat = g_manual_beat;
            if (g_manual_vl == 0 && g_manual_vr == 0)
            {
                /* DRIVE(0,0) = 松手/停手动 */
                manual_active = 0;
                Motor_Stop();
                PID_Reset(&pidL);
                PID_Reset(&pidR);
            }
            else
            {
                manual_active = 1;
                straight_active = 0;   /* 手按 W/A/D 接管 */
                Nav_Stop();
            }
        }

        /* 4. 导航 → 目标轮速 */
        if (straight_active)
        {
            float e = straight_yaw - yaw;
            float u;

            while (e >  180.0f) e -= 360.0f;
            while (e < -180.0f) e += 360.0f;

            if (straight_dis >= (float)g_straight_dist ||
                (now - straight_ms) > 30000 ||
                g_straight_dist <= 0)
            {
                straight_active = 0;
                Motor_Stop();
                PID_Reset(&pidL);
                PID_Reset(&pidR);
                tvL = 0.0f;
                tvR = 0.0f;
            }
            else
            {
                /* yaw 航向保持（主力）+ 左右里程差（抑制轮子不一致） */
                u = Clamp_F(STRAIGHT_KP * e + 0.8f * (straight_dL - straight_dR),
                            -120.0f, 120.0f);
                tvL = straight_spd - u;
                tvR = straight_spd + u;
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

            if (fabsf(spin_remain) < 3.0f || (now - spin_ms) > 5000)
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
                us = Clamp_F(6.0f * spin_remain, -420.0f, 420.0f);
                tvL = -us;
                tvR =  us;
            }
        }
        else if (manual_active)
        {
            float vl_cmd = (float)g_manual_vl;
            float vr_cmd = (float)g_manual_vr;

            if (vl_cmd == vr_cmd && vl_cmd > 0.0f)
            {
                /* W：闭环直行（yaw 目标 + 左右里程差） */
                float e, u;
                if (!manual_hold)
                {
                    manual_hold = 1;
                    manual_yaw = yaw;
                    manual_dL = 0.0f; manual_dR = 0.0f;
                }
                e = manual_yaw - yaw;
                while (e >  180.0f) e -= 360.0f;
                while (e < -180.0f) e += 360.0f;
                u = Clamp_F(MANUAL_KP * e + 0.8f * (manual_dL - manual_dR),
                            -120.0f, 120.0f);
                tvL = vl_cmd - u;
                tvR = vr_cmd + u;
            }
            else
            {
                manual_hold = 0;
                tvL = vl_cmd;
                tvR = vr_cmd;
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
        if (!straight_active && !spin_active && !manual_active && !Nav_IsActive())
        {
            Motor_Stop();
            PID_Reset(&pidL);
            PID_Reset(&pidR);
        }
        else
        {
#if SWAP_LR
            Motor_SetLeft((int16_t)PID_Update(&pidR, tvR, vRf, dt));
            Motor_SetRight((int16_t)PID_Update(&pidL, tvL, vLf, dt));
#else
            Motor_SetLeft((int16_t)PID_Update(&pidL, tvL, vLf, dt));
            Motor_SetRight((int16_t)PID_Update(&pidR, tvR, vRf, dt));
#endif
        }

        /* 6. 里程推算 */
        if (straight_active)
        {
            straight_dL += vL * dt;
            straight_dR += vR * dt;
            straight_dis = (straight_dL + straight_dR) * 0.5f;
        }
        if (manual_active && manual_hold)
        {
            manual_dL += vL * dt;
            manual_dR += vR * dt;
        }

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
            uint8_t mode, flags;
            oled_tick = 0;
            mode = straight_active ? 2 : (spin_active ? 3 : (manual_active ? 1 : (Nav_IsActive() ? 4 : 0)));
            flags = (uint8_t)((enc_cal_ok ? 1 : 0) | (imu_ok ? 2 : 0) | (manual_hold ? 4 : 0));
            Protocol_SendStatus(mode, encSgnL, encSgnR, flags, g_rx_frames,
                                (int16_t)tvL, (int16_t)tvR);
            OLED_ShowString(1, 1, "YAW ");
            OLED_ShowSignedNum(1, 5, (int32_t)yaw, 4);
            OLED_ShowChar(1, 12, straight_active ? 'G' : (spin_active ? 'S' : (manual_active ? 'M' : 'N')));
            OLED_ShowString(2, 1, "VL ");
            OLED_ShowSignedNum(2, 4, (int32_t)vL, 5);
            OLED_ShowString(3, 1, "VR ");
            OLED_ShowSignedNum(3, 4, (int32_t)vR, 5);
            OLED_ShowString(4, 1, "X");
            OLED_ShowSignedNum(4, 2, (int32_t)pos_x, 5);
            OLED_ShowString(4, 8, "Y");
            OLED_ShowSignedNum(4, 9, (int32_t)pos_y, 5);
        }

        if (!manual_active) { manual_hold = 0; }
        was_idle = (uint8_t)(!straight_active && !spin_active && !manual_active && !Nav_IsActive());

        if (!enc_cal_ok && was_idle &&
            (Millis_Get() - enc_cal_ms) > 1000)
        {
            if (Encoder_Calibrate())
            {
                enc_cal_ok = 1;
                vL = vR = 0.0f; vLf = vRf = 0.0f;
                PID_Reset(&pidL); PID_Reset(&pidR);
            }
            enc_cal_ms = Millis_Get();
            last_ms = Millis_Get();
        }

        Delay_ms(10);
    }
}




