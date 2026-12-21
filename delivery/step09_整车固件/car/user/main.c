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

#define MAP_YAW_OFFSET_DEG 45.0f   /* 地图方向相对车头偏移：起点(1,1)，车头朝地图45° */
#define START_X_MM 1000.0f
#define START_Y_MM 1000.0f

static PID  pidL, pidR;
static float pos_x = START_X_MM, pos_y = START_Y_MM;
static float map_yaw = MAP_YAW_OFFSET_DEG;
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
static uint16_t encMisL = 0, encMisR = 0;   /* 方向不符计数 */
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
    Motor_SetLeft(60);
    Motor_SetRight(60);
    Delay_ms(350);
    cntL = Encoder_GetLeft();
    cntR = Encoder_GetRight();
    Motor_Stop();
#if SWAP_LR
    { int16_t t = cntL; cntL = cntR; cntR = t; }
#endif
    /* 编码器反了只翻编码器，不翻电机：保证 + 永远是前进 */
    encSgnL = (cntL < 0) ? -1 : 1;
    encSgnR = (cntR < 0) ? -1 : 1;
    Delay_ms(250);
    if (imu_ok) { Attitude_SetYaw(0.0f); }   /* 校准后重设 yaw 零点：地图方向=此时车头 */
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
        map_yaw = yaw + MAP_YAW_OFFSET_DEG;
        while (map_yaw >  180.0f) map_yaw -= 360.0f;
        while (map_yaw < -180.0f) map_yaw += 360.0f;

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

        if (g_straight_flag)
        {
            g_straight_flag = 0;
            manual_active = 0;
            spin_active = 0;
            Nav_Stop();
            straight_active = 1;
            straight_yaw = yaw;
            straight_dis = 0.0f;
            straight_dL = 0.0f; straight_dR = 0.0f;
            straight_spd = (g_straight_speed > 80) ? (float)g_straight_speed : 250.0f;
            straight_ms = now;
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
            Nav_Update(pos_x, pos_y, map_yaw, &tvL, &tvR, dt);
        }
        else
        {
            tvL = 0.0f;
            tvR = 0.0f;
        }

        /* 4.5 自适应方向校正：指令正、实测却负 持续 0.7s -> 翻编码器符号 */
        if (fabsf(tvL) > 80.0f && fabsf(vL) > 40.0f && (tvL * vL) < 0.0f) encMisL++;
        else encMisL = 0;
        if (encMisL >= 70)
        {
            encMisL = 0;
            encSgnL = (int8_t)(-encSgnL);
            vL = -vL; vLf = -vLf;
            PID_Reset(&pidL);
        }
        if (fabsf(tvR) > 80.0f && fabsf(vR) > 40.0f && (tvR * vR) < 0.0f) encMisR++;
        else encMisR = 0;
        if (encMisR >= 70)
        {
            encMisR = 0;
            encSgnR = (int8_t)(-encSgnR);
            vR = -vR; vRf = -vRf;
            PID_Reset(&pidR);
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

        pos_x += (vL + vR) * 0.5f * cosf(map_yaw * DEG2RAD) * dt;
        pos_y += (vL + vR) * 0.5f * sinf(map_yaw * DEG2RAD) * dt;

        /* 7. 遥测 20Hz */
        tele_tick++;
        if (tele_tick >= 5)
        {
            tele_tick = 0;
            Protocol_SendPose((int16_t)pos_x, (int16_t)pos_y,
                              (int16_t)(map_yaw * 10.0f),
                              (int16_t)((vL + vR) * 0.5f));
        }

        /* 8. 显示 5Hz */
        oled_tick++;
        if (oled_tick >= 20)
        {
            oled_tick = 0;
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

        Delay_ms(10);
    }
}




