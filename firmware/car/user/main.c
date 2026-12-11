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
static uint32_t last_ms = 0;
static uint16_t tele_tick = 0, oled_tick = 0;

int main(void)
{
    int16_t cntL, cntR;
    uint32_t now;
    float dt, yaw, tvL = 0.0f, tvR = 0.0f;

    OLED_Init();
    OLED_ShowString(1, 1, "AEAI CAR");

    if (MPU6050_Init() != 0)
    {
        OLED_ShowString(2, 1, "MPU FAIL");
        while (1) { }
    }

    OLED_ShowString(2, 1, "Calibrating");
    Attitude_Init();

    Motor_Init();
    Encoder_Init();
    Serial2_Init(115200);
    Protocol_Init();
    Nav_Init();
    Millis_Init();

    PID_Init(&pidL, 1.2f, 0.3f, 0.0f, 100.0f, 60.0f);
    PID_Init(&pidR, 1.2f, 0.3f, 0.0f, 100.0f, 60.0f);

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

        /* 2. 姿态 */
        Attitude_Update(dt);
        yaw = Attitude_GetYaw();

        /* 3. 指令 */
        Protocol_Feed();
        if (g_stop_flag)
        {
            g_stop_flag = 0;
            Nav_Stop();
            Motor_Stop();
            PID_Reset(&pidL);
            PID_Reset(&pidR);
        }
        if (g_target_ready)
        {
            g_target_ready = 0;
            Nav_SetTarget((float)g_target_x, (float)g_target_y);
        }

        /* 4. 导航 → 目标轮速 */
        if (Nav_IsActive())
        {
            Nav_Update(pos_x, pos_y, yaw, &tvL, &tvR, dt);
        }
        else
        {
            tvL = 0.0f;
            tvR = 0.0f;
        }

        /* 5. 速度环 */
        Motor_SetLeft((int16_t)PID_Update(&pidL, tvL, vL, dt));
        Motor_SetRight((int16_t)PID_Update(&pidR, tvR, vR, dt));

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
            OLED_ShowString(2, 1, "VL ");
            OLED_ShowSignedNum(2, 4, (int32_t)vL, 5);
            OLED_ShowString(3, 1, "VR ");
            OLED_ShowSignedNum(3, 4, (int32_t)vR, 5);
            OLED_ShowString(4, 1, "X ");
            OLED_ShowSignedNum(4, 3, (int32_t)pos_x, 5);
        }

        Delay_ms(10);
    }
}
