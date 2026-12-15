#include "stm32f10x.h"
#include <math.h>
#include "Delay.h"
#include "OLED.h"
#include "Motor.h"
#include "MPU6050.h"
#include "Attitude.h"
#include "Common.h"

/* =====================================================================
 * check06_straight_line 修改记录
 * ---------------------------------------------------------------------
 * V1-V12  ……（见历史）
 * V13 改用 STM Mission4 的 I2C/MPU/Attitude 驱动（已验证可读数）
 * V14 在 V13 驱动基础上恢复航向闭环直行 + K1/K2 按键
 * ===================================================================== */
#define FW_VERSION   14


#define KP_YAW       1.2f
#define YAW_SIGN     (-1.0f)   /* 画圈就改成 1.0f */
#define MAX_CORR     25.0f
#define BASE_DEF     40
#define BASE_MIN     20
#define BASE_MAX     70

static uint8_t run_flag = 0;
static int16_t base_pwm = BASE_DEF;
static float   target_yaw = 0.0f;

static void Key_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Pin   = GPIO_Pin_8 | GPIO_Pin_9;
    GPIO_Init(GPIOC, &gpio);
}

/* 带 300ms 超时，防止坏键卡死主循环 */
static uint8_t Key_Pressed(GPIO_TypeDef *GPIOx, uint16_t pin)
{
    uint16_t wait = 0;

    if (GPIO_ReadInputDataBit(GPIOx, pin) == 0)
    {
        Delay_ms(15);
        if (GPIO_ReadInputDataBit(GPIOx, pin) == 0)
        {
            while (GPIO_ReadInputDataBit(GPIOx, pin) == 0 && wait < 300)
            {
                Delay_ms(1);
                wait++;
            }
            return 1;
        }
    }
    return 0;
}

static int16_t RawGz(void)
{
    int16_t ax, ay, az, gx, gy, gz;
    Attitude_GetRaw(&ax, &ay, &az, &gx, &gy, &gz);
    return gz;
}

int main(void)
{
    float yaw, err, u;
    int16_t pwmL, pwmR;
    uint8_t ok;

    OLED_Init();
    OLED_ShowString(1, 1, "V");
    OLED_ShowNum(1, 2, FW_VERSION, 2);

    Motor_Init();
    Motor_Stop();
    Key_Init();

    ok = (uint8_t)(MPU6050_Init() == 0);
    OLED_ShowString(1, 6, ok ? "IMU OK  " : "IMU FAIL");

    if (ok)
    {
        Attitude_Init();              /* 静止校准，别碰车 */
        target_yaw = Attitude_GetYaw();
    }

    while (1)
    {
        /* K2：启动/停止；K1：切换基础速度 */
        if (Key_Pressed(GPIOC, GPIO_Pin_8))
        {
            run_flag = (uint8_t)!run_flag;
        }
        if (Key_Pressed(GPIOC, GPIO_Pin_9))
        {
            base_pwm += 10;
            if (base_pwm > BASE_MAX) base_pwm = BASE_MIN;
        }

        if (ok)
        {
            Attitude_Update(0.02f);
            yaw = Attitude_GetYaw();

            err = target_yaw - yaw;
            while (err >  180.0f) err -= 360.0f;
            while (err < -180.0f) err += 360.0f;

            u = Clamp_F(YAW_SIGN * KP_YAW * err, -MAX_CORR, MAX_CORR);

            pwmL = (int16_t)Clamp_F((float)base_pwm - u, -100.0f, 100.0f);
            pwmR = (int16_t)Clamp_F((float)base_pwm + u, -100.0f, 100.0f);
        }
        else
        {
            yaw = 0.0f;
            err = 0.0f;
            pwmL = base_pwm;
            pwmR = base_pwm;
        }

        if (run_flag)
        {
            Motor_SetLeft(pwmL);
            Motor_SetRight(pwmR);
        }
        else
        {
            Motor_Stop();
        }

        OLED_ShowString(1, 12, run_flag ? "RUN " : "STOP");

        OLED_ShowString(2, 1, "Y");
        OLED_ShowSignedNum(2, 3, (int32_t)yaw, 4);
        OLED_ShowString(2, 9, "E");
        OLED_ShowSignedNum(2, 11, (int32_t)err, 4);

        OLED_ShowString(3, 1, "L");
        OLED_ShowSignedNum(3, 3, pwmL, 4);
        OLED_ShowString(3, 9, "R");
        OLED_ShowSignedNum(3, 11, pwmR, 4);

        OLED_ShowString(4, 1, "GZ:");
        OLED_ShowSignedNum(4, 4, RawGz(), 5);

        Delay_ms(20);
    }
}

