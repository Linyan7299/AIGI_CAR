#include "stm32f10x.h"
#include "Delay.h"
#include "OLED.h"
#include "MPU6050.h"

/**
 * check08_mpu_filter —— MPU6050 去噪演示
 *
 * 屏幕：
 *   第1行  RAW : 原始 GZ（会抖）
 *   第2行  LPF : 一阶低通后的 GZ（平滑）
 *   第3行  ACC : 原始 AX（会抖）
 *   第4行  ACCF: 低通后的 AX
 *
 * 低通系数 GYRO_LPF 越小越平滑、响应越慢。
 */
#define GYRO_LPF   0.35f
#define ACC_LPF    0.20f

int main(void)
{
    int16_t ax, ay, az, gx, gy, gz;
    float gzF = 0.0f, axF = 0.0f;
    int32_t gzShown, axShown;

    OLED_Init();
    OLED_ShowString(1, 1, "MPU FILTER");

    if (MPU6050_Init() != 0)
    {
        OLED_ShowString(2, 1, "INIT FAIL");
        while (1) { }
    }

    while (1)
    {
        MPU6050_GetDataBurst(&ax, &ay, &az, &gx, &gy, &gz);

        gzF += GYRO_LPF * ((float)gz - gzF);
        axF += ACC_LPF * ((float)ax - axF);

        gzShown = (int32_t)gz;
        axShown = (int32_t)ax;

        OLED_ShowString(2, 1, "RAW GZ:");
        OLED_ShowSignedNum(2, 8, gzShown, 5);
        OLED_ShowString(3, 1, "LPF GZ:");
        OLED_ShowSignedNum(3, 8, (int32_t)gzF, 5);
        OLED_ShowString(4, 1, "RAW AX:");
        OLED_ShowSignedNum(4, 8, axShown, 5);

        Delay_ms(100);
    }
}
