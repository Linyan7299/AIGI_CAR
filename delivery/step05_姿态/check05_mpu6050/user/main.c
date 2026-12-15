#include "stm32f10x.h"
#include "Delay.h"
#include "OLED.h"
#include "MPU6050.h"

/**
 * check05_mpu6050 —— MPU6050 六轴读数（无串口版）
 * 屏幕每 400ms 轮换显示：
 *   AX/AY → AZ/GX → GY/GZ
 */
int main(void)
{
    uint8_t id;
    int16_t ax, ay, az, gx, gy, gz;

    OLED_Init();
    OLED_ShowString(1, 1, "MPU6050 TEST");

    if (MPU6050_Init() != 0)
    {
        OLED_ShowString(2, 1, "INIT FAIL");
        while (1) { }
    }

    id = MPU6050_GetID();
    OLED_ShowString(2, 1, "ID:0x");
    OLED_ShowHexNum(2, 6, id, 2);

    while (1)
    {
        MPU6050_GetDataBurst(&ax, &ay, &az, &gx, &gy, &gz);
        OLED_ShowString(3, 1, "AX:");
        OLED_ShowSignedNum(3, 4, ax, 5);
        OLED_ShowString(4, 1, "AY:");
        OLED_ShowSignedNum(4, 4, ay, 5);
        Delay_ms(400);

        MPU6050_GetDataBurst(&ax, &ay, &az, &gx, &gy, &gz);
        OLED_ShowString(3, 1, "AZ:");
        OLED_ShowSignedNum(3, 4, az, 5);
        OLED_ShowString(4, 1, "GX:");
        OLED_ShowSignedNum(4, 4, gx, 5);
        Delay_ms(400);

        MPU6050_GetDataBurst(&ax, &ay, &az, &gx, &gy, &gz);
        OLED_ShowString(3, 1, "GY:");
        OLED_ShowSignedNum(3, 4, gy, 5);
        OLED_ShowString(4, 1, "GZ:");
        OLED_ShowSignedNum(4, 4, gz, 5);
        Delay_ms(400);
    }
}

