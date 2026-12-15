#include "stm32f10x.h"
#include "Delay.h"
#include "OLED.h"
#include "Serial.h"
#include "Motor.h"
#include "Encoder.h"
#include "MPU6050.h"
#include "Attitude.h"
#include "Serial2.h"
#include "Protocol.h"
#include "Millis.h"

/* ============================================================
 * 分阶段测试：改 TEST_STAGE 后重新编译即可
 *   1  LED 闪灯（PA8）
 *   2  USART1 打印（板载 CH340，插 USB 看串口）
 *   3  左轮正反转
 *   4  双轮正反转
 *   5  编码器计数打印
 *   6  MPU6050 + OLED
 *   7  速度环 + 蓝牙遥测（USART2）
 * ============================================================ */
#define TEST_STAGE   5

int main(void)
{
#if (TEST_STAGE == 1)
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    gpio.GPIO_Pin   = GPIO_Pin_8;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    while (1)
    {
        GPIO_ResetBits(GPIOA, GPIO_Pin_8);
        Delay_ms(500);
        GPIO_SetBits(GPIOA, GPIO_Pin_8);
        Delay_ms(500);
    }

#elif (TEST_STAGE == 2)
    Serial_Init();
    while (1)
    {
        Serial_SendString("AEAI CHECK OK\r\n");
        Delay_ms(500);
    }

#elif (TEST_STAGE == 3)
    Motor_Init();
    while (1)
    {
        Motor_SetLeft(40);
        Delay_ms(2000);
        Motor_SetLeft(0);
        Delay_ms(1000);
        Motor_SetLeft(-40);
        Delay_ms(2000);
        Motor_SetLeft(0);
        Delay_ms(1000);
    }

#elif (TEST_STAGE == 4)
    Motor_Init();
    while (1)
    {
        Motor_SetLeft(40);  Motor_SetRight(40);
        Delay_ms(2000);
        Motor_Stop();
        Delay_ms(1000);
        Motor_SetLeft(-40); Motor_SetRight(-40);
        Delay_ms(2000);
        Motor_Stop();
        Delay_ms(1000);
    }

#elif (TEST_STAGE == 5)
    {
        int16_t l, r;
        int32_t sumL = 0, sumR = 0;

        OLED_Init();
        Encoder_Init();
        OLED_ShowString(1, 1, "ENCODER TEST");
        OLED_ShowString(2, 1, "L:");
        OLED_ShowString(3, 1, "R:");
        OLED_ShowString(4, 1, "SUM:");

        while (1)
        {
            l = Encoder_GetLeft();
            r = Encoder_GetRight();
            sumL += l;
            sumR += r;
            OLED_ShowSignedNum(2, 3, l, 6);
            OLED_ShowSignedNum(3, 3, r, 6);
            OLED_ShowSignedNum(4, 5, sumL + sumR, 6);
            Delay_ms(50);
        }
    }

#elif (TEST_STAGE == 6)
    {
        uint8_t id;
        Serial_Init();
        OLED_Init();
        OLED_ShowString(1, 1, "MPU6050 TEST");

        if (MPU6050_Init() != 0)
        {
            OLED_ShowString(2, 1, "INIT FAIL");
            Serial_SendString("MPU INIT FAIL\r\n");
            while (1) { }
        }

        id = MPU6050_GetID();
        OLED_ShowString(2, 1, "ID:0x");
        OLED_ShowHexNum(2, 6, id, 2);
        Serial_SendString("MPU OK\r\n");

        while (1)
        {
            int16_t ax, ay, az, gx, gy, gz;
            MPU6050_GetDataBurst(&ax, &ay, &az, &gx, &gy, &gz);
            OLED_ShowString(3, 1, "AX:");
            OLED_ShowSignedNum(3, 4, ax, 5);
            OLED_ShowString(4, 1, "GX:");
            OLED_ShowSignedNum(4, 4, gx, 5);
            Delay_ms(200);
        }
    }

#else
    /* 预留：完整闭环，需补 PID 实例，暂不启用 */
    while (1) { }
#endif
}





