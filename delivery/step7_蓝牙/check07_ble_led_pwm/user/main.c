#include "stm32f10x.h"
#include "OLED.h"
#include "Serial2.h"
#include "Protocol.h"

/**
 * check07_ble_led_pwm —— 蓝牙控制板载 LED 亮度（PA8 / TIM1_CH1）
 *
 * 协议：AA 55 01 06 <duty> CRC8      duty = 0~100
 * 收到后设置亮度，并原样回一帧 06 供电脑确认。
 *
 * 注意：本工程不用 Millis，TIM1 才空出来给 PA8。
 */
static void LED_PWM_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef oc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_TIM1, ENABLE);

    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Pin   = GPIO_Pin_8;
    GPIO_Init(GPIOA, &gpio);

    tb.TIM_Prescaler     = 72 - 1;
    tb.TIM_Period        = 100 - 1;      /* 10kHz */
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &tb);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = 0;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC1Init(TIM1, &oc);
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM1, ENABLE);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
    TIM_Cmd(TIM1, ENABLE);
}

int main(void)
{
    uint8_t duty = 0;

    OLED_Init();
    OLED_ShowString(1, 1, "BT LED PWM");
    OLED_ShowString(2, 1, "DUTY:");

    LED_PWM_Init();
    Serial2_Init(9600);   /* HC-05 出厂默认 9600 */
    Protocol_Init();

    while (1)
    {
        Protocol_Feed();

        if (g_led_ready)
        {
            g_led_ready = 0;
            duty = g_led_duty;
            if (duty > 100) duty = 100;
            TIM_SetCompare1(TIM1, (uint16_t)(100 - duty));   /* 板载 LED 低电平点亮 */
            Protocol_SendLed(duty);
        }

        OLED_ShowNum(2, 6, duty, 3);
    }
}


