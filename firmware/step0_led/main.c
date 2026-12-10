/**
 * step0_led —— 最小验证程序
 *
 * 功能：PA8 板载 LED 闪烁（低电平点亮）
 * 平台：STM32F103RCT6 系统板（升级款）
 * 库  ：STM32 标准外设库
 *
 * 说明：
 *   该板 LED 电路为 3V3 → 510Ω → LED → PA8，
 *   因此 PA8 输出低电平时灯亮。
 */
#include "stm32f10x.h"

/* 基于 SysTick 的阻塞延时，不依赖外部 Delay.c */
static void delay_ms(uint32_t ms)
{
    while (ms--)
    {
        SysTick->LOAD = 72000UL - 1;   /* 72MHz / 1000 = 72000 */
        SysTick->VAL  = 0;
        SysTick->CTRL = 5;             /* 使能、使用内核时钟 */
        while (!(SysTick->CTRL & (1UL << 16)))
        {
            /* 等待计数到 0 */
        }
    }
    SysTick->CTRL = 0;
}

int main(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_8;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    GPIO_SetBits(GPIOA, GPIO_Pin_8);   /* 上电先灭 */

    while (1)
    {
        GPIO_ResetBits(GPIOA, GPIO_Pin_8);  /* 亮 */
        delay_ms(200);
        GPIO_SetBits(GPIOA, GPIO_Pin_8);    /* 灭 */
        delay_ms(200);
    }
}
