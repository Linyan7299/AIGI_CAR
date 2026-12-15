#include "stm32f10x.h"
#include "Millis.h"

/* 用 TIM1 做 1ms 时基，不占引脚（TIM2 已给 PWM，TIM3/4 给编码器） */
static volatile uint32_t s_ms = 0;

void Millis_Init(void)
{
    TIM_TimeBaseInitTypeDef tb;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = 1000 - 1;
    tb.TIM_Prescaler         = 72 - 1;       /* 72MHz / 72 = 1MHz → 1ms */
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &tb);

    TIM_ClearFlag(TIM1, TIM_FLAG_Update);
    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    {
        NVIC_InitTypeDef nvic;
        nvic.NVIC_IRQChannel = TIM1_UP_IRQn;
        nvic.NVIC_IRQChannelCmd = ENABLE;
        nvic.NVIC_IRQChannelPreemptionPriority = 2;
        nvic.NVIC_IRQChannelSubPriority = 0;
        NVIC_Init(&nvic);
    }

    TIM_Cmd(TIM1, ENABLE);
}

uint32_t Millis_Get(void)
{
    return s_ms;
}

void TIM1_UP_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
    {
        s_ms++;
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    }
}
