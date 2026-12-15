#include "stm32f10x.h"

/**
 * PWM：TIM2 CH1(PA0) 左轮、CH2(PA1) 右轮
 * 72MHz / 72 / 100 = 10kHz，占空比 0~100
 */
void PWM_Init(void)
{
	GPIO_InitTypeDef gpio;
	TIM_TimeBaseInitTypeDef tb;
	TIM_OCInitTypeDef oc;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

	gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
	gpio.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &gpio);

	tb.TIM_ClockDivision     = TIM_CKD_DIV1;
	tb.TIM_CounterMode       = TIM_CounterMode_Up;
	tb.TIM_Period            = 100 - 1;
	tb.TIM_Prescaler         = 72 - 1;
	tb.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM2, &tb);

	TIM_OCStructInit(&oc);
	oc.TIM_OCMode      = TIM_OCMode_PWM1;
	oc.TIM_OCPolarity  = TIM_OCPolarity_High;
	oc.TIM_OutputState = TIM_OutputState_Enable;
	oc.TIM_Pulse       = 0;
	TIM_OC1Init(TIM2, &oc);
	TIM_OC2Init(TIM2, &oc);

	TIM_Cmd(TIM2, ENABLE);
}

void PWM_SetLeft(uint16_t Compare)
{
	if (Compare > 100) Compare = 100;
	TIM_SetCompare1(TIM2, Compare);
}

void PWM_SetRight(uint16_t Compare)
{
	if (Compare > 100) Compare = 100;
	TIM_SetCompare2(TIM2, Compare);
}
