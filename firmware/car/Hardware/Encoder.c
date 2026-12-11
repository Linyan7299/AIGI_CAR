#include "stm32f10x.h"

/**
 * 双路编码器（TIM3 左轮 PA6/PA7，TIM4 右轮 PB6/PB7）
 * 四倍频，每 10ms 读一次并清零
 */
static void Encoder_TIM_Init(TIM_TypeDef *TIMx, uint16_t pin1, uint16_t pin2, GPIO_TypeDef *GPIOx)
{
	GPIO_InitTypeDef gpio;
	TIM_TimeBaseInitTypeDef tb;
	TIM_ICInitTypeDef ic;

	gpio.GPIO_Mode  = GPIO_Mode_IPU;
	gpio.GPIO_Pin   = pin1 | pin2;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOx, &gpio);

	tb.TIM_ClockDivision     = TIM_CKD_DIV1;
	tb.TIM_CounterMode       = TIM_CounterMode_Up;
	tb.TIM_Period            = 65536 - 1;
	tb.TIM_Prescaler         = 1 - 1;
	tb.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIMx, &tb);

	TIM_ICStructInit(&ic);
	ic.TIM_Channel = TIM_Channel_1;
	ic.TIM_ICFilter = 0xF;
	TIM_ICInit(TIMx, &ic);
	ic.TIM_Channel = TIM_Channel_2;
	ic.TIM_ICFilter = 0xF;
	TIM_ICInit(TIMx, &ic);

	TIM_EncoderInterfaceConfig(TIMx, TIM_EncoderMode_TI12,
	                           TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
	TIM_Cmd(TIMx, ENABLE);
}

void Encoder_Init(void)
{
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3 | RCC_APB1Periph_TIM4, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

	Encoder_TIM_Init(TIM3, GPIO_Pin_6, GPIO_Pin_7, GPIOA);
	Encoder_TIM_Init(TIM4, GPIO_Pin_6, GPIO_Pin_7, GPIOB);
}

int16_t Encoder_GetLeft(void)
{
	int16_t v = (int16_t)TIM_GetCounter(TIM3);
	TIM_SetCounter(TIM3, 0);
	return v;
}

int16_t Encoder_GetRight(void)
{
	int16_t v = (int16_t)TIM_GetCounter(TIM4);
	TIM_SetCounter(TIM4, 0);
	return v;
}
