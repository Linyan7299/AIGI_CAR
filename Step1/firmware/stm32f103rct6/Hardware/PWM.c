#include "stm32f10x.h"

void PWM_Init(void)
{
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	

	
	GPIO_InitTypeDef ly;
	ly.GPIO_Mode = GPIO_Mode_AF_PP;
	ly.GPIO_Pin = GPIO_Pin_0;  //switch1
	ly.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &ly);
	TIM_InternalClockConfig (TIM2);

	TIM_TimeBaseInitTypeDef ly5;
	ly5.TIM_ClockDivision = TIM_CKD_DIV1;
	ly5.TIM_CounterMode = TIM_CounterMode_Up;
	ly5.TIM_Period = 100 - 1;            // ARR
	ly5.TIM_Prescaler = 720 - 1;         // PSC
	ly5.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM2, &ly5);    //switch2

	TIM_OCInitTypeDef ly8;                
	TIM_OCStructInit(&ly8);
	ly8.TIM_OCMode = TIM_OCMode_PWM1;
	ly8.TIM_OCPolarity = TIM_OCPolarity_High;
	ly8.TIM_OutputState = TIM_OutputState_Enable;
	ly8.TIM_Pulse = 0;                   // CCR 
	TIM_OC1Init(TIM2, &ly8);                //switch3

	TIM_Cmd(TIM2, ENABLE);               // 3. 
}

void PWM_SetCompare1(uint16_t Compare)
{
	TIM_SetCompare1(TIM2, Compare);
}



void PWM_SetPrescaler(uint16_t Prescaler){
	TIM_PrescalerConfig(TIM2,Prescaler,TIM_PSCReloadMode_Immediate);
}
