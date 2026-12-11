#include "stm32f10x.h"                  // Device header

uint16_t Encoder_Count;
void Encoder_Init(void)
{
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	GPIO_InitTypeDef ly;
	ly.GPIO_Mode = GPIO_Mode_IPU;
	ly.GPIO_Pin = GPIO_Pin_6|GPIO_Pin_7;  //switch1
	ly.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &ly);
	TIM_TimeBaseInitTypeDef ly5;
	ly5.TIM_ClockDivision = TIM_CKD_DIV1;
	ly5.TIM_CounterMode = TIM_CounterMode_Up;
	ly5.TIM_Period = 65536 - 1;            // ARR
	ly5.TIM_Prescaler = 1  -1;         // PSC
	ly5.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM3, &ly5);    //switch2
	TIM_ICInitTypeDef ly0;
	TIM_ICStructInit (&ly0);
	ly0.TIM_Channel = TIM_Channel_1;
	ly0.TIM_ICFilter = 0xF;
    TIM_ICInit(TIM3,&ly0);
	ly0.TIM_Channel = TIM_Channel_2;
	ly0.TIM_ICFilter = 0xF;
    TIM_ICInit(TIM3,&ly0);
	
	
	TIM_EncoderInterfaceConfig(TIM3,TIM_EncoderMode_TI12,TIM_ICPolarity_Rising,TIM_ICPolarity_Rising);
	TIM_Cmd(TIM3,ENABLE);
}

int16_t Encoder_Get(void)
{
	int16_t Temp;
	Temp=TIM_GetCounter (TIM3);
	TIM_SetCounter(TIM3,0);
	return Temp;  
}

