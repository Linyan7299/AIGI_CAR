#include "stm32f10x.h"                  // Device header
void IC_Init(void){
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	GPIO_InitTypeDef ly;
	ly.GPIO_Mode = GPIO_Mode_IPU;
	ly.GPIO_Pin = GPIO_Pin_6;  //switch1
	ly.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &ly);
	TIM_InternalClockConfig (TIM3);
	TIM_TimeBaseInitTypeDef ly5;
	ly5.TIM_ClockDivision = TIM_CKD_DIV1;
	ly5.TIM_CounterMode = TIM_CounterMode_Up;
	ly5.TIM_Period = 65536 - 1;            // ARR
	ly5.TIM_Prescaler = 72  -1;         // PSC
	ly5.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM3, &ly5);    //switch2
	TIM_ICInitTypeDef ly0;
	ly0.TIM_Channel = TIM_Channel_1;
	ly0.TIM_ICFilter = 0xF;
	ly0.TIM_ICPolarity =TIM_ICPolarity_Rising;
	ly0.TIM_ICPrescaler =TIM_ICPSC_DIV1;
	ly0.TIM_ICSelection =TIM_ICSelection_DirectTI;
    TIM_ICInit(TIM3,&ly0);
	TIM_SelectInputTrigger(TIM3,TIM_TS_TI1FP1);
	TIM_SelectSlaveMode(TIM3,TIM_SlaveMode_Reset);
	TIM_Cmd(TIM3,ENABLE);
}


uint32_t IC_GetFreq(void){
	return 1000000/(TIM_GetCapture1(TIM3)+1);
}

uint32_t IC_GetDuty(void){
	return (TIM_GetCapture2 (TIM3)+1)*100/(TIM_GetCapture1 (TIM3)+1);
}