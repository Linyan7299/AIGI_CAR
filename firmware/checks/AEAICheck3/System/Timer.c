#include "stm32f10x.h"
volatile uint16_t Num=0;
void Timer_Init(void)
{
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2,ENABLE);
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	GPIO_InitTypeDef ly7;
	ly7.GPIO_Mode=GPIO_Mode_IPU;
	ly7.GPIO_Pin=GPIO_Pin_0;
	ly7.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&ly7);
	
	TIM_ETRClockMode2Config(TIM2,TIM_ExtTRGPSC_OFF,TIM_ExtTRGPolarity_NonInverted,0X00);
	TIM_TimeBaseInitTypeDef ly5;
	ly5.TIM_ClockDivision=TIM_CKD_DIV1;
	ly5.TIM_CounterMode=TIM_CounterMode_Up;
	ly5.TIM_Period=10-1;
	ly5.TIM_Prescaler=1-1;
	ly5.TIM_RepetitionCounter=0;
	TIM_TimeBaseInit(TIM2,&ly5);
	TIM_ClearFlag(TIM2,TIM_FLAG_Update);
	TIM_ITConfig(TIM2,TIM_IT_Update,ENABLE);
	
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	NVIC_InitTypeDef ly6;
	ly6.NVIC_IRQChannel=TIM2_IRQn;
	ly6.NVIC_IRQChannelCmd=ENABLE;
	ly6.NVIC_IRQChannelPreemptionPriority=2;
	ly6.NVIC_IRQChannelSubPriority=1;
	NVIC_Init(&ly6);
	TIM_Cmd(TIM2,ENABLE);
	
}
uint16_t Timer_GetCounter(void){

	return TIM_GetCounter(TIM2);

}
void TIM2_IRQHandler(void){
	if(TIM_GetITStatus(TIM2,TIM_IT_Update)==SET){
		Num++;
		TIM_ClearITPendingBit(TIM2,TIM_IT_Update);
	}
}
