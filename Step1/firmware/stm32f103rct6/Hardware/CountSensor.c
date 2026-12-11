#include "stm32f10x.h"                  // Device header


uint16_t CountSensor_Count;

void CountSensor_Init(void)
{
	 
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
	 
	GPIO_InitTypeDef ly2;
	ly2.GPIO_Mode=GPIO_Mode_IPU;
	ly2.GPIO_Pin=GPIO_Pin_14;
	ly2.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOB,&ly2);
	 
	 
	GPIO_EXTILineConfig(GPIO_PortSourceGPIOB,GPIO_PinSource14);
	 
	 
	EXTI_InitTypeDef ly3;
	ly3.EXTI_Line=EXTI_Line14;
	ly3.EXTI_LineCmd=ENABLE;
	ly3.EXTI_Mode=EXTI_Mode_Interrupt;
	ly3.EXTI_Trigger=EXTI_Trigger_Falling;
	EXTI_Init(&ly3);
	 
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	 
	NVIC_InitTypeDef ly4;
	ly4.NVIC_IRQChannel=EXTI15_10_IRQn;
	ly4.NVIC_IRQChannelCmd=ENABLE;
	ly4.NVIC_IRQChannelPreemptionPriority=1;
	ly4.NVIC_IRQChannelSubPriority=1;
	NVIC_Init(&ly4);
}
 
uint16_t CountSensor_Get(void)
{
	return CountSensor_Count;
	
}
void EXTI15_10_IRQHandler (void)
{
	if(EXTI_GetITStatus(EXTI_Line14)==SET)
	{
		CountSensor_Count++;
		EXTI_ClearITPendingBit(EXTI_Line14);
	}
}
