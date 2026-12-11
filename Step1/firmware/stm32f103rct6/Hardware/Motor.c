#include "stm32f10x.h"                 
#include "PWM.h"

void Motor_Init(){
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	
	GPIO_InitTypeDef ly7;
	ly7.GPIO_Mode=GPIO_Mode_Out_PP;
	ly7.GPIO_Pin=GPIO_Pin_4|GPIO_Pin_5; 
	ly7.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&ly7);
	PWM_Init ();
	
}


void Motor_SetSpeed(int8_t Speed){
	if(Speed>=0){
		GPIO_SetBits (GPIOA,GPIO_Pin_4);
		GPIO_ResetBits (GPIOA,GPIO_Pin_5);
		PWM_SetCompare3 (Speed);
	}
	else{
		GPIO_SetBits (GPIOA,GPIO_Pin_5);
		GPIO_ResetBits (GPIOA,GPIO_Pin_4);
		PWM_SetCompare3 (-Speed);
	}
}