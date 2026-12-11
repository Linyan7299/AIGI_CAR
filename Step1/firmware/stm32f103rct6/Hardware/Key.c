#include "stm32f10x.h"
#include "Delay.h"
 void Key_Init(void){
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
	
	GPIO_InitTypeDef ly7;
	ly7.GPIO_Mode=GPIO_Mode_IPU;
	ly7.GPIO_Pin=GPIO_Pin_1; 
	ly7.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOB,&ly7);

}

uint8_t Key_GetNum(void){
	uint8_t Key_Num=0;
	if (GPIO_ReadInputDataBit(GPIOB,GPIO_Pin_1)==0){
		Delay_ms(20);
		while(GPIO_ReadInputDataBit(GPIOB,GPIO_Pin_1)==0);
		Delay_ms(20);
		Key_Num=1;
		
	}
	
	
	
	return Key_Num;

}
