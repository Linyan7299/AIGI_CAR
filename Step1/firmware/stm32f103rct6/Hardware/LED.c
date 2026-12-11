#include "stm32f10x.h"
#include "Delay.h"
#include "Key.h"

void LED_Init(void){
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	
	GPIO_InitTypeDef ly;
	ly.GPIO_Mode=GPIO_Mode_Out_PP;
	ly.GPIO_Pin=GPIO_Pin_All;
	ly.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&ly);
	
	GPIO_SetBits(GPIOA,GPIO_Pin_0);
	GPIO_SetBits(GPIOA,GPIO_Pin_1);
	GPIO_SetBits(GPIOA,GPIO_Pin_2);
	GPIO_SetBits(GPIOA,GPIO_Pin_3);
	GPIO_SetBits(GPIOA,GPIO_Pin_4);
	GPIO_SetBits(GPIOA,GPIO_Pin_5);
	GPIO_SetBits(GPIOA,GPIO_Pin_6);
}

void LED01356_FastFlash(void){
	static uint8_t step=0;
	uint16_t pins[5]={GPIO_Pin_0,GPIO_Pin_1,GPIO_Pin_3,GPIO_Pin_5,GPIO_Pin_6};
	GPIO_SetBits(GPIOA,GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_3|GPIO_Pin_5|GPIO_Pin_6);
	GPIO_ResetBits(GPIOA,pins[step]);
	step=(step+1)%5;
	Delay_ms(50);

}

void LED01356_on(void){
		GPIO_ResetBits(GPIOA,GPIO_Pin_0);
		GPIO_ResetBits(GPIOA,GPIO_Pin_1);
		GPIO_ResetBits(GPIOA,GPIO_Pin_3);
		GPIO_ResetBits(GPIOA,GPIO_Pin_5);
		GPIO_ResetBits(GPIOA,GPIO_Pin_6);
}

void LED01356_off(void){
	GPIO_SetBits(GPIOA,GPIO_Pin_0);
	GPIO_SetBits(GPIOA,GPIO_Pin_1);
	GPIO_SetBits(GPIOA,GPIO_Pin_3);
	GPIO_SetBits(GPIOA,GPIO_Pin_5);
	GPIO_SetBits(GPIOA,GPIO_Pin_6);
}

void LED0_turn(void){
	if (GPIO_ReadOutputDataBit(GPIOA,GPIO_Pin_0)==0){
		GPIO_SetBits(GPIOA,GPIO_Pin_0);
	}
	else {
		GPIO_ResetBits(GPIOA,GPIO_Pin_0);
	}
}


void LED01356_SlowFlash(void){

	static uint8_t step=0;
	uint16_t pins[5]={GPIO_Pin_0,GPIO_Pin_1,GPIO_Pin_3,GPIO_Pin_5,GPIO_Pin_6};
	GPIO_SetBits(GPIOA,GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_3|GPIO_Pin_5|GPIO_Pin_6);
	GPIO_ResetBits(GPIOA,pins[step]);
	step=(step+1)%5;
	Delay_ms(300);
}
