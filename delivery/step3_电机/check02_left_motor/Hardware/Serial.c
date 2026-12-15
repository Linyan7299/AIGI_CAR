#include "stm32f10x.h"                  // Device header
#include <stdio.h>


uint8_t Serial_RxFlag;
uint8_t Serial_TxPacket[4];
uint8_t Serial_RxPacket[4];

void Serial_Init(void){
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	GPIO_InitTypeDef ly7;
	ly7.GPIO_Mode=GPIO_Mode_AF_PP;
	ly7.GPIO_Pin=GPIO_Pin_9; 
	ly7.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&ly7);
    ly7.GPIO_Mode=GPIO_Mode_IPU;
	ly7.GPIO_Pin=GPIO_Pin_10; 
	ly7.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&ly7);
	
	USART_InitTypeDef ly9;
	ly9.USART_BaudRate =9600;
	ly9.USART_HardwareFlowControl =USART_HardwareFlowControl_None;
	ly9.USART_Mode =USART_Mode_Tx|USART_Mode_Rx ;
	ly9.USART_Parity =USART_Parity_No;
	ly9.USART_StopBits =USART_StopBits_1;
	ly9.USART_WordLength =USART_WordLength_8b;
	USART_Init(USART1,&ly9);
	
	USART_ITConfig (USART1,USART_IT_RXNE,ENABLE);
	
	
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	NVIC_InitTypeDef ly4;
	ly4.NVIC_IRQChannel =USART1_IRQn;
	ly4.NVIC_IRQChannelCmd =ENABLE;
	ly4.NVIC_IRQChannelPreemptionPriority =1;
	ly4.NVIC_IRQChannelSubPriority =1;
	NVIC_Init(&ly4);
	
	USART_Cmd(USART1,ENABLE);
}
void Serial_SendByte(uint8_t Byte)
{
	USART_SendData(USART1,Byte);
	while (USART_GetFlagStatus(USART1,USART_FLAG_TXE)==RESET);
}

void Serial_SendArray(uint8_t *Array,uint16_t Length)
{
	uint16_t i;
	for(i=0;i < Length;i++)
	{
		Serial_SendByte (Array[i]);
	}
}

void Serial_SendString(char *String)
{
	uint8_t i;
	for(i=0;String[i]!=0;i++)
	{
		Serial_SendByte (String[i]);
	}
}

uint32_t Serial_Pow(uint32_t X,uint32_t Y)
{
	uint32_t Result =1;
	while(Y--)
	{
		Result*=X;
		
	}
	return Result;
}

void Serial_SendNumber(uint32_t Number,uint8_t Length)
{
	uint8_t i;
	for(i=0;i<Length;i++){
		Serial_SendByte (Number/Serial_Pow(10,Length-i-1)%10+'0');
	}
}
int fputc(int ch,FILE*f)
{
	Serial_SendByte(ch);
	return ch;
}
uint8_t Serial_GetRxFlag(void)
{
	if(Serial_RxFlag==1){
		Serial_RxFlag=0;
		return 1;
	}
	return 0;
}


void Serial_SendPacket(void){
	Serial_SendByte(0xFF);
	Serial_SendArray(Serial_TxPacket ,4);
	Serial_SendByte(0xFE);
}

void USART1_IRQHandler(void)
{
	static uint8_t RxState = 0;
	static uint8_t pRxPacket = 0;
	if(USART_GetITStatus (USART1,USART_IT_RXNE)==SET)
	{
		uint8_t RxData=USART_ReceiveData (USART1);
		if(RxState==0)
		{
			if(RxData==0xFF)
			{
				RxState=1;
				pRxPacket=0;
			}
		}
		else if(RxState==1)
		{
			Serial_RxPacket[pRxPacket]=RxData;
			pRxPacket++;
			if(pRxPacket>=4)
			{
				RxState=2;
			}
		}
		else if(RxState==2)
		{
			if(RxData==0xFE)
			{
				RxState=0;
				Serial_RxFlag=1;
			}
		}
		USART_ClearITPendingBit (USART1,USART_IT_RXNE);
	}
}
