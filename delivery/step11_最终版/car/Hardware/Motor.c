#include "stm32f10x.h"
#include "PWM.h"
#include "Motor.h"

/**
 * 双路电机（TB6612）
 *   左：PA0 调速，PA4/PA5 方向
 *   右：PA1 调速，PB0/PB1 方向
 *   STBY 由硬件接 3.3V
 */
static int8_t sgnL = 1, sgnR = 1;

void Motor_SetSign(int8_t left, int8_t right)
{
	sgnL = (left  < 0) ? -1 : 1;
	sgnR = (right < 0) ? -1 : 1;
}

void Motor_Init(void)
{
	GPIO_InitTypeDef gpio;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

	gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;

	gpio.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5;
	GPIO_Init(GPIOA, &gpio);

	gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
	GPIO_Init(GPIOB, &gpio);

	PWM_Init();
	Motor_Stop();
}

void Motor_SetLeft(int16_t Speed)
{
	if (Speed > 100)  Speed = 100;
	if (Speed < -100) Speed = -100;
	Speed = (int16_t)(Speed * sgnL);

	if (Speed > 0)
	{
		GPIO_SetBits(GPIOA, GPIO_Pin_4);
		GPIO_ResetBits(GPIOA, GPIO_Pin_5);
		PWM_SetLeft((uint16_t)Speed);
	}
	else if (Speed < 0)
	{
		GPIO_ResetBits(GPIOA, GPIO_Pin_4);
		GPIO_SetBits(GPIOA, GPIO_Pin_5);
		PWM_SetLeft((uint16_t)(-Speed));
	}
	else
	{
		GPIO_ResetBits(GPIOA, GPIO_Pin_4 | GPIO_Pin_5);
		PWM_SetLeft(0);
	}
}

void Motor_SetRight(int16_t Speed)
{
	if (Speed > 100)  Speed = 100;
	if (Speed < -100) Speed = -100;
	Speed = (int16_t)(Speed * sgnR);

	if (Speed > 0)
	{
		GPIO_SetBits(GPIOB, GPIO_Pin_0);
		GPIO_ResetBits(GPIOB, GPIO_Pin_1);
		PWM_SetRight((uint16_t)Speed);
	}
	else if (Speed < 0)
	{
		GPIO_ResetBits(GPIOB, GPIO_Pin_0);
		GPIO_SetBits(GPIOB, GPIO_Pin_1);
		PWM_SetRight((uint16_t)(-Speed));
	}
	else
	{
		GPIO_ResetBits(GPIOB, GPIO_Pin_0 | GPIO_Pin_1);
		PWM_SetRight(0);
	}
}

void Motor_Stop(void)
{
	Motor_SetLeft(0);
	Motor_SetRight(0);
}

