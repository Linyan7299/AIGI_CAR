#include "stm32f10x.h"
#include "Delay.h"
#include "OLED.h"
#include "Serial.h"
uint8_t RxData;
int main(void)
{

	OLED_Init ();
	Serial_Init ();
	

	while(1)
	{
	

	}
}