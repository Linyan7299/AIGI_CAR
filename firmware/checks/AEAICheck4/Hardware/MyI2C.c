#include "stm32f10x.h"
#include "MyI2C.h"

/* 软件 I2C：SCL=PB10，SDA=PB11（MPU6050 专用，OLED 用 PB8/PB9） */
#define W_SCL(x)  GPIO_WriteBit(GPIOB, GPIO_Pin_10, (BitAction)(x))
#define W_SDA(x)  GPIO_WriteBit(GPIOB, GPIO_Pin_11, (BitAction)(x))

static void I2C_Delay(void)
{
    volatile uint32_t i = 20;
    while (i--) { }
}

void MyI2C_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    gpio.GPIO_Mode  = GPIO_Mode_Out_OD;
    gpio.GPIO_Pin   = GPIO_Pin_10 | GPIO_Pin_11;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    W_SCL(1);
    W_SDA(1);
}

void MyI2C_Start(void)
{
    W_SDA(1); W_SCL(1); I2C_Delay();
    W_SDA(0); I2C_Delay();
    W_SCL(0); I2C_Delay();
}

void MyI2C_Stop(void)
{
    W_SDA(0); I2C_Delay();
    W_SCL(1); I2C_Delay();
    W_SDA(1); I2C_Delay();
}

void MyI2C_SendByte(uint8_t Byte)
{
    uint8_t i;
    for (i = 0; i < 8; i++)
    {
        W_SDA((Byte & (0x80 >> i)) ? 1 : 0);
        I2C_Delay();
        W_SCL(1); I2C_Delay();
        W_SCL(0); I2C_Delay();
    }
}

uint8_t MyI2C_ReceiveByte(void)
{
    uint8_t i, byte = 0x00;
    W_SDA(1);
    for (i = 0; i < 8; i++)
    {
        W_SCL(1); I2C_Delay();
        if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_11)) byte |= (0x80 >> i);
        W_SCL(0); I2C_Delay();
    }
    return byte;
}

void MyI2C_SendAck(uint8_t AckBit)
{
    W_SDA(AckBit ? 0 : 1);
    I2C_Delay();
    W_SCL(1); I2C_Delay();
    W_SCL(0); I2C_Delay();
    W_SDA(1);
}

uint8_t MyI2C_ReceiveAck(void)
{
    uint8_t ack;
    W_SDA(1);
    I2C_Delay();
    W_SCL(1); I2C_Delay();
    ack = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_11);
    W_SCL(0); I2C_Delay();
    return ack;
}
