#include "stm32f10x.h"
#include "Serial2.h"

/* 蓝牙串口：USART2，PA2=TX，PA3=RX */
#define RX_BUF_SIZE  256
#define TX_BUF_SIZE  256

static volatile uint8_t  s_rx[RX_BUF_SIZE];
static volatile uint16_t s_rx_head = 0;
static volatile uint16_t s_rx_tail = 0;

static volatile uint8_t  s_tx[TX_BUF_SIZE];
static volatile uint16_t s_tx_head = 0;
static volatile uint16_t s_tx_tail = 0;

static uint16_t TxFreeUnlocked(void)
{
    if (s_tx_head >= s_tx_tail)
        return (uint16_t)(TX_BUF_SIZE - (s_tx_head - s_tx_tail) - 1);
    return (uint16_t)(s_tx_tail - s_tx_head - 1);
}

void Serial2_Init(uint32_t baud)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    s_rx_head = s_rx_tail = 0;
    s_tx_head = s_tx_tail = 0;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_2;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin  = GPIO_Pin_3;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate            = baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART2, &usart);

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);

    nvic.NVIC_IRQChannel = USART2_IRQn;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 1;
    NVIC_Init(&nvic);

    USART_Cmd(USART2, ENABLE);
}

/*
 * 发送数据只进入环形缓冲区；实际的移位发送由 TXE 中断逐字节完成。
 * 对协议帧要求“整帧入队”，避免缓冲区只剩半个帧时产生截断包。
 */
uint16_t Serial2_TxFree(void)
{
    uint16_t free_bytes;

    USART_ITConfig(USART2, USART_IT_TXE, DISABLE);
    free_bytes = TxFreeUnlocked();
    if (s_tx_head != s_tx_tail)
        USART_ITConfig(USART2, USART_IT_TXE, ENABLE);
    return free_bytes;
}

uint8_t Serial2_SendFrame(const uint8_t *Frame, uint16_t Length)
{
    uint16_t i;
    uint16_t head;

    if (Length == 0 || Length >= TX_BUF_SIZE || Frame == 0)
        return 0;

    USART_ITConfig(USART2, USART_IT_TXE, DISABLE);

    if (TxFreeUnlocked() < Length)
    {
        if (s_tx_head != s_tx_tail)
            USART_ITConfig(USART2, USART_IT_TXE, ENABLE);
        return 0;
    }

    head = s_tx_head;
    for (i = 0; i < Length; i++)
    {
        s_tx[head] = Frame[i];
        head = (uint16_t)((head + 1) % TX_BUF_SIZE);
    }
    s_tx_head = head;

    USART_ITConfig(USART2, USART_IT_TXE, ENABLE);
    return 1;
}

void Serial2_SendByte(uint8_t Byte)
{
    (void)Serial2_SendFrame(&Byte, 1);
}

void Serial2_SendArray(const uint8_t *Array, uint16_t Length)
{
    uint16_t i;

    if (Array == 0 || Length == 0)
        return;

    for (i = 0; i < Length; i++)
        Serial2_SendByte(Array[i]);
}

void Serial2_SendString(const char *String)
{
    if (String == 0)
        return;

    while (*String)
    {
        Serial2_SendByte((uint8_t)*String);
        String++;
    }
}

int16_t Serial2_ReadByte(void)
{
    int16_t v = -1;

    if (s_rx_head != s_rx_tail)
    {
        v = s_rx[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1) % RX_BUF_SIZE);
    }
    return v;
}

void USART2_IRQHandler(void)
{
    /* 接收 */
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        uint8_t data = (uint8_t)USART_ReceiveData(USART2);
        uint16_t next = (uint16_t)((s_rx_head + 1) % RX_BUF_SIZE);
        if (next != s_rx_tail)
        {
            s_rx[s_rx_head] = data;
            s_rx_head = next;
        }
    }

    /* 溢出错误也读一次 DR，避免 RXNE 锁死 */
    if (USART_GetFlagStatus(USART2, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART2);
    }

    /* 发送：只发一个字节，然后让 TXE 在下一个字节空出后再次触发 */
    if (USART_GetITStatus(USART2, USART_IT_TXE) != RESET)
    {
        if (s_tx_head != s_tx_tail)
        {
            USART_SendData(USART2, s_tx[s_tx_tail]);
            s_tx_tail = (uint16_t)((s_tx_tail + 1) % TX_BUF_SIZE);
        }
        else
        {
            USART_ITConfig(USART2, USART_IT_TXE, DISABLE);
        }
    }
}
