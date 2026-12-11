/**
 * test_motor —— 固定车控程序：两轮前进 2s → 停 1s → 后退 2s → 停
 *
 * 平台：STM32F103RCT6 + TB6612（绿色 44×44）
 * 库  ：STM32 标准外设库
 *
 * 引脚：
 *   PA0  TIM2_CH1  PWMA（左轮调速）
 *   PA4 / PA5      AIN1 / AIN2（左轮方向）
 *   PA1  TIM2_CH2  PWMB（右轮调速）
 *   PB0 / PB1      BIN1 / BIN2（右轮方向）
 *   STBY           外部接 3.3V
 *
 * 方向真值：
 *   AIN1=1, AIN2=0 → 正转
 *   AIN1=0, AIN2=1 → 反转
 *   两者相同        → 停止/刹车
 */
#include "stm32f10x.h"

#define PWM_ARR   100      /* 0~100 对应 0~100% */
#define SPEED     50       /* 测试用占空比 */

static void delay_ms(uint32_t ms)
{
    while (ms--)
    {
        SysTick->LOAD = 72000UL - 1;
        SysTick->VAL  = 0;
        SysTick->CTRL = 5;
        while (!(SysTick->CTRL & (1UL << 16))) { }
    }
    SysTick->CTRL = 0;
}

/* ---------- 初始化 ---------- */
static void Motor_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef oc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    /* PA0/PA1 复用推挽，输出 PWM */
    gpio.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* PA4/PA5、PB0/PB1 普通推挽，方向控制 */
    gpio.GPIO_Pin  = GPIO_Pin_4 | GPIO_Pin_5;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_Init(GPIOB, &gpio);

    /* TIM2：72MHz / 72 / 100 = 10kHz */
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = PWM_ARR - 1;
    tb.TIM_Prescaler         = 72 - 1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM2, &tb);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_Pulse       = 0;

    TIM_OC1Init(TIM2, &oc);   /* CH1 → PA0 */
    TIM_OC2Init(TIM2, &oc);   /* CH2 → PA1 */

    TIM_Cmd(TIM2, ENABLE);

    /* 上电先停 */
    GPIO_ResetBits(GPIOA, GPIO_Pin_4 | GPIO_Pin_5);
    GPIO_ResetBits(GPIOB, GPIO_Pin_0 | GPIO_Pin_1);
    TIM_SetCompare1(TIM2, 0);
    TIM_SetCompare2(TIM2, 0);
}

/* speed: -100 ~ +100 */
static void Motor_SetLeft(int16_t speed)
{
    if (speed > 100)  speed = 100;
    if (speed < -100) speed = -100;

    if (speed > 0)
    {
        GPIO_SetBits(GPIOA, GPIO_Pin_4);
        GPIO_ResetBits(GPIOA, GPIO_Pin_5);
        TIM_SetCompare1(TIM2, (uint16_t)speed);
    }
    else if (speed < 0)
    {
        GPIO_ResetBits(GPIOA, GPIO_Pin_4);
        GPIO_SetBits(GPIOA, GPIO_Pin_5);
        TIM_SetCompare1(TIM2, (uint16_t)(-speed));
    }
    else
    {
        GPIO_ResetBits(GPIOA, GPIO_Pin_4 | GPIO_Pin_5);
        TIM_SetCompare1(TIM2, 0);
    }
}

static void Motor_SetRight(int16_t speed)
{
    if (speed > 100)  speed = 100;
    if (speed < -100) speed = -100;

    if (speed > 0)
    {
        GPIO_SetBits(GPIOB, GPIO_Pin_0);
        GPIO_ResetBits(GPIOB, GPIO_Pin_1);
        TIM_SetCompare2(TIM2, (uint16_t)speed);
    }
    else if (speed < 0)
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_0);
        GPIO_SetBits(GPIOB, GPIO_Pin_1);
        TIM_SetCompare2(TIM2, (uint16_t)(-speed));
    }
    else
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_0 | GPIO_Pin_1);
        TIM_SetCompare2(TIM2, 0);
    }
}

static void Car_Stop(void)
{
    Motor_SetLeft(0);
    Motor_SetRight(0);
}

int main(void)
{
    Motor_Init();
    delay_ms(500);

    while (1)
    {
        Motor_SetLeft(SPEED);       /* 前进 2s */
        Motor_SetRight(SPEED);
        delay_ms(2000);
        Car_Stop();
        delay_ms(1000);

        Motor_SetLeft(-SPEED);      /* 后退 2s */
        Motor_SetRight(-SPEED);
        delay_ms(2000);
        Car_Stop();
        delay_ms(1000);
    }
}
