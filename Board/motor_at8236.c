#include "motor_at8236.h"
#include "stm32f4xx.h"
#include "control.h"
#include "car_config.h"

static uint32_t period3, period9;
static void setup_timer(TIM_TypeDef *tim, uint32_t clock, int channel34)
{
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef oc;
    uint32_t period = clock / 20000U;
    TIM_DeInit(tim);
    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler = 0;
    tb.TIM_Period = period - 1U;
    TIM_TimeBaseInit(tim, &tb);
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity = TIM_OCPolarity_High;
    oc.TIM_Pulse = period; /* 两个输入都为高电平时制动，上电采用此状态。 */
    if (channel34) {
        TIM_OC3Init(tim, &oc); TIM_OC4Init(tim, &oc);
        TIM_OC3PreloadConfig(tim, TIM_OCPreload_Enable);
        TIM_OC4PreloadConfig(tim, TIM_OCPreload_Enable);
        period3 = period;
    } else {
        TIM_OC1Init(tim, &oc); TIM_OC2Init(tim, &oc);
        TIM_OC1PreloadConfig(tim, TIM_OCPreload_Enable);
        TIM_OC2PreloadConfig(tim, TIM_OCPreload_Enable);
        period9 = period;
    }
    TIM_ARRPreloadConfig(tim, ENABLE);
    TIM_GenerateEvent(tim, TIM_EventSource_Update);
    TIM_Cmd(tim, ENABLE);
}
void Motor8236_Init(void)
{
    RCC_ClocksTypeDef clocks;
    GPIO_InitTypeDef gpio;
    uint32_t apb1_timer, apb2_timer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM9, ENABLE);
    RCC_GetClocksFreq(&clocks);
    apb1_timer = clocks.PCLK1_Frequency;
    apb2_timer = clocks.PCLK2_Frequency;
    if (RCC->CFGR & RCC_CFGR_PPRE1) apb1_timer *= 2U;
    if (RCC->CFGR & RCC_CFGR_PPRE2) apb2_timer *= 2U;
    setup_timer(TIM3, apb1_timer, 1);
    setup_timer(TIM9, apb2_timer, 0);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode = GPIO_Mode_AF; gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_UP; gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource0, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource1, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_TIM9);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_TIM9);
    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1; GPIO_Init(GPIOB, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_2 | GPIO_Pin_3; GPIO_Init(GPIOA, &gpio);
}
static void write_pair(TIM_TypeDef *tim, uint32_t period, float duty, int channel34)
{
    uint32_t a, b, inactive;
    /* 先把越界值或 NaN 置零，再应用本车的最大占空比。 */
    if (!(duty >= -1.0f && duty <= 1.0f)) duty = 0.0f;
    duty = Control_Clamp(duty, -CAR_DUTY_MAX, CAR_DUTY_MAX);
    inactive = (uint32_t)(period * (1.0f - (duty < 0.0f ? -duty : duty)));
    a = duty >= 0.0f ? period : inactive;
    b = duty >= 0.0f ? inactive : period;
    /* 两路比较值一起写入预装寄存器，到下一个 PWM 周期时同步生效。 */
    tim->CR1 |= TIM_CR1_UDIS;
    if (channel34) { tim->CCR3 = a; tim->CCR4 = b; }
    else { tim->CCR1 = a; tim->CCR2 = b; }
    tim->CR1 &= ~TIM_CR1_UDIS;
}
void Motor8236_Set(float ch1, float ch2)
{
    write_pair(TIM3, period3, ch1, 1);
    write_pair(TIM9, period9, ch2, 0);
}
