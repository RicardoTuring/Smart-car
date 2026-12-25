#include "encoder.h"

/*********************************************************************************************************************
*                                              编码器驱动（N20 减速电机霍尔编码器）
*
*   计数原理：定时器编码器模式 TI12，A/B 两相双边沿计数，即 4 倍频。
*   电机轴每圈 7 个脉冲 -> 4 x 7 = 28 计数/圈（电机轴）。
*   输出轴（减速后）每圈计数 = 28 x 减速比。
*
*   方向约定：A 相超前 B 相时计数增加，反之减小（正负号即为转向）。
*   掉电前请勿依赖计数初值，上电后建议调用 Encoder_Reset() 对齐零点。
*********************************************************************************************************************/

/*--------------------------- 参数配置 -----------------------------*/

#define ENC_PULSE_PER_MOTOR_REV     7       // 编码器盘每圈脉冲数（N20 磁编码器常见为 7）
#define ENC_GEAR_RATIO              10      // 减速比（按实际电机型号修改，如 1:10 填 10）
#define ENC_QUAD_MULT               4       // 四倍频系数

// 输出轴转一圈的计数：7 x 4 x 10 = 280
#define ENC_COUNT_PER_OUTPUT_REV    (ENC_PULSE_PER_MOTOR_REV * ENC_QUAD_MULT * ENC_GEAR_RATIO)

/*--------------------------- 内部状态 -----------------------------*/

typedef struct
{
    TIM_TypeDef *TIMx;          // 对应定时器
    int32        count;         // 最近一次读到的累计计数
    int32        last_count;    // 上一个测速周期的累计计数
    volatile int32 delta;      // 最近一次采样的计数增量（带符号）
    int32        speed;         // 输出轴转速 x100（单位 0.01 r/min）
    int32        sample_sum;
    volatile int32 count_100ms;
} encoder_t;

static encoder_t s_enc[2] =
{
    { TIM5, 0, 0, 0, 0, 0, 0 },       // ENC_LEFT
    { TIM1, 0, 0, 0, 0, 0, 0 },       // ENC_RIGHT
};

static uint8 s_sample_count;

/*--------------------------- 内部函数 -----------------------------*/

// 一次性读出当前计数；16 位计数器（TIM1）用两次读取消除翻转窗口
static int32 Encoder_ReadCounter(encoder_t *enc)
{
    if (enc->TIMx->CR1 & TIM_CR1_CEN)
    {
        uint32 cnt1 = enc->TIMx->CNT;
        uint32 cnt2 = enc->TIMx->CNT;
        if (cnt1 != cnt2)                       // 读期间发生了变化，取第二次更稳
        {
            return (int32)(int16)cnt2;
        }
        return (int32)(int16)cnt1;
    }
    return 0;
}

static void Encoder_GpioInit(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOE, ENABLE);

    // 左编码器 A/B：PA0 / PA1 -> TIM5_CH1 / CH2
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;       // 编码器板 3.3~5V 供电，内部上拉增强抗扰
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_TIM5);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_TIM5);

    // 右编码器 A/B：PE9 / PE11 -> TIM1_CH1 / CH2
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9 | GPIO_Pin_11;
    GPIO_Init(GPIOE, &GPIO_InitStructure);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource9,  GPIO_AF_TIM1);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource11, GPIO_AF_TIM1);
}

// 通用定时器（TIM2~TIM5）编码器模式配置
static void Encoder_TimInit(TIM_TypeDef *TIMx)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_ICInitTypeDef       TIM_ICInitStructure;

    TIM_TimeBaseStructure.TIM_Prescaler         = 0;    // 不分频，保留最高分辨率
    TIM_TimeBaseStructure.TIM_CounterMode       = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_Period            = 0xFFFF;
    TIM_TimeBaseStructure.TIM_ClockDivision     = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIMx, &TIM_TimeBaseStructure);

    TIM_EncoderInterfaceConfig(TIMx, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

    // 输入滤波，抑制电机换向火花带来的毛刺
    TIM_ICInitStructure.TIM_Channel     = TIM_Channel_1;
    TIM_ICInitStructure.TIM_ICPolarity  = TIM_ICPolarity_Rising;
    TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;
    TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    TIM_ICInitStructure.TIM_ICFilter    = 6;
    TIM_ICInit(TIMx, &TIM_ICInitStructure);

    TIM_ICInitStructure.TIM_Channel     = TIM_Channel_2;
    TIM_ICInit(TIMx, &TIM_ICInitStructure);

    TIM_SetCounter(TIMx, 0);
    TIM_Cmd(TIMx, ENABLE);
}

/*--------------------------- 接口实现 -----------------------------*/

/***
 * @brief  初始化左右两路编码器
 * @note   TIM5 挂在 APB1（84MHz），TIM1 挂在 APB2（168MHz），
 *         编码器模式只用计数功能，不需要额外开时钟分频。
 */
void Encoder_Init(void)
{
    Encoder_GpioInit();

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE);    // 左编码器
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);    // 右编码器

    Encoder_TimInit(TIM5);      // ENC_LEFT  @ PA0 / PA1
    Encoder_TimInit(TIM1);      // ENC_RIGHT @ PE9 / PE11

    // TIM1 是高级定时器，编码器模式仍需打开主输出（部分批次不打开会不计数）
    TIM_CtrlPWMOutputs(TIM1, ENABLE);

    Encoder_Reset(ENC_LEFT);
    Encoder_Reset(ENC_RIGHT);
    Encoder_UpdateSpeed();      // 建立测速基准
}

void Encoder_Init5ms(void)
{
    RCC_ClocksTypeDef clocks;
    TIM_TimeBaseInitTypeDef time_base;
    NVIC_InitTypeDef nvic;
    uint32 timer_clock;

    Encoder_Init();
    RCC_GetClocksFreq(&clocks);
    timer_clock = clocks.PCLK1_Frequency;
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0U)
    {
        timer_clock *= 2U;
    }

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE);
    TIM_TimeBaseStructInit(&time_base);
    time_base.TIM_Prescaler = (uint16)(timer_clock / 10000U - 1U);
    time_base.TIM_Period = 50U - 1U;
    TIM_TimeBaseInit(TIM6, &time_base);
    TIM_SetCounter(TIM6, 0);
    TIM_ClearITPendingBit(TIM6, TIM_IT_Update);

    nvic.NVIC_IRQChannel = TIM6_DAC_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    s_sample_count = 0U;
    Encoder_Reset(ENC_LEFT);
    Encoder_Reset(ENC_RIGHT);
    TIM_ITConfig(TIM6, TIM_IT_Update, ENABLE);
    TIM_Cmd(TIM6, ENABLE);
}

void TIM6_DAC_IRQHandler(void)
{
    uint8 i;

    if (TIM_GetITStatus(TIM6, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
        for (i = 0; i < 2U; i++)
        {
            s_enc[i].delta = Encoder_ReadCounter(&s_enc[i]);
            TIM_SetCounter(s_enc[i].TIMx, 0);
            s_enc[i].sample_sum += s_enc[i].delta;
        }

        if (++s_sample_count == 20U)
        {
            for (i = 0; i < 2U; i++)
            {
                s_enc[i].count_100ms = s_enc[i].sample_sum;
                s_enc[i].sample_sum = 0;
            }
            s_sample_count = 0U;
        }
    }
}

/***
 * @brief  计数器清零（同时清除测速历史，避免下一次测速出现巨大跳变）
 */
void Encoder_Reset(encoder_id_enum id)
{
    encoder_t *enc = &s_enc[id];

    TIM_SetCounter(enc->TIMx, 0);

    enc->count      = 0;
    enc->last_count = 0;
    enc->delta      = 0;
    enc->speed      = 0;
    enc->sample_sum = 0;
    enc->count_100ms = 0;
}

/***
 * @brief  读当前累计计数（带符号，正负表示转向）
 */
int32 Encoder_GetCount(encoder_id_enum id)
{
    encoder_t *enc = &s_enc[id];

    enc->count = Encoder_ReadCounter(enc);
    return enc->count;
}

/***
 * @brief  读最近一次更新的计数增量，5ms模式由TIM6中断更新
 */
int32 Encoder_GetDelta(encoder_id_enum id)
{
    return s_enc[id].delta;
}

int32 Encoder_GetCount100ms(encoder_id_enum id)
{
    return s_enc[id].count_100ms;
}

/***
 * @brief  读累计圈数，放大 1000 倍（返回值 1500 表示正转 1.5 圈）
 */
int32 Encoder_GetPeriod(encoder_id_enum id)
{
    return (int32)(((int64)Encoder_GetCount(id) * 1000) / ENC_COUNT_PER_OUTPUT_REV);
}

/***
 * @brief  读输出轴转速，放大 100 倍（返回值 1200 表示 12.00 r/min）
 * @note   必须先按周期调用 Encoder_UpdateSpeed()，否则返回上一次结果
 */
int32 Encoder_GetSpeed(encoder_id_enum id)
{
    return s_enc[id].speed;
}

/***
 * @brief  刷新两路速度
 * @note   period_ms 为距上次更新的实际间隔；0不消费计数。
 *         固定周期任务可传固定周期；有阻塞的主循环应传实际经过时间。
 *         旧 Encoder_UpdateSpeed() 包装固定100ms，调用方需保证周期准确。
 */
void Encoder_UpdateSpeedMs(uint32 period_ms)
{
    uint8 i;

    if (period_ms == 0U) { return; }
    for (i = 0; i < 2; i++)
    {
        encoder_t *enc = &s_enc[i];

        enc->count = Encoder_ReadCounter(enc);
        // 两路 ARR 都为 0xFFFF；按16位模差分消除正/反向回绕。
        // 每个采样间隔的实际变化必须小于32768计数，超出无法判别方向。
        enc->delta = (int32)(int16)(uint16)((uint16)enc->count - (uint16)enc->last_count);
        enc->last_count = enc->count;

        // 计数/周期 -> 输出轴 rpm x100：delta x 6000000 / (周期ms x 每圈计数)
        enc->speed = (int32)(((int64)enc->delta * 6000000) /
                             ((int64)period_ms * ENC_COUNT_PER_OUTPUT_REV));
    }
}

// 兼容旧的100ms调用入口；新闭环由调用方提供实际采样周期。
void Encoder_UpdateSpeed(void)
{
    Encoder_UpdateSpeedMs(ENC_SPEED_PERIOD_MS);
}
