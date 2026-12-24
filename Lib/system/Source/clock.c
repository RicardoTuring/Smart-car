/*********************************************************************************************************************
* 文件名称          clock.c
* 功能描述          摄像头 XCLK：默认 PA8 / AF0 / MCO1，硬件持续输出 HSI 16MHz
* 修改记录          2026-09-15 核对 MCO1 寄存器并按实际所选源等待 ready；保留 TIM1 对照接口。
* 说明              RM0090：CFGR[22:21] 选源、[26:24] 分频，CFGR[9:8] 必须保持复位值。
*                   MCO1 没有单独使能位；HSI 未就绪也没有自动切换到 HSE 的机制。
*                   停止输出仅把 PA8 切成模拟输入，不关闭可能被其它外设使用的振荡源。
*                   TIM1 分支默认不启用；其 24MHz / 42.86% PWM 参数保留用于实验对照。
*********************************************************************************************************************/
#include "clock.h"

/*********************************************************************************************************************
*                                              内部函数
*********************************************************************************************************************/

#if (CLOCK_XCLK_MODE == CLOCK_XCLK_MODE_TIM1)
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     TIM1_CH1 PWM 方式初始化（PA8，给 24MHz）
// 参数说明     void
// 返回参数     status_enum     STATUS_OK 成功
// 备注信息     1. PA8 = TIM1_CH1，复用 AF1（GPIO_AF_TIM1）
//              2. TIM1 挂 APB2(168MHz)：频率 = 168MHz / ((PSC+1)×(ARR+1))
//                 PSC=0、ARR=6 -> 24.0MHz；CCR=3 -> 42.86% 占空比（非额定 XCLK）
//              3. 高级定时器必须调 TIM_CtrlPWMOutputs(TIM1, ENABLE)
//-------------------------------------------------------------------------------------------------------------------
static status_enum clock_xclk_tim1_init (void)
{
    GPIO_InitTypeDef        GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef       TIM_OCInitStructure;

    //--------------------------------------------------------- 1. 引脚：PA8 -> TIM1_CH1 (AF1)
    RCC_AHB1PeriphClockCmd(CLOCK_XCLK_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = CLOCK_XCLK_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(CLOCK_XCLK_PORT, &GPIO_InitStructure);

    GPIO_PinAFConfig(CLOCK_XCLK_PORT, CLOCK_XCLK_PinSource, CLOCK_XCLK_AF);

    //--------------------------------------------------------- 2. 时基：TIM1 时钟 168MHz 时输出 24MHz、42.86% 占空比
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    TIM_TimeBaseStructure.TIM_Prescaler         = CLOCK_XCLK_PWM_PSC;
    TIM_TimeBaseStructure.TIM_Period            = CLOCK_XCLK_PWM_ARR;
    TIM_TimeBaseStructure.TIM_CounterMode       = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_ClockDivision     = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure);

    //--------------------------------------------------------- 3. 输出比较：PWM1 模式
    TIM_OCStructInit(&TIM_OCInitStructure);                     // 初始化包括互补输出在内的全部字段
    TIM_OCInitStructure.TIM_OCMode       = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState  = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse        = CLOCK_XCLK_PWM_CCR;
    TIM_OCInitStructure.TIM_OCPolarity   = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_OCNPolarity  = TIM_OCNPolarity_High;
    TIM_OCInitStructure.TIM_OCIdleState  = TIM_OCIdleState_Reset;
    TIM_OCInitStructure.TIM_OCNIdleState = TIM_OCNIdleState_Reset;
    TIM_OC1Init(TIM1, &TIM_OCInitStructure);

    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM1, ENABLE);

    //--------------------------------------------------------- 4. 启动
    TIM_Cmd(TIM1, ENABLE);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);                           // 高级定时器必须加这句

    return STATUS_OK;
}
#endif /* CLOCK_XCLK_MODE_TIM1 */

#if (CLOCK_XCLK_MODE == CLOCK_XCLK_MODE_MCO1)
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     MCO1 方式初始化（默认 HSI 16MHz / 1）
// 参数说明     void
// 返回参数     status_enum     STATUS_OK 成功；STATUS_TIMEOUT 所选时钟源未就绪
// 备注信息     RCC_MCO1Config() 仅配置源和分频；不修改 CFGR 的保留位或 MCO2。
//-------------------------------------------------------------------------------------------------------------------
static status_enum clock_xclk_mco1_init (void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    volatile uint32 wait = 0x40000;
    uint32 ready_mask;

    // 只启动所选择的振荡源；有界等待失败时不把 PA8 接到未就绪的时钟上。
#if (CLOCK_XCLK_SRC_SEL == CLOCK_XCLK_SRC_HSI)
    RCC->CR |= RCC_CR_HSION;
    ready_mask = RCC_CR_HSIRDY;
#elif (CLOCK_XCLK_SRC_SEL == CLOCK_XCLK_SRC_HSE)
    RCC->CR |= RCC_CR_HSEON;
    ready_mask = RCC_CR_HSERDY;
#else
    #error Unsupported camera XCLK source
#endif
    while ((RESET == (RCC->CR & ready_mask)) && (wait > 0))
    {
        wait--;
    }
    if (RESET == (RCC->CR & ready_mask))
    {
        return STATUS_TIMEOUT;
    }

    RCC_MCO1Config(CLOCK_XCLK_SOURCE, CLOCK_XCLK_DIV);
    RCC_AHB1PeriphClockCmd(CLOCK_XCLK_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = CLOCK_XCLK_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(CLOCK_XCLK_PORT, &GPIO_InitStructure);
    GPIO_PinAFConfig(CLOCK_XCLK_PORT, CLOCK_XCLK_PinSource, CLOCK_XCLK_AF);

    return STATUS_OK;
}
#endif /* CLOCK_XCLK_MODE_MCO1 */

/*********************************************************************************************************************
*                                              函数实现
*********************************************************************************************************************/

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     摄像头主时钟 XCLK 初始化
// 参数说明     void
// 返回参数     status_enum     STATUS_OK 成功；其它见各产生方式的说明
// 使用示例     clock_xclk_init();
// 备注信息     按 clock.h 的 CLOCK_XCLK_MODE 选择产生方式，默认 MCO1 输出 HSI 16MHz。
//              调用后 XCLK 持续硬件输出，不占 CPU
//-------------------------------------------------------------------------------------------------------------------
status_enum clock_xclk_init (void)
{
#if (CLOCK_XCLK_MODE == CLOCK_XCLK_MODE_TIM1)
    return clock_xclk_tim1_init();
#elif (CLOCK_XCLK_MODE == CLOCK_XCLK_MODE_MCO1)
    return clock_xclk_mco1_init();
#else
    #error "CLOCK_XCLK_MODE 配置无效"
#endif
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     启动 XCLK 输出
// 参数说明     void
// 返回参数     status_enum     STATUS_OK 成功
// 使用示例     clock_xclk_start();
// 备注信息     等同于重新初始化一遍，用于从 clock_xclk_stop() 恢复
//-------------------------------------------------------------------------------------------------------------------
status_enum clock_xclk_start (void)
{
    return clock_xclk_init();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     停止 XCLK 输出
// 参数说明     void
// 返回参数     status_enum     STATUS_OK 成功
// 使用示例     clock_xclk_stop();
// 备注信息     把 PA8 摘成模拟输入；仅 TIM1 模式额外关闭所占用的 PWM 输出
//-------------------------------------------------------------------------------------------------------------------
status_enum clock_xclk_stop (void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

#if (CLOCK_XCLK_MODE == CLOCK_XCLK_MODE_TIM1)
    TIM_CtrlPWMOutputs(TIM1, DISABLE);                          // 高级定时器先关输出
    TIM_Cmd(TIM1, DISABLE);
#endif

    RCC_AHB1PeriphClockCmd(CLOCK_XCLK_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin  = CLOCK_XCLK_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN;                // 模拟输入：与输出断开
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(CLOCK_XCLK_PORT, &GPIO_InitStructure);

    return STATUS_OK;
}
