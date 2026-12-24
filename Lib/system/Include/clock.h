/*********************************************************************************************************************
* 文件名称          clock.h
* 功能描述          摄像头主时钟 XCLK：默认 PA8 / AF0 / MCO1，HSI 16MHz 持续输出
* 修改记录          2026-09-15 核对 RM0090：CFGR[9:8] 保留，没有 MCO1 输出使能位。
* 说明              1. MCO1 的源选择和分频由 RCC_MCO1Config() 配置；停止输出用 PA8 模拟输入。
*                   2. HSI 16MHz 配合 OV7670 PLL x6、CLKRC=1，可得到标称 30fps 的内部 24MHz。
*                      依据 OV7670 Implementation Guide 3.2.1，最终帧率须以 VSYNC 测量确认。
*                   3. 保留 DS 的 TIM1 对照分支，默认不启用，也不改变 TIM1 的占用规划。
*                      168MHz / 7 = 24MHz，CCR=3 的占空比是 3/7（42.86%），并非 50%。
*                      该参数不满足 OV7670 XCLK 45%~55% 规格，不能当作额定工作配置。
*********************************************************************************************************************/
#ifndef _CLOCK_H_
#define _CLOCK_H_

#include "common_typedef.h"

/*********************************************************************************************************************
*                                              配置宏定义
*********************************************************************************************************************/

// XCLK 产生方式
//   CLOCK_XCLK_MODE_TIM1 (0) —— 保留的 TIM1_CH1 实验分支，默认不启用
//   CLOCK_XCLK_MODE_MCO1 (1) —— 默认 PA8 = MCO1，HSI 16MHz 持续输出
#define CLOCK_XCLK_MODE_TIM1        (0)
#define CLOCK_XCLK_MODE_MCO1        (1)

#ifndef CLOCK_XCLK_MODE
#define CLOCK_XCLK_MODE             CLOCK_XCLK_MODE_MCO1
#endif

#if (CLOCK_XCLK_MODE == CLOCK_XCLK_MODE_TIM1)
  //--------------------------------------------------------- TIM1 方式：PA8 / AF1 / TIM1_CH1
  #define CLOCK_XCLK_PIN            GPIO_Pin_8
  #define CLOCK_XCLK_PORT           GPIOA
  #define CLOCK_XCLK_CLK            RCC_AHB1Periph_GPIOA
  #define CLOCK_XCLK_PinSource      GPIO_PinSource8
  #define CLOCK_XCLK_AF             GPIO_AF_TIM1

  // TIM1 时钟 168MHz 时：168/7 = 24MHz；CCR=3 的占空比为 42.86%
  #define CLOCK_XCLK_PWM_PSC        (0)
  #define CLOCK_XCLK_PWM_ARR        (6)
  #define CLOCK_XCLK_PWM_CCR        (3)
#elif (CLOCK_XCLK_MODE == CLOCK_XCLK_MODE_MCO1)
  //--------------------------------------------------------- MCO1 方式（默认）
  #define CLOCK_XCLK_PIN            GPIO_Pin_8
  #define CLOCK_XCLK_PORT           GPIOA
  #define CLOCK_XCLK_CLK            RCC_AHB1Periph_GPIOA
  #define CLOCK_XCLK_PinSource      GPIO_PinSource8
  #define CLOCK_XCLK_AF             GPIO_AF_MCO

  // 选择宏不带类型转换，便于在 #if 里比较
  #define CLOCK_XCLK_SRC_HSI        (0)
  #define CLOCK_XCLK_SRC_HSE        (1)
  #ifndef CLOCK_XCLK_SRC_SEL
  #define CLOCK_XCLK_SRC_SEL        CLOCK_XCLK_SRC_HSI
  #endif

  #if   (CLOCK_XCLK_SRC_SEL == CLOCK_XCLK_SRC_HSI)
    #define CLOCK_XCLK_SOURCE       RCC_MCO1Source_HSI          // 16MHz
  #elif (CLOCK_XCLK_SRC_SEL == CLOCK_XCLK_SRC_HSE)
    #define CLOCK_XCLK_SOURCE       RCC_MCO1Source_HSE          // 板载 HSE 8MHz，不适合作 OV7670 额定 XCLK
  #else
    #error Unsupported camera XCLK source
  #endif

  #define CLOCK_XCLK_DIV            RCC_MCO1Div_1
#else
  #error Unsupported camera XCLK mode
#endif

/*********************************************************************************************************************
*                                              函数声明
*********************************************************************************************************************/

status_enum     clock_xclk_init     (void);                     // 初始化 XCLK 输出
status_enum     clock_xclk_start    (void);                     // 启动 XCLK 输出
status_enum     clock_xclk_stop     (void);                     // 停止 XCLK 输出

#endif /* _CLOCK_H_ */
