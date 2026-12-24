/***
	***************************************************************************
	*	@file  	delay.c
	*	@brief   delay接口相关函数
   ***************************************************************************
   *  @description
	*
	*  SysTick定时器配置为1ms中断，实现毫秒延时
	* 	
	***************************************************************************
***/

#include "delay.h"

static __IO uint32_t TimingDelay;  //计数变量


//	函数：延时初始化
//	说明：配置 SysTick 为1ms中断，并启动定时器
//
void Delay_Init(void)
{
	SysTick_Config(SystemCoreClock / 1000);  //配置SysTick时钟为1ms中断
}

//	函数：计时函数
//	说明：在 SysTick 中断服务函数里被调用
//
void TimingDelay_Decrement(void)
{
	if (TimingDelay != 0)
	{ 
		TimingDelay--;
	}
}

//	函数：毫秒延时
// 参数：nTime - 延时时间，单位ms
//	说明：每次调用都会重新给TimingDelay赋值，实现 n 毫秒的延时，最大延时 4294967295 ms。	
//
void Delay_ms(uint32_t nTime)
{ 
	TimingDelay = nTime;

	while(TimingDelay != 0);
}

//	函数：微秒延时初始化
//	说明：使能 DWT 周期计数器。用 DWT 而非 SysTick，避免与已有 1ms 中断冲突
//
void Delay_us_Init(void)
{
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   // 使能跟踪调试单元
	if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
	{
		DWT->CYCCNT = 0U;                                // 仅首次启用时清零
	}
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;              // 启动周期计数器
}

//	函数：微秒延时
//	参数：nus - 延时时间，单位 us
//	说明：基于 CPU 周期计数，不占用中断。无符号减法自动处理 32 位溢出，
//	      最大延时 ≈ 2^32 / (SystemCoreClock/1e6) us（168MHz 下约 25.6s）
//
void Delay_us(uint32_t nus)
{
	uint32_t start = DWT->CYCCNT;
	uint32_t ticks = nus * (SystemCoreClock / 1000000);
	while ((DWT->CYCCNT - start) < ticks);
}


/*===================================================================================
 *  扩展接口：供摄像头（SCCB / OV7670）等驱动统一调用，实现与上述函数完全相同，
 *  仅统一命名风格，便于在驱动层只依赖一套延时接口。
 *
 *  使用前仍需先调用 Delay_Init() 与 Delay_us_Init()
 *  （或由 CAM_Init() 内部统一完成）。
 *===================================================================================*/

//	函数：毫秒级延时
//	参数：time_ms - 延时时间，单位 ms
//
void DelayMs(uint32_t time_ms)
{
	Delay_ms(time_ms);
}

//	函数：微秒级延时
//	参数：time_us - 延时时间，单位 us
//
void DelayUs(uint32_t time_us)
{
	Delay_us(time_us);
}
