#ifndef __DELAY_H
#define __DELAY_H

#include "stm32f4xx.h"

void Delay_Init(void);				//延时函数初始化
void TimingDelay_Decrement(void);  //SysTick中断中递减毫秒延时
void Delay_ms(uint32_t nTime);	//毫秒延时函数
void Delay_us_Init(void);
void Delay_us(uint32_t nus);

/*---------------------- 扩展接口（供摄像头等驱动统一调用） ------------------------*/
void DelayMs(uint32_t time_ms);	//毫秒级延时
void DelayUs(uint32_t time_us);	//微秒级延时

#endif //__DELAY_H

