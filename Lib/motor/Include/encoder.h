#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f4xx.h"
#include "common_typedef.h"

/*********************************************************************************************************************
*                                              硬件资源（依据考核原理图 + 网表1.tel）
*
*   左编码器（ENC_1）  A -> PA0   定时器 TIM5_CH1
*                      B -> PA1   定时器 TIM5_CH2
*   右编码器（ENC_2）  A -> PE9   定时器 TIM1_CH1
*                      B -> PE11  定时器 TIM1_CH2
*
*   网表对应关系：ENC_1_A = P1.81(PA0) / ENC_1_B = P1.80(PA1)
*                 ENC_2_A = P1.66(PE9) / ENC_2_B = P1.64(PE11)
*
*   两路都工作在定时器硬件编码器模式（TI12，A/B 双边沿计数），无需外部中断和软件查表。
*
*   N20 减速电机霍尔编码器：电机轴每圈 7 个脉冲，4 倍频后 28 计数/圈（电机轴）。
*********************************************************************************************************************/

/*--------------------------- 编码器编号 ---------------------------*/
typedef enum
{
    ENC_LEFT  = 0,          // 左编码器 TIM5 @ PA0/PA1
    ENC_RIGHT = 1,          // 右编码器 TIM1 @ PE9/PE11
} encoder_id_enum;

/*--------------------------- 测速周期 -----------------------------*/
#define ENC_SPEED_PERIOD_MS     100     // 两次测速之间的间隔(ms)，调用方需保证按此间隔调用

/*--------------------------- 接口函数 -----------------------------*/

void    Encoder_Init(void);                             // 初始化左右两路编码器（定时器编码器模式）
void    Encoder_Init5ms(void);                          // TIM6每5ms读取并清零，同时每100ms汇总
void    Encoder_Reset(encoder_id_enum id);              // 计数器清零
int32   Encoder_GetCount(encoder_id_enum id);           // 读当前累计计数（带符号，正/负代表方向）
int32   Encoder_GetDelta(encoder_id_enum id);           // 读最近一次更新的计数增量，5ms模式由中断更新
int32   Encoder_GetCount100ms(encoder_id_enum id);      // 读最近完成的100ms有符号计数和，保持到下次发布
int32   Encoder_GetPeriod(encoder_id_enum id);          // 读累计圈数，放大 1000 倍（1.000 = 转 1 圈）
int32   Encoder_GetSpeed(encoder_id_enum id);           // 读输出轴转速，放大 100 倍（单位 0.01 r/min）
void    Encoder_UpdateSpeedMs(uint32 period_ms);        // 按实际间隔(ms)测速；0不更新，单次计数变化须小于32768
void    Encoder_UpdateSpeed(void);                      // 刷新两路速度，按 ENC_SPEED_PERIOD_MS 周期调用

#endif
