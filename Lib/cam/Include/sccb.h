/*********************************************************************************************************************
* 文件名称          sccb.h
* 公司名称          中国海洋大学（培训工程）
* 代码风格          与工程既有驱动（Drive/ 目录）保持一致
* 版本信息          V1.0
* 编写作者          沧海一粟
* 编写日期          2026-09-14
* 修改记录
* 功能描述          SCCB 驱动头文件：GPIO 模拟 SCCB（兼容 I2C）时序，用于读写摄像头寄存器
* 硬件连接          SIO_C -> PD3（开漏输出）    SIO_D -> PD6（开漏输出）
*                   要求 SIO_C / SIO_D 均外接 4.7k 上拉到 3.3V，否则总线无法拉高
* 说明              OV7670 的 SCCB 在电气与时序上兼容 I2C，但只支持 7 位从机地址、
*                   不支持重复起始条件与多主仲裁，因此这里用普通 GPIO 模拟，
*                   不使用 STM32 硬件 I2C（硬件 I2C 无法直接产生 SCCB 要求的
*                   "写时序在停止条件前有一个不关心的第九位"这一时序）
*********************************************************************************************************************/

#ifndef _SCCB_H_
#define _SCCB_H_

#include "common_typedef.h"
#include "delay.h"

/*********************************************************************************************************************
*                                              配置宏定义
*********************************************************************************************************************/

#define SCCB_SIO_C_PIN              GPIO_Pin_3                  // SIO_C（串行时钟）引脚
#define SCCB_SIO_C_PORT             GPIOD                       // SIO_C 引脚所在端口
#define SCCB_SIO_C_CLK              RCC_AHB1Periph_GPIOD        // SIO_C 引脚端口时钟
#define SCCB_SIO_C_PinSource        GPIO_PinSource3             // SIO_C 引脚号（预留复用用）

#define SCCB_SIO_D_PIN              GPIO_Pin_6                  // SIO_D（串行数据）引脚
#define SCCB_SIO_D_PORT             GPIOD                       // SIO_D 引脚所在端口
#define SCCB_SIO_D_CLK              RCC_AHB1Periph_GPIOD        // SIO_D 引脚端口时钟
#define SCCB_SIO_D_PinSource        GPIO_PinSource6             // SIO_D 引脚号（预留复用用）

#define SCCB_DELAY_US               (10)                         // SCCB 半周期延时，单位：us

// 地址握手失败后的重试次数。
// 上拉偏弱时（只有内部 40k、没接外部 4.7k）SCCB 边沿很缓，
// 快速握手容易失败，多试几次往往能应答上
#define SCCB_ACK_RETRY              (8)
                                                                // 5us 半周期 -> 约 100kHz，正好是
                                                                // SCCB 规范建议的上限
                                                                // （曾用 2us/250kHz，在摄像头内部时钟
                                                                //   偏低时从机采样跟不上，表现为写到
                                                                //   一半突然无应答；放慢后稳定）
                                                                // 通信仍不稳定可继续加大到 10

/*********************************************************************************************************************
*                                              控制宏定义
* 说明  SCCB 引脚需要频繁翻转，直接用 BSRR 寄存器操作，效率高于库函数
*********************************************************************************************************************/

#define SCCB_SIO_C_HIGH()           (SCCB_SIO_C_PORT->BSRRL = SCCB_SIO_C_PIN)    // SIO_C 输出高电平
#define SCCB_SIO_C_LOW()            (SCCB_SIO_C_PORT->BSRRH = SCCB_SIO_C_PIN)    // SIO_C 输出低电平

#define SCCB_SIO_D_HIGH()           (SCCB_SIO_D_PORT->BSRRL = SCCB_SIO_D_PIN)    // SIO_D 输出高电平
#define SCCB_SIO_D_LOW()            (SCCB_SIO_D_PORT->BSRRH = SCCB_SIO_D_PIN)    // SIO_D 输出低电平

#define SCCB_SIO_D_READ()           ((SCCB_SIO_D_PORT->IDR & SCCB_SIO_D_PIN) ? 1 : 0)   // 读 SIO_D 电平

/*********************************************************************************************************************
*                                              函数声明
*********************************************************************************************************************/

void            SCCB_Init           (void);                                         // SCCB 初始化
status_enum     SCCB_CheckIdle      (void);                                         // 检测总线空闲电平（两线都应被上拉为高）
void            SCCB_Start          (void);                                         // 产生 SCCB 起始条件
void            SCCB_Stop           (void);                                         // 产生 SCCB 停止条件
uint8           SCCB_WriteByte      (uint8 data);                                   // SCCB 写一个字节，返回应答位（0=应答）
uint8           SCCB_ReadByte       (uint8 ack);                                    // SCCB 读一个字节，ack=1 发送应答

status_enum     SCCB_WriteReg       (uint8 device_addr, uint8 reg_addr, uint8 data);    // 写寄存器（8 位寄存器地址，OV7670）
status_enum     SCCB_ReadReg        (uint8 device_addr, uint8 reg_addr, uint8 *data);   // 读寄存器（8 位寄存器地址，OV7670）
status_enum     SCCB_WriteReg16     (uint8 device_addr, uint16 reg_addr, uint8 data);   // 写寄存器（16 位寄存器地址，OV5640）
status_enum     SCCB_ReadReg16      (uint8 device_addr, uint16 reg_addr, uint8 *data);  // 读寄存器（16 位寄存器地址，OV5640）
status_enum     SCCB_CheckDevice    (uint8 device_addr);                                // 检测设备是否在线

#endif /* _SCCB_H_ */
