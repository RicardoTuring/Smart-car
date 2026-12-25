/*********************************************************************************************************************
* 文件名称          sccb.c
* 公司名称          中国海洋大学（培训工程）
* 代码风格          与工程既有驱动（Drive/ 目录）保持一致
* 版本信息          V1.0
* 编写作者          沧海一粟
* 编写日期          2026-09-14
* 修改记录
* 功能描述          SCCB 驱动：GPIO 模拟 SCCB 时序，实现摄像头寄存器的读写
*********************************************************************************************************************/

#include "sccb.h"

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     SCCB 初始化
// 参数说明     void
// 返回参数     void
// 使用示例     SCCB_Init();
// 备注信息     SIO_C / SIO_D 均配置为开漏输出；
//              总线空闲时两线都由外部上拉电阻保持高电平
//-------------------------------------------------------------------------------------------------------------------
void SCCB_Init (void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(SCCB_SIO_C_CLK, ENABLE);             // 使能 SCCB 引脚端口时钟
    RCC_AHB1PeriphClockCmd(SCCB_SIO_D_CLK, ENABLE);             // SIO_C 与 SIO_D 同端口，重复使能无副作用

    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;              // 普通输出模式
    GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;              // 开漏输出，只能拉低不能拉高
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;               // 内部上拉（外部仍需 4.7k 上拉）
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;           // 高速

    GPIO_InitStructure.GPIO_Pin = SCCB_SIO_C_PIN;               // 配置 SIO_C
    GPIO_Init(SCCB_SIO_C_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = SCCB_SIO_D_PIN;               // 配置 SIO_D
    GPIO_Init(SCCB_SIO_D_PORT, &GPIO_InitStructure);

    SCCB_SIO_C_HIGH();                                          // 总线置为空闲状态
    SCCB_SIO_D_HIGH();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     检测 SCCB 总线空闲电平
// 参数说明     void
// 返回参数     status_enum     STATUS_OK 表示两线都被拉高（空闲正常）；
//                              STATUS_ERROR 表示有线路为低（被拉死）
// 使用示例     if (STATUS_OK != SCCB_CheckIdle()) { /* 查上拉电阻与接线 */ }
// 备注信息     开漏输出无法主动拉高，因此这里把两个引脚临时切成"输入 + 上拉"来读真实电平：
//                - 正常情况：外部 4.7k 上拉（或至少内部上拉）把线拉高 -> 读到高
//                - 缺上拉且从机不驱动：靠内部上拉一般仍能读到高
//                - 接线短路到 GND、或从机把线拉死：读到低 -> 报错
//              检测完会把引脚恢复为开漏输出，不影响后续通信。
//-------------------------------------------------------------------------------------------------------------------
status_enum SCCB_CheckIdle (void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    uint8 sio_c_level;
    uint8 sio_d_level;

    // 切成输入 + 上拉，读真实电平
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_InitStructure.GPIO_Pin = SCCB_SIO_C_PIN;
    GPIO_Init(SCCB_SIO_C_PORT, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = SCCB_SIO_D_PIN;
    GPIO_Init(SCCB_SIO_D_PORT, &GPIO_InitStructure);

    DelayUs(SCCB_DELAY_US);                                     // 等电平稳定
    sio_c_level = (SCCB_SIO_C_PORT->IDR & SCCB_SIO_C_PIN) ? 1 : 0;
    sio_d_level = (SCCB_SIO_D_PORT->IDR & SCCB_SIO_D_PIN) ? 1 : 0;

    // 恢复为开漏输出并置空闲
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;

    GPIO_InitStructure.GPIO_Pin = SCCB_SIO_C_PIN;
    GPIO_Init(SCCB_SIO_C_PORT, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = SCCB_SIO_D_PIN;
    GPIO_Init(SCCB_SIO_D_PORT, &GPIO_InitStructure);

    SCCB_SIO_C_HIGH();
    SCCB_SIO_D_HIGH();

    if (sio_c_level && sio_d_level)
    {
        return STATUS_OK;                                       // 两线均高，空闲正常
    }

    return STATUS_ERROR;                                        // 有线路为低
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     产生 SCCB 起始条件
// 参数说明     void
// 返回参数     void
// 使用示例     SCCB_Start();
// 备注信息     起始条件：SIO_C 为高期间，SIO_D 由高变低
//-------------------------------------------------------------------------------------------------------------------
void SCCB_Start (void)
{
    SCCB_SIO_D_HIGH();                                          // 先保证数据线为高
    SCCB_SIO_C_HIGH();                                          // 时钟线拉高
    DelayUs(SCCB_DELAY_US);

    SCCB_SIO_D_LOW();                                           // 时钟线为高时，数据线由高变低 -> 起始条件
    DelayUs(SCCB_DELAY_US);

    SCCB_SIO_C_LOW();                                           // 时钟线拉低，准备传输数据
    DelayUs(SCCB_DELAY_US);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     产生 SCCB 停止条件
// 参数说明     void
// 返回参数     void
// 使用示例     SCCB_Stop();
// 备注信息     停止条件：SIO_C 为高期间，SIO_D 由低变高
//-------------------------------------------------------------------------------------------------------------------
void SCCB_Stop (void)
{
    SCCB_SIO_D_LOW();                                           // 先保证数据线为低
    SCCB_SIO_C_HIGH();                                          // 时钟线拉高
    DelayUs(SCCB_DELAY_US);

    SCCB_SIO_D_HIGH();                                          // 时钟线为高时，数据线由低变高 -> 停止条件
    DelayUs(SCCB_DELAY_US);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     SCCB 写一个字节
// 参数说明     data            待写入的字节
// 返回参数     uint8           应答位：0 = 从机应答，1 = 从机未应答
// 使用示例     SCCB_WriteByte(0x42);
// 备注信息     数据在 SIO_C 低电平期间变化，在 SIO_C 高电平期间被从机采样（MSB 先行）
//-------------------------------------------------------------------------------------------------------------------
uint8 SCCB_WriteByte (uint8 data)
{
    uint8 i;
    uint8 ack;

    for (i = 0; i < 8; i++)
    {
        SCCB_SIO_C_LOW();                                       // 时钟线拉低，允许数据线变化
        DelayUs(SCCB_DELAY_US);

        if (data & 0x80)                                        // 先发最高位
        {
            SCCB_SIO_D_HIGH();
        }
        else
        {
            SCCB_SIO_D_LOW();
        }
        data <<= 1;
        DelayUs(SCCB_DELAY_US);

        SCCB_SIO_C_HIGH();                                      // 时钟线拉高，从机采样数据
        DelayUs(SCCB_DELAY_US);
    }

    SCCB_SIO_C_LOW();                                           // 第 9 个时钟：读取从机应答
    DelayUs(SCCB_DELAY_US);
    SCCB_SIO_D_HIGH();                                          // 主机释放数据线，交由从机驱动
    DelayUs(SCCB_DELAY_US);

    SCCB_SIO_C_HIGH();
    DelayUs(SCCB_DELAY_US);
    ack = SCCB_SIO_D_READ();                                    // 读取应答位：0 表示从机拉低应答
    DelayUs(SCCB_DELAY_US);

    SCCB_SIO_C_LOW();
    DelayUs(SCCB_DELAY_US);

    return ack;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     SCCB 读一个字节
// 参数说明     ack             主机应答控制：1 = 发送应答（继续读），0 = 发送非应答（结束读）
// 返回参数     uint8           读到的字节
// 使用示例     data = SCCB_ReadByte(0);
// 备注信息     读数据前主机需先释放 SIO_D，由从机驱动数据线
//-------------------------------------------------------------------------------------------------------------------
uint8 SCCB_ReadByte (uint8 ack)
{
    uint8 i;
    uint8 data = 0;

    SCCB_SIO_D_HIGH();                                          // 主机释放数据线，切换为输入
    DelayUs(SCCB_DELAY_US);

    for (i = 0; i < 8; i++)
    {
        data <<= 1;                                             // 先收最高位

        SCCB_SIO_C_HIGH();                                      // 时钟线拉高，数据有效
        DelayUs(SCCB_DELAY_US);
        data |= SCCB_SIO_D_READ();                              // 采样数据线
        DelayUs(SCCB_DELAY_US);

        SCCB_SIO_C_LOW();                                       // 时钟线拉低
        DelayUs(SCCB_DELAY_US);
    }

    if (ack)                                                    // 第 9 个时钟：主机发送应答
    {
        SCCB_SIO_D_LOW();                                       // 拉低表示应答
    }
    else
    {
        SCCB_SIO_D_HIGH();                                      // 保持高表示非应答
    }
    DelayUs(SCCB_DELAY_US);

    SCCB_SIO_C_HIGH();
    DelayUs(SCCB_DELAY_US);
    SCCB_SIO_C_LOW();
    DelayUs(SCCB_DELAY_US);

    SCCB_SIO_D_HIGH();                                          // 释放数据线

    return data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     写摄像头寄存器
// 参数说明     device_addr     SCCB 从机地址（OV7670 写地址为 0x42）
// 参数说明     reg_addr        寄存器地址
// 参数说明     data            待写入的数据
// 返回参数     status_enum     STATUS_OK 表示成功，STATUS_ERROR 表示从机未应答
// 使用示例     SCCB_WriteReg(OV7670_DEV_ADDR, 0x12, 0x80);
// 备注信息     SCCB 写时序：起始 + 设备地址(写) + 寄存器地址 + 数据 + 停止
//              注意 SCCB 规定写时序在停止条件前还有一个"不关心"的第九位，
//              由 SCCB_Stop() 的时序自然满足，无需额外发送
//-------------------------------------------------------------------------------------------------------------------
status_enum SCCB_WriteReg (uint8 device_addr, uint8 reg_addr, uint8 data)
{
    SCCB_Start();

    if (SCCB_WriteByte(device_addr & 0xFE))                     // 设备地址 + 写方向位
    {
        SCCB_Stop();
        return STATUS_ERROR;
    }

    if (SCCB_WriteByte(reg_addr))                               // 寄存器地址
    {
        SCCB_Stop();
        return STATUS_ERROR;
    }

    if (SCCB_WriteByte(data))                                   // 寄存器数据
    {
        SCCB_Stop();
        return STATUS_ERROR;
    }

    SCCB_Stop();

    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读摄像头寄存器
// 参数说明     device_addr     SCCB 从机地址（OV7670 写地址为 0x42）
// 参数说明     reg_addr        寄存器地址
// 参数说明     data            读回的数据缓存指针
// 返回参数     status_enum     STATUS_OK 表示成功，STATUS_ERROR 表示从机未应答
// 使用示例     SCCB_ReadReg(OV7670_DEV_ADDR, 0x0A, &pid);
// 备注信息     SCCB 读时序为"两阶段"：先写寄存器地址（写阶段），
//              再以读地址重新起始并读回数据（读阶段），中间用停止条件隔开
//-------------------------------------------------------------------------------------------------------------------
status_enum SCCB_ReadReg (uint8 device_addr, uint8 reg_addr, uint8 *data)
{
    if (NULL == data)
    {
        return STATUS_PARAM;
    }

    SCCB_Start();                                               // ---- 写阶段：发送寄存器地址 ----
    if (SCCB_WriteByte(device_addr & 0xFE))                     // 设备地址 + 写方向位
    {
        SCCB_Stop();
        return STATUS_ERROR;
    }
    if (SCCB_WriteByte(reg_addr))                               // 寄存器地址
    {
        SCCB_Stop();
        return STATUS_ERROR;
    }
    SCCB_Stop();

    SCCB_Start();                                               // ---- 读阶段：读回寄存器数据 ----
    if (SCCB_WriteByte(device_addr | 0x01))                     // 设备地址 + 读方向位
    {
        SCCB_Stop();
        return STATUS_ERROR;
    }

    *data = SCCB_ReadByte(0);                                   // 读一个字节后发送非应答，结束读取
    SCCB_Stop();

    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     写摄像头寄存器（16 位寄存器地址）
// 参数说明     device_addr     SCCB 从机地址（OV5640 写地址为 0x78）
// 参数说明     reg_addr        寄存器地址（16 位，先发高字节再发低字节）
// 参数说明     data            待写入的数据
// 返回参数     status_enum     STATUS_OK 表示成功，STATUS_ERROR 表示从机未应答
// 使用示例     SCCB_WriteReg16(OV5640_DEV_ADDR, 0x3008, 0x82);
// 备注信息     与 SCCB_WriteReg() 的区别只在寄存器地址占两个字节（OV5640 等新器件），
//              时序仍是：起始 + 设备地址(写) + 地址高字节 + 地址低字节 + 数据 + 停止
//-------------------------------------------------------------------------------------------------------------------
status_enum SCCB_WriteReg16 (uint8 device_addr, uint16 reg_addr, uint8 data)
{
    SCCB_Start();

    if (SCCB_WriteByte(device_addr & 0xFE))                     // 设备地址 + 写方向位
    {
        SCCB_Stop();
        return STATUS_ERROR;
    }

    if (SCCB_WriteByte((uint8)(reg_addr >> 8)))                 // 寄存器地址高字节
    {
        SCCB_Stop();
        return STATUS_ERROR;
    }

    if (SCCB_WriteByte((uint8)(reg_addr & 0xFF)))               // 寄存器地址低字节
    {
        SCCB_Stop();
        return STATUS_ERROR;
    }

    if (SCCB_WriteByte(data))                                   // 寄存器数据
    {
        SCCB_Stop();
        return STATUS_ERROR;
    }

    SCCB_Stop();

    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读摄像头寄存器（16 位寄存器地址）
// 参数说明     device_addr     SCCB 从机地址（OV5640 写地址为 0x78）
// 参数说明     reg_addr        寄存器地址（16 位，先发高字节再发低字节）
// 参数说明     data            读回的数据缓存指针
// 返回参数     status_enum     STATUS_OK 表示成功，STATUS_ERROR 表示从机未应答
// 使用示例     SCCB_ReadReg16(OV5640_DEV_ADDR, 0x300A, &pidh);
// 备注信息     两阶段读时序与 SCCB_ReadReg() 一致，只是写阶段要发两个地址字节
//-------------------------------------------------------------------------------------------------------------------
status_enum SCCB_ReadReg16 (uint8 device_addr, uint16 reg_addr, uint8 *data)
{
    if (NULL == data)
    {
        return STATUS_PARAM;
    }

    SCCB_Start();                                               // ---- 写阶段：发送寄存器地址 ----
    if (SCCB_WriteByte(device_addr & 0xFE))                     // 设备地址 + 写方向位
    {
        SCCB_Stop();
        return STATUS_ERROR;
    }
    if (SCCB_WriteByte((uint8)(reg_addr >> 8)))                 // 寄存器地址高字节
    {
        SCCB_Stop();
        return STATUS_ERROR;
    }
    if (SCCB_WriteByte((uint8)(reg_addr & 0xFF)))               // 寄存器地址低字节
    {
        SCCB_Stop();
        return STATUS_ERROR;
    }
    SCCB_Stop();

    SCCB_Start();                                               // ---- 读阶段：读回寄存器数据 ----
    if (SCCB_WriteByte(device_addr | 0x01))                     // 设备地址 + 读方向位
    {
        SCCB_Stop();
        return STATUS_ERROR;
    }

    *data = SCCB_ReadByte(0);                                   // 读一个字节后发送非应答，结束读取
    SCCB_Stop();

    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     检测 SCCB 设备是否在线
// 参数说明     device_addr     SCCB 从机地址（OV7670 写地址为 0x42）
// 返回参数     status_enum     STATUS_OK 表示设备在线，STATUS_ERROR 表示无应答
// 使用示例     SCCB_CheckDevice(OV7670_DEV_ADDR);
// 备注信息     1. 只发送设备地址并检查应答位，不进行任何寄存器读写
//              2. 地址无应答时【慢速重试】若干次。原因：上拉偏弱（例如只有 MCU 内部
//                 40k 上拉、没接外部 4.7k）时，SCCB 边沿很缓，快速连续握手容易失败，
//                 放慢并重试往往就能应答上。重试都失败才认定器件不在线。
//-------------------------------------------------------------------------------------------------------------------
status_enum SCCB_CheckDevice (uint8 device_addr)
{
    uint8 i;
    uint8 ack;

    for (i = 0; i < SCCB_ACK_RETRY; i++)
    {
        SCCB_Start();
        ack = SCCB_WriteByte(device_addr & 0xFE);               // 设备地址 + 写方向位
        SCCB_Stop();

        if (0 == ack)                                           // 0 = 从机应答
        {
            return STATUS_OK;
        }

        // 失败后拉长两次握手之间的间隔，给弱上拉的线路足够时间恢复高电平
        DelayUs(SCCB_DELAY_US * 20);
    }

    return STATUS_ERROR;                                        // 重试仍在无应答
}
