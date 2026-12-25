/*********************************************************************************************************************
* 文件名称          bmi160.c
* 公司名称          中国海洋大学（培训工程）
* 作者             沧海一粟
* 编写日期          2026-09-19
* 功能描述          BMI160 六轴 IMU 的 SPI2 驱动实现
* 说明              硬件依据、SPI 时序取舍、与 BMI270 的寄存器差异速查，都写在 bmi160.h，本文件只标实现要点。
*                   寄存器地址与上电顺序逐条对照过 Bosch 官方 BMI160_SensorAPI（bmi160_defs.h / bmi160.c）。
*********************************************************************************************************************/
#include "bmi160.h"
#include "delay.h"

/*--------------------------- 换算表 -----------------------------*/

/***
 * 统一用"物理量 = 原始码 x num / den"的定点式子，不用浮点，也不用移位：
 *   加速度  mg   = raw x 125   / den，den = 4096 / 量程g      （±2g 时 den=2048）
 *   陀螺    mdps = raw x 15625 / den，den = 512000 / 量程dps  （±2000 时 den=256）
 * 分子取 125 / 15625 而不是 1000/32768，是为了先把分数约到最简，
 * 保证最大码值 32767 乘分子仍落在 int32 里（32767 x 15625 = 5.12e8 < 2.1e9）。
 *
 * 换算系数与 BMI270 完全一样（都是 16 位输出、同样的灵敏度表），差别只在量程寄存器的编码。
 *
 * 自检：水平静止时 Z 轴 raw 应约等于 8192（±4g 档），换算后约 1000 mg。
 */
typedef struct
{
    int32 num;
    int32 den;
} bmi160_scale_struct;

static const bmi160_scale_struct s_acc_scale[4] =
{
    { 125, 2048 },       /* ±2g  ，16384 LSB/g */
    { 125, 1024 },       /* ±4g  ， 8192 LSB/g */
    { 125,  512 },       /* ±8g  ， 4096 LSB/g */
    { 125,  256 }        /* ±16g ， 2048 LSB/g */
};

static const bmi160_scale_struct s_gyr_scale[5] =
{
    { 15625,  256 },     /* ±2000dps，16.4  LSB/dps */
    { 15625,  512 },     /* ±1000dps，32.8  LSB/dps */
    { 15625, 1024 },     /* ±500dps ，65.6  LSB/dps */
    { 15625, 2048 },     /* ±250dps ，131.2 LSB/dps */
    { 15625, 4096 }      /* ±125dps ，262.4 LSB/dps */
};

/* 当前量程。Init 之前先取头文件里的默认值，SetXxxRange 会同步更新它，
   这样换算永远跟着寄存器实际值走，不会出现"改了量程忘了改换算"。 */
static bmi160_acc_range_enum s_acc_range = BMI160_ACC_RANGE_DEF;
static bmi160_gyr_range_enum s_gyr_range = BMI160_GYR_RANGE_DEF;

/***
 * ACC_RANGE 的编码是不连续的 0x03/0x05/0x08/0x0C，不能像 BMI270 那样直接
 * 拿寄存器值当下标（0x03 会越界），先折算成 0~3 的换算表下标。
 */
static uint8 Bmi160_AccScaleIndex(bmi160_acc_range_enum range)
{
    switch (range)
    {
        case BMI160_ACC_2G:   return 0;
        case BMI160_ACC_4G:   return 1;
        case BMI160_ACC_8G:   return 2;
        case BMI160_ACC_16G:  return 3;
        default:              return 1;    /* 理论上走不到：SetAccRange 有白名单校验 */
    }
}

/*--------------------------- 片选与时序 -----------------------------*/

/***
 * CS 拉低后到第一个 SCK 沿之间手册要求 >= 160ns。
 * GPIO 写 BSRR 到 SPI 写 DR 之间只有几条指令，168MHz 下可能不够，
 * 所以这里插一个固定空转循环。40 次 volatile 循环在 -O1 下约 0.3us，留了一倍余量。
 */
static void Bmi160_CsLow(void)
{
    volatile uint32 i;

    GPIO_ResetBits(BMI160_CS_PORT, BMI160_CS_PIN);
    for (i = 0; i < 40U; i++)
    {
        __NOP();
    }
}

static void Bmi160_CsHigh(void)
{
    GPIO_SetBits(BMI160_CS_PORT, BMI160_CS_PIN);
}

/*--------------------------- SPI 原语 -----------------------------*/

/***
 * @brief  全双工搬运 len 个字节：tx 为空就发 0xFF，rx 为空就丢掉收到的数据
 * @note   读写都走这一个函数，SPI 的"读"本质上是"边发边收"，发 0xFF 只是为了把时钟要够。
 */
static status_enum Bmi160_Transfer(const uint8 *tx, uint8 *rx, uint16 len)
{
    uint16 i;
    uint32 guard;

    for (i = 0; i < len; i++)
    {
        guard = 0;
        while (RESET == SPI_I2S_GetFlagStatus(BMI160_SPIx, SPI_I2S_FLAG_TXE))
        {
            if (++guard >= BMI160_SPI_WAIT_LIMIT)
            {
                return STATUS_TIMEOUT;
            }
        }
        SPI_I2S_SendData(BMI160_SPIx, (NULL != tx) ? tx[i] : 0xFF);

        guard = 0;
        while (RESET == SPI_I2S_GetFlagStatus(BMI160_SPIx, SPI_I2S_FLAG_RXNE))
        {
            if (++guard >= BMI160_SPI_WAIT_LIMIT)
            {
                return STATUS_TIMEOUT;
            }
        }
        if (NULL != rx)
        {
            rx[i] = (uint8)SPI_I2S_ReceiveData(BMI160_SPIx);
        }
        else
        {
            (void)SPI_I2S_ReceiveData(BMI160_SPIx);
        }
    }
    return STATUS_OK;
}

/***
 * @brief  逐寄存器写入：挂起模式不支持突发写，每次写入后等待 1ms
 */
static status_enum Bmi160_WriteReg(uint8 reg, const uint8 *data, uint16 len)
{
    status_enum result;
    uint16 i;

    for (i = 0; i < len; i++)
    {
        uint8 cmd = (uint8)((reg + i) & 0x7FU);

        Bmi160_CsLow();
        result = Bmi160_Transfer(&cmd, NULL, 1);
        if (STATUS_OK == result)
        {
            result = Bmi160_Transfer(&data[i], NULL, 1);
        }
        Bmi160_CsHigh();
        if (STATUS_OK != result)
        {
            return result;
        }
        Delay_ms(1U);
    }
    return STATUS_OK;
}

static status_enum Bmi160_WriteUint8(uint8 reg, uint8 value)
{
    return Bmi160_WriteReg(reg, &value, 1);
}

static status_enum Bmi160_ReadReg(uint8 reg, uint8 *data, uint16 len)
{
    status_enum result;
    uint8 cmd = (uint8)(reg | 0x80U);        /* bit7 = 1 表示读 */

    if ((NULL == data) && (len > 0U))
    {
        return STATUS_PARAM;
    }

    Bmi160_CsLow();
    result = Bmi160_Transfer(&cmd, NULL, 1);
    if (STATUS_OK == result)
    {
        result = Bmi160_Transfer(NULL, data, len);
    }
    Bmi160_CsHigh();
    return result;
}

/*--------------------------- 底层初始化 -----------------------------*/

/***
 * @brief  配 GPIO：PB12 做软件片选，PB13/14/15 复用成 SPI2 的 SCK/MISO/MOSI
 * @note   先把 CS 配成输出并拉高，再去配那三个 AF 脚：
 *         万一 SPI 使能瞬间总线上有杂波，CS 是高阻态就可能被从机当成一次真实片选。
 */
static void Bmi160_GpioInit(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(BMI160_GPIO_CLK, ENABLE);

    GPIO_StructInit(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Pin   = BMI160_CS_PIN;
    GPIO_Init(BMI160_CS_PORT, &GPIO_InitStructure);
    GPIO_SetBits(BMI160_CS_PORT, BMI160_CS_PIN);

    GPIO_PinAFConfig(BMI160_GPIO_PORT, BMI160_SCK_PinSource,  BMI160_SPI_AF);
    GPIO_PinAFConfig(BMI160_GPIO_PORT, BMI160_MISO_PinSource, BMI160_SPI_AF);
    GPIO_PinAFConfig(BMI160_GPIO_PORT, BMI160_MOSI_PinSource, BMI160_SPI_AF);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Pin  = BMI160_SCK_PIN | BMI160_MISO_PIN | BMI160_MOSI_PIN;
    GPIO_Init(BMI160_GPIO_PORT, &GPIO_InitStructure);
}

static void Bmi160_SpiInit(void)
{
    SPI_InitTypeDef SPI_InitStructure;

    RCC_APB1PeriphClockCmd(BMI160_SPI_CLK, ENABLE);
    SPI_I2S_DeInit(BMI160_SPIx);

    SPI_InitStructure.SPI_Direction         = SPI_Direction_2Lines_FullDuplex;
    SPI_InitStructure.SPI_Mode              = SPI_Mode_Master;
    SPI_InitStructure.SPI_DataSize          = SPI_DataSize_8b;
    SPI_InitStructure.SPI_CPOL              = SPI_CPOL_Low;      /* Mode 0，见 bmi160.h 第二节 */
    SPI_InitStructure.SPI_CPHA              = SPI_CPHA_1Edge;
    SPI_InitStructure.SPI_NSS               = SPI_NSS_Soft;      /* PB12 手动片选，别让硬件 NSS 把脚吃掉 */
    SPI_InitStructure.SPI_BaudRatePrescaler = BMI160_SPI_PRESCALER;
    SPI_InitStructure.SPI_FirstBit          = SPI_FirstBit_MSB;
    SPI_InitStructure.SPI_CRCPolynomial     = 7;
    SPI_Init(BMI160_SPIx, &SPI_InitStructure);

    SPI_Cmd(BMI160_SPIx, ENABLE);
}

/*--------------------------- 接口实现 -----------------------------*/

status_enum BMI160_Init(void)
{
    status_enum result;
    uint8 chip_id = 0;
    uint8 data[2];
    uint16 waited;

    Bmi160_GpioInit();
    Bmi160_SpiInit();

    /* 上电后寄存器要过约 1ms 才可访问，这里给 2ms */
    Delay_ms(2);

    /* 伪首读：把接口从默认的 I2C 侧拉回 SPI，这次读到的值必须作废 */
    (void)Bmi160_ReadReg(BMI160_REG_CHIP_ID, &chip_id, 1);
    result = Bmi160_ReadReg(BMI160_REG_CHIP_ID, &chip_id, 1);
    if (STATUS_OK != result)
    {
        return result;                        /* 总线本身不通 */
    }
    if ((BMI160_CHIP_ID_VALUE != chip_id) && (BMI160_CHIP_ID_ALT_VALUE != chip_id))
    {
        return STATUS_ERROR;                  /* 没插 / 插成 BMI270 / 线序错 / CS 没上拉 */
    }

    /* 软复位，把所有寄存器带回默认值；复位后又一次伪首读 */
    result = Bmi160_WriteUint8(BMI160_REG_CMD, BMI160_CMD_SOFTRESET);
    if (STATUS_OK == result)
    {
        Delay_ms(2);
        (void)Bmi160_ReadReg(BMI160_REG_CHIP_ID, &chip_id, 1);
    }

    /* acc/gyr 此刻还在 suspend，先配置 ODR/带宽/量程再启动。
       Bmi160_WriteReg 逐寄存器写入，并保证挂起模式要求的写入间隔。 */
    if (STATUS_OK == result)
    {
        data[0] = BMI160_ACC_CONF_VALUE;
        data[1] = (uint8)s_acc_range;
        result = Bmi160_WriteReg(BMI160_REG_ACC_CONF, data, 2);
    }
    if (STATUS_OK == result)
    {
        data[0] = BMI160_GYR_CONF_VALUE;
        data[1] = (uint8)s_gyr_range;
        result = Bmi160_WriteReg(BMI160_REG_GYR_CONF, data, 2);
    }

    /* 启动：向 CMD 写模式命令把 acc/gyr 切进 normal。
       手册要求 CMD 不能在 1ms 内连写，两次命令之间隔 5ms。 */
    if (STATUS_OK == result)
    {
        result = Bmi160_WriteUint8(BMI160_REG_CMD, BMI160_CMD_ACC_NORMAL);
    }
    if (STATUS_OK == result)
    {
        Delay_ms(5);
        result = Bmi160_WriteUint8(BMI160_REG_CMD, BMI160_CMD_GYR_NORMAL);
    }

    /* 等第一帧数据：这是"芯片真的在出数"的最终证据（BMI160 没有配置文件状态可查，
       就靠它兜底——如果模式命令写错或芯片没起振，数据寄存器会一直是 0）。
       陀螺手册典型起振 80ms，先干等再轮询；200ms 还等不到两位 drdy 按失败处理。 */
    if (STATUS_OK == result)
    {
        Delay_ms(80);
        waited = 0;
        while (waited < 200U)
        {
            uint8 status = 0;

            result = Bmi160_ReadReg(BMI160_REG_STATUS, &status, 1);
            if (STATUS_OK != result)
            {
                break;
            }
            if (0xC0U == (status & 0xC0U))
            {
                return STATUS_OK;
            }
            Delay_ms(5);
            waited += 5;
        }
        result = STATUS_ERROR;
    }
    return result;
}

uint8 BMI160_IsDataReady(void)
{
    uint8 status;

    if (STATUS_OK != Bmi160_ReadReg(BMI160_REG_STATUS, &status, 1))
    {
        return 0;
    }
    /* bit7 = acc_drdy，bit6 = gyr_drdy，两个都置起才算一帧完整数据 */
    return (uint8)((0xC0U == (status & 0xC0U)) ? 1U : 0U);
}

status_enum BMI160_ReadRaw(int16 acc_raw[3], int16 gyr_raw[3])
{
    /* 0x0C~0x11 是陀螺，0x12~0x17 是加速度（与 BMI270 相反），地址连续，
       无论要哪路都从 0x0C 一次片选读 12 字节，顺序统一不搞两套读法 */
    uint8 data[12];
    status_enum result;

    if ((NULL == acc_raw) && (NULL == gyr_raw))
    {
        return STATUS_PARAM;
    }

    result = Bmi160_ReadReg(BMI160_REG_GYR_X_LSB, data, 12);
    if (STATUS_OK != result)
    {
        return result;
    }

    if (NULL != gyr_raw)
    {
        gyr_raw[0] = (int16)(((uint16)data[1] << 8) | data[0]);
        gyr_raw[1] = (int16)(((uint16)data[3] << 8) | data[2]);
        gyr_raw[2] = (int16)(((uint16)data[5] << 8) | data[4]);
    }
    if (NULL != acc_raw)
    {
        acc_raw[0] = (int16)(((uint16)data[7]  << 8) | data[6]);
        acc_raw[1] = (int16)(((uint16)data[9]  << 8) | data[8]);
        acc_raw[2] = (int16)(((uint16)data[11] << 8) | data[10]);
    }
    return STATUS_OK;
}

static int32 Bmi160_Convert(int16 raw, const bmi160_scale_struct *scale)
{
    return (int32)raw * scale->num / scale->den;
}

status_enum BMI160_ReadAccMg(int32 acc_mg[3])
{
    int16 raw[3];
    status_enum result = BMI160_ReadRaw(raw, NULL);

    if ((STATUS_OK == result) && (NULL != acc_mg))
    {
        const bmi160_scale_struct *scale = &s_acc_scale[Bmi160_AccScaleIndex(s_acc_range)];
        acc_mg[0] = Bmi160_Convert(raw[0], scale);
        acc_mg[1] = Bmi160_Convert(raw[1], scale);
        acc_mg[2] = Bmi160_Convert(raw[2], scale);
    }
    return result;
}

status_enum BMI160_ReadGyroMdps(int32 gyr_mdps[3])
{
    int16 raw[3];
    status_enum result = BMI160_ReadRaw(NULL, raw);

    if ((STATUS_OK == result) && (NULL != gyr_mdps))
    {
        const bmi160_scale_struct *scale = &s_gyr_scale[s_gyr_range];
        gyr_mdps[0] = Bmi160_Convert(raw[0], scale);
        gyr_mdps[1] = Bmi160_Convert(raw[1], scale);
        gyr_mdps[2] = Bmi160_Convert(raw[2], scale);
    }
    return result;
}

status_enum BMI160_ReadAll(int32 acc_mg[3], int32 gyr_mdps[3])
{
    int16 acc_raw[3];
    int16 gyr_raw[3];
    status_enum result;
    uint8 i;

    result = BMI160_ReadRaw(acc_raw, gyr_raw);
    if (STATUS_OK != result)
    {
        return result;
    }

    if (NULL != acc_mg)
    {
        for (i = 0; i < 3U; i++)
        {
            acc_mg[i] = Bmi160_Convert(acc_raw[i], &s_acc_scale[Bmi160_AccScaleIndex(s_acc_range)]);
        }
    }
    if (NULL != gyr_mdps)
    {
        for (i = 0; i < 3U; i++)
        {
            gyr_mdps[i] = Bmi160_Convert(gyr_raw[i], &s_gyr_scale[s_gyr_range]);
        }
    }
    return STATUS_OK;
}

status_enum BMI160_ReadTempX10(int16 *temp_x10)
{
    uint8 data[2];
    int16 raw;
    status_enum result;

    if (NULL == temp_x10)
    {
        return STATUS_PARAM;
    }

    result = Bmi160_ReadReg(BMI160_REG_TEMP_LSB, data, 2);
    if (STATUS_OK != result)
    {
        return result;
    }

    raw = (int16)(((uint16)data[1] << 8) | data[0]);
    /* 手册：512 LSB/摄氏度，0 码值对应 23 摄氏度。放大到 0.1 度：
       temp_x10 = 230 + raw x 10 / 512 = 230 + raw x 5 / 256 */
    *temp_x10 = (int16)(230 + ((int32)raw * 5 / 256));
    return STATUS_OK;
}

/***
 * @brief  写 ACC_CONF + ACC_RANGE 并记住当前量程
 * @note   BMI160 的量程编码不连续（0x03/0x05/0x08/0x0C），先按白名单校验再写，
 *         传错值不会把非法编码塞进寄存器。配完顺带读一次 ERR_REG，但**只用它判断
 *         "还读不读得到"**（读到 0xFF = 链路有问题），不把非零当失败条件——
 *         上电时 I2C 看门狗一类非致命位本来就可能是 1，判非零会让好板子报初始化失败。
 *         怀疑 ODR/带宽组合非法时，自己调 BMI160_GetErrorReg() 看具体值。
 */
status_enum BMI160_SetAccRange(bmi160_acc_range_enum range)
{
    uint8 data[2];
    status_enum result;

    if ((BMI160_ACC_2G != range) && (BMI160_ACC_4G != range) &&
        (BMI160_ACC_8G != range) && (BMI160_ACC_16G != range))
    {
        return STATUS_PARAM;
    }

    /* ACC_CONF(0x40) 和 ACC_RANGE(0x41) 地址相邻，一次 2 字节突发写下去 */
    data[0] = BMI160_ACC_CONF_VALUE;
    data[1] = (uint8)range;
    result = Bmi160_WriteReg(BMI160_REG_ACC_CONF, data, 2);
    if (STATUS_OK != result)
    {
        return result;
    }

    s_acc_range = range;

    if (0xFFU == BMI160_GetErrorReg())
    {
        return STATUS_TIMEOUT;
    }
    return STATUS_OK;
}

status_enum BMI160_SetGyrRange(bmi160_gyr_range_enum range)
{
    uint8 data[2];
    status_enum result;

    if ((uint8)range > (uint8)BMI160_GYR_125DPS)
    {
        return STATUS_PARAM;
    }

    /* 同上：GYR_CONF(0x42) 与 GYR_RANGE(0x43) 一次 2 字节突发写 */
    data[0] = BMI160_GYR_CONF_VALUE;
    data[1] = (uint8)range;
    result = Bmi160_WriteReg(BMI160_REG_GYR_CONF, data, 2);
    if (STATUS_OK != result)
    {
        return result;
    }

    s_gyr_range = range;

    if (0xFFU == BMI160_GetErrorReg())
    {
        return STATUS_TIMEOUT;
    }
    return STATUS_OK;
}

uint8 BMI160_GetErrorReg(void)
{
    uint8 value;

    if (STATUS_OK != Bmi160_ReadReg(BMI160_REG_ERR_REG, &value, 1))
    {
        return 0xFFU;
    }
    return value;
}

status_enum BMI160_ReadChipId(uint8 *chip_id)
{
    if (NULL == chip_id)
    {
        return STATUS_PARAM;
    }
    return Bmi160_ReadReg(BMI160_REG_CHIP_ID, chip_id, 1);
}
