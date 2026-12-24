/*********************************************************************************************************************
* 文件名称          bmi160.h
* 公司名称          中国海洋大学（培训工程）
* 作者             沧海一粟
* 编写日期          2026-09-19
* 版本信息          V1.0
* 功能描述          BMI160 六轴惯性测量单元（三轴加速度 + 三轴陀螺仪）SPI 驱动，输出原始数据
* 依据              《考核原理图2026室内 V1.0》《网表1.tel》《引脚分配方案.md》第七节
*                   + Bosch《BMI160 Data Sheet》BST-BMI160-DS000 + 官方 BMI160_SensorAPI（寄存器地址与
*                     上电时序逐条对照过官方 bmi160_defs.h / bmi160.c，见下面各节标注）
*                   2026-09-19：实配模块确认为 BMI160（原理图框名本来就是"惯性测量BMI160"），
*                   整套 BMI270 驱动（含 8KB 配置文件）被本驱动替换。
*
*-------------------------------------------------------------------------------------------------
* 一、硬件连接（H2 7P 排母，原理图框名"惯性测量BMI160"）
*
*   网表1.tel 原文：  MISO ; H2.1 P1.57     CS ; H2.2 P1.56     MOSI ; H2.3 P1.54     PB13 ; H2.4 P1.55
*   原理图标注：      SCK = PB13   MOSI = PB15   CS = PB12   MISO = PB14
*
*   模块脚（GY-BMI160 一类 1x7 排针）        本底板网络      MCU 引脚        方向
*   -------------------------------------   ------------   -------------   ------------------
*   SCL（SPI 时 = SCK）                        SPI2_SCK       PB13 / U6-13   MCU 出 -> 模块
*   SDA（SPI 时 = MOSI）                       SPI2_MOSI      PB15 / U6-12   MCU 出 -> 模块
*   SAO（SPI 时 = MISO）                       SPI2_MISO      PB14 / U6-15   模块出 -> MCU
*   CS （片选 CSB）                            BMI_CS         PB12 / U6-14   MCU 出，软件片选
*   VIN / GND                                  3V3 / GND      --             模块板载 LDO 前级
*   INT1 / INT2                                未接           --             只能轮询，见三-3
*
*   本驱动按 BMI160 写。BMI270 模块四根信号线完全通用，但寄存器表和上电时序不通用，
*   插错模块 BMI160_Init() 直接返回 STATUS_ERROR，不会读假数据：两者 CHIP_ID 不同
*   （BMI160 = 0xD1，BMI270 = 0x24）。
*
*   CS 必须外部上拉 10k 到 3.3V（原理图 R7 就是这颗）：BMI160/270 家族在上电瞬间用 CSB 的
*   电平选 SPI 还是 I2C，MCU 复位期间 PB12 是高阻，没有这颗上拉就进不了 SPI 模式。
*
*-------------------------------------------------------------------------------------------------
* 二、SPI 时序参数（为什么这么配）
*
*   模式      CPOL = 0 / CPHA = 0（Mode 0）。手册明确 4 线 SPI 支持 mode 0 和 mode 3 两种，
*             本驱动取 mode 0，与工程里其它 SPI 从机（LCD 屏）一致，排查时可以复用思路。
*             《引脚分配方案》第七节写的 Mode 3 也没错，两种都能跑。
*   时钟      手册上限 fSPI = 10MHz。SPI2 挂 APB1 = 42MHz：
*                 /4 = 10.5MHz -> 超限，不要用
*                 /8 = 5.25MHz -> 本驱动取这一档（BMI160_SPI_PRESCALER）
*   帧格式    8 位、MSB first、全双工主机、NSS 软件控制。
*   命令字节  读 = 地址 | 0x80，写 = 地址 & 0x7F（bit7 是"读使能"，不是地址的一部分）。
*             片选拉低期间地址自动增量，多字节一次片选连读即可。本驱动用到的寄存器
*             都是普通自增地址，没有 BMI270 INIT_DATA 那类"地址不自增"的例外。
*   伪首读    上电和软复位后接口可能停在 I2C 侧，先用一次 SPI 读（读 CHIP_ID，值作废）
*             把接口拉回 SPI，之后读到的 CHIP_ID 才算数。官方驱动上电也是连读两次。
*   片选时序  CS 拉低到第一个 SCK 沿至少 160ns，所以 Bmi160_CsLow() 里插了短延时。
*   IF_CONF   不去动它。0x6B 的 bit0 是"3 线 SPI 选择"，不是 SPI 使能位；
*             默认 0 就是 4 线 SPI，写 1 会立刻从 4 线变 3 线，MOSI 上再也读不出东西。
*
*-------------------------------------------------------------------------------------------------
* 三、这个驱动能做什么、不能做什么
*
*   1) 不需要灌配置文件 —— 这是 BMI160 和 BMI270 最大的区别，也是换回 BMI160 最省事的一点。
*      BMI160 是普通寄存器芯片：上电 -> 软复位 -> 写 ACC_CONF/ACC_RANGE/GYR_CONF/GYR_RANGE ->
*      向 CMD(0x7E) 写 0x11/0x15 把 acc/gyr 切进 normal 模式，数据寄存器就开始更新
*      （加速度起振约 4ms，陀螺约 80ms）。BMI270 那套"8KB 配置文件 + INTERNAL_STATUS"在
*      BMI160 上完全不存在；网上搜到"不灌配置文件读不到数"的教程说的都是 BMI270，别照搬。
*   2) 能：读加速度/陀螺 16 位原始码值、换算成 mg 和 mdps、读芯片温度、改量程、读 ERR_REG。
*   3) 不能靠中断取数：INT1/INT2 本底板没接线，只能定时轮询 STATUS 的 drdy 位
*      （BMI160_IsDataReady()），或干脆按固定周期读。
*   4) 姿态融合、零偏校准这些更进一步的功能靠上层算法，本驱动只负责稳定地出原始数。
*   5) 换算系数：按"16 位有符号满量程 32768 对应所选量程"，与手册的 LSB/g 表一致
*      （±4g = 8192 LSB/g，±500dps = 65.6 LSB/dps）。数据寄存器是完整 16 位补码，
*      官方驱动不做任何移位，本驱动也不移。
*      上板验收只看一条：模块水平静止放平，Z 轴读数绝对值应约等于 1000 mg。
*      若读到约 500 mg，说明量程系数差 2 倍，改 bmi160.c 里的 s_acc_scale 表即可，接口不动。
*
*-------------------------------------------------------------------------------------------------
* 四、接口用法
*
*   Delay_Init();                                     // 先准备好毫秒延时
*   if (STATUS_OK != BMI160_Init()) { ... }           // 约 110ms，上电跑一次
*   while (1)
*   {
*       if (BMI160_IsDataReady())
*       {
*           BMI160_ReadAll(acc_mg, gyr_mdps);         // 一次片选读 12 字节并换算
*           // acc_mg[] 单位 mg；gyr_mdps[] 单位千分之一 dps
*       }
*   }
*
*-------------------------------------------------------------------------------------------------
* 五、BMI160 与 BMI270 的寄存器差异速查（移植/排错用，两芯片四线通用但软件不通用）
*
*   项                BMI160（本驱动）                BMI270（旧驱动 2026-09-18 版，已移出工程）
*   CHIP_ID(0x00)     0xD1（兼容模块有回 0x12 的）     0x24
*   ACC 数据          0x12~0x17                       0x0C~0x11
*   GYR 数据          0x0C~0x11（陀螺在前！）          0x12~0x17
*   ACC_RANGE 编码    0x03/0x05/0x08/0x0C（不连续）    0x00/0x01/0x02/0x03
*   ACC 100Hz 的 ODR  0x08                            0x0C
*   GYR 200Hz 的 ODR  0x09                            0x0D
*   温度寄存器        0x20/0x21                       0x22/0x23
*   STATUS 的 drdy    bit7=acc，bit6=gyr              bit7=acc，bit6=gyr
*   启动方式          CMD 写 0x11/0x15 切 normal       PWR_CTRL 置位 + 灌 8KB 配置文件
*   GYR_RANGE 编码    0x00~0x04（两芯片相同）          0x00~0x04
*   换算系数          完全相同（16.4 LSB/dps 等）      完全相同
*
*-------------------------------------------------------------------------------------------------
* 六、冲突提示
*
*   占用 PB12/PB13/PB14/PB15（SPI2）。这四个脚在《引脚分配方案》里就是留给 BMI 的，
*   与 SPI 屏（PB3/PB5/PA15/PD12/PD13）、摄像头（PB6/PB7/PC6~PC9/PD2/PD3/PD6/PE0~PE6）、
*   电机（PB0/PB1/PA2/PA3）、编码器（PA0/PA1/PE9/PE11）、HC-15（PC10/PC11）都不冲突。
*   只用 SPI2 的 SCK/MISO/MOSI 三个复用脚，PB12 当普通 GPIO 做软件片选；
*   不要再启用 SPI2 硬件 NSS，否则 PB12 会被 NSS 模式吃掉。
*********************************************************************************************************************/
#ifndef __BMI160_H
#define __BMI160_H

#include "stm32f4xx.h"
#include "common_typedef.h"

/*--------------------------- 硬件资源（改板子只动这一段） -----------------------------*/

#define BMI160_SPIx             SPI2
#define BMI160_SPI_CLK          RCC_APB1Periph_SPI2
#define BMI160_GPIO_PORT        GPIOB
#define BMI160_GPIO_CLK         RCC_AHB1Periph_GPIOB
#define BMI160_SCK_PIN          GPIO_Pin_13
#define BMI160_SCK_PinSource    GPIO_PinSource13
#define BMI160_MISO_PIN         GPIO_Pin_14
#define BMI160_MISO_PinSource   GPIO_PinSource14
#define BMI160_MOSI_PIN         GPIO_Pin_15
#define BMI160_MOSI_PinSource   GPIO_PinSource15
#define BMI160_SPI_AF           GPIO_AF_SPI2
#define BMI160_CS_PORT          GPIOB
#define BMI160_CS_PIN           GPIO_Pin_12

/* 42MHz / 8 = 5.25MHz，低于手册 10MHz 上限；改成 Prescaler_4 就超了，别动 */
#define BMI160_SPI_PRESCALER    SPI_BaudRatePrescaler_8

/* 等待 TXE/RXNE 的空转上限，避免 SPI 时钟没开时死等 */
#define BMI160_SPI_WAIT_LIMIT   20000U

/*--------------------------- 寄存器地址（对照官方 bmi160_defs.h） -----------------------------*/

#define BMI160_REG_CHIP_ID        0x00    /* 只读，复位值 0xD1（部分兼容模块回 0x12，两个都认） */
#define BMI160_REG_ERR_REG        0x02    /* 只读，非 0 表示内部有错 */
#define BMI160_REG_STATUS         0x1B    /* 只读，bit7 acc_drdy，bit6 gyr_drdy */
#define BMI160_REG_GYR_X_LSB      0x0C    /* 0x0C~0x11：GYR X/Y/Z，16 位补码，低字节在前。注意陀螺在前！ */
#define BMI160_REG_ACC_X_LSB      0x12    /* 0x12~0x17：ACC X/Y/Z */
#define BMI160_REG_TEMP_LSB       0x20    /* 0x20/0x21：16 位温度，T = raw/512 + 23（摄氏度） */
#define BMI160_REG_ACC_CONF       0x40    /* [3:0] odr，[6:4] bwp */
#define BMI160_REG_ACC_RANGE      0x41    /* 量程编码不连续：0x03/0x05/0x08/0x0C */
#define BMI160_REG_GYR_CONF       0x42    /* [3:0] odr，[6:4] bwp */
#define BMI160_REG_GYR_RANGE      0x43    /* [2:0] 量程，编码 0x00~0x04 连续 */
#define BMI160_REG_IF_CONF        0x6B    /* bit0：0 = 4 线 SPI，1 = 3 线 SPI。本工程不动 */
#define BMI160_REG_CMD            0x7E    /* 命令寄存器：软复位 / 切电源模式 */

#define BMI160_CHIP_ID_VALUE      0xD1    /* 官方手册值 */
#define BMI160_CHIP_ID_ALT_VALUE  0x12    /* 部分市售兼容模块返回的 ID，一并放行（BMI270 是 0x24，不认） */
#define BMI160_CMD_SOFTRESET      0xB6
#define BMI160_CMD_ACC_NORMAL     0x11    /* 加速度进 normal 模式（0x10=suspend、0x12=low power） */
#define BMI160_CMD_GYR_NORMAL     0x15    /* 陀螺进 normal 模式（还有 0x14=suspend、0x17=快速启动） */

/*--------------------------- 默认 ODR / 带宽 -----------------------------*/

/***
 * ACC_CONF(0x40) 位域：odr[3:0] + bwp[6:4]
 *   odr：0x01=0.8Hz 0x02=1.6 0x03=3.1 0x04=6.25 0x05=12.5 0x06=25 0x07=50 0x08=100
 *        0x09=200 0x0A=400 0x0B=800 0x0C=1600
 *   bwp：0=OSR4 1=OSR2 2=normal（滤波采样组，越大越平滑、延迟越大）
 * 默认 0x28 = bwp 2(normal) | odr 8(100Hz)。注意 BMI270 的 100Hz 是 0x0C，两芯片 ODR 编码不同，别混。
 */
#ifndef BMI160_ACC_CONF_VALUE
#define BMI160_ACC_CONF_VALUE   0x28
#endif

/***
 * GYR_CONF(0x42) 位域：odr[3:0] + bwp[6:4]（与 ACC_CONF 同布局，这里就不用担心抄错位）
 *   odr：0x06=25Hz 0x07=50 0x08=100 0x09=200 0x0A=400 0x0B=800 0x0C=1600 0x0D=3200
 * 默认 0x29 = bwp 2(normal) | odr 9(200Hz)。陀螺 ODR 取加速计的整倍数，drdy 对齐最省事。
 */
#ifndef BMI160_GYR_CONF_VALUE
#define BMI160_GYR_CONF_VALUE   0x29
#endif

/*--------------------------- 量程枚举（数值就是寄存器编码） -----------------------------*/

/***
 * 注意：BMI160 的加速度量程编码是不连续的 0x03/0x05/0x08/0x0C，
 * 和 BMI270 的 0x00/0x01/0x02/0x03 完全不同，这是两芯片最容易踩的坑之一。
 */
typedef enum
{
    BMI160_ACC_2G  = 0x03,              /* ±2g， 16384 LSB/g，0.061 mg/LSB */
    BMI160_ACC_4G  = 0x05,              /* ±4g，  8192 LSB/g，0.122 mg/LSB */
    BMI160_ACC_8G  = 0x08,              /* ±8g，  4096 LSB/g，0.244 mg/LSB */
    BMI160_ACC_16G = 0x0C               /* ±16g， 2048 LSB/g，0.488 mg/LSB */
} bmi160_acc_range_enum;

typedef enum
{
    BMI160_GYR_2000DPS = 0x00,          /* ±2000dps，16.4  LSB/dps */
    BMI160_GYR_1000DPS = 0x01,          /* ±1000dps，32.8  LSB/dps */
    BMI160_GYR_500DPS  = 0x02,          /* ±500dps， 65.6  LSB/dps */
    BMI160_GYR_250DPS  = 0x03,          /* ±250dps， 131.2 LSB/dps */
    BMI160_GYR_125DPS  = 0x04           /* ±125dps， 262.4 LSB/dps（编码与 BMI270 相同） */
} bmi160_gyr_range_enum;

/* 上电默认量程：小车俯仰角速度超不过 ±500dps，选它比 ±2000 精度高一倍；
   加速度 ±4g 够吸收过坎冲击，又比 ±16g 多两位有效位。 */
/* 加速度量程，初期保留 ±4 g；增大可量到更强的冲击，同一 LSB 对应的加速度也会更大。 */
#define BMI160_ACC_RANGE_DEF    BMI160_ACC_4G
/* 角速度量程，初期保留 ±500 °/s；增大可量到更快的旋转，同一 LSB 对应角速度也会更大。 */
#define BMI160_GYR_RANGE_DEF    BMI160_GYR_500DPS

/*--------------------------- 接口函数 -----------------------------*/

/**
 * @brief  上电初始化：配 SPI2 -> 伪首读拉回 SPI -> 校验 CHIP_ID -> 软复位 ->
 *         设 ODR/带宽/量程 -> CMD 启动 acc/gyr normal 模式 -> 等数据就绪
 * @note   BMI160 不需要灌配置文件，流程比 BMI270 短一截。
 *         依赖 Delay_ms()，调用前必须先跑过 Delay_Init()。
 *         整个流程约 110ms（软复位 2ms + 陀螺起振 80ms + 就绪轮询余量）。
 * @retval STATUS_OK      成功，芯片在出数（两位 drdy 已见到）
 *         STATUS_ERROR   CHIP_ID 不对（没插 / 插成 BMI270 / 线序错 / CS 没上拉），
 *                        或切 normal 模式后一直等不到数据
 *         STATUS_TIMEOUT SPI 总线卡住（时钟没开、MISO 没接）
 */
status_enum BMI160_Init(void);

/**
 * @brief  读 STATUS(0x1B)，判断加速度和陀螺是否都有新数据
 * @retval TRUE 就绪；FALSE 未就绪或通信失败
 */
uint8 BMI160_IsDataReady(void);

/**
 * @brief  一次片选突发读 0x0C~0x17，取 6 个 16 位原始码值
 * @param  acc_raw 3 元素有符号原始值，可为 NULL
 * @param  gyr_raw 同上
 */
status_enum BMI160_ReadRaw(int16 acc_raw[3], int16 gyr_raw[3]);

/**
 * @brief  读加速度并换算
 * @param  acc_mg 三轴，单位 mg（千分之一 g）。水平静止时 |Z| 应约 1000
 */
status_enum BMI160_ReadAccMg(int32 acc_mg[3]);

/**
 * @brief  读陀螺仪并换算
 * @param  gyr_mdps 三轴，单位千分之一 dps
 */
status_enum BMI160_ReadGyroMdps(int32 gyr_mdps[3]);

/**
 * @brief  推荐用法：一次片选同时拿到加速度(mg)和陀螺(千分之一 dps)
 */
status_enum BMI160_ReadAll(int32 acc_mg[3], int32 gyr_mdps[3]);

/**
 * @brief  读芯片温度
 * @param  temp_x10 输出，单位 0.1 摄氏度（253 表示 25.3 摄氏度）
 * @note   换算按手册：512 LSB/摄氏度，0 码值对应 23 摄氏度，即 T = 23 + raw/512。
 *         BMI160 没有独立的温度使能位，acc/gyr 只要有一个在工作它就在刷新。
 *         这个值只适合做温度漂移参考，别当精密温度用；上板先跟室温对一下数量级。
 */
status_enum BMI160_ReadTempX10(int16 *temp_x10);

/**
 * @brief  改加速度量程，之后的换算自动跟着变
 * @note   传不在 0x03/0x05/0x08/0x0C 白名单里的值返回 STATUS_PARAM，不会写坏寄存器
 */
status_enum BMI160_SetAccRange(bmi160_acc_range_enum range);

/**
 * @brief  改陀螺量程，之后的换算自动跟着变
 */
status_enum BMI160_SetGyrRange(bmi160_gyr_range_enum range);

/**
 * @brief  读 ERR_REG(0x02)，非 0 表示芯片内部报错；通信失败返回 0xFF
 */
uint8 BMI160_GetErrorReg(void);

/**
 * @brief  读回 CHIP_ID，用于诊断（不要求 Init 已经成功，但 SPI 必须已配置）
 */
status_enum BMI160_ReadChipId(uint8 *chip_id);

#endif
