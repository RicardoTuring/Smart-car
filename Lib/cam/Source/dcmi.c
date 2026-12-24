/*********************************************************************************************************************
* 文件名称          dcmi.c
* 公司名称          中国海洋大学（培训工程）
* 代码风格          与工程既有驱动（Drive/ 目录）保持一致
* 版本信息          V1.0
* 编写作者          沧海一粟
* 编写日期          2026-09-14
* 修改记录
* 功能描述          DCMI 驱动：配置 DCMI 接口与 DMA2_Stream1，把摄像头输出的
*                   一帧图像数据搬运到指定内存缓冲区
* 说明              支持 snapshot 与连续双缓冲流；连续流 API 见文件末尾。
*                   snapshot 采集流程：
*                      1. 停止采集、清空 FIFO 和状态，装载 DMA 地址及 32 位字数
*                      2. 先使能 DMA，再使能 DCMI 和 CAPTURE
*                      3. DCMI 自动等待下一帧起点，DMA 按 32 位字写入缓冲区
*                      4. 缓冲区写满 buffer_size 字节后 DMA 置传输完成标志
*                      5. OV5640 再确认帧结束和 FIFO 排空，停 DCMI/DMA 后才允许读缓存
*********************************************************************************************************************/

#include "dcmi.h"
#include "delay.h"

/*********************************************************************************************************************
*                                              内部变量
*********************************************************************************************************************/

static void         *dcmi_buffer_ptr    = NULL;                 // 当前图像缓冲区首地址
static uint32       dcmi_buffer_size    = 0;                    // 当前图像缓冲区大小（字节）
static volatile uint8 dcmi_busy_flag    = 0;                    // 采集进行中标志：1 = 正在采集
volatile uint32 dcmi_start_cycle = 0;                              // DCMI 启动时的 DWT 周期数
static void         (*dcmi_wait_hook)   (uint32 us) = NULL;       // 可选等待钩子；主时钟必须由硬件连续输出

// owned 在成功 Stop 前一直保持，错误 ISR 也不能释放 DMA 缓冲区。
static volatile uint8 dcmi_stream_owned = 0;
static volatile uint8 dcmi_stream_running = 0;
static volatile uint8 dcmi_stream_fault = 0;
static volatile uint8 dcmi_stream_ready = 0;
static volatile uint8 dcmi_stream_index = 0;
static volatile uint32 dcmi_stream_sequence = 0;
static volatile uint32 dcmi_stream_generation = 0;
static volatile uint32 dcmi_stream_last_cycle = 0;
static volatile dcmi_stream_stats dcmi_stream_counters;
static uint8 *dcmi_stream_buffers[2] = { NULL, NULL };

#if (CAM_SENSOR == CAM_SENSOR_OV5640)
static volatile dcmi_stream_stats dcmi_snapshot_counters;
static volatile dcmi_snapshot_diagnostics dcmi_snapshot_details;
static uint32 dcmi_snapshot_last_cycle = 0;
static uint8 dcmi_snapshot_fault = 0;
static uint8 dcmi_snapshot_tail_pending = 0;
static uint32 dcmi_snapshot_tail_cycle = 0;
static uint32 dcmi_snapshot_tail_ndtr = 0;
#endif

#define DCMI_STREAM_DMA_IRQS (DMA_IT_TC | DMA_IT_TE | DMA_IT_DME | DMA_IT_FE)
#define DCMI_STREAM_DCMI_IRQS (DCMI_IT_VSYNC | DCMI_IT_OVF | DCMI_IT_ERR)


/*********************************************************************************************************************
*                                              内部函数
*********************************************************************************************************************/

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     配置一个 DCMI 相关引脚为复用功能
// 参数说明     port            引脚端口
// 参数说明     pin             引脚（GPIO_Pin_x）
// 参数说明     pin_source      引脚号（GPIO_PinSourcex）
// 返回参数     void
// 备注信息     统一配置为复用推挽 + 100MHz，保证像素时钟下的信号完整性
//-------------------------------------------------------------------------------------------------------------------
static void dcmi_gpio_config (GPIO_TypeDef *port, uint16 pin, uint8 pin_source)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_InitStructure.GPIO_Pin   = pin;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;               // 复用模式
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;              // 推挽
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;          // 高速（数据手册建议 VeryHigh）
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;           // 摄像头模块已驱动该信号，无需上下拉
    GPIO_Init(port, &GPIO_InitStructure);

    GPIO_PinAFConfig(port, pin_source, DCMI_GPIO_AF);           // 复用为 DCMI
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     配置 DMA 数据流
// 参数说明     buffer          图像缓冲区首地址
// 参数说明     buffer_size     缓冲区大小（字节）
// 返回参数     void
// 备注信息     外设地址固定为 DCMI->DR，存储器地址自增，每次搬运 4 字节
//-------------------------------------------------------------------------------------------------------------------
// DMA 停止必须有界，异常时保持绑定状态，禁止继续重配仍在运行的数据流。
static status_enum dcmi_dma_disable (void)
{
    uint32 remaining = DCMI_DMA_STOP_TIMEOUT_US;
    DMA_Cmd(DCMI_DMA, DISABLE);
    while (DMA_GetCmdStatus(DCMI_DMA) != DISABLE)
    {
        if (0 == remaining)
        {
            return STATUS_TIMEOUT;
        }
        DelayUs(1);
        remaining--;
    }
    return STATUS_OK;
}

// 仅在停止且 DMA 已禁用后复位 FIFO，保留同步极性/裁剪配置。
// 连续采集的帧间不会进入这里；错误/取消时不能只清标志而留下半帧数据。
static void dcmi_reset_fifo (void)
{
    uint32 cr = DCMI->CR & ~(DCMI_CR_ENABLE | DCMI_CR_CAPTURE);
    uint32 cwstrt = DCMI->CWSTRTR;
    uint32 cwsize = DCMI->CWSIZER;
    RCC_AHB2PeriphResetCmd(RCC_AHB2Periph_DCMI, ENABLE);
    RCC_AHB2PeriphResetCmd(RCC_AHB2Periph_DCMI, DISABLE);
    DCMI->CR = cr;
    DCMI->CWSTRTR = cwstrt;
    DCMI->CWSIZER = cwsize;
    DMA_ClearFlag(DCMI_DMA, DCMI_DMA_ALL_FLAGS);
}

static void dcmi_stream_irq_disable (void)
{
    NVIC_DisableIRQ(DMA2_Stream1_IRQn);
    NVIC_DisableIRQ(DCMI_IRQn);
    DMA_ITConfig(DCMI_DMA, DCMI_STREAM_DMA_IRQS, DISABLE);
    DCMI_ITConfig(DCMI_STREAM_DCMI_IRQS, DISABLE);
}

static uint8 dcmi_stream_hw_error (void)
{
    return (uint8)((SET == DMA_GetFlagStatus(DCMI_DMA, DMA_FLAG_TEIF1)) ||
                   (SET == DMA_GetFlagStatus(DCMI_DMA, DMA_FLAG_DMEIF1)) ||
                   (SET == DMA_GetFlagStatus(DCMI_DMA, DMA_FLAG_FEIF1)) ||
                   (SET == DCMI_GetFlagStatus(DCMI_FLAG_OVFRI)) ||
                   (SET == DCMI_GetFlagStatus(DCMI_FLAG_ERRRI)));
}

// ISR 中只停止请求并记录故障，不阻塞等待 DMA 关闭，不释放缓冲区。
static void dcmi_stream_fail (void)
{
    if (0 == dcmi_stream_fault)
    {
        dcmi_stream_counters.errors++;
    }
    dcmi_stream_fault = 1;
    dcmi_stream_running = 0;
    DCMI_Cmd(DISABLE);
    DCMI_CaptureCmd(DISABLE);
    DMA_Cmd(DCMI_DMA, DISABLE);
    dcmi_stream_irq_disable();
    __DMB();
}

static status_enum dcmi_dma_config (void *buffer, uint32 buffer_size)
{
    DMA_InitTypeDef DMA_InitStructure;

    RCC_AHB1PeriphClockCmd(DCMI_DMA_CLK, ENABLE);               // 使能 DMA2 时钟

    if (STATUS_OK != dcmi_dma_disable())
    {
        return STATUS_TIMEOUT;
    }
    DMA_DeInit(DCMI_DMA);                                       // 数据流关闭后重置配置

    DMA_InitStructure.DMA_Channel            = DCMI_DMA_CHANNEL;                // DCMI 对应通道 1
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32)&(DCMI->DR);             // 外设地址：DCMI 数据寄存器
    DMA_InitStructure.DMA_Memory0BaseAddr    = (uint32)buffer;                  // 存储器地址：图像缓冲区
    DMA_InitStructure.DMA_DIR                = DMA_DIR_PeripheralToMemory;      // 外设 -> 存储器
    DMA_InitStructure.DMA_BufferSize         = buffer_size / 4U;                     // NDTR 以 32 位字为单位
    DMA_InitStructure.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;       // 外设地址不自增
    DMA_InitStructure.DMA_MemoryInc          = DMA_MemoryInc_Enable;            // 存储器地址自增
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Word;     // DCMI 每次请求提供 32 位
    DMA_InitStructure.DMA_MemoryDataSize     = DMA_MemoryDataSize_Word;         // 存储器按 32 位写入
    DMA_InitStructure.DMA_Mode               = DMA_Mode_Normal;                 // 普通模式，搬运完即停
    DMA_InitStructure.DMA_Priority           = DMA_Priority_VeryHigh;           // 最高优先级
#if (CAM_SENSOR == CAM_SENSOR_OV5640)
    // 微雪开启FIFO；SRAM目标仍用Word+地址递增，不能照搬LCD GRAM的HalfWord固定地址。
    DMA_InitStructure.DMA_FIFOMode           = DMA_FIFOMode_Enable;
    DMA_InitStructure.DMA_FIFOThreshold      = DMA_FIFOThreshold_HalfFull;
#else
    DMA_InitStructure.DMA_FIFOMode           = DMA_FIFOMode_Disable;
    DMA_InitStructure.DMA_FIFOThreshold      = DMA_FIFOThreshold_1QuarterFull;
#endif
    DMA_InitStructure.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
    DMA_InitStructure.DMA_PeripheralBurst    = DMA_PeripheralBurst_Single;
    DMA_Init(DCMI_DMA, &DMA_InitStructure);

    DMA_ClearFlag(DCMI_DMA, DCMI_DMA_ALL_FLAGS);
    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     重新装载 DMA 传输（用于连续采集多帧）
// 参数说明     buffer          图像缓冲区首地址
// 参数说明     buffer_size     缓冲区大小（字节）
// 返回参数     void
// 备注信息     修改地址与长度前必须先关闭数据流，否则写入被忽略
//-------------------------------------------------------------------------------------------------------------------
static status_enum dcmi_dma_reload (void *buffer, uint32 buffer_size)
{
    if (STATUS_OK != dcmi_dma_disable())
    {
        return STATUS_TIMEOUT;
    }
    DMA_SetCurrDataCounter(DCMI_DMA, (uint16)(buffer_size / 4U));
    DMA_MemoryTargetConfig(DCMI_DMA, (uint32)buffer, DMA_Memory_0);
    DMA_ClearFlag(DCMI_DMA, DCMI_DMA_ALL_FLAGS);
    return STATUS_OK;
}

/*********************************************************************************************************************
*                                              函数实现
*********************************************************************************************************************/

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     DCMI 初始化
// 参数说明     buffer          图像缓冲区首地址（必须 4 字节对齐）
// 参数说明     buffer_size     缓冲区大小，单位：字节；应等于 宽 x 高 x 每像素字节数
// 返回参数     status_enum     STATUS_OK 成功；STATUS_PARAM 入参非法；STATUS_TIMEOUT 等时钟使能超时
// 使用示例     Camera_DcmiInit(camera_buffer, 320 * 240 * 2);   // QVGA RGB565
// 备注信息     1. 调用前请先调用 CAM_Init() 或至少保证摄像头 XCLK 已在输出
//              2. buffer 必须足够大且生命周期覆盖整个采集过程（不能用局部数组）
//-------------------------------------------------------------------------------------------------------------------
status_enum Camera_DcmiInit (void *buffer, uint32 buffer_size)
{
    DCMI_InitTypeDef DCMI_InitStructure;
    if (dcmi_stream_owned)
    {
        return STATUS_BUSY;
    }


    if ((NULL == buffer) || (0 == buffer_size) ||
        (0 != ((uint32)buffer & 3U)) || (0 != (buffer_size & 3U)) ||
        ((buffer_size / 4U) > 0xFFFFU))
    {
        return STATUS_PARAM;
    }

    if ((NULL != dcmi_buffer_ptr) && (STATUS_OK != Camera_DcmiDeInit()))
    {
        return STATUS_TIMEOUT;
    }

    //--------------------------------------------------------- 1. 使能 DCMI 与相关 GPIO 时钟
    RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_DCMI, ENABLE);        // DCMI 挂在 AHB2 总线

    RCC_AHB1PeriphClockCmd(DCMI_D0_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(DCMI_D1_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(DCMI_D2_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(DCMI_D3_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(DCMI_D4_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(DCMI_D5_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(DCMI_D6_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(DCMI_D7_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(DCMI_PCLK_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(DCMI_VSYNC_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(DCMI_HREF_CLK, ENABLE);

    //--------------------------------------------------------- 2. 配置 DCMI 相关引脚
    dcmi_gpio_config(DCMI_D0_PORT,    DCMI_D0_PIN,    DCMI_D0_PinSource);
    dcmi_gpio_config(DCMI_D1_PORT,    DCMI_D1_PIN,    DCMI_D1_PinSource);
    dcmi_gpio_config(DCMI_D2_PORT,    DCMI_D2_PIN,    DCMI_D2_PinSource);
    dcmi_gpio_config(DCMI_D3_PORT,    DCMI_D3_PIN,    DCMI_D3_PinSource);
    dcmi_gpio_config(DCMI_D4_PORT,    DCMI_D4_PIN,    DCMI_D4_PinSource);
    dcmi_gpio_config(DCMI_D5_PORT,    DCMI_D5_PIN,    DCMI_D5_PinSource);
    dcmi_gpio_config(DCMI_D6_PORT,    DCMI_D6_PIN,    DCMI_D6_PinSource);
    dcmi_gpio_config(DCMI_D7_PORT,    DCMI_D7_PIN,    DCMI_D7_PinSource);
    dcmi_gpio_config(DCMI_PCLK_PORT,  DCMI_PCLK_PIN,  DCMI_PCLK_PinSource);
    dcmi_gpio_config(DCMI_VSYNC_PORT, DCMI_VSYNC_PIN, DCMI_VSYNC_PinSource);
    dcmi_gpio_config(DCMI_HREF_PORT,  DCMI_HREF_PIN,  DCMI_HREF_PinSource);

    // 说明：未使用的 DCMI 高位数据线引脚（D8~D13）在本工程中分别被 BMI160(SPI2)
    //       等其他外设占用，因此这里不做任何配置，避免破坏其它外设的引脚状态。
    //       8 位模式下 DCMI 只采样 D0~D7，高位引脚的状态不影响采集。

    //--------------------------------------------------------- 3. 配置 DCMI 接口
    DCMI_DeInit();                                              // 复位 DCMI 寄存器

    DCMI_InitStructure.DCMI_CaptureMode      = DCMI_CaptureMode_SnapShot;       // 单帧采集，不能拼接多帧凑满 DMA
    DCMI_InitStructure.DCMI_SynchroMode      = DCMI_SynchroMode_Hardware;       // 硬件同步（VSYNC/HREF）
    DCMI_InitStructure.DCMI_PCKPolarity      = DCMI_PCK_POLARITY;               // 像素时钟采样边沿
    DCMI_InitStructure.DCMI_VSPolarity       = DCMI_VS_POLARITY;                // 极性按传感器选择（见 dcmi.h）
    DCMI_InitStructure.DCMI_HSPolarity       = DCMI_HSPolarity_Low;             // DCMI 低电平为空白，HREF 高时才采数据
    DCMI_InitStructure.DCMI_CaptureRate      = DCMI_CaptureRate_All_Frame;      // 每帧都采集
    DCMI_InitStructure.DCMI_ExtendedDataMode = DCMI_ExtendedDataMode_8b;        // 8 位数据宽度
    DCMI_Init(&DCMI_InitStructure);

    //--------------------------------------------------------- 4. 配置 DMA
    if (STATUS_OK != dcmi_dma_config(buffer, buffer_size))
    {
        return STATUS_TIMEOUT;
    }

    // 注意：本函数【不】使能 DCMI，DCMI 与 DMA 都保持关闭状态。
    //       原因有两个：
    //         1. DCMI 使能后部分寄存器不允许修改，采集窗口(CROP)必须在使能前配置；
    //         2. 先使能 DCMI 会让 FIFO 里残留半帧数据，导致取到的第一帧错位。
    //       真正的启动在 Camera_DcmiStart() 中完成。
    DCMI_Cmd(DISABLE);
    DCMI_CaptureCmd(DISABLE);
    DMA_Cmd(DCMI_DMA, DISABLE);

    // 走到这里 DCMI/DMA 已配置完毕，此时才登记缓冲区，
    // 这样 Camera_DcmiDeInit() 只在"确实配置过"时才去操作寄存器
    dcmi_buffer_ptr  = buffer;
    dcmi_buffer_size = buffer_size;
    dcmi_busy_flag   = 0;
#if (CAM_SENSOR == CAM_SENSOR_OV5640)
    dcmi_snapshot_counters.frames = 0;
    dcmi_snapshot_counters.vsyncs = 0;
    dcmi_snapshot_counters.errors = 0;
    dcmi_snapshot_counters.frame_cycles = 0;
    dcmi_snapshot_details.attempts = 0;
    dcmi_snapshot_details.timeouts = 0;
    dcmi_snapshot_details.hardware_errors = 0;
    dcmi_snapshot_details.stop_errors = 0;
    dcmi_snapshot_details.last_reason = 0;
    dcmi_snapshot_details.last_dcmi_cr = 0;
    dcmi_snapshot_details.last_dcmi_sr = 0;
    dcmi_snapshot_details.last_dcmi_risr = 0;
    dcmi_snapshot_details.last_dma_lisr = 0;
    dcmi_snapshot_details.last_dma_ndtr = 0;
    dcmi_snapshot_details.last_dma_cr = 0;
    dcmi_snapshot_details.last_dma_fcr = 0;
    dcmi_snapshot_details.last_capture_cycles = 0;
    dcmi_snapshot_details.max_capture_cycles = 0;
    dcmi_snapshot_details.frame_errors = 0;
    dcmi_snapshot_last_cycle = 0;
    dcmi_snapshot_fault = 0;
    dcmi_snapshot_tail_pending = 0;
#endif

    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置采集窗口（CROP）
// 参数说明     x               窗口左上角在整帧中的横坐标（像素）
// 参数说明     y               窗口左上角在整帧中的纵坐标（行）
// 参数说明     width           窗口宽度（像素）
// 参数说明     height          窗口高度（行）
// 返回参数     status_enum     STATUS_OK 成功；STATUS_PARAM 参数非法或超出范围
// 使用示例     Camera_DcmiSetCrop(0, 64, 320, 112);
// 备注信息     用于只采集画面中的一块区域，从而把一帧的字节数压进 SRAM。
//              调用时必须处于停止状态（Camera_DcmiStart 之前）；
//              若正在采集，本函数会先停止采集再配置。
//-------------------------------------------------------------------------------------------------------------------
status_enum Camera_DcmiSetCrop (uint16 x, uint16 y, uint16 width, uint16 height)
{
    DCMI_CROPInitTypeDef crop;
    uint32 row_bytes = (uint32)width * DCMI_BYTES_PER_PIXEL;
    uint32 offset_bytes = (uint32)x * DCMI_BYTES_PER_PIXEL;
    uint32 capture_bytes = row_bytes * (uint32)height;
    if (dcmi_stream_owned)
    {
        return STATUS_BUSY;
    }


    if ((0 == width) || (0 == height) || (0 != (row_bytes & 3U)) ||
        (offset_bytes > 0x3FFFU) || (row_bytes > 0x4000U) ||
        (y > 0x1FFFU) || (height > 0x4000U))
    {
        return STATUS_PARAM;
    }
    if (NULL == dcmi_buffer_ptr)
    {
        return STATUS_ERROR;
    }
    if (capture_bytes != dcmi_buffer_size)
    {
        return STATUS_PARAM;                                    // 一帧恰好填满本次 DMA 长度
    }
    if (STATUS_OK != Camera_DcmiStop())
    {
        return STATUS_TIMEOUT;
    }

    // YUV422 / RGB565 每像素 2 个 PCLK；CWSIZE 两个计数字段均为实际数量减 1。
    crop.DCMI_VerticalStartLine = y;
    crop.DCMI_HorizontalOffsetCount = (uint16)offset_bytes;
    crop.DCMI_VerticalLineCount = (uint16)(height - 1U);
    crop.DCMI_CaptureCount = (uint16)(row_bytes - 1U);
    DCMI_CROPConfig(&crop);
    DCMI_CROPCmd(ENABLE);
    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     关闭采集窗口（改为整帧输出）
// 参数说明     void
// 返回参数     status_enum     STATUS_OK 成功
// 使用示例     Camera_DcmiCropDisable();
// 备注信息     关闭后 DCMI 会把整帧全部写入缓冲区，缓冲区必须足够大
//-------------------------------------------------------------------------------------------------------------------
status_enum Camera_DcmiCropDisable (void)
{
    if (dcmi_stream_owned)
    {
        return STATUS_BUSY;
    }

    if (NULL == dcmi_buffer_ptr)
    {
        return STATUS_ERROR;
    }
    if (STATUS_OK != Camera_DcmiStop())
    {
        return STATUS_TIMEOUT;
    }
    DCMI_CROPCmd(DISABLE);
    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     启动一帧采集
// 参数说明     void
// 返回参数     status_enum     STATUS_OK 成功；STATUS_ERROR 未初始化
// 使用示例     Camera_DcmiStart();
// 备注信息     使能 DMA 数据流后，DCMI 会在下一个 VSYNC 起始处开始搬运数据
//-------------------------------------------------------------------------------------------------------------------
status_enum Camera_DcmiStart (void)
{
    status_enum result;
    if (dcmi_stream_owned)
    {
        return STATUS_BUSY;
    }

    if (NULL == dcmi_buffer_ptr)
    {
        return STATUS_ERROR;
    }
    if (dcmi_busy_flag)
    {
        return STATUS_BUSY;
    }
    // snapshot 每帧重新装载；连续采集请使用 StreamStart。
    result = dcmi_dma_reload(dcmi_buffer_ptr, dcmi_buffer_size);
    if (STATUS_OK != result)
    {
        return result;
    }

#if (CAM_SENSOR == CAM_SENSOR_OV5640)
    // 旧 FRAME/VSYNC 不能满足本次采集；DMA reload 已清 DMA 标志。
    DCMI_ClearFlag(DCMI_FLAG_OVFRI | DCMI_FLAG_ERRRI | DCMI_FLAG_FRAMERI |
                   DCMI_FLAG_VSYNCRI | DCMI_FLAG_LINERI);
    (void)DCMI->RISR;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    dcmi_snapshot_fault = 0;
    dcmi_snapshot_tail_pending = 0;
#endif
    // RM0090: CAPTURE 自行等下一帧起点；先让 DMA 就绪，不能等 FNE 后再搬运。
    DMA_Cmd(DCMI_DMA, ENABLE);
    dcmi_busy_flag = 1;
    DCMI_Cmd(ENABLE);
    DCMI_CaptureCmd(ENABLE);
    // 记下启动时刻，供上层拆分「等帧同步」与「DMA 搬运」耗时
    dcmi_start_cycle = DWT->CYCCNT;
#if (CAM_SENSOR == CAM_SENSOR_OV5640)
    dcmi_snapshot_details.attempts++;
#endif
    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     停止采集
// 参数说明     void
// 返回参数     status_enum     STATUS_OK 成功
// 使用示例     Camera_DcmiStop();
// 备注信息     先关 DCMI 停止数据输出，再关 DMA，顺序不能颠倒
//-------------------------------------------------------------------------------------------------------------------
status_enum Camera_DcmiStop (void)
{
    status_enum result;
    uint32 primask;
    if (NULL == dcmi_buffer_ptr)
    {
        return STATUS_OK;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    dcmi_stream_irq_disable();
    dcmi_stream_running = 0;
    DCMI_Cmd(DISABLE);
    DCMI_CaptureCmd(DISABLE);
    __DMB();
    __set_PRIMASK(primask);
    result = dcmi_dma_disable();
    if (STATUS_OK != result)
    {
        // EN 未确认清零，保留 owned/busy/所有缓冲区地址，禁止重配。
        if (dcmi_stream_owned && (0 == dcmi_stream_fault))
        {
            dcmi_stream_fault = 1;
            dcmi_stream_counters.errors++;
        }
        return result;
    }
    dcmi_reset_fifo();
    DMA_DoubleBufferModeCmd(DCMI_DMA, DISABLE);
    DCMI_DMA->CR &= ~DMA_SxCR_CIRC;
    DCMI->CR |= DCMI_CR_CM;                         // 后续 snapshot 仍是单帧模式。
    NVIC_ClearPendingIRQ(DMA2_Stream1_IRQn);
    NVIC_ClearPendingIRQ(DCMI_IRQn);
    dcmi_busy_flag = 0;
    dcmi_stream_owned = 0;
    dcmi_stream_ready = 0;
    dcmi_stream_buffers[0] = NULL;
    dcmi_stream_buffers[1] = NULL;
    return STATUS_OK;
}

#if (CAM_SENSOR == CAM_SENSOR_OV5640)
// Stop 确认 DMA 停止并清 FIFO 后才发布；停止失败仍保留 busy/缓冲区所有权。
static status_enum dcmi_snapshot_finish (status_enum result, uint32 reason)
{
    status_enum stopped;
    uint32 now = DWT->CYCCNT;
    uint32 capture_cycles = now - dcmi_start_cycle;
    // Stop 会清掉标志/FIFO；成功候选也先暂存，以保留随后 Stop 失败的现场。
    uint32 dcmi_cr = DCMI->CR;
    uint32 dcmi_sr = DCMI->SR;
    uint32 dcmi_risr = DCMI->RISR;
    uint32 dma_lisr = DMA2->LISR;
    uint32 dma_ndtr = DCMI_DMA->NDTR;
    uint32 dma_cr = DCMI_DMA->CR;
    uint32 dma_fcr = DCMI_DMA->FCR;

    dcmi_snapshot_details.last_capture_cycles = capture_cycles;
    if (capture_cycles > dcmi_snapshot_details.max_capture_cycles)
    {
        dcmi_snapshot_details.max_capture_cycles = capture_cycles;
    }
    stopped = Camera_DcmiStop();
    if (STATUS_OK != stopped)
    {
        reason |= DCMI_SNAPSHOT_REASON_STOP_ERROR;
        result = stopped;
    }
    if (STATUS_OK == result)
    {
        now = DWT->CYCCNT;
        if (dcmi_snapshot_counters.frames)
        {
            dcmi_snapshot_counters.frame_cycles = now - dcmi_snapshot_last_cycle;
        }
        dcmi_snapshot_last_cycle = now;
        dcmi_snapshot_counters.frames++;
    }
    else if (0 == dcmi_snapshot_fault)
    {
        dcmi_snapshot_fault = 1;
        dcmi_snapshot_counters.errors++;
        if (reason & DCMI_SNAPSHOT_REASON_TIMEOUT)
        {
            dcmi_snapshot_details.timeouts++;
        }
        if (reason & DCMI_SNAPSHOT_REASON_HW_ERROR)
        {
            dcmi_snapshot_details.hardware_errors++;
        }
        if (reason & DCMI_SNAPSHOT_REASON_STOP_ERROR)
        {
            dcmi_snapshot_details.stop_errors++;
        }
        if (reason & (DCMI_SNAPSHOT_REASON_FRAME_ERROR | DCMI_SNAPSHOT_REASON_SHORT_FRAME))
        {
            dcmi_snapshot_details.frame_errors++;
        }
        dcmi_snapshot_details.last_reason = reason;
        dcmi_snapshot_details.last_dcmi_cr = dcmi_cr;
        dcmi_snapshot_details.last_dcmi_sr = dcmi_sr;
        dcmi_snapshot_details.last_dcmi_risr = dcmi_risr;
        dcmi_snapshot_details.last_dma_lisr = dma_lisr;
        dcmi_snapshot_details.last_dma_ndtr = dma_ndtr;
        dcmi_snapshot_details.last_dma_cr = dma_cr;
        dcmi_snapshot_details.last_dma_fcr = dma_fcr;
    }
    return result;
}
#endif

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     阻塞等待一帧采集完成
// 参数说明     timeout_ms      超时时间，单位：ms；传 0 表示不等待直接查询
// 返回参数     status_enum     STATUS_OK 采集完成；STATUS_TIMEOUT 超时；STATUS_ERROR 未初始化
// 使用示例     Camera_DcmiWaitFrame(500);
// 备注信息     OV5640 同时等帧结束、DMA 完成和 FIFO 排空；OV7670 保持既有 TC 判定
//-------------------------------------------------------------------------------------------------------------------
status_enum Camera_DcmiWaitFrame (uint32 timeout_ms)
{
#if (CAM_SENSOR == CAM_SENSOR_OV5640)
    uint32 waited_from = DWT->CYCCNT;
    uint32 cycles_per_ms = SystemCoreClock / 1000U;
    uint32 timeout_cycles;
    if (!cycles_per_ms || timeout_ms > 0x7FFFFFFFU / cycles_per_ms)
    {
        return STATUS_PARAM;
    }
    timeout_cycles = timeout_ms * cycles_per_ms;
#else
    uint32 elapsed = 0;
#endif
    if (dcmi_stream_owned)
    {
        return STATUS_BUSY;
    }

    if ((NULL == dcmi_buffer_ptr) || (0 == dcmi_busy_flag))
    {
        return STATUS_ERROR;
    }
    for (;;)
    {
#if (CAM_SENSOR == CAM_SENSOR_OV5640)
        // 这是轮询看见的 VSYNC 事件数；同一轮询间的多个事件会合并，不能作为帧率。
        if (SET == DCMI_GetFlagStatus(DCMI_FLAG_VSYNCRI))
        {
            DCMI_ClearFlag(DCMI_FLAG_VSYNCRI);
            (void)DCMI->RISR;
            dcmi_snapshot_counters.vsyncs++;
        }
        if (dcmi_snapshot_fault || dcmi_stream_hw_error())
        {
            return dcmi_snapshot_finish(STATUS_ERROR, DCMI_SNAPSHOT_REASON_HW_ERROR);
        }
        // RM0090 15.8.3: FRAME 也可能来自空/短裁剪窗口，不能单独证明缓冲区完整。
        // 10.3.12: 提前停 DMA 后的 FIFO flush 也可置 TC，因此同时要求 NDTR 为零。
        if ((SET == DMA_GetFlagStatus(DCMI_DMA, DCMI_DMA_TC_FLAG)) &&
            (SET == DCMI_GetFlagStatus(DCMI_FLAG_FRAMERI)) &&
            (0U == DMA_GetCurrDataCounter(DCMI_DMA)) &&
            (RESET == DCMI_GetFlagStatus(DCMI_FLAG_FNE)))
        {
            // 两个完成标志无固定先后；最后复查错误，不能交付溢出或同步错误的图像。
            if (dcmi_stream_hw_error())
            {
                return dcmi_snapshot_finish(STATUS_ERROR, DCMI_SNAPSHOT_REASON_HW_ERROR);
            }
            return dcmi_snapshot_finish(STATUS_OK, 0U);
        }
        // 实机已见 FRAME/TC/NDTR0，但 DMA 与 CAPTURE 都停下后 FNE 仍非空。
        // 此时没有 DMA 读者，继续等整秒不能排空；先给状态跨时钟同步留 100us。
        // 持续满足终态则丢弃此帧并复位 FIFO，不把清尾当作图像完整的证据。
        if ((SET == DCMI_GetFlagStatus(DCMI_FLAG_FRAMERI)) &&
            (0U == (DCMI->CR & DCMI_CR_CAPTURE)) &&
            (SET == DMA_GetFlagStatus(DCMI_DMA, DCMI_DMA_TC_FLAG)) &&
            (0U == DMA_GetCurrDataCounter(DCMI_DMA)) &&
            (DISABLE == DMA_GetCmdStatus(DCMI_DMA)) &&
            (SET == DCMI_GetFlagStatus(DCMI_FLAG_FNE)))
        {
            if (1U != dcmi_snapshot_tail_pending)
            {
                dcmi_snapshot_tail_pending = 1U;
                dcmi_snapshot_tail_cycle = DWT->CYCCNT;
            }
            else if ((uint32)(DWT->CYCCNT - dcmi_snapshot_tail_cycle) >=
                     ((cycles_per_ms + 9U) / 10U))
            {
                if (dcmi_stream_hw_error())
                {
                    return dcmi_snapshot_finish(STATUS_ERROR, DCMI_SNAPSHOT_REASON_HW_ERROR);
                }
                return dcmi_snapshot_finish(STATUS_ERROR, DCMI_SNAPSHOT_REASON_FRAME_ERROR);
            }
        }
        else if ((SET == DCMI_GetFlagStatus(DCMI_FLAG_FRAMERI)) &&
                 (0U == (DCMI->CR & DCMI_CR_CAPTURE)) &&
                 (RESET == DCMI_GetFlagStatus(DCMI_FLAG_FNE)) &&
                 (0U != DMA_GetCurrDataCounter(DCMI_DMA)))
        {
            uint32 remaining = DMA_GetCurrDataCounter(DCMI_DMA);
            // 实机短帧：FRAME已到、CAPTURE停止、DCMI FIFO空，但NDTR仍非零。
            // DMA FIFO可暂存少量尾字，不能立即断言短帧；给尾部搬运100us，
            // 每次NDTR继续前进均重新计时。确认不再前进才丢弃，不交付半帧。
            if ((2U != dcmi_snapshot_tail_pending) || (remaining != dcmi_snapshot_tail_ndtr))
            {
                dcmi_snapshot_tail_pending = 2U;
                dcmi_snapshot_tail_ndtr = remaining;
                dcmi_snapshot_tail_cycle = DWT->CYCCNT;
            }
            else if ((uint32)(DWT->CYCCNT - dcmi_snapshot_tail_cycle) >=
                     ((cycles_per_ms + 9U) / 10U))
            {
                if (dcmi_stream_hw_error())
                {
                    return dcmi_snapshot_finish(STATUS_ERROR, DCMI_SNAPSHOT_REASON_HW_ERROR);
                }
                return dcmi_snapshot_finish(STATUS_ERROR, DCMI_SNAPSHOT_REASON_SHORT_FRAME);
            }
        }
        else
        {
            dcmi_snapshot_tail_pending = 0U;
        }
#else
        // 先查错误，不能把已经溢出的图像判成成功。
        if ((SET == DMA_GetFlagStatus(DCMI_DMA, DMA_FLAG_TEIF1)) ||
            (SET == DMA_GetFlagStatus(DCMI_DMA, DMA_FLAG_DMEIF1)) ||
            (SET == DMA_GetFlagStatus(DCMI_DMA, DMA_FLAG_FEIF1)) ||
            (SET == DCMI_GetFlagStatus(DCMI_FLAG_OVFRI)) ||
            (SET == DCMI_GetFlagStatus(DCMI_FLAG_ERRRI)))
        {
            Camera_DcmiStop();
            return STATUS_ERROR;
        }
        if (SET == DMA_GetFlagStatus(DCMI_DMA, DCMI_DMA_TC_FLAG))
        {
            return Camera_DcmiStop();
        }
#endif
        if (0 == timeout_ms)
        {
            return STATUS_TIMEOUT;                              // 直接查询不终止正在进行的采集
        }
#if (CAM_SENSOR == CAM_SENSOR_OV5640)
        if ((uint32)(DWT->CYCCNT - waited_from) >= timeout_cycles)
        {
            // 保留完整性条件与真实超时预算；5us轮询减少帧尾检测延迟（实测VSYNC低脉冲约37us）。
            return dcmi_snapshot_finish(STATUS_TIMEOUT, DCMI_SNAPSHOT_REASON_TIMEOUT);
        }
        if (NULL != dcmi_wait_hook) { dcmi_wait_hook(5U); }
        DelayUs(5U);
#else
        if (elapsed >= timeout_ms)
        {
            Camera_DcmiStop();
            return STATUS_TIMEOUT;
        }
        if (NULL != dcmi_wait_hook) { dcmi_wait_hook(1000); }
        DelayUs(1000);
        elapsed++;
#endif
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     采集一帧图像（完整流程）
// 参数说明     timeout_ms      超时时间，单位：ms
// 返回参数     status_enum     STATUS_OK 成功；STATUS_TIMEOUT 超时；STATUS_ERROR 未初始化
// 使用示例     Camera_DcmiCaptureFrame(500);
// 备注信息     使用 Camera_DcmiInit() 时绑定的缓冲区与长度，可直接重复调用实现连续取图；
//              每次采集前都会重装 DMA，无需重新初始化
//-------------------------------------------------------------------------------------------------------------------
status_enum Camera_DcmiCaptureFrame (uint32 timeout_ms)
{
    status_enum result;
#if (CAM_SENSOR == CAM_SENSOR_OV5640)
    uint32 cycles_per_ms = SystemCoreClock / 1000U;
    if (!cycles_per_ms || timeout_ms > 0x7FFFFFFFU / cycles_per_ms)
    {
        return STATUS_PARAM;  // 非法超时不能启动硬件后遗留busy状态。
    }
#endif
    result = Camera_DcmiStart();
    if (STATUS_OK != result)
    {
        return result;
    }
    result = Camera_DcmiWaitFrame(timeout_ms);
    // 完整采集接口返回时必须释放硬件；直接查询语义只属于 WaitFrame(0)。
    if ((0 == timeout_ms) && (STATUS_TIMEOUT == result))
    {
#if (CAM_SENSOR == CAM_SENSOR_OV5640)
        result = dcmi_snapshot_finish(result, DCMI_SNAPSHOT_REASON_TIMEOUT);
#else
        Camera_DcmiStop();
#endif
    }
    return result;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     查询是否正在采集
// 参数说明     void
// 返回参数     uint8           1 = 正在采集，0 = 空闲
// 使用示例     if (Camera_DcmiGetBusy()) { /* 等待中 */ }
// 备注信息     -
//-------------------------------------------------------------------------------------------------------------------
/* Runtime edge changes are permitted only after all DMA ownership is released. */
/* Rebind an idle snapshot without reinitializing geometry or diagnostics.
 * Hardware receives the address on Start; current/stream DMA must be stopped. */
status_enum Camera_DcmiSnapshotSetBuffer(void *buffer, uint32 size)
{
    if (dcmi_busy_flag || dcmi_stream_owned) { return STATUS_BUSY; }
    if (NULL == dcmi_buffer_ptr) { return STATUS_ERROR; }
    if (NULL == buffer || ((uint32)buffer & 3U) || size != dcmi_buffer_size)
    { return STATUS_PARAM; }
    dcmi_buffer_ptr = (uint8 *)buffer;
    __DMB();
    return STATUS_OK;
}

status_enum Camera_DcmiSetPixelClockEdge(uint8 rising)
{
    status_enum stopped;
    if (rising > 1U) { return STATUS_PARAM; }
    if (dcmi_busy_flag || dcmi_stream_owned) { return STATUS_BUSY; }
    if (NULL == dcmi_buffer_ptr) { return STATUS_ERROR; }
    stopped = Camera_DcmiStop();
    if (stopped != STATUS_OK) { return stopped; }
    if (rising) { DCMI->CR |= DCMI_CR_PCKPOL; }
    else { DCMI->CR &= ~DCMI_CR_PCKPOL; }
    return STATUS_OK;
}

uint8 Camera_DcmiGetBusy (void)
{
    return dcmi_busy_flag;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     注册等待采集期间的回调
// 参数说明     hook            回调函数指针（参数为本次占用时长 us）；传 NULL 取消
// 返回参数     void
// 使用示例     Camera_DcmiSetWaitHook(NULL);             // 无额外轮询服务
// 备注信息     兼容现有接口，仅作可选轮询服务；回调应尽快返回。
//              XCLK 必须由硬件持续输出，不能依靠此钩子提供时钟。
//              驱动每次轮询另延时 1ms，回调执行时间会增加实际等待时长。
//-------------------------------------------------------------------------------------------------------------------
void Camera_DcmiSetWaitHook (void (*hook)(uint32 us))
{
    dcmi_wait_hook = hook;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     关闭 DCMI 并释放绑定的缓冲区
// 参数说明     void
// 返回参数     status_enum     STATUS_OK 成功
// 使用示例     Camera_DcmiDeInit();
// 备注信息     与 Camera_DcmiInit() 配对使用。摄像头初始化失败需要重试时，
//              先调用本函数把 DCMI 停干净，再重新 Camera_DcmiInit()，
//              避免残留的采集中断或 DMA 配置影响下一次初始化。
//              本函数不改变引脚复用状态（下次初始化会重新配置）。
//-------------------------------------------------------------------------------------------------------------------
status_enum Camera_DcmiDeInit (void)
{
    status_enum result;
    if (NULL == dcmi_buffer_ptr)
    {
        dcmi_busy_flag = 0;
        return STATUS_OK;
    }
    result = Camera_DcmiStop();
    if (STATUS_OK != result)
    {
        return result;
    }
    DCMI_DeInit();
    DMA_DeInit(DCMI_DMA);
    DMA_ClearFlag(DCMI_DMA, DCMI_DMA_ALL_FLAGS);
    dcmi_buffer_ptr = NULL;
    dcmi_buffer_size = 0;
    dcmi_busy_flag = 0;
    dcmi_wait_hook = NULL;
    return STATUS_OK;
}

/*********************************************************************************************************************
* 连续采集：硬件双缓冲；DMA TC 只发布最新完成帧，调用者复制后必须 Validate。
* 数据格式仍是每像素 2 字节的 YUV422/RGB565。这里不执行灰度转换。
*********************************************************************************************************************/
static status_enum dcmi_stream_start (void *buffer0, void *buffer1, uint32 buffer_size,
                                     uint16 x, uint16 y, uint16 width, uint16 height, uint8 crop)
{
    status_enum result;
    NVIC_InitTypeDef irq;
    uint32 address0 = (uint32)buffer0;
    uint32 address1 = (uint32)buffer1;
    uint32 row_bytes = (uint32)width * DCMI_BYTES_PER_PIXEL;
    uint32 offset_bytes = (uint32)x * DCMI_BYTES_PER_PIXEL;

    if (dcmi_stream_owned || dcmi_busy_flag)
    {
        return STATUS_BUSY;
    }
    if ((NULL == buffer0) || (NULL == buffer1) || (0 == buffer_size) ||
        ((address0 | address1 | buffer_size) & 3U) ||
        ((buffer_size / 4U) > 0xFFFFU) ||
        (address0 > (0xFFFFFFFFU - buffer_size)) ||
        (address1 > (0xFFFFFFFFU - buffer_size)) ||
        ((address0 < address1 + buffer_size) && (address1 < address0 + buffer_size)) ||
        (0 == width) || (0 == height) || (row_bytes & 3U) ||
        (offset_bytes > 0x3FFFU) || (row_bytes > 0x4000U) ||
        (y > 0x1FFFU) || (height > 0x4000U) ||
        (row_bytes * (uint32)height != buffer_size) || (SystemCoreClock < 1000U))
    {
        return STATUS_PARAM;
    }
    result = Camera_DcmiInit(buffer0, buffer_size);
    if (STATUS_OK != result)
    {
        return result;
    }
    result = crop ? Camera_DcmiSetCrop(x, y, width, height) : Camera_DcmiCropDisable();
    if (STATUS_OK != result)
    {
        return result;
    }

    // Init/SetCrop 均保持硬件关闭，此时才能修改 CM、DBM、CIRC 和 M1AR。
    DCMI->CR &= ~DCMI_CR_CM;
    DCMI_DMA->CR |= DMA_SxCR_CIRC;
    DMA_DoubleBufferModeConfig(DCMI_DMA, address1, DMA_Memory_0);
    DMA_DoubleBufferModeCmd(DCMI_DMA, ENABLE);
    DMA_ClearFlag(DCMI_DMA, DCMI_DMA_ALL_FLAGS);
    DCMI_ClearFlag(DCMI_FLAG_OVFRI | DCMI_FLAG_ERRRI | DCMI_FLAG_FRAMERI |
                   DCMI_FLAG_VSYNCRI | DCMI_FLAG_LINERI);
    NVIC_ClearPendingIRQ(DMA2_Stream1_IRQn);
    NVIC_ClearPendingIRQ(DCMI_IRQn);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    dcmi_stream_buffers[0] = (uint8 *)buffer0;
    dcmi_stream_buffers[1] = (uint8 *)buffer1;
    dcmi_stream_sequence = 0;
    dcmi_stream_generation++;                    // 拒绝前一代流留下的 frame_view。
    dcmi_stream_last_cycle = 0;
    dcmi_stream_index = 0;
    dcmi_stream_ready = 0;
    dcmi_stream_fault = 0;
    dcmi_stream_counters.frames = 0;
    dcmi_stream_counters.vsyncs = 0;
    dcmi_stream_counters.errors = 0;
    dcmi_stream_counters.frame_cycles = 0;
    dcmi_stream_owned = 1;
    dcmi_stream_running = 1;
    dcmi_busy_flag = 1;
    __DMB();

    // 两个 IRQ 同优先级，互不嵌套；没有像素级中断。
    irq.NVIC_IRQChannelPreemptionPriority = 5;
    irq.NVIC_IRQChannelSubPriority = 0;
    irq.NVIC_IRQChannelCmd = ENABLE;
    irq.NVIC_IRQChannel = DMA2_Stream1_IRQn;
    NVIC_Init(&irq);
    irq.NVIC_IRQChannel = DCMI_IRQn;
    NVIC_Init(&irq);
    DMA_ITConfig(DCMI_DMA, DCMI_STREAM_DMA_IRQS, ENABLE);
    DCMI_ITConfig(DCMI_STREAM_DCMI_IRQS, ENABLE);
    DMA_Cmd(DCMI_DMA, ENABLE);
    DCMI_Cmd(ENABLE);
    DCMI_CaptureCmd(ENABLE);
    return STATUS_OK;
}

status_enum Camera_DcmiStreamStart (void *buffer0, void *buffer1, uint32 buffer_size,
                                   uint16 x, uint16 y, uint16 width, uint16 height)
{
    return dcmi_stream_start(buffer0, buffer1, buffer_size, x, y, width, height, 1U);
}

status_enum Camera_DcmiStreamStartFullFrame (void *buffer0, void *buffer1, uint32 buffer_size,
                                            uint16 width, uint16 height)
{
    return dcmi_stream_start(buffer0, buffer1, buffer_size, 0U, 0U, width, height, 0U);
}

void DMA2_Stream1_IRQHandler (void)
{
    uint32 now;
    if (0 == dcmi_stream_owned)
    {
        DMA_ClearFlag(DCMI_DMA, DCMI_DMA_ALL_FLAGS);
        return;
    }
    if (dcmi_stream_hw_error())
    {
        dcmi_stream_fail();
        return;
    }
    if (dcmi_stream_running && (SET == DMA_GetFlagStatus(DCMI_DMA, DCMI_DMA_TC_FLAG)))
    {
        // TC 后 CT 已指向下一块正在写入的缓存，完成的是另一块。
        DMA_ClearFlag(DCMI_DMA, DCMI_DMA_TC_FLAG);
        now = DWT->CYCCNT;
        if (dcmi_stream_ready)
        {
            dcmi_stream_counters.frame_cycles = now - dcmi_stream_last_cycle;
        }
        dcmi_stream_last_cycle = now;
        dcmi_stream_index = (uint8)(DMA_GetCurrentMemoryTarget(DCMI_DMA) ^ 1U);
        dcmi_stream_sequence++;
        dcmi_stream_counters.frames++;
        __DMB();
        dcmi_stream_ready = 1;
    }
}

void DCMI_IRQHandler (void)
{
    if (0 == dcmi_stream_owned)
    {
        DCMI_ClearFlag(DCMI_FLAG_OVFRI | DCMI_FLAG_ERRRI | DCMI_FLAG_VSYNCRI);
        return;
    }
    if (dcmi_stream_hw_error())
    {
        dcmi_stream_fail();
        return;
    }
    if (dcmi_stream_running && (SET == DCMI_GetFlagStatus(DCMI_FLAG_VSYNCRI)))
    {
        DCMI_ClearFlag(DCMI_FLAG_VSYNCRI);
        dcmi_stream_counters.vsyncs++;
    }
}

// PRIMASK 只保护 CPU 发布的元数据；DMA 不会随关中断停止，因此还要核对 TC/CT。
static uint8 dcmi_stream_view_valid (const dcmi_frame_view *frame)
{
    uint8 target;
    if ((0 == dcmi_stream_owned) || (0 == dcmi_stream_running) || dcmi_stream_fault ||
        (0 == dcmi_stream_ready) || (NULL == frame) || (frame->index > 1U) ||
        (frame->sequence != dcmi_stream_sequence) ||
        (frame->generation != dcmi_stream_generation) ||
        (frame->index != dcmi_stream_index) ||
        (frame->data != dcmi_stream_buffers[frame->index]))
    {
        return 0;
    }
    target = (uint8)DMA_GetCurrentMemoryTarget(DCMI_DMA);
    if ((target == frame->index) || dcmi_stream_hw_error() ||
        (SET == DMA_GetFlagStatus(DCMI_DMA, DCMI_DMA_TC_FLAG)))
    {
        return 0;
    }
    __DMB();
    // 再取 CT，覆盖 TC 尚未由 ISR 处理以及核对期间发生切换的情况。
    return (uint8)((target == DMA_GetCurrentMemoryTarget(DCMI_DMA)) &&
                   (RESET == DMA_GetFlagStatus(DCMI_DMA, DCMI_DMA_TC_FLAG)) &&
                   (0 == dcmi_stream_hw_error()));
}

status_enum Camera_DcmiStreamAcquire (uint32 after_sequence, dcmi_frame_view *frame,
                                     uint32 timeout_ms)
{
    uint32 start;
    uint32 cycles_per_ms = SystemCoreClock / 1000U;
    uint32 timeout_cycles;
    uint32 primask;
    uint8 valid;
    dcmi_frame_view candidate;
    if ((NULL == frame) || (0 == cycles_per_ms) ||
        (timeout_ms > (0x7FFFFFFFU / cycles_per_ms)))
    {
        return STATUS_PARAM;
    }
    timeout_cycles = timeout_ms * cycles_per_ms;
    start = DWT->CYCCNT;
    for (;;)
    {
        primask = __get_PRIMASK();
        __disable_irq();
        if ((0 == dcmi_stream_owned) || (0 == dcmi_stream_running) || dcmi_stream_fault)
        {
            __set_PRIMASK(primask);
            return STATUS_ERROR;
        }
        if (dcmi_stream_hw_error())
        {
            dcmi_stream_fail();
            __set_PRIMASK(primask);
            return STATUS_ERROR;
        }
        candidate.sequence = dcmi_stream_sequence;
        candidate.generation = dcmi_stream_generation;
        candidate.index = dcmi_stream_index;
        candidate.data = dcmi_stream_buffers[candidate.index];
        valid = (uint8)((candidate.sequence != after_sequence) &&
                         dcmi_stream_view_valid(&candidate));
        if (valid)
        {
            *frame = candidate;
        }
        __set_PRIMASK(primask);
        if (valid)
        {
            return STATUS_OK;
        }
        if ((0 == timeout_ms) || ((uint32)(DWT->CYCCNT - start) >= timeout_cycles))
        {
            return STATUS_TIMEOUT;
        }
        DelayUs(10);
    }
}

uint8 Camera_DcmiStreamValidate (const dcmi_frame_view *frame)
{
    uint32 primask = __get_PRIMASK();
    uint8 valid;
    // 调用者复制到私有暂存区的读取必须先完成，再验证此帧未被复用。
    __DMB();
    __disable_irq();
    valid = dcmi_stream_view_valid(frame);
    __set_PRIMASK(primask);
    return valid;
}

void Camera_DcmiStreamGetStats (dcmi_stream_stats *stats)
{
    uint32 primask;
    if (NULL == stats)
    {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    stats->frames = dcmi_stream_counters.frames;
    stats->vsyncs = dcmi_stream_counters.vsyncs;
    stats->errors = dcmi_stream_counters.errors;
    stats->frame_cycles = dcmi_stream_counters.frame_cycles;
    __set_PRIMASK(primask);
}

// OV5640 单帧统计独立于连续流；停止和重复采集不清零，成功 Init 才清零。
void Camera_DcmiSnapshotGetStats (dcmi_stream_stats *stats)
{
    uint32 primask;
    if (NULL == stats)
    {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
#if (CAM_SENSOR == CAM_SENSOR_OV5640)
    stats->frames = dcmi_snapshot_counters.frames;
    stats->vsyncs = dcmi_snapshot_counters.vsyncs;
    stats->errors = dcmi_snapshot_counters.errors;
    stats->frame_cycles = dcmi_snapshot_counters.frame_cycles;
#else
    stats->frames = 0;
    stats->vsyncs = 0;
    stats->errors = 0;
    stats->frame_cycles = 0;
#endif
    __set_PRIMASK(primask);
}


// 明确逐字段复制 volatile 状态；调用者得到同一次中断保护区内的完整快照。
void Camera_DcmiSnapshotGetDiagnostics (dcmi_snapshot_diagnostics *diagnostics)
{
    uint32 primask;
    if (NULL == diagnostics)
    {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
#if (CAM_SENSOR == CAM_SENSOR_OV5640)
    diagnostics->attempts = dcmi_snapshot_details.attempts;
    diagnostics->timeouts = dcmi_snapshot_details.timeouts;
    diagnostics->hardware_errors = dcmi_snapshot_details.hardware_errors;
    diagnostics->stop_errors = dcmi_snapshot_details.stop_errors;
    diagnostics->last_reason = dcmi_snapshot_details.last_reason;
    diagnostics->last_dcmi_cr = dcmi_snapshot_details.last_dcmi_cr;
    diagnostics->last_dcmi_sr = dcmi_snapshot_details.last_dcmi_sr;
    diagnostics->last_dcmi_risr = dcmi_snapshot_details.last_dcmi_risr;
    diagnostics->last_dma_lisr = dcmi_snapshot_details.last_dma_lisr;
    diagnostics->last_dma_ndtr = dcmi_snapshot_details.last_dma_ndtr;
    diagnostics->last_dma_cr = dcmi_snapshot_details.last_dma_cr;
    diagnostics->last_dma_fcr = dcmi_snapshot_details.last_dma_fcr;
    diagnostics->last_capture_cycles = dcmi_snapshot_details.last_capture_cycles;
    diagnostics->max_capture_cycles = dcmi_snapshot_details.max_capture_cycles;
    diagnostics->frame_errors = dcmi_snapshot_details.frame_errors;
#else
    diagnostics->attempts = 0;
    diagnostics->timeouts = 0;
    diagnostics->hardware_errors = 0;
    diagnostics->stop_errors = 0;
    diagnostics->last_reason = 0;
    diagnostics->last_dcmi_cr = 0;
    diagnostics->last_dcmi_sr = 0;
    diagnostics->last_dcmi_risr = 0;
    diagnostics->last_dma_lisr = 0;
    diagnostics->last_dma_ndtr = 0;
    diagnostics->last_dma_cr = 0;
    diagnostics->last_dma_fcr = 0;
    diagnostics->last_capture_cycles = 0;
    diagnostics->max_capture_cycles = 0;
    diagnostics->frame_errors = 0;
#endif
    __set_PRIMASK(primask);
}
