/*********************************************************************************************************************
* 文件名称          dcmi.h
* 公司名称          中国海洋大学（培训工程）
* 代码风格          与工程既有驱动（Drive/ 目录）保持一致
* 版本信息          V1.0
* 编写作者          沧海一粟
* 编写日期          2026-09-14
* 修改记录
* 功能描述          DCMI 驱动头文件：STM32F407 数字摄像头接口 + DMA2 搬运
* 硬件连接          D0~D3  -> PC6  / PC7  / PC8  / PC9      （DCMI_D0~D3，AF13）
*                   D4     -> PE4                        （DCMI_D4，AF13）
*                   D5     -> PB6                        （DCMI_D5，AF13）
*                   D6~D7  -> PE5  / PE6                 （DCMI_D6~D7，AF13）
*                   PCLK   -> PA6                        （DCMI_PIXCLK，AF13）
*                   VSYNC  -> PB7                        （DCMI_VSYNC，AF13）
*                   HREF   -> PA4                        （DCMI_HSYNC，AF13）
*                   DMA    -> DMA2_Stream1 / Channel 1
* 说明              本驱动按 YUV422 / RGB565 总线（每像素 2 字节）计算裁剪和 DMA 长度；
*                  裁剪宽度必须为偶数，缓存长度须与裁剪后的图像字节数一致。
*
*                  【引脚占用提示】D0 使用的 PC6 早期曾是呼吸灯 PWM（TIM3_CH1）输出脚，
*                  该演示模块已于 2026-09-16 代码整理移除；不要把 PC6 再配成其它
*                  复用功能，否则摄像头 D0 将采集不到正确数据。
*********************************************************************************************************************/

#ifndef _DCMI_H_
#define _DCMI_H_

#include "cam_select.h"
#include "common_typedef.h"

/*********************************************************************************************************************
*                                              配置宏定义
*********************************************************************************************************************/

//--------------------------------------------------------- 数据线 D0 ~ D7
#define DCMI_D0_PIN                 GPIO_Pin_6                  // D0 引脚
#define DCMI_D0_PORT                GPIOC                       // D0 端口
#define DCMI_D0_CLK                 RCC_AHB1Periph_GPIOC        // D0 端口时钟
#define DCMI_D0_PinSource           GPIO_PinSource6             // D0 引脚号

#define DCMI_D1_PIN                 GPIO_Pin_7                  // D1 引脚
#define DCMI_D1_PORT                GPIOC                       // D1 端口
#define DCMI_D1_CLK                 RCC_AHB1Periph_GPIOC        // D1 端口时钟
#define DCMI_D1_PinSource           GPIO_PinSource7             // D1 引脚号

#define DCMI_D2_PIN                 GPIO_Pin_8                  // D2 引脚
#define DCMI_D2_PORT                GPIOC                       // D2 端口
#define DCMI_D2_CLK                 RCC_AHB1Periph_GPIOC        // D2 端口时钟
#define DCMI_D2_PinSource           GPIO_PinSource8             // D2 引脚号

#define DCMI_D3_PIN                 GPIO_Pin_9                  // D3 引脚
#define DCMI_D3_PORT                GPIOC                       // D3 端口
#define DCMI_D3_CLK                 RCC_AHB1Periph_GPIOC        // D3 端口时钟
#define DCMI_D3_PinSource           GPIO_PinSource9             // D3 引脚号

#define DCMI_D4_PIN                 GPIO_Pin_4                  // D4 引脚
#define DCMI_D4_PORT                GPIOE                       // D4 端口
#define DCMI_D4_CLK                 RCC_AHB1Periph_GPIOE        // D4 端口时钟
#define DCMI_D4_PinSource           GPIO_PinSource4             // D4 引脚号

#define DCMI_D5_PIN                 GPIO_Pin_6                  // D5 引脚
#define DCMI_D5_PORT                GPIOB                       // D5 端口
#define DCMI_D5_CLK                 RCC_AHB1Periph_GPIOB        // D5 端口时钟
#define DCMI_D5_PinSource           GPIO_PinSource6             // D5 引脚号

#define DCMI_D6_PIN                 GPIO_Pin_5                  // D6 引脚
#define DCMI_D6_PORT                GPIOE                       // D6 端口
#define DCMI_D6_CLK                 RCC_AHB1Periph_GPIOE        // D6 端口时钟
#define DCMI_D6_PinSource           GPIO_PinSource5             // D6 引脚号

#define DCMI_D7_PIN                 GPIO_Pin_6                  // D7 引脚
#define DCMI_D7_PORT                GPIOE                       // D7 端口
#define DCMI_D7_CLK                 RCC_AHB1Periph_GPIOE        // D7 端口时钟
#define DCMI_D7_PinSource           GPIO_PinSource6             // D7 引脚号

//--------------------------------------------------------- 同步信号
#define DCMI_PCLK_PIN               GPIO_Pin_6                  // PCLK（像素时钟）引脚
#define DCMI_PCLK_PORT              GPIOA                       // PCLK 端口
#define DCMI_PCLK_CLK               RCC_AHB1Periph_GPIOA        // PCLK 端口时钟
#define DCMI_PCLK_PinSource         GPIO_PinSource6             // PCLK 引脚号

#define DCMI_VSYNC_PIN              GPIO_Pin_7                  // VSYNC（帧同步）引脚
#define DCMI_VSYNC_PORT             GPIOB                       // VSYNC 端口
#define DCMI_VSYNC_CLK              RCC_AHB1Periph_GPIOB        // VSYNC 端口时钟
#define DCMI_VSYNC_PinSource        GPIO_PinSource7             // VSYNC 引脚号

#define DCMI_HREF_PIN               GPIO_Pin_4                  // HREF（行同步）引脚
#define DCMI_HREF_PORT              GPIOA                       // HREF 端口
#define DCMI_HREF_CLK               RCC_AHB1Periph_GPIOA        // HREF 端口时钟
#define DCMI_HREF_PinSource         GPIO_PinSource4             // HREF 引脚号

#define DCMI_GPIO_AF                GPIO_AF_DCMI                // 上述引脚统一复用为 DCMI（AF13）

//--------------------------------------------------------- DMA 配置
#define DCMI_DMA                    DMA2_Stream1                // DCMI 对应的 DMA 数据流
#define DCMI_DMA_CHANNEL            DMA_Channel_1               // DCMI 对应的 DMA 通道
#define DCMI_DMA_CLK                RCC_AHB1Periph_DMA2         // DMA2 时钟
#define DCMI_DMA_TC_FLAG            DMA_FLAG_TCIF1              // 数据流 1 传输完成标志
#define DCMI_DMA_ERROR_FLAGS        (DMA_FLAG_TEIF1 | DMA_FLAG_DMEIF1 | DMA_FLAG_FEIF1)
#define DCMI_DMA_ALL_FLAGS          (DCMI_DMA_ERROR_FLAGS | DMA_FLAG_HTIF1 | DMA_FLAG_TCIF1)
#define DCMI_DMA_STOP_TIMEOUT_US    1000U                       // 数据流关闭等待上限
#define DCMI_BYTES_PER_PIXEL        2U                          // YUV422/RGB565 总线均为2字节；不等于上层Gray8输出字节数

//--------------------------------------------------------- DCMI 采样参数
// OV5640采用微雪F407的Rising/VS Low；仍需当前板验收图像质量。
#if (CAM_SENSOR == CAM_SENSOR_OV5640)
#ifndef DCMI_PCK_POLARITY
#define DCMI_PCK_POLARITY           DCMI_PCKPolarity_Rising
#endif
#define DCMI_VS_POLARITY            DCMI_VSPolarity_Low
#else
#define DCMI_PCK_POLARITY           DCMI_PCKPolarity_Falling     // OV7670 已验收
#define DCMI_VS_POLARITY            DCMI_VSPolarity_High
#endif

/*********************************************************************************************************************
*                                              函数声明
*********************************************************************************************************************/

status_enum     Camera_DcmiInit           (void *buffer, uint32 buffer_size);     // 缓存必须 4 字节对齐，长度为 4 的倍数且不超过 65535 个字
status_enum     Camera_DcmiDeInit         (void);                                 // 关闭 DCMI 并解除缓冲区绑定（初始化重试前调用）
status_enum     Camera_DcmiSetCrop        (uint16 x, uint16 y, uint16 width, uint16 height);  // 设置采集窗口（在整帧中的位置与大小）
status_enum     Camera_DcmiCropDisable    (void);                                 // 关闭采集窗口，改为整帧输出
status_enum     Camera_DcmiStart          (void);                                 // 启动一帧采集
status_enum     Camera_DcmiStop           (void);                                 // 停止采集
status_enum     Camera_DcmiWaitFrame      (uint32 timeout_ms);                    // 阻塞等待一帧采集完成
status_enum Camera_DcmiSnapshotSetBuffer(void *buffer, uint32 size);
status_enum Camera_DcmiSetPixelClockEdge(uint8 rising);
status_enum     Camera_DcmiCaptureFrame   (uint32 timeout_ms);                    // 采集一帧（完整流程，使用已绑定的缓冲区）
uint8           Camera_DcmiGetBusy        (void);                                 // 查询是否正在采集
void            Camera_DcmiSetWaitHook    (void (*hook)(uint32 us));             // 注册等待采集期间的回调（可为空）


// 连续流视图只在 DMA 尚未重新写入该块时有效。复制到私有暂存区后必须 Validate，
// Validate 失败时丢弃暂存数据；不要直接把未经验证的视图交给慢速显示/算法。
typedef struct
{
    const uint8 *data;
    uint32 sequence;                      // 每次 Start 从 1 开始发布完成帧
    uint8 index;
    uint32 generation;                    // 用于拒绝前一代流的过期视图
} dcmi_frame_view;

typedef struct
{
    uint32 frames;
    uint32 vsyncs;
    uint32 errors;
    uint32 frame_cycles;
} dcmi_stream_stats;

// 单帧诊断；计数在成功 Init 时清零，最近失败现场在随后成功采集后仍保留。
#define DCMI_SNAPSHOT_REASON_TIMEOUT       1U
#define DCMI_SNAPSHOT_REASON_HW_ERROR      2U
#define DCMI_SNAPSHOT_REASON_STOP_ERROR    4U
#define DCMI_SNAPSHOT_REASON_FRAME_ERROR   8U
#define DCMI_SNAPSHOT_REASON_SHORT_FRAME  16U
typedef struct
{
    uint32 attempts;
    uint32 timeouts;
    uint32 hardware_errors;
    uint32 stop_errors;
    uint32 last_reason;
    uint32 last_dcmi_cr;
    uint32 last_dcmi_sr;
    uint32 last_dcmi_risr;
    uint32 last_dma_lisr;
    uint32 last_dma_ndtr;
    uint32 last_dma_cr;
    uint32 last_dma_fcr;
    uint32 last_capture_cycles;
    uint32 max_capture_cycles;
    uint32 frame_errors;                 // 已结束帧的尾部残留或短帧计数；不计为硬件错误。
} dcmi_snapshot_diagnostics;

// 两个永久缓存必须同长、互不重叠、4 字节对齐，buffer_size = width*height*2。
// 一次启动后硬件持续采集。Camera_DcmiStop/DeInit 成功返回后才可释放缓存。
status_enum Camera_DcmiStreamStart(void *buffer0, void *buffer1, uint32 buffer_size,
                                   uint16 x, uint16 y, uint16 width, uint16 height);
// 传感器已输出所需完整尺寸时使用本接口：不启用DCMI裁剪，缓冲长度仍须精确匹配整帧。
status_enum Camera_DcmiStreamStartFullFrame(void *buffer0, void *buffer1, uint32 buffer_size,
                                            uint16 width, uint16 height);
// timeout_ms=0 立即查询；超时不停止流。超时周期必须不超过 0x7FFFFFFF 个 CPU 周期。
status_enum Camera_DcmiStreamAcquire(uint32 after_sequence, dcmi_frame_view *frame, uint32 timeout_ms);
uint8 Camera_DcmiStreamValidate(const dcmi_frame_view *frame);
// 成功帧/VSYNC/错误次数保留到下一次 StreamStart；frame_cycles 是相邻完成帧的 DWT 间隔。
void Camera_DcmiStreamGetStats(dcmi_stream_stats *stats);
// OV5640 snapshot：完整成功/失败次数，成功 Init 清零；OV7670 此接口返回零。
// vsyncs 只是轮询观察到的事件数；frame_cycles 含两次交付间的显示/处理时间，不是传感器 FPS。
void Camera_DcmiSnapshotGetStats(dcmi_stream_stats *stats);
// last_capture_cycles/max_capture_cycles 为 Start 到完成判定的周期数，不含 Stop/LCD。
// 失败现场在 Stop 清除硬件标志前保存；OV7670 返回全零。
void Camera_DcmiSnapshotGetDiagnostics(dcmi_snapshot_diagnostics *diagnostics);

#endif /* _DCMI_H_ */
