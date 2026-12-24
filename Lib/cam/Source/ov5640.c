/*********************************************************************************************************************
* 文件名称          ov5640.c
* 公司名称          中国海洋大学（培训工程）
* 代码风格          与工程既有驱动（Drive/ 目录）保持一致
* 版本信息          V1.0
* 编写作者          沧海一粟
* 编写日期          2026-09-28
* 修改记录
* 功能描述          OV5640 器件层：上电时序控制、寄存器配置、图像参数调节、取图接口
* 寄存器表来源      微雪电子 OV5640 Camera Board (B) 官方 F407 例程（OV5640_F407V-C/MY_BSP/
*                   ov5640cfg.h、ov5640.c）与 OmniVision OV5640 数据手册（version 2.01），
*                   结合本工程全视野 QQVGA YUV422/Gray8（默认）或 RGB565 + DCMI 硬件同步方案整理
* 说明              1. 与 ov7670.c 写法保持一致；经 cam_select.h 编译期二选一，不能与 ov7670.c 同时编译。
*                   2. OV5640 寄存器地址是 16 位，读写走 SCCB_WriteReg16/SCCB_ReadReg16。
*                   3. 曝光/增益/白平衡等位定义见 ov5640.h（全部取自数据手册，未标"待校准"的均为手册值）。
*********************************************************************************************************************/

#include "cam_select.h"

#if (CAM_SENSOR == CAM_SENSOR_OV5640)

#include "ov5640.h"
#include "clock.h"
#include "delay.h"
#include <string.h>

/*********************************************************************************************************************
*                                              控制引脚宏
* 说明  摄像头控制引脚操作不频繁，但为与工程既有写法一致，直接使用库函数
*********************************************************************************************************************/

#define OV5640_RST_LOW()            GPIO_ResetBits(OV5640_RST_PORT,  OV5640_RST_PIN)    // RESET 拉低（复位有效）
#define OV5640_RST_HIGH()           GPIO_SetBits(OV5640_RST_PORT,    OV5640_RST_PIN)    // RESET 拉高（释放复位）
#define OV5640_PWDN_LOW()           GPIO_ResetBits(OV5640_PWDN_PORT, OV5640_PWDN_PIN)   // PWDN 拉低（正常工作）
#define OV5640_PWDN_HIGH()          GPIO_SetBits(OV5640_PWDN_PORT,   OV5640_PWDN_PIN)   // PWDN 拉高（掉电模式）

/*********************************************************************************************************************
*                                              内部变量
*********************************************************************************************************************/

#if (CAM_OUTPUT_FORMAT == CAM_FORMAT_GRAY8)
// 普通 SRAM，4字节对齐；不能放入 DMA 无法访问的 CCM。
__align(4) static uint8 cam_capture_buffer[CAM_CAPTURE_BUFFER_SIZE];
#if !CAM_ENABLE_STREAM
__align(4) static uint8 cam_capture_buffer_ahead[CAM_CAPTURE_BUFFER_SIZE];
#endif
#endif

static uint16 cam_width      = CAM_WIDTH;                       // 当前采集窗口宽度
static uint16 cam_height     = CAM_HEIGHT;                      // 当前采集窗口高度
static uint16 cam_offset_x   = (CAM_SENSOR_WIDTH  - CAM_WIDTH)  / 2;    // 采集窗口横向偏移
static uint16 cam_offset_y   = (CAM_SENSOR_HEIGHT - CAM_HEIGHT) / 2;    // 采集窗口纵向偏移
static uint8  cam_init_flag  = 0;                               // 摄像头初始化完成标志
#if !CAM_ENABLE_STREAM
static uint8  cam_dcmi_flag  = 0;                               // DCMI 已初始化（缓冲区已绑定）标志
static uint8 *cam_dcmi_buffer = NULL;                           // 当前绑定的 DMA 缓冲区
static uint32 cam_dcmi_bytes = 0;                               // 当前 DMA 的精确帧长度
#endif
static uint8 cam_frame_rate = CAM_DEFAULT_FRAMERATE;            // 最近成功应用的档位，运行期改尺寸后恢复
static uint32 cam_exposure_time_us = 0;                        // 最近成功请求的us；与请求行数模式互斥
static uint16 cam_requested_exposure_lines = 0;                // 最近成功请求的行数；切帧率后重新限幅
static uint16 cam_exposure_lines = 0;                          // 最近成功写入的曝光行数；0表示未知
static uint16 cam_sensor_id = 0;                                // 最近一次读回的 PID / VER
static cam_error_enum cam_error = CAM_ERR_NONE;                 // 初始化或运行期配置失效原因
#if CAM_ENABLE_STREAM
__align(4) static uint8 cam_capture_buffer_next[CAM_CAPTURE_BUFFER_SIZE];
static uint8 cam_gray_staging[CAM_BUFFER_SIZE];                 // 校验稳定后才提交给调用者
static uint8 cam_stream_started = 0;
static uint32 cam_stream_sequence = 0;
static uint32 cam_dropped_frames = 0;

static status_enum ov5640_stop_stream(void)
{
    status_enum result;
    if (!cam_stream_started) { return STATUS_OK; }
    result = Camera_DcmiStop();
    if (result != STATUS_OK) { return result; }                  // 停止失败保留DMA所有权
    cam_stream_started = 0;
    return STATUS_OK;
}
#endif


/*********************************************************************************************************************
*                                              寄存器配置表
* 表结构：{寄存器地址, 数据}；以 {0xFFFF, 0xFF} 作为结束标志
* 数值来源：微雪电子 OV5640_F407V-C 例程 MY_BSP/ov5640cfg.h（ov5640_init_reg_tbl /
*           ov5640_rgb565_reg_tbl）与 MY_BSP/ov5640.c（饱和度/特效参数表），；最终运行时 PLL 及输出窗口在初始化末尾覆盖
*********************************************************************************************************************/

//--------------------------------------------------------- 通用初始化表
// 上电后先写本表：全幅窗口 + ISP 缩放 + YUV422 基本工作状态；表末尾自带 0x3008=0x02 唤醒
static const uint16 ov5640_init_reg[][2] =
{
    {0x3008, 0x42},                 // software power down, bit[6]
    {0x3103, 0x03},                 // system clock from PLL, bit[1]
    {0x3017, 0xFF},                 // FREX, Vsync, HREF, PCLK, D[9:6] output enable
    {0x302C, 0x02},                 // Explicit reset-default 1x pad drive
    {0x3018, 0xFF},                 // D[5:0], GPIO[1:0] output enable
    {0x3034, 0x1A},                 // MIPI 10-bit
    {0x3037, 0x13},                 // PLL root divider, bit[4], PLL pre-divider, bit[3:0]
    {0x3108, 0x01},                 // PCLK root divider, bit[5:4], SCLK2x root divider, bit[3:2]
    {0x3630, 0x36},
    {0x3631, 0x0E},
    {0x3632, 0xE2},
    {0x3633, 0x12},
    {0x3621, 0xE0},
    {0x3704, 0xA0},
    {0x3703, 0x5A},
    {0x3715, 0x78},
    {0x3717, 0x01},
    {0x370B, 0x60},
    {0x3705, 0x1A},
    {0x3905, 0x02},
    {0x3906, 0x10},
    {0x3901, 0x0A},
    {0x3731, 0x12},
    {0x3600, 0x08},                 // VCM control
    {0x3601, 0x33},                 // VCM control
    {0x302D, 0x60},                 // system control
    {0x3620, 0x52},
    {0x371B, 0x20},
    {0x471C, 0x50},
    {0x3A13, 0x43},                 // pre-gain = 1.047x
    {0x3A18, 0x00},                 // gain ceiling
    {0x3A19, 0xF8},                 // gain ceiling = 15.5x
    {0x3635, 0x13},
    {0x3636, 0x03},
    {0x3634, 0x40},
    {0x3622, 0x01},
    {0x3C01, 0x34},                 // Band auto, bit[7]
    {0x3C04, 0x28},                 // threshold low sum
    {0x3C05, 0x98},                 // threshold high sum
    {0x3C06, 0x00},                 // light meter 1 threshold[15:8]
    {0x3C07, 0x08},                 // light meter 1 threshold[7:0]
    {0x3C08, 0x00},                 // light meter 2 threshold[15:8]
    {0x3C09, 0x1C},                 // light meter 2 threshold[7:0]
    {0x3C0A, 0x9C},                 // sample number[15:8]
    {0x3C0B, 0x40},                 // sample number[7:0]
    {0x3810, 0x00},                 // Timing Hoffset[11:8]
    {0x3811, 0x10},                 // Timing Hoffset[7:0]
    {0x3812, 0x00},                 // Timing Voffset[10:8]
    {0x3708, 0x64},
    {0x4001, 0x02},                 // BLC start from line 2
    {0x4005, 0x1A},                 // BLC always update
    {0x3000, 0x00},                 // enable blocks
    {0x3004, 0xFF},                 // enable clocks
    {0x300E, 0x58},                 // MIPI power down, DVP enable
    {0x302E, 0x00},
    {0x4300, 0x30},                 // YUV 422, YUYV
    {0x501F, 0x00},                 // YUV 422
    {0x440E, 0x00},
    {0x5000, 0xA7},                 // Lenc on, raw gamma on, BPC on, WPC on, CIP on
    {0x3A0F, 0x30},                 // stable range in high
    {0x3A10, 0x28},                 // stable range in low
    {0x3A1B, 0x30},                 // stable range out high
    {0x3A1E, 0x26},                 // stable range out low
    {0x3A11, 0x60},                 // fast zone high
    {0x3A1F, 0x14},                 // fast zone low
    {0x5800, 0x23},
    {0x5801, 0x14},
    {0x5802, 0x0F},
    {0x5803, 0x0F},
    {0x5804, 0x12},
    {0x5805, 0x26},
    {0x5806, 0x0C},
    {0x5807, 0x08},
    {0x5808, 0x05},
    {0x5809, 0x05},
    {0x580A, 0x08},
    {0x580B, 0x0D},
    {0x580C, 0x08},
    {0x580D, 0x03},
    {0x580E, 0x00},
    {0x580F, 0x00},
    {0x5810, 0x03},
    {0x5811, 0x09},
    {0x5812, 0x07},
    {0x5813, 0x03},
    {0x5814, 0x00},
    {0x5815, 0x01},
    {0x5816, 0x03},
    {0x5817, 0x08},
    {0x5818, 0x0D},
    {0x5819, 0x08},
    {0x581A, 0x05},
    {0x581B, 0x06},
    {0x581C, 0x08},
    {0x581D, 0x0E},
    {0x581E, 0x29},
    {0x581F, 0x17},
    {0x5820, 0x11},
    {0x5821, 0x11},
    {0x5822, 0x15},
    {0x5823, 0x28},
    {0x5824, 0x46},
    {0x5825, 0x26},
    {0x5826, 0x08},
    {0x5827, 0x26},
    {0x5828, 0x64},
    {0x5829, 0x26},
    {0x582A, 0x24},
    {0x582B, 0x22},
    {0x582C, 0x24},
    {0x582D, 0x24},
    {0x582E, 0x06},
    {0x582F, 0x22},
    {0x5830, 0x40},
    {0x5831, 0x42},
    {0x5832, 0x24},
    {0x5833, 0x26},
    {0x5834, 0x24},
    {0x5835, 0x22},
    {0x5836, 0x22},
    {0x5837, 0x26},
    {0x5838, 0x44},
    {0x5839, 0x24},
    {0x583A, 0x26},
    {0x583B, 0x28},
    {0x583C, 0x42},
    {0x583D, 0xCE},                 // lenc BR offset
    {0x5180, 0xFF},                 // AWB B block
    {0x5181, 0xF2},                 // AWB control
    {0x5182, 0x00},                 // [7:4] max local counter, [3:0] max fast counter
    {0x5183, 0x14},                 // AWB advanced
    {0x5184, 0x25},
    {0x5185, 0x24},
    {0x5186, 0x09},
    {0x5187, 0x09},
    {0x5188, 0x09},
    {0x5189, 0x75},
    {0x518A, 0x54},
    {0x518B, 0xE0},
    {0x518C, 0xB2},
    {0x518D, 0x42},
    {0x518E, 0x3D},
    {0x518F, 0x56},
    {0x5190, 0x46},
    {0x5191, 0xF8},                 // AWB top limit
    {0x5192, 0x04},                 // AWB bottom limit
    {0x5193, 0x70},                 // red limit
    {0x5194, 0xF0},                 // green limit
    {0x5195, 0xF0},                 // blue limit
    {0x5196, 0x03},                 // AWB control
    {0x5197, 0x01},                 // local limit
    {0x5198, 0x04},
    {0x5199, 0x12},
    {0x519A, 0x04},
    {0x519B, 0x00},
    {0x519C, 0x06},
    {0x519D, 0x82},
    {0x519E, 0x38},                 // AWB control
    {0x5480, 0x01},                 // Gamma bias plus on, bit[0]
    {0x5481, 0x08},
    {0x5482, 0x14},
    {0x5483, 0x28},
    {0x5484, 0x51},
    {0x5485, 0x65},
    {0x5486, 0x71},
    {0x5487, 0x7D},
    {0x5488, 0x87},
    {0x5489, 0x91},
    {0x548A, 0x9A},
    {0x548B, 0xAA},
    {0x548C, 0xB8},
    {0x548D, 0xCD},
    {0x548E, 0xDD},
    {0x548F, 0xEA},
    {0x5490, 0x1D},
    {0x5381, 0x1E},                 // CMX1 for Y
    {0x5382, 0x5B},                 // CMX2 for Y
    {0x5383, 0x08},                 // CMX3 for Y
    {0x5384, 0x0A},                 // CMX4 for U
    {0x5385, 0x7E},                 // CMX5 for U
    {0x5386, 0x88},                 // CMX6 for U
    {0x5387, 0x7C},                 // CMX7 for V
    {0x5388, 0x6C},                 // CMX8 for V
    {0x5389, 0x10},                 // CMX9 for V
    {0x538A, 0x01},                 // sign[9]
    {0x538B, 0x98},                 // sign[8:1]
    {0x5580, 0x06},                 // saturation on, bit[1]
    {0x5583, 0x40},
    {0x5584, 0x10},
    {0x5589, 0x10},
    {0x558A, 0x00},
    {0x558B, 0xF8},
    {0x501D, 0x40},                 // enable manual offset of contrast
    {0x5300, 0x08},                 // CIP sharpen MT threshold 1
    {0x5301, 0x30},                 // CIP sharpen MT threshold 2
    {0x5302, 0x10},                 // CIP sharpen MT offset 1
    {0x5303, 0x00},                 // CIP sharpen MT offset 2
    {0x5304, 0x08},                 // CIP DNS threshold 1
    {0x5305, 0x30},                 // CIP DNS threshold 2
    {0x5306, 0x08},                 // CIP DNS offset 1
    {0x5307, 0x16},                 // CIP DNS offset 2
    {0x5309, 0x08},                 // CIP sharpen TH threshold 1
    {0x530A, 0x30},                 // CIP sharpen TH threshold 2
    {0x530B, 0x04},                 // CIP sharpen TH offset 1
    {0x530C, 0x06},                 // CIP sharpen TH offset 2
    {0x5025, 0x00},
    {0x3008, 0x02},                 // wake up from standby, bit[6]
    {0x4740, 0x21},                 // DVP polarity: board uses DCMI VS Low
    {0xFFFF, 0xFF}                      // 表结束标志
};

//--------------------------------------------------------- YUV422 输出模式表（可选 Gray8 提Y对照）
// 抄微雪 ov5640_rgb565_reg_tbl，仅把格式寄存器改回 YUV422（0x4300=0x30、0x501F=0x00）；
// 时序/PLL 沿用其经过实测的 DVP 连续采集配置，DVPHO/DVPVO 由 CAM_SetImageSize() 覆盖
#if !CAM_SENSOR_RGB565
static const uint16 ov5640_yuv422_reg[][2] =
{
    {0x4300, 0x30},                 // YUV 422, YUYV（抄微雪 rgb565 表，仅格式寄存器改回 YUV422）
    {0x501F, 0x00},                 // YUV 422
    {0x3035, 0x41},                 // PLL
    {0x3036, 0x69},                 // PLL
    {0x3C07, 0x07},                 // lightmeter 1 threshold[7:0]
    {0x3820, 0x46},                 // flip
    {0x3821, 0x00},                 // mirror
    {0x3814, 0x31},                 // timing X inc
    {0x3815, 0x31},                 // timing Y inc
    {0x3800, 0x00},                 // HS
    {0x3801, 0x00},                 // HS
    {0x3802, 0x00},                 // VS
    {0x3803, 0x00},                 // VS
    {0x3804, 0x0A},                 // HW (HE)
    {0x3805, 0x3F},                 // HW (HE)
    {0x3806, 0x06},                 // VH (VE)
    {0x3807, 0xA9},                 // VH (VE)
    {0x3808, 0x05},                 // DVPHO
    {0x3809, 0x00},                 // DVPHO
    {0x380A, 0x02},                 // DVPVO
    {0x380B, 0xD0},                 // DVPVO
    {0x380C, 0x05},                 // HTS
    {0x380D, 0xF8},                 // HTS
    {0x380E, 0x03},                 // VTS
    {0x380F, 0x84},                 // VTS
    {0x3813, 0x04},                 // timing V offset
    {0x3618, 0x00},
    {0x3612, 0x29},
    {0x3709, 0x52},
    {0x370C, 0x03},
    {0x3A02, 0x02},                 // 60Hz max exposure
    {0x3A03, 0xE0},                 // 60Hz max exposure
    {0x3A14, 0x02},                 // 50Hz max exposure
    {0x3A15, 0xE0},                 // 50Hz max exposure
    {0x4004, 0x02},                 // BLC line number
    {0x3002, 0x1C},                 // reset JFIFO, SFIFO, JPG
    {0x3006, 0xC3},                 // disable clock of JPEG2x, JPEG
    {0x4713, 0x03},                 // JPEG mode 3
    {0x4407, 0x04},                 // Quantization scale
    {0x460B, 0x37},
    {0x460C, CAM_SENSOR_VFIFO_CTRL},
    {0x4837, 0x16},                 // MIPI global timing
    {0x3824, CAM_SENSOR_PCLK_DIV},                 // 微雪原始分频值，460C=20时由自动分频控制
    {0x5001, 0xA3},                 // SDE on, scale on, UV average off, color matrix on, AWB on
    {0x3503, 0x00},                 // AEC/AGC on
    {0xFFFF, 0xFF}                      // 表结束标志
};
#endif

//--------------------------------------------------------- RGB565 输出模式表
#if CAM_SENSOR_RGB565
static const uint16 ov5640_rgb565_reg[][2] =
{
    {0x4300, 0x6F},
    {0x501F, 0x01},
    {0x3035, 0x41},                 // PLL
    {0x3036, 0x69},                 // PLL
    {0x3C07, 0x07},                 // lightmeter 1 threshold[7:0]
    {0x3820, 0x46},                 // flip
    {0x3821, 0x00},                 // mirror
    {0x3814, 0x31},                 // timing X inc
    {0x3815, 0x31},                 // timing Y inc
    {0x3800, 0x00},                 // HS
    {0x3801, 0x00},                 // HS
    {0x3802, 0x00},                 // VS
    {0x3803, 0x00},                 // VS
    {0x3804, 0x0A},                 // HW (HE)
    {0x3805, 0x3F},                 // HW (HE)
    {0x3806, 0x06},                 // VH (VE)
    {0x3807, 0xA9},                 // VH (VE)
    {0x3808, 0x05},                 // DVPHO
    {0x3809, 0x00},                 // DVPHO
    {0x380A, 0x02},                 // DVPVO
    {0x380B, 0xD0},                 // DVPVO
    {0x380C, 0x05},                 // HTS
    {0x380D, 0xF8},                 // HTS
    {0x380E, 0x03},                 // VTS
    {0x380F, 0x84},                 // VTS
    {0x3813, 0x04},                 // timing V offset
    {0x3618, 0x00},
    {0x3612, 0x29},
    {0x3709, 0x52},
    {0x370C, 0x03},
    {0x3A02, 0x02},                 // 60Hz max exposure
    {0x3A03, 0xE0},                 // 60Hz max exposure
    {0x3A14, 0x02},                 // 50Hz max exposure
    {0x3A15, 0xE0},                 // 50Hz max exposure
    {0x4004, 0x02},                 // BLC line number
    {0x3002, 0x1C},                 // reset JFIFO, SFIFO, JPG
    {0x3006, 0xC3},                 // disable clock of JPEG2x, JPEG
    {0x4713, 0x03},                 // JPEG mode 3
    {0x4407, 0x04},                 // Quantization scale
    {0x460B, 0x37},
    {0x460C, CAM_SENSOR_VFIFO_CTRL},
    {0x4837, 0x16},                 // MIPI global timing
    {0x3824, CAM_SENSOR_PCLK_DIV},                 // 微雪原始分频值，460C=20时由自动分频控制
    {0x5001, 0xA3},                 // SDE on, scale on, UV average off, color matrix on, AWB on
    {0x3503, 0x00},                 // AEC/AGC on
    {0xFFFF, 0xFF}                      // 表结束标志
};
#endif

//--------------------------------------------------------- 帧率档位表
// 每项：0x3035、0x3036、HTS、VTS；所有档位用同一82.666667MHz SCLK。
// 只按VTS调整传感器帧周期；下列为理论值，应用交付帧率由采集/显示耗时决定。
static const uint16 ov5640_framerate_tbl[][4] =
{
    {CAM_SENSOR_PLL_3035, CAM_SENSOR_PLL_3036, 1528U, 1803U},       // CAM_FPS_HIGH：30.006FPS
    {CAM_SENSOR_PLL_3035, CAM_SENSOR_PLL_3036, 1528U, 3607U},       // CAM_FPS_MID：14.999FPS
    {CAM_SENSOR_PLL_3035, CAM_SENSOR_PLL_3036, 1528U, 7214U},       // CAM_FPS_LOW：7.499FPS
    {CAM_SENSOR_PLL_3035, CAM_SENSOR_PLL_3036, 1528U, 1082U},       // CAM_FPS_EXPERIMENT_50：50.001FPS
    {CAM_SENSOR_PLL_3035, CAM_SENSOR_PLL_3036, 1528U, 2705U},       // CAM_FPS_20：20.000FPS
    {CAM_SENSOR_PLL_3035, CAM_SENSOR_PLL_3036, 1528U, 902U},       // CAM_FPS_60：59.979FPS
};

//--------------------------------------------------------- 饱和度参数表（写 0x5384~0x5389）
static const uint8 ov5640_saturation_tbl[7][6] =
{
    {0x0C, 0x30, 0x3D, 0x3E, 0x3D, 0x01},// -3
    {0x10, 0x3D, 0x4D, 0x4E, 0x4D, 0x01},// -2
    {0x15, 0x52, 0x66, 0x68, 0x66, 0x02},// -1
    {0x1A, 0x66, 0x80, 0x82, 0x80, 0x02},// +0
    {0x1F, 0x7A, 0x9A, 0x9C, 0x9A, 0x02},// +1
    {0x24, 0x8F, 0xB3, 0xB6, 0xB3, 0x03},// +2
    {0x2B, 0xAB, 0xD6, 0xDA, 0xD6, 0x04},// +3
};

//--------------------------------------------------------- 特效参数表（写 0x5580/0x5583/0x5584）
static const uint8 ov5640_effects_tbl[7][3] =
{
    {0x06, 0x40, 0x10},               // normal
    {0x1E, 0xA0, 0x40},
    {0x1E, 0x80, 0xC0},
    {0x1E, 0x80, 0x80},
    {0x1E, 0x40, 0xA0},
    {0x40, 0x40, 0x10},
    {0x1E, 0x60, 0x60},
};

/*********************************************************************************************************************
*                                              寄存器读写（内部使用）
* 说明  OV5640 的寄存器地址为 16 位，与 OV7670 的 8 位不同，因此底层走 SCCB_*16 接口；
*       写寄存器表以 {0xFFFF, 0xFF} 作为结束标志
*********************************************************************************************************************/

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     写 OV5640 寄存器
// 参数说明     reg_addr        16 位寄存器地址
// 参数说明     data            待写入数据
// 返回参数     status_enum     STATUS_OK 成功，STATUS_ERROR 从机未应答
// 使用示例     ov5640_write_reg(OV5640_REG_SYSTEM_CTRL, OV5640_SYSTEM_RESET);
// 备注信息     封装 SCCB_WriteReg16()，统一从机地址 OV5640_DEV_ADDR
//-------------------------------------------------------------------------------------------------------------------
static status_enum ov5640_write_reg (uint16 reg_addr, uint8 data)
{
    if (STATUS_OK != SCCB_WriteReg16(OV5640_DEV_ADDR, reg_addr, data))
    {
        return STATUS_ERROR;
    }

    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     写 OV5640 寄存器表
// 参数说明     table           {寄存器地址, 数据} 表，以 {0xFFFF, 0xFF} 结束
// 返回参数     status_enum     STATUS_OK 成功，STATUS_ERROR 任一条写入失败
// 使用示例     ov5640_write_reg_table(ov5640_init_reg);
// 备注信息     任一条失败立即返回，不继续写后面的寄存器（部分生效比不生效更难排查）
//-------------------------------------------------------------------------------------------------------------------
static status_enum ov5640_write_reg_table (const uint16 table[][2])
{
    uint16 i;

    for (i = 0; table[i][0] != 0xFFFF; i++)
    {
        if (STATUS_OK != ov5640_write_reg(table[i][0], (uint8)table[i][1]))
        {
            return STATUS_ERROR;
        }
    }

    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     配置摄像头控制引脚（PWDN / RESET）
// 参数说明     void
// 返回参数     void
// 备注信息     两个引脚均为推挽输出；RESET 低有效，PWDN 高有效
//-------------------------------------------------------------------------------------------------------------------
static void ov5640_control_pin_init (void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(OV5640_RST_CLK, ENABLE);             // 使能 RESET 引脚时钟
    RCC_AHB1PeriphClockCmd(OV5640_PWDN_CLK, ENABLE);            // 使能 PWDN 引脚时钟

    /* Preload output latches before switching pins to output mode. */
    OV5640_RST_LOW();
    OV5640_PWDN_HIGH();

    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;              // 普通输出
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;              // 推挽输出
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;               // 上拉
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;           // 高速

    GPIO_InitStructure.GPIO_Pin = OV5640_RST_PIN;               // PD2 -> RESET
    GPIO_Init(OV5640_RST_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = OV5640_PWDN_PIN;              // PE0 -> PWDN
    GPIO_Init(OV5640_PWDN_PORT, &GPIO_InitStructure);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     等待摄像头寄存器写入生效
// 参数说明     void
// 返回参数     void
// 备注信息     OV5640 内部 DSP 需要若干毫秒完成重配置，写表之后统一等待；
//              等待时长由 ov5640.h 的 CAM_CONFIG_SETTLE_MS 配置
//-------------------------------------------------------------------------------------------------------------------
static void ov5640_config_delay (void)
{
    DelayMs(CAM_CONFIG_SETTLE_MS);                              // 等待内部 DSP 完成重配置
}


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读 OV5640 产品 ID
// 参数说明     id              ID 缓存指针（0x300A 高字节 + 0x300B 低字节）
// 返回参数     status_enum     STATUS_OK 成功
// 备注信息     读失败返回错误且 *id=0，调用方必须终止当前配置；
//              正常器件应答读出 0x5640
//-------------------------------------------------------------------------------------------------------------------
static status_enum ov5640_read_id (uint16 *id)
{
    uint8 idh, idl;

    if (STATUS_OK != SCCB_ReadReg16(OV5640_DEV_ADDR, OV5640_REG_CHIP_ID_H, &idh)
        || STATUS_OK != SCCB_ReadReg16(OV5640_DEV_ADDR, OV5640_REG_CHIP_ID_L, &idl))
    {
        *id = 0;                                                // 读失败：按 0 处理，由调用方报 CAM_ERR_ID_READ
        return STATUS_ERROR;
    }

    *id = (uint16)(((uint16)idh << 8) | idl);

    return STATUS_OK;
}

// 曝光换算：行时间 = HTS / SCLK；SCLK 约 82.667MHz，不能使用 DVP 输出 PCLK。
// 按最近整数行量化，且留出帧末四行，自动与手动曝光共用相同预算。
static uint16 ov5640_exposure_time_to_lines(uint32 exposure_us, uint8 profile)
{
    uint32 hts = (uint32)ov5640_framerate_tbl[profile][2];      // 当前档位行总长 HTS
    uint16 limit = (uint16)(ov5640_framerate_tbl[profile][3] - CAM_SENSOR_EXPOSURE_MARGIN);  // 帧总长 VTS 减 4 行
    uint64 lines;

    if (exposure_us > 1000000U) { exposure_us = 1000000U; }     // 1s 封顶，防 64 位以下运算溢出
    // lines = us * SCLK_Hz / (HTS * 1000000)
    lines = ((uint64)exposure_us * (uint64)CAM_SENSOR_SCLK_NOM_HZ
             + (uint64)hts * 500000U) / ((uint64)hts * 1000000U);
    if (lines < 1U) { lines = 1U; }
    if (lines > limit) { lines = limit; }

    return (uint16)lines;
}

static uint32 ov5640_exposure_lines_to_time(uint16 lines, uint8 profile)
{
    uint32 hts = (uint32)ov5640_framerate_tbl[profile][2];

    // us = lines * HTS * 1000000 / SCLK_Hz
    return (uint32)(((uint64)lines * hts * 1000000U + CAM_SENSOR_SCLK_NOM_HZ / 2U)
                    / CAM_SENSOR_SCLK_NOM_HZ);
}

// 曝光寄存器 0x3500~0x3502 为 20 位"行数 x 16"（低 4 位是行的小数部分，数据手册 7.5 节）；
// 手动曝光必须先置 0x3503 bit0，自动曝光模式下不允许手动写入。
static status_enum ov5640_write_exposure_lines(uint16 lines)
{
    uint8 manual;
    uint32 reg;

    if (STATUS_OK != SCCB_ReadReg16(OV5640_DEV_ADDR, OV5640_REG_AEC_MANUAL, &manual))
    {
        return STATUS_ERROR;
    }
    if (0 == (manual & OV5640_AEC_MANUAL)) { return STATUS_PARAM; }  // 自动曝光中

    reg = (uint32)lines << 4;                                   // 行数 -> "行数 x 16" 编码
    if (STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_EXPO_H, (uint8)((reg >> 16) & 0x0F))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_EXPO_M, (uint8)((reg >> 8) & 0xFF))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_EXPO_L, (uint8)(reg & 0xFF)))
    {
        return STATUS_ERROR;
    }
    cam_exposure_lines = lines;
    return STATUS_OK;
}

// 曝光行模式保持请求行数；总行数减4为安全上限，不额外延长一帧。
static status_enum ov5640_apply_exposure_lines(uint16 lines, uint8 profile)
{
    uint16 limit;

    if (!lines || profile > CAM_FPS_MAX) { return STATUS_PARAM; }
    limit = (uint16)(ov5640_framerate_tbl[profile][3] - CAM_SENSOR_EXPOSURE_MARGIN);
    if (lines > limit) { lines = limit; }
    return ov5640_write_exposure_lines(lines);
}

static status_enum ov5640_apply_exposure_time(uint32 exposure_us, uint8 profile)
{
    if (!exposure_us || profile > CAM_FPS_MAX) { return STATUS_PARAM; }
    return ov5640_write_exposure_lines(ov5640_exposure_time_to_lines(exposure_us, profile));
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     按 ov5640.h 配置区的宏逐项下发摄像头参数（内部使用）
// 参数说明     void
// 返回参数     status_enum     STATUS_OK 成功；STATUS_ERROR 有寄存器写入失败
// 备注信息     这里集中使用 CAM_AUTO_EXPOSURE / OV5640_EXP_LINES_DEF / CAM_AGC_CEILING /
//              CAM_MANUAL_GAIN / CAM_AUTO_WHITE_BALANCE / CAM_WB_*_GAIN /
//              CAM_BRIGHTNESS / CAM_CONTRAST / CAM_COLOR_SATURATION / CAM_SHARPNESS /
//              CAM_SPECIAL_EFFECT / CAM_DEFAULT_MIRROR / CAM_DEFAULT_FLIP
//              等宏，改宏即可改变摄像头行为，不需要动本函数。
//              画质参数组写入带 0x3212 group 提交协议（微雪例程做法），保证同帧生效。
//              CAM_DENOISE 为占位宏：OV5640 由 ISP 默认去噪，无需单独配置。
//-------------------------------------------------------------------------------------------------------------------
static status_enum ov5640_apply_config (void)
{
    //--------------------------------------------------------- 1. 亮度 / 对比度 / 饱和度 / 锐度 / 特效
    if (STATUS_OK != CAM_SetImageParameter(OV5640_BRIGHTNESS, CAM_BRIGHTNESS)
        || STATUS_OK != CAM_SetImageParameter(OV5640_CONTRAST, CAM_CONTRAST)
        || STATUS_OK != CAM_SetImageParameter(OV5640_COLOR_SATURATION, CAM_COLOR_SATURATION)
        || STATUS_OK != CAM_SetImageParameter(OV5640_SHARPNESS, CAM_SHARPNESS))
    {
        return STATUS_ERROR;
    }

    // 微雪默认未调用 Special_Effects(0)，避免额外改写5003。
    if (CAM_SPECIAL_EFFECT != 0
        && STATUS_OK != CAM_SetImageParameter(OV5640_SPECIAL_EFFECT, CAM_SPECIAL_EFFECT))
    {
        return STATUS_ERROR;
    }

    //--------------------------------------------------------- 2. 自动曝光 / 自动增益
    if (CAM_AUTO_EXPOSURE)
    {
        if (STATUS_OK != CAM_SetAutoExposure(1))
        {
            return STATUS_ERROR;
        }
        if (STATUS_OK != CAM_SetGain(CAM_AGC_CEILING))          // 自动模式：增益上限档位
        {
            return STATUS_ERROR;
        }
    }
    else
    {
        if (STATUS_OK != CAM_SetAutoExposure(0))
        {
            return STATUS_ERROR;
        }
        // 固定曝光要在最终帧率确定之后按us换算，由CAM_Init末尾应用。
        if (STATUS_OK != CAM_SetGain(CAM_MANUAL_GAIN))
        {
            return STATUS_ERROR;
        }
    }

    //--------------------------------------------------------- 3. 白平衡
    if (STATUS_OK != CAM_SetAutoWhiteBalance(CAM_AUTO_WHITE_BALANCE ? 1 : 0))
    {
        return STATUS_ERROR;
    }
    if (0 == CAM_AUTO_WHITE_BALANCE)
    {
        if (STATUS_OK != CAM_SetWhiteBalanceGain(CAM_WB_RED_GAIN,
                                                 CAM_WB_GREEN_GAIN,
                                                 CAM_WB_BLUE_GAIN))
        {
            return STATUS_ERROR;
        }
    }

    //--------------------------------------------------------- 4. 镜像与翻转
    if (STATUS_OK != CAM_SetMirror(CAM_DEFAULT_MIRROR))
    {
        return STATUS_ERROR;
    }
    if (STATUS_OK != CAM_SetFlip(CAM_DEFAULT_FLIP))
    {
        return STATUS_ERROR;
    }

    //--------------------------------------------------------- 5. 测试彩条保持关闭
    if (STATUS_OK != CAM_SetColorBar(0))
    {
        return STATUS_ERROR;
    }

    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 回读 XCLK 相关寄存器，确认配置真的生效
// 参数说明     void
// 返回参数     cam_error_enum  CAM_ERR_NONE 表示一致
// 备注信息     按 clock.h 的 CLOCK_XCLK_MODE 分两种检查：
//               - TIM1 模式：PA8 复用必须是 AF1(TIM1)，且 TIM1 已使能、ARR/CCR 符合预期
//               - MCO1 模式：查 RCC_CFGR 的 MCO1 源/分频位
//              注意：寄存器检查只能证明"配置写对了"，不能证明模块端真的收到波形。
//              另外绝不要把 PA8 切成输入去"测波形"——那会主动切断 XCLK。
//-------------------------------------------------------------------------------------------------------------------
static cam_error_enum ov5640_check_xclk_regs (void)
{
    //--------------------------------------------------------- 1. 引脚必须配成复用输出
    if (((CLOCK_XCLK_PORT->MODER >> (CLOCK_XCLK_PinSource * 2)) & 3U) != 2U)   // 2 = 复用模式
    {
        return CAM_ERR_XCLK_PIN;
    }
    if ((CLOCK_XCLK_PORT->AFR[1] & 0x0FU) != (uint32)(CLOCK_XCLK_AF & 0x0FU))
    {
        return CAM_ERR_XCLK_PIN;                                // PA8 没接到所选复用
    }
    if ((CLOCK_XCLK_PORT->OTYPER & CLOCK_XCLK_PIN) != 0U)
    {
        return CAM_ERR_XCLK_PIN;                                // 应为推挽
    }

#if (CLOCK_XCLK_MODE == CLOCK_XCLK_MODE_TIM1)
    //--------------------------------------------------------- 2. TIM1 必须真的在跑
    if (0U == (TIM1->CR1 & TIM_CR1_CEN))                        // 计数器未使能
    {
        return CAM_ERR_XCLK_CFGR;
    }
    if (TIM1->ARR != CLOCK_XCLK_PWM_ARR)                        // 分频/周期不对
    {
        return CAM_ERR_XCLK_CFGR;
    }
    if (TIM1->CCR1 != CLOCK_XCLK_PWM_CCR)                       // 占空比不对
    {
        return CAM_ERR_XCLK_CFGR;
    }
    if (0U == (TIM1->BDTR & TIM_BDTR_MOE))                      // 高级定时器主输出未开
    {
        return CAM_ERR_XCLK_CFGR;
    }
#else
    //--------------------------------------------------------- 2. MCO1 源/分频位
    {
        uint32 expected = (CLOCK_XCLK_SOURCE & RCC_CFGR_MCO1)
                        | (CLOCK_XCLK_DIV & RCC_CFGR_MCO1PRE);
        if ((RCC->CFGR & (RCC_CFGR_MCO1 | RCC_CFGR_MCO1PRE)) != expected)
        {
            return CAM_ERR_XCLK_CFGR;
        }
    }
#endif

    return CAM_ERR_NONE;
}

/*********************************************************************************************************************
*                                              函数实现
*********************************************************************************************************************/

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     摄像头初始化
// 参数说明     void
// 返回参数     status_enum     STATUS_OK 成功；STATUS_ERROR 失败
// 使用示例     CAM_Init();
// 备注信息     初始化流程（顺序依据模块手册："通电 -> 加时钟 -> RESET 拉高 -> PWDN 拉低"）：
//                  1. 延时模块初始化（SysTick + DWT）
//                  2. 控制引脚初始化 + 上电时序（RESET/PWDN）
//                  3. 启动 XCLK（MCO1 输出）—— 必须在 SCCB 之前！
//                     OV5640 的数字核依赖 XCLK，没有时钟时 SCCB 不应答
//                  4. SCCB 总线初始化，先查空闲电平再检测器件应答
//                  5. 写基础寄存器表 / 伽马表 / 附加配置表
//                  6. 应用帧率、曝光、增益、白平衡、画质
//                  7. 设置采集窗口大小
//              失败时可通过 CAM_GetErrorCode() 取出具体失败在哪一步
//-------------------------------------------------------------------------------------------------------------------

status_enum CAM_Init (void)
{
#if CAM_ENABLE_STREAM
    status_enum stopped = ov5640_stop_stream();
    if (stopped != STATUS_OK)
    {
        cam_error = CAM_ERR_DCMI_INIT;
        return stopped;                                          // 停流失败不能复位传感器或DWT
    }
#endif
    cam_error = CAM_ERR_NONE;
    cam_sensor_id = 0;
    cam_init_flag = 0;
    cam_exposure_time_us = 0;
    cam_requested_exposure_lines = 0;
    cam_exposure_lines = 0;

    //--------------------------------------------------------- 1. 延时模块
    Delay_Init();                                               // SysTick 1ms 中断
    Delay_us_Init();                                            // DWT 微秒延时

    //--------------------------------------------------------- 2. 先保持 RESET/PWDN，再启动连续 XCLK
    ov5640_control_pin_init();
    OV5640_PWDN_HIGH();
    OV5640_RST_LOW();
    clock_xclk_stop();  /* Restart the clock only while reset/standby is asserted. */
    DelayMs(CAM_RESET_HOLD_MS);
    {
        cam_error_enum xclk_err;
        if (STATUS_OK != clock_xclk_init())
        {
            cam_error = CAM_ERR_XCLK_INIT;
            return STATUS_ERROR;
        }
        xclk_err = ov5640_check_xclk_regs();
        if (CAM_ERR_NONE != xclk_err)
        {
            cam_error = xclk_err;
            return STATUS_ERROR;
        }
    }
    DelayMs(CAM_XCLK_SETTLE_MS);
    /* Wake the sensor with XCLK present and RESET still asserted.
     * Release RESET only after the active power state has settled. */
    OV5640_PWDN_LOW();
    DelayMs(CAM_POWER_UP_MS);
    OV5640_RST_HIGH();
    DelayMs(CAM_RESET_RELEASE_MS);

    //--------------------------------------------------------- 3. SCCB 总线（此时 XCLK 持续输出）
    SCCB_Init();

    if (STATUS_OK != SCCB_CheckIdle())                          // 先看两条线是否被拉高
    {
        cam_error = CAM_ERR_SCCB_IDLE;                          // 线被拉死：查短路 / 上拉
        return STATUS_ERROR;
    }

    if (STATUS_OK != CAM_CheckDevice())                         // 再看器件是否应答并读产品 ID
    {
        return STATUS_ERROR;
    }

    //--------------------------------------------------------- 5. 写基础寄存器表
    // 先单独做一次软复位，便于区分"完全通信不上"和"能通信但配置失败"
    if (STATUS_OK != ov5640_write_reg(OV5640_REG_SCCB_SYS0, 0x11))   // 系统时钟来自 pad
    {
        cam_error = CAM_ERR_RESET_WRITE;
        return STATUS_ERROR;
    }
    if (STATUS_OK != ov5640_write_reg(OV5640_REG_SYSTEM_CTRL, OV5640_SYSTEM_RESET))
    {
        cam_error = CAM_ERR_RESET_WRITE;
        return STATUS_ERROR;
    }
    DelayMs(CAM_CONFIG_SETTLE_MS);                              // 软复位后需要等待稳定

    if (STATUS_OK != ov5640_write_reg_table(ov5640_init_reg))   // 表末尾自带 0x3008=0x02 唤醒
    {
        cam_error = CAM_ERR_BASE_TABLE;
        return STATUS_ERROR;
    }
#if !CAM_SENSOR_RGB565
    if (STATUS_OK != ov5640_write_reg_table(ov5640_yuv422_reg))
#else
    if (STATUS_OK != ov5640_write_reg_table(ov5640_rgb565_reg))
#endif
    {
        cam_error = CAM_ERR_CONFIG_TABLE;
        return STATUS_ERROR;
    }

    ov5640_config_delay();                                      // 等待配置生效

    //--------------------------------------------------------- 6. 应用曝光/增益/白平衡/画质
    if (STATUS_OK != ov5640_apply_config())
    {
        cam_error = CAM_ERR_APPLY_CONFIG;
        return STATUS_ERROR;
    }

    ov5640_config_delay();                                      // 等待配置生效

    //--------------------------------------------------------- 7. 设置采集窗口大小
    if (STATUS_OK != CAM_SetImageSize(CAM_WIDTH, CAM_HEIGHT))   // 内部会写 ISP 输出尺寸与窗口偏移
    {
        cam_init_flag = 0;
        cam_error = CAM_ERR_SET_SIZE;
        return STATUS_ERROR;
    }

    // 时序寄存器集中生效：必须在最后一次尺寸配置后下发目标帧率（PLL + HTS/VTS）。
    if (STATUS_OK != CAM_SetFrameRate(CAM_DEFAULT_FRAMERATE))
    {
        cam_init_flag = 0;
        cam_error = CAM_ERR_FRAMERATE;
        return STATUS_ERROR;
    }

    if (!CAM_AUTO_EXPOSURE)
    {
#if defined(CAM_AEC_CEILING)
        if (STATUS_OK != CAM_SetExposure(CAM_AEC_CEILING))
#elif defined(OV5640_EXP_TIME_DEF)
        if (STATUS_OK != ov5640_apply_exposure_time(OV5640_EXP_TIME_DEF, cam_frame_rate))
#else
        if (STATUS_OK != ov5640_apply_exposure_lines(OV5640_EXP_LINES_DEF, cam_frame_rate))
#endif
        {
            cam_error = CAM_ERR_EXPOSURE;
            return STATUS_ERROR;
        }
#if !defined(CAM_AEC_CEILING)
#if defined(OV5640_EXP_TIME_DEF)
        cam_exposure_time_us = OV5640_EXP_TIME_DEF;
#else
        cam_requested_exposure_lines = OV5640_EXP_LINES_DEF;
#endif
#endif
    }

    cam_init_flag = 1;                                          // 全部配置成功后才允许采集
    cam_error = CAM_ERR_NONE;
    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置帧率档
// 参数说明     framerate       HIGH=30 / 20=20 / MID=15 / LOW=7.5 / EXPERIMENT_50=50 / 60=60
// 返回参数     STATUS_OK成功；STATUS_PARAM档位非法；其它值表示停采或SCCB失败
// 备注信息     fps=SCLK/(HTS*VTS)。停止采集、待机并冻结AEC/AGC后统一更新时序。
//              成功恢复原自动/手动状态；失败使初始化失效，不在半套参数下恢复采集。
//              行模式保持请求行数；us模式保持时间，均限于VTS-4行。
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_SetFrameRate (uint8 framerate)
{
    uint8 manual, aec_ctrl, exposure_h, exposure_m, exposure_l;
    uint16 hts, vts, limit, band50, band60;
    uint32 exposure;
    status_enum result;

    if (framerate > CAM_FPS_MAX) { return STATUS_PARAM; }
#if CAM_ENABLE_STREAM
    result = ov5640_stop_stream();
#else
    result = cam_dcmi_flag ? Camera_DcmiStop() : STATUS_OK;
#endif
    if (result != STATUS_OK)
    {
        cam_init_flag = 0;
        cam_error = CAM_ERR_DCMI_INIT;
        return result;
    }
    hts = ov5640_framerate_tbl[framerate][2];
    vts = ov5640_framerate_tbl[framerate][3];
    limit = (uint16)(vts - CAM_SENSOR_EXPOSURE_MARGIN);
    band50 = (uint16)(CAM_SENSOR_SCLK_NOM_HZ / ((uint32)hts * 100U));
    band60 = (uint16)(CAM_SENSOR_SCLK_NOM_HZ / ((uint32)hts * 120U));

    if (STATUS_OK != SCCB_ReadReg16(OV5640_DEV_ADDR, OV5640_REG_AEC_MANUAL, &manual)
        || STATUS_OK != SCCB_ReadReg16(OV5640_DEV_ADDR, OV5640_REG_AEC_CTRL00, &aec_ctrl)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_SYSTEM_CTRL, OV5640_SYSTEM_SLEEP)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_MANUAL, (uint8)(manual | OV5640_AEC_MANUAL | OV5640_AGC_MANUAL))
        || STATUS_OK != SCCB_ReadReg16(OV5640_DEV_ADDR, OV5640_REG_AEC_EXPO_H, &exposure_h)
        || STATUS_OK != SCCB_ReadReg16(OV5640_DEV_ADDR, OV5640_REG_AEC_EXPO_M, &exposure_m)
        || STATUS_OK != SCCB_ReadReg16(OV5640_DEV_ADDR, OV5640_REG_AEC_EXPO_L, &exposure_l))
    {
        goto timing_failed;
    }
    if (STATUS_OK != ov5640_write_reg(OV5640_REG_PLL_CTRL0, CAM_SENSOR_PLL_3034)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_PLL_CTRL1, (uint8)ov5640_framerate_tbl[framerate][0])
        || STATUS_OK != ov5640_write_reg(OV5640_REG_PLL_CTRL2, (uint8)ov5640_framerate_tbl[framerate][1])
        || STATUS_OK != ov5640_write_reg(OV5640_REG_PLL_CTRL3, CAM_SENSOR_PLL_3037)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_ROOT_DIVIDER, CAM_SENSOR_ROOT_3108)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_TIMING_HTS_H, (uint8)(hts >> 8))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_TIMING_HTS_L, (uint8)hts)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_TIMING_VTS_H, (uint8)(vts >> 8))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_TIMING_VTS_L, (uint8)vts)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_CTRL00, (uint8)(aec_ctrl & ~0x04U))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_MAX60_H, (uint8)(limit >> 8))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_MAX60_L, (uint8)limit)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_MAX50_H, (uint8)(limit >> 8))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_MAX50_L, (uint8)limit)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_B50_H, (uint8)(band50 >> 8))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_B50_L, (uint8)band50)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_B60_H, (uint8)(band60 >> 8))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_B60_L, (uint8)band60)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_MAX_B60, (uint8)(limit / band60))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_MAX_B50, (uint8)(limit / band50))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_VTS_H, 0)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_VTS_L, 0))
    {
        goto timing_failed;
    }

    // 在恢复AEC前先钳位旧曝光，避免降VTS后的首帧沿用超长积分。
    exposure = (((uint32)exposure_h & 0x0FU) << 16)
               | ((uint32)exposure_m << 8) | exposure_l;
    if ((manual & OV5640_AEC_MANUAL) && cam_requested_exposure_lines)
    {
        result = ov5640_apply_exposure_lines(cam_requested_exposure_lines, framerate);
    }
    else if ((manual & OV5640_AEC_MANUAL) && cam_exposure_time_us)
    {
        result = ov5640_apply_exposure_time(cam_exposure_time_us, framerate);
    }
    else if (exposure > ((uint32)limit << 4))
    {
        result = ov5640_write_exposure_lines(limit);
    }
    else { result = STATUS_OK; }
    if (result != STATUS_OK)
    {
        cam_init_flag = 0;
        cam_error = CAM_ERR_EXPOSURE;
        return result;
    }
    if (STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_MANUAL, manual)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_SYSTEM_CTRL, OV5640_SYSTEM_NORMAL))
    {
        goto timing_failed;
    }
    ov5640_config_delay();
    if (!(manual & OV5640_AEC_MANUAL)) { cam_exposure_lines = 0; }
    cam_frame_rate = framerate;
    return STATUS_OK;

timing_failed:
    cam_init_flag = 0;
    cam_error = CAM_ERR_FRAMERATE;
    return STATUS_ERROR;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     检测摄像头是否在线并读产品 ID
// 参数说明     void
// 返回参数     status_enum     STATUS_OK 在线且 ID 正确
// 备注信息     1. SCCB 无应答 -> CAM_ERR_NO_ACK
//              2. 应答但 ID 读失败 -> CAM_ERR_ID_READ
//              3. ID 不是 0x5640 -> CAM_ERR_ID_MISMATCH
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_CheckDevice (void)
{
    uint16 id;

    if (STATUS_OK != SCCB_CheckDevice(OV5640_DEV_ADDR))
    {
        cam_error = CAM_ERR_NO_ACK;
        return STATUS_ERROR;
    }

    if (STATUS_OK != ov5640_read_id(&id))
    {
        cam_error = CAM_ERR_ID_READ;
        return STATUS_ERROR;
    }
    cam_sensor_id = id;

    if (0x5640 != id)                                          // OV5640 产品 ID 固定为 0x5640
    {
        cam_error = CAM_ERR_ID_MISMATCH;
        return STATUS_ERROR;
    }

    return STATUS_OK;
}

uint16 CAM_GetSensorId(void)
{
    return cam_sensor_id;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置采集窗口大小
// 参数说明     width           窗口宽度（像素，必须为偶数，不超过 CAM_WIDTH 缓冲容量）
// 参数说明     height          窗口高度（像素，不超过 CAM_HEIGHT 缓冲容量）
// 返回参数     STATUS_OK 成功；STATUS_PARAM 参数非法；其它值表示 SCCB 写失败
// 备注信息     ISP 固定输出 CAM_SENSOR_WIDTH x CAM_SENSOR_HEIGHT，内部偏移固定 4,0。
//              较小请求只改变 DCMI 居中裁剪区域，会缩小视野；不重复缩放传感器输出。
//              写失败使初始化状态失效，须重新初始化后才可采集。
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_SetImageSize (uint16 width, uint16 height)
{
    uint16 offx, offy;

    if ((0 == width) || (0 == height) || (width & 1))
    {
        return STATUS_PARAM;
    }
    if ((width > CAM_WIDTH) || (height > CAM_HEIGHT))
    {
        return STATUS_PARAM;
    }
#if CAM_ENABLE_STREAM
    {
        status_enum stopped = ov5640_stop_stream();
        if (stopped != STATUS_OK) { return stopped; }
    }
#endif
    offx = (uint16)((CAM_SENSOR_WIDTH - width) / 2U);
    offy = (uint16)((CAM_SENSOR_HEIGHT - height) / 2U);

    // ISP 始终输出完整 160x120；较小窗口仅由 DCMI 居中裁剪一次。
    // 3810~3813 是传感器内部偏移，不能写成 DCMI 的 offx/offy。
    if (STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0x03)       // 开始参数组
        || STATUS_OK != ov5640_write_reg(OV5640_REG_TIMING_DVPHO_H, (uint8)(CAM_SENSOR_WIDTH >> 8))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_TIMING_DVPHO_L, (uint8)(CAM_SENSOR_WIDTH & 0xFF))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_TIMING_DVPVO_H, (uint8)(CAM_SENSOR_HEIGHT >> 8))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_TIMING_DVPVO_L, (uint8)(CAM_SENSOR_HEIGHT & 0xFF))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_TIMING_HOFFSET_H, (uint8)(CAM_SENSOR_ISP_OFFSET_X >> 8))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_TIMING_HOFFSET_L, (uint8)(CAM_SENSOR_ISP_OFFSET_X & 0xFF))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_TIMING_VOFFSET_H, (uint8)(CAM_SENSOR_ISP_OFFSET_Y >> 8))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_TIMING_VOFFSET_L, (uint8)(CAM_SENSOR_ISP_OFFSET_Y & 0xFF))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0x13)   // 结束参数组
        || STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0xA3))  // 提交参数组
    {
        cam_init_flag = 0;  // 参数组可能只写了一部分，须重新初始化后才可采集
        cam_error = CAM_ERR_SET_SIZE;
        return STATUS_ERROR;
    }

    cam_width = width;
    cam_height = height;
    cam_offset_x = offx;
    cam_offset_y = offy;
    return STATUS_OK;
}

// 亮度：0~8，4 为默认（微雪 OV5640_Brightness 的寄存器序列）
static status_enum ov5640_set_brightness (uint8 bright)
{
    uint8 brtval;

    if (bright > 8) { return STATUS_PARAM; }
    brtval = (bright < 4) ? (uint8)(4 - bright) : (uint8)(bright - 4);

    if (STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0x03)
        || STATUS_OK != ov5640_write_reg(0x5587, (uint8)(brtval << 4))
        || STATUS_OK != ov5640_write_reg(0x5588, (bright < 4) ? 0x09 : 0x01)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0x13)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0xA3))
    {
        return STATUS_ERROR;
    }
    return STATUS_OK;
}

// 对比度：0~6，3 为默认（微雪 OV5640_Contrast 的寄存器序列）
static status_enum ov5640_set_contrast (uint8 contrast)
{
    uint8 reg0val = 0x00;
    uint8 reg1val = 0x20;

    if (contrast > 6) { return STATUS_PARAM; }
    switch (contrast)
    {
        case 0:                                                 // -3
            reg1val = reg0val = 0x14;
            break;
        case 1:                                                 // -2
            reg1val = reg0val = 0x18;
            break;
        case 2:                                                 // -1
            reg1val = reg0val = 0x1C;
            break;
        case 4:                                                 // +1
            reg0val = 0x10;
            reg1val = 0x24;
            break;
        case 5:                                                 // +2
            reg0val = 0x18;
            reg1val = 0x28;
            break;
        case 6:                                                 // +3
            reg0val = 0x1C;
            reg1val = 0x2C;
            break;
        default:                                                // 3：默认
            break;
    }

    if (STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0x03)
        || STATUS_OK != ov5640_write_reg(0x5585, reg0val)
        || STATUS_OK != ov5640_write_reg(0x5586, reg1val)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0x13)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0xA3))
    {
        return STATUS_ERROR;
    }
    return STATUS_OK;
}

// 饱和度：0~6，3 为默认（微雪 OV5640_Color_Saturation 的寄存器序列 + 参数表）
static status_enum ov5640_set_saturation (uint8 sat)
{
    uint8 i;

    if (sat > 6) { return STATUS_PARAM; }
    if (STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0x03)
        || STATUS_OK != ov5640_write_reg(0x5381, 0x1C)
        || STATUS_OK != ov5640_write_reg(0x5382, 0x5A)
        || STATUS_OK != ov5640_write_reg(0x5383, 0x06))
    {
        return STATUS_ERROR;
    }
    for (i = 0; i < 6; i++)
    {
        if (STATUS_OK != ov5640_write_reg((uint16)(0x5384 + i), ov5640_saturation_tbl[sat][i]))
        {
            return STATUS_ERROR;
        }
    }
    if (STATUS_OK != ov5640_write_reg(0x538B, 0x98)
        || STATUS_OK != ov5640_write_reg(0x538A, 0x01)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0x13)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0xA3))
    {
        return STATUS_ERROR;
    }
    return STATUS_OK;
}

// 锐度：0~32 手动，33 为自动（微雪 OV5640_Sharpness 的寄存器序列）
static status_enum ov5640_set_sharpness (uint8 sharp)
{
    if (sharp > 33) { return STATUS_PARAM; }
    if (sharp < 33)
    {
        if (STATUS_OK != ov5640_write_reg(0x5308, 0x65)
            || STATUS_OK != ov5640_write_reg(0x5302, sharp))
        {
            return STATUS_ERROR;
        }
    }
    else                                                        // 自动
    {
        if (STATUS_OK != ov5640_write_reg(0x5308, 0x25)
            || STATUS_OK != ov5640_write_reg(0x5300, 0x08)
            || STATUS_OK != ov5640_write_reg(0x5301, 0x30)
            || STATUS_OK != ov5640_write_reg(0x5302, 0x10)
            || STATUS_OK != ov5640_write_reg(0x5303, 0x00)
            || STATUS_OK != ov5640_write_reg(0x5309, 0x08)
            || STATUS_OK != ov5640_write_reg(0x530A, 0x30)
            || STATUS_OK != ov5640_write_reg(0x530B, 0x04)
            || STATUS_OK != ov5640_write_reg(0x530C, 0x06))
        {
            return STATUS_ERROR;
        }
    }
    return STATUS_OK;
}

// 特效：0 正常，1~6 负片/黑白/偏色等（微雪 OV5640_Special_Effects 的寄存器序列 + 参数表）
static status_enum ov5640_set_effect (uint8 eft)
{
    if (eft > 6) { return STATUS_PARAM; }
    if (STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0x03)
        || STATUS_OK != ov5640_write_reg(0x5580, ov5640_effects_tbl[eft][0])
        || STATUS_OK != ov5640_write_reg(0x5583, ov5640_effects_tbl[eft][1])   // sat U
        || STATUS_OK != ov5640_write_reg(0x5584, ov5640_effects_tbl[eft][2])   // sat V
        || STATUS_OK != ov5640_write_reg(0x5003, 0x08)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0x13)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_GROUP_LAUNCH, 0xA3))
    {
        return STATUS_ERROR;
    }
    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置图像参数
// 参数说明     param           OV5640_MIRROR / FLIP / BRIGHTNESS / CONTRAST / COLOR_SATURATION /
//                              SHARPNESS / SPECIAL_EFFECT
// 参数说明     value           参数值（范围见 ov5640.h 各宏注释）
// 返回参数     STATUS_OK 成功；STATUS_PARAM 参数编号或数值非法
// 使用示例     CAM_SetImageParameter(OV5640_BRIGHTNESS, 4);
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_SetImageParameter (uint8 param, uint8 value)
{
    switch (param)
    {
        case OV5640_MIRROR:
            return CAM_SetMirror(value);
        case OV5640_FLIP:
            return CAM_SetFlip(value);
        case OV5640_BRIGHTNESS:
            return ov5640_set_brightness(value);
        case OV5640_CONTRAST:
            return ov5640_set_contrast(value);
        case OV5640_COLOR_SATURATION:
            return ov5640_set_saturation(value);
        case OV5640_SHARPNESS:
            return ov5640_set_sharpness(value);
        case OV5640_SPECIAL_EFFECT:
            return ov5640_set_effect(value);
        default:
            return STATUS_PARAM;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置水平镜像
// 参数说明     enable          1 开，0 关
// 返回参数     STATUS_OK 成功；STATUS_PARAM 参数非法；其它值表示 SCCB 失败
// 备注信息     0x3821 bit[2:1] = ISP/传感器水平镜像（数据手册表 7-7），读改写保持其它位
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_SetMirror (uint8 enable)
{
    uint8 value;

    if (enable > 1) { return STATUS_PARAM; }
#if CAM_ENABLE_STREAM
    {
        status_enum stopped = ov5640_stop_stream();
        if (stopped != STATUS_OK) { return stopped; }
    }
#endif
    if (STATUS_OK != SCCB_ReadReg16(OV5640_DEV_ADDR, OV5640_REG_TIMING_TC21, &value))
    {
        return STATUS_ERROR;
    }
    value = enable ? (uint8)(value | OV5640_TC21_MIRROR_MASK)
                   : (uint8)(value & (uint8)~OV5640_TC21_MIRROR_MASK);
    return (STATUS_OK == ov5640_write_reg(OV5640_REG_TIMING_TC21, value)) ? STATUS_OK : STATUS_ERROR;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置垂直翻转
// 参数说明     enable          1 开，0 关
// 返回参数     STATUS_OK 成功；STATUS_PARAM 参数非法；其它值表示 SCCB 失败
// 备注信息     0x3820 bit[2:1] = ISP/传感器垂直翻转（数据手册表 7-7），读改写保持其它位
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_SetFlip (uint8 enable)
{
    uint8 value;

    if (enable > 1) { return STATUS_PARAM; }
#if CAM_ENABLE_STREAM
    {
        status_enum stopped = ov5640_stop_stream();
        if (stopped != STATUS_OK) { return stopped; }
    }
#endif
    if (STATUS_OK != SCCB_ReadReg16(OV5640_DEV_ADDR, OV5640_REG_TIMING_TC20, &value))
    {
        return STATUS_ERROR;
    }
    value = enable ? (uint8)(value | OV5640_TC20_VFLIP_MASK)
                   : (uint8)(value & (uint8)~OV5640_TC20_VFLIP_MASK);
    return (STATUS_OK == ov5640_write_reg(OV5640_REG_TIMING_TC20, value)) ? STATUS_OK : STATUS_ERROR;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     开关自动曝光（含 AGC）
// 参数说明     enable          1 自动，0 手动
// 返回参数     STATUS_OK 成功；STATUS_PARAM 参数非法；其它值表示 SCCB 失败
// 备注信息     0x3503 bit0=AEC 手动、bit1=AGC 手动（数据手册 7.5 节），0=自动
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_SetAutoExposure (uint8 enable)
{
    if (enable > 1) { return STATUS_PARAM; }
#if CAM_ENABLE_STREAM
    {
        status_enum stopped = ov5640_stop_stream();
        if (stopped != STATUS_OK) { return stopped; }
    }
#endif
    return (STATUS_OK == ov5640_write_reg(OV5640_REG_AEC_MANUAL,
                                          enable ? 0x00 : (uint8)(OV5640_AEC_MANUAL | OV5640_AGC_MANUAL)))
           ? STATUS_OK : STATUS_ERROR;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     旧曝光接口（AECH 语义兼容）
// 参数说明     value           曝光值，映射为手动曝光行数 = value x 4 行（与 ov7670 旧接口一致）
// 返回参数     STATUS_OK 成功；STATUS_PARAM 自动曝光模式或参数非法
// 备注信息     新代码请用 ov5640_set_exposure_time() / ov5640_set_exposure_lines()
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_SetExposure (uint8 value)
{
    uint16 lines = (uint16)((uint16)value << 2);
    status_enum result;

    if (!lines) { return STATUS_PARAM; }
    result = ov5640_apply_exposure_lines(lines, cam_frame_rate);
    if (STATUS_OK != result) { return result; }
    cam_requested_exposure_lines = cam_exposure_lines;
    cam_exposure_time_us = 0;
    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置增益 / 自动增益上限档位
// 参数说明     value           手动模式：增益编码（1/16 倍单位，0x10=1倍，上限 0xFF）
//                              自动模式：上限档位 1~6 = 2x/4x/8x/16x/32x/64x（OV5640 钳位 15.5x）
// 返回参数     STATUS_OK 成功；STATUS_PARAM 参数非法；其它值表示 SCCB 失败
// 备注信息     手动增益寄存器 0x350A/0x350B（10 位，单位 1/16 倍）；
//              自动增益上限 0x3A18/0x3A19（同单位，最大 0x0F8=15.5 倍）
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_SetGain (uint8 value)
{
    uint8 manual;

    if (STATUS_OK != SCCB_ReadReg16(OV5640_DEV_ADDR, OV5640_REG_AEC_MANUAL, &manual))
    {
        return STATUS_ERROR;
    }

    if (manual & OV5640_AGC_MANUAL)                             // 手动增益：value 即增益编码
    {
        uint16 gain = value;
        if (gain > OV5640_GAIN_MAX_X) { gain = OV5640_GAIN_MAX_X; }
#if CAM_ENABLE_STREAM
        {
            status_enum stopped = ov5640_stop_stream();
            if (stopped != STATUS_OK) { return stopped; }
        }
#endif
        if (STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_GAIN_H, (uint8)((gain >> 8) & 0x03))
            || STATUS_OK != ov5640_write_reg(OV5640_REG_AEC_GAIN_L, (uint8)(gain & 0xFF)))
        {
            return STATUS_ERROR;
        }
        return STATUS_OK;
    }

    // 自动增益：value 为上限档位 1~6
    {
        static const uint16 ceiling[7] = {0, 32, 64, 128, 256, 512, 1024};  // 档位 -> 1/16 倍单位
        uint16 limit;
        if ((value < 1) || (value > 6)) { return STATUS_PARAM; }
        limit = ceiling[value];
        if (limit > OV5640_GAIN_CEILING_MAX) { limit = OV5640_GAIN_CEILING_MAX; }
#if CAM_ENABLE_STREAM
        {
            status_enum stopped = ov5640_stop_stream();
            if (stopped != STATUS_OK) { return stopped; }
        }
#endif
        if (STATUS_OK != ov5640_write_reg(OV5640_REG_GAIN_CEILING_H, (uint8)((limit >> 8) & 0x03))
            || STATUS_OK != ov5640_write_reg(OV5640_REG_GAIN_CEILING_L, (uint8)(limit & 0xFF)))
        {
            return STATUS_ERROR;
        }
    }
    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     开关自动白平衡
// 参数说明     enable          1 自动，0 手动（手动增益用 CAM_SetWhiteBalanceGain 写入）
// 返回参数     STATUS_OK 成功；STATUS_PARAM 参数非法；其它值表示 SCCB 失败
// 备注信息     0x3406 bit0=1 手动 AWB（数据手册 7.4 节）
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_SetAutoWhiteBalance (uint8 enable)
{
    if (enable > 1) { return STATUS_PARAM; }
#if CAM_ENABLE_STREAM
    {
        status_enum stopped = ov5640_stop_stream();
        if (stopped != STATUS_OK) { return stopped; }
    }
#endif
    return (STATUS_OK == ov5640_write_reg(OV5640_REG_AWB_MANUAL,
                                          enable ? 0x00 : OV5640_AWB_MANUAL_ON))
           ? STATUS_OK : STATUS_ERROR;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置手动白平衡三通道增益
// 参数说明     red/green/blue  通道增益编码（0x80 为中性，映射到 12 位增益 0x0400）
// 返回参数     STATUS_OK 成功；STATUS_ERROR 写失败
// 备注信息     写 0x3400~0x3405（R/G/B 各 12 位，数据手册 7.4 节），并自动切换为手动 AWB
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_SetWhiteBalanceGain (uint8 red, uint8 green, uint8 blue)
{
#if CAM_ENABLE_STREAM
    {
        status_enum stopped = ov5640_stop_stream();
        if (stopped != STATUS_OK) { return stopped; }
    }
#endif
    if (STATUS_OK != ov5640_write_reg(OV5640_REG_AWB_MANUAL, OV5640_AWB_MANUAL_ON)
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AWB_R_GAIN_H, (uint8)(((uint16)red << 3) >> 8))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AWB_R_GAIN_L, (uint8)(((uint16)red << 3) & 0xFF))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AWB_G_GAIN_H, (uint8)(((uint16)green << 3) >> 8))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AWB_G_GAIN_L, (uint8)(((uint16)green << 3) & 0xFF))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AWB_B_GAIN_H, (uint8)(((uint16)blue << 3) >> 8))
        || STATUS_OK != ov5640_write_reg(OV5640_REG_AWB_B_GAIN_L, (uint8)(((uint16)blue << 3) & 0xFF)))
    {
        return STATUS_ERROR;
    }
    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     打开/关闭测试彩条
// 参数说明     enable          1 开（标准 8 彩条），0 关
// 返回参数     STATUS_OK 成功；STATUS_PARAM 参数非法；其它值表示 SCCB 失败
// 备注信息     0x503D bit7（数据手册：Pre ISP test enable，标准彩条样式 bit[3:2]=00）
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_SetColorBar (uint8 enable)
{
    if (enable > 1) { return STATUS_PARAM; }
#if CAM_ENABLE_STREAM
    {
        status_enum stopped = ov5640_stop_stream();
        if (stopped != STATUS_OK)
        {
            if (!enable)
            {
                cam_init_flag = 0;  // 停流失败也不能继续发布尚未关闭的测试图
                cam_error = CAM_ERR_DCMI_INIT;
            }
            return stopped;
        }
    }
#endif
    if (STATUS_OK != ov5640_write_reg(OV5640_REG_ISP_TEST,
                                     enable ? OV5640_TEST_PATTERN_ON : 0x00))
    {
        cam_init_flag = 0;  // 退出测试图失败时，禁止把彩条继续当实景发布
        cam_error = CAM_ERR_APPLY_CONFIG;
        return STATUS_ERROR;
    }
    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     写单个寄存器
// 参数说明     reg_addr        16 位寄存器地址
// 参数说明     data            待写入数据
// 返回参数     STATUS_OK 成功；STATUS_ERROR 从机未应答
// 使用示例     CAM_WriteReg(0x503D, 0x80);
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_WriteReg (uint16 reg_addr, uint8 data)
{
    return (STATUS_OK == SCCB_WriteReg16(OV5640_DEV_ADDR, reg_addr, data)) ? STATUS_OK : STATUS_ERROR;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读单个寄存器
// 参数说明     reg_addr        16 位寄存器地址
// 参数说明     data            读回数据缓存指针
// 返回参数     STATUS_OK 成功；其它值表示失败或参数非法
// 使用示例     CAM_ReadReg(OV5640_REG_CHIP_ID_H, &idh);
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_ReadReg (uint16 reg_addr, uint8 *data)
{
    return SCCB_ReadReg16(OV5640_DEV_ADDR, reg_addr, data);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     采集一帧图像
// 参数说明     buffer          图像缓冲区首地址
// 参数说明     buffer_size     缓冲区大小，单位：字节，必须 >= CAM_GetBufferSize()
// 参数说明     timeout_ms      超时时间，单位：ms
// 返回参数     status_enum     STATUS_OK 成功；STATUS_ERROR 未初始化；STATUS_PARAM 缓冲区太小
// 使用示例     CAM_CaptureFrame(camera_buffer, CAM_BUFFER_SIZE, 500);
// 备注信息     1. 缓冲区建议定义为全局数组（不要用局部数组，栈会溢出）
//              2. Gray8连续模式首次取帧启动双缓冲，以后只等待新帧并验证稳定性。
//                 DMA在CPU灰度转换及LCD发送时仍继续工作；错误/超时不覆盖输出。
//              3. RGB565或关闭连续模式时，保留单帧路径。
//-------------------------------------------------------------------------------------------------------------------
#if (CAM_OUTPUT_FORMAT == CAM_FORMAT_GRAY8)
// 0x4300=6F 输出 RGB565 低字节在前。扩展到8位通道后按亮度权重转换。
// 不增加帧缓存；流模式先写私有暂存区，Validate通过才提交给调用者。
#if CAM_SENSOR_RGB565
// 两张表合计1024字节RAM，由启动代码从Flash初始化，避免逐像素读Flash。
// 与(77R+150G+29B+128)>>8逐值等价；表只由转换函数读取。
static uint16 ov5640_gray_high[256] =
{
    0U, 4800U, 9750U, 14550U, 19500U, 24300U, 29250U, 34050U,
    616U, 5416U, 10366U, 15166U, 20116U, 24916U, 29866U, 34666U,
    1232U, 6032U, 10982U, 15782U, 20732U, 25532U, 30482U, 35282U,
    1848U, 6648U, 11598U, 16398U, 21348U, 26148U, 31098U, 35898U,
    2541U, 7341U, 12291U, 17091U, 22041U, 26841U, 31791U, 36591U,
    3157U, 7957U, 12907U, 17707U, 22657U, 27457U, 32407U, 37207U,
    3773U, 8573U, 13523U, 18323U, 23273U, 28073U, 33023U, 37823U,
    4389U, 9189U, 14139U, 18939U, 23889U, 28689U, 33639U, 38439U,
    5082U, 9882U, 14832U, 19632U, 24582U, 29382U, 34332U, 39132U,
    5698U, 10498U, 15448U, 20248U, 25198U, 29998U, 34948U, 39748U,
    6314U, 11114U, 16064U, 20864U, 25814U, 30614U, 35564U, 40364U,
    6930U, 11730U, 16680U, 21480U, 26430U, 31230U, 36180U, 40980U,
    7623U, 12423U, 17373U, 22173U, 27123U, 31923U, 36873U, 41673U,
    8239U, 13039U, 17989U, 22789U, 27739U, 32539U, 37489U, 42289U,
    8855U, 13655U, 18605U, 23405U, 28355U, 33155U, 38105U, 42905U,
    9471U, 14271U, 19221U, 24021U, 28971U, 33771U, 38721U, 43521U,
    10164U, 14964U, 19914U, 24714U, 29664U, 34464U, 39414U, 44214U,
    10780U, 15580U, 20530U, 25330U, 30280U, 35080U, 40030U, 44830U,
    11396U, 16196U, 21146U, 25946U, 30896U, 35696U, 40646U, 45446U,
    12012U, 16812U, 21762U, 26562U, 31512U, 36312U, 41262U, 46062U,
    12705U, 17505U, 22455U, 27255U, 32205U, 37005U, 41955U, 46755U,
    13321U, 18121U, 23071U, 27871U, 32821U, 37621U, 42571U, 47371U,
    13937U, 18737U, 23687U, 28487U, 33437U, 38237U, 43187U, 47987U,
    14553U, 19353U, 24303U, 29103U, 34053U, 38853U, 43803U, 48603U,
    15246U, 20046U, 24996U, 29796U, 34746U, 39546U, 44496U, 49296U,
    15862U, 20662U, 25612U, 30412U, 35362U, 40162U, 45112U, 49912U,
    16478U, 21278U, 26228U, 31028U, 35978U, 40778U, 45728U, 50528U,
    17094U, 21894U, 26844U, 31644U, 36594U, 41394U, 46344U, 51144U,
    17787U, 22587U, 27537U, 32337U, 37287U, 42087U, 47037U, 51837U,
    18403U, 23203U, 28153U, 32953U, 37903U, 42703U, 47653U, 52453U,
    19019U, 23819U, 28769U, 33569U, 38519U, 43319U, 48269U, 53069U,
    19635U, 24435U, 29385U, 34185U, 39135U, 43935U, 48885U, 53685U,
};
static uint16 ov5640_gray_low[256] =
{
    0U, 232U, 464U, 696U, 957U, 1189U, 1421U, 1653U,
    1914U, 2146U, 2378U, 2610U, 2871U, 3103U, 3335U, 3567U,
    3828U, 4060U, 4292U, 4524U, 4785U, 5017U, 5249U, 5481U,
    5742U, 5974U, 6206U, 6438U, 6699U, 6931U, 7163U, 7395U,
    600U, 832U, 1064U, 1296U, 1557U, 1789U, 2021U, 2253U,
    2514U, 2746U, 2978U, 3210U, 3471U, 3703U, 3935U, 4167U,
    4428U, 4660U, 4892U, 5124U, 5385U, 5617U, 5849U, 6081U,
    6342U, 6574U, 6806U, 7038U, 7299U, 7531U, 7763U, 7995U,
    1200U, 1432U, 1664U, 1896U, 2157U, 2389U, 2621U, 2853U,
    3114U, 3346U, 3578U, 3810U, 4071U, 4303U, 4535U, 4767U,
    5028U, 5260U, 5492U, 5724U, 5985U, 6217U, 6449U, 6681U,
    6942U, 7174U, 7406U, 7638U, 7899U, 8131U, 8363U, 8595U,
    1800U, 2032U, 2264U, 2496U, 2757U, 2989U, 3221U, 3453U,
    3714U, 3946U, 4178U, 4410U, 4671U, 4903U, 5135U, 5367U,
    5628U, 5860U, 6092U, 6324U, 6585U, 6817U, 7049U, 7281U,
    7542U, 7774U, 8006U, 8238U, 8499U, 8731U, 8963U, 9195U,
    2400U, 2632U, 2864U, 3096U, 3357U, 3589U, 3821U, 4053U,
    4314U, 4546U, 4778U, 5010U, 5271U, 5503U, 5735U, 5967U,
    6228U, 6460U, 6692U, 6924U, 7185U, 7417U, 7649U, 7881U,
    8142U, 8374U, 8606U, 8838U, 9099U, 9331U, 9563U, 9795U,
    3000U, 3232U, 3464U, 3696U, 3957U, 4189U, 4421U, 4653U,
    4914U, 5146U, 5378U, 5610U, 5871U, 6103U, 6335U, 6567U,
    6828U, 7060U, 7292U, 7524U, 7785U, 8017U, 8249U, 8481U,
    8742U, 8974U, 9206U, 9438U, 9699U, 9931U, 10163U, 10395U,
    3600U, 3832U, 4064U, 4296U, 4557U, 4789U, 5021U, 5253U,
    5514U, 5746U, 5978U, 6210U, 6471U, 6703U, 6935U, 7167U,
    7428U, 7660U, 7892U, 8124U, 8385U, 8617U, 8849U, 9081U,
    9342U, 9574U, 9806U, 10038U, 10299U, 10531U, 10763U, 10995U,
    4200U, 4432U, 4664U, 4896U, 5157U, 5389U, 5621U, 5853U,
    6114U, 6346U, 6578U, 6810U, 7071U, 7303U, 7535U, 7767U,
    8028U, 8260U, 8492U, 8724U, 8985U, 9217U, 9449U, 9681U,
    9942U, 10174U, 10406U, 10638U, 10899U, 11131U, 11363U, 11595U,
};
#endif
static void ov5640_convert_gray(uint8 *dest, const uint8 *source, uint32 pixels)
{
#if OV5640_GRAY_ROTATE_180
    dest += pixels; /* One past the end; each store steps back into the array. */
#endif
#if CAM_SENSOR_RGB565
    // 每轮处理四像素，减少分支和索引计算；末尾兼容非四倍数窗口。
    while (pixels >= 4U)
    {
#if OV5640_GRAY_ROTATE_180
        dest -= 4U;
        dest[3] = (uint8)((ov5640_gray_high[source[1]]
                           + ov5640_gray_low[source[0]] + 128U) >> 8);
        dest[2] = (uint8)((ov5640_gray_high[source[3]]
                           + ov5640_gray_low[source[2]] + 128U) >> 8);
        dest[1] = (uint8)((ov5640_gray_high[source[5]]
                           + ov5640_gray_low[source[4]] + 128U) >> 8);
        dest[0] = (uint8)((ov5640_gray_high[source[7]]
                           + ov5640_gray_low[source[6]] + 128U) >> 8);
#else
        dest[0] = (uint8)((ov5640_gray_high[source[1]]
                           + ov5640_gray_low[source[0]] + 128U) >> 8);
        dest[1] = (uint8)((ov5640_gray_high[source[3]]
                           + ov5640_gray_low[source[2]] + 128U) >> 8);
        dest[2] = (uint8)((ov5640_gray_high[source[5]]
                           + ov5640_gray_low[source[4]] + 128U) >> 8);
        dest[3] = (uint8)((ov5640_gray_high[source[7]]
                           + ov5640_gray_low[source[6]] + 128U) >> 8);
        dest += 4U;
#endif
        source += 8U;
        pixels -= 4U;
    }
    while (pixels)
    {
#if OV5640_GRAY_ROTATE_180
        *--dest =
#else
        *dest++ =
#endif
            (uint8)((ov5640_gray_high[source[1]]
                           + ov5640_gray_low[source[0]] + 128U) >> 8);
        source += 2U;
        pixels--;
    }
#else
    uint32 i;
    for (i = 0; i < pixels; i++)
    {
#if OV5640_GRAY_ROTATE_180
        *--dest = source[i * CAM_CAPTURE_BPP + CAM_Y_BYTE_OFFSET];
#else
        dest[i] = source[i * CAM_CAPTURE_BPP + CAM_Y_BYTE_OFFSET];
#endif
    }
#endif
}
#endif

#if CAM_ENABLE_STREAM
static status_enum ov5640_capture_stream(uint8 *buffer, uint32 pixels, uint32 timeout_ms)
{
    dcmi_frame_view view;
    status_enum result;
    uint32 start = DWT->CYCCNT;
    uint32 cycles_per_ms = SystemCoreClock / 1000U;
    uint32 after_sequence = cam_stream_sequence;
    uint32 elapsed_ms, remaining_ms;
    if (!cycles_per_ms || timeout_ms > CAM_STREAM_TIMEOUT_MAX_MS) { return STATUS_PARAM; }
    if (!cam_stream_started)
    {
        if (cam_width == CAM_SENSOR_WIDTH && cam_height == CAM_SENSOR_HEIGHT)
        {
            result = Camera_DcmiStreamStartFullFrame(cam_capture_buffer, cam_capture_buffer_next,
                         pixels * CAM_CAPTURE_BPP, cam_width, cam_height);
        }
        else
        {
            result = Camera_DcmiStreamStart(cam_capture_buffer, cam_capture_buffer_next,
                         pixels * CAM_CAPTURE_BPP, cam_offset_x, cam_offset_y, cam_width, cam_height);
        }
        if (result != STATUS_OK) { return result; }
        cam_stream_started = 1;
        cam_stream_sequence = 0;
        after_sequence = 0;
    }
    for (;;)
    {
        elapsed_ms = (DWT->CYCCNT - start) / cycles_per_ms;
        if (timeout_ms && elapsed_ms >= timeout_ms) { return STATUS_TIMEOUT; }
        remaining_ms = timeout_ms ? timeout_ms - elapsed_ms : 0;
        result = Camera_DcmiStreamAcquire(after_sequence, &view, remaining_ms);
        if (result != STATUS_OK)
        {
            if (result == STATUS_ERROR)
            {
                status_enum stopped = ov5640_stop_stream();
                if (stopped != STATUS_OK) { return stopped; }
            }
            return result;
        }
        ov5640_convert_gray(cam_gray_staging, view.data, pixels);
        __DMB();
        if (Camera_DcmiStreamValidate(&view))
        {
            memcpy(buffer, cam_gray_staging, pixels);
            cam_dropped_frames += view.sequence - cam_stream_sequence - 1U;
            cam_stream_sequence = view.sequence;
            return STATUS_OK;
        }
        // DMA已追上这个缓冲区，丢弃临时转换结果；调用者仍保有上一张完整图像。
        after_sequence = view.sequence;
        if (!timeout_ms) { return STATUS_TIMEOUT; }
    }
}
#endif

status_enum CAM_CaptureFrame (uint8 *buffer, uint32 buffer_size, uint32 timeout_ms)
{
    uint32 pixels = (uint32)cam_width * cam_height;
    uint32 capture_bytes = pixels * CAM_CAPTURE_BPP;
#if !CAM_ENABLE_STREAM
    uint8 *capture_buffer;
    status_enum result;
#endif

    if (0 == cam_init_flag) { return STATUS_ERROR; }
    if ((NULL == buffer) || (buffer_size < CAM_GetBufferSize())) { return STATUS_PARAM; }

#if CAM_ENABLE_STREAM
    if (capture_bytes > sizeof(cam_capture_buffer)) { return STATUS_PARAM; }
    return ov5640_capture_stream(buffer, pixels, timeout_ms);
#else
#if (CAM_OUTPUT_FORMAT == CAM_FORMAT_GRAY8)
    if (capture_bytes > sizeof(cam_capture_buffer)) { return STATUS_PARAM; }
    capture_buffer = cam_capture_buffer;
#else
    capture_buffer = buffer;
#endif

    /* A UART snapshot may follow ahead capture on the second raw buffer.
     * Keep counters and polarity when only the idle DMA address changes. */
    if (cam_dcmi_flag && cam_dcmi_bytes == capture_bytes && cam_dcmi_buffer != capture_buffer)
    {
        result = Camera_DcmiSnapshotSetBuffer(capture_buffer, capture_bytes);
        if (result != STATUS_OK) { return result; }
        cam_dcmi_buffer = capture_buffer;
    }
    if ((0 == cam_dcmi_flag) || (cam_dcmi_buffer != capture_buffer)
        || (cam_dcmi_bytes != capture_bytes))
    {
        result = Camera_DcmiInit(capture_buffer, capture_bytes);
        if (STATUS_OK != result) { return result; }
        cam_dcmi_flag = 1;
        cam_dcmi_buffer = capture_buffer;
        cam_dcmi_bytes = capture_bytes;
    }
    /* Enforce exactly 320 bytes per line and 120 lines, including full frames. */
    result = Camera_DcmiSetCrop(cam_offset_x, cam_offset_y, cam_width, cam_height);
    if (STATUS_OK != result) { return result; }
    result = Camera_DcmiCaptureFrame(timeout_ms);
    if (STATUS_OK != result) { return result; }                  // 失败时不把半帧转换为有效灰度图

#if (CAM_OUTPUT_FORMAT == CAM_FORMAT_GRAY8)
    ov5640_convert_gray(buffer, capture_buffer, pixels);
#endif
    return STATUS_OK;
#endif
}

#if !CAM_ENABLE_STREAM && (CAM_OUTPUT_FORMAT == CAM_FORMAT_GRAY8)
/* Split-phase snapshot: raw DMA and LCD use separate buffers. No conversion
 * starts until the same strict snapshot checks have stopped DMA successfully. */
status_enum CAM_BeginGrayFrame(void)
{
    uint32 bytes = (uint32)cam_width * cam_height * CAM_CAPTURE_BPP;
    status_enum result;
    if (!cam_init_flag) { return STATUS_ERROR; }
    if (Camera_DcmiGetBusy()) { return STATUS_BUSY; }
    if (!bytes || bytes > sizeof(cam_capture_buffer)) { return STATUS_PARAM; }
    if (!cam_dcmi_flag || (cam_dcmi_buffer != cam_capture_buffer &&
        cam_dcmi_buffer != cam_capture_buffer_ahead) || cam_dcmi_bytes != bytes)
    {
        result = Camera_DcmiInit(cam_capture_buffer, bytes);
        if (result != STATUS_OK) { return result; }
        cam_dcmi_flag = 1;
        cam_dcmi_buffer = cam_capture_buffer;
        cam_dcmi_bytes = bytes;
    }
    result = (cam_width == CAM_SENSOR_WIDTH && cam_height == CAM_SENSOR_HEIGHT)
        ? Camera_DcmiCropDisable()
        : Camera_DcmiSetCrop(cam_offset_x, cam_offset_y, cam_width, cam_height);
    if (result != STATUS_OK) { return result; }
    return Camera_DcmiStart();
}

/* Rearm into the OTHER raw buffer before converting the completed one.
 * Snapshot integrity checks still delimit each frame. No circular DMA or
 * unvalidated raw frame is exposed to the application. */
status_enum CAM_EndGrayFrameAhead(uint8 *gray, uint32 size, uint32 timeout_ms, uint32 *convert_cycles)
{
    uint32 pixels = (uint32)cam_width * cam_height;
    uint32 started;
    uint8 *completed, *next;
    status_enum result;
    if (convert_cycles != NULL) { *convert_cycles = 0U; }
    if (gray == NULL || size < pixels) { return STATUS_PARAM; }
    if (!cam_init_flag || !cam_dcmi_flag ||
        (cam_dcmi_buffer != cam_capture_buffer && cam_dcmi_buffer != cam_capture_buffer_ahead) ||
        cam_dcmi_bytes != pixels * CAM_CAPTURE_BPP || !Camera_DcmiGetBusy())
    { return STATUS_ERROR; }
    completed = cam_dcmi_buffer;
    result = Camera_DcmiWaitFrame(timeout_ms);
    if (result != STATUS_OK) { return result; }
    if (Camera_DcmiGetBusy()) { return STATUS_ERROR; }
    next = completed == cam_capture_buffer ? cam_capture_buffer_ahead : cam_capture_buffer;
    result = Camera_DcmiSnapshotSetBuffer(next, cam_dcmi_bytes);
    if (result != STATUS_OK) { return result; }
    cam_dcmi_buffer = next;
    result = Camera_DcmiStart();
    if (result != STATUS_OK) { return result; }
    started = DWT->CYCCNT;
    ov5640_convert_gray(gray, completed, pixels);
    if (convert_cycles != NULL) { *convert_cycles = DWT->CYCCNT - started; }
    return STATUS_OK;
}

status_enum CAM_EndGrayFrame(uint8 *gray, uint32 size, uint32 timeout_ms, uint32 *convert_cycles)
{
    uint32 pixels = (uint32)cam_width * cam_height;
    uint32 started;
    status_enum result;
    if (convert_cycles != NULL) { *convert_cycles = 0U; }
    /* Zero is a poll: leave ownership intact if the frame is not ready yet.
     * Bad arguments also leave ownership with the caller, which may retry or stop. */
    if (gray == NULL || size < pixels) { return STATUS_PARAM; }
    if (!cam_init_flag || !cam_dcmi_flag || (cam_dcmi_buffer != cam_capture_buffer &&
        cam_dcmi_buffer != cam_capture_buffer_ahead) ||
        cam_dcmi_bytes != pixels * CAM_CAPTURE_BPP || !Camera_DcmiGetBusy())
    { return STATUS_ERROR; }
    result = Camera_DcmiWaitFrame(timeout_ms);
    if (result != STATUS_OK) { return result; }
    if (Camera_DcmiGetBusy()) { return STATUS_ERROR; }
    started = DWT->CYCCNT;
    ov5640_convert_gray(gray, cam_dcmi_buffer, pixels);
    if (convert_cycles != NULL) { *convert_cycles = DWT->CYCCNT - started; }
    return STATUS_OK;
}
#endif

#if !CAM_ENABLE_STREAM && (CAM_OUTPUT_FORMAT == CAM_FORMAT_GRAY8)
status_enum CAM_CaptureFrameWithRaw(uint8 *gray, uint32 gray_size, const uint8 **raw,
                                    uint32 *raw_bytes, uint32 timeout_ms)
{
    status_enum result;
    if (raw != NULL) { *raw = NULL; }
    if (raw_bytes != NULL) { *raw_bytes = 0; }
    if (raw == NULL || raw_bytes == NULL) { return STATUS_PARAM; }
    result = CAM_CaptureFrame(gray, gray_size, timeout_ms);
    if (result != STATUS_OK) { return result; }
    // CAM_CaptureFrame成功意味着单帧采集已停止，UART发送期间缓冲不会再被DMA覆盖。
    *raw = cam_capture_buffer;
    *raw_bytes = (uint32)cam_width * cam_height * CAM_CAPTURE_BPP;
    return STATUS_OK;
}

status_enum CAM_GetStoppedRawForDiagnostics(const uint8 **raw, uint32 *raw_bytes)
{
    uint32 bytes = (uint32)cam_width * cam_height * CAM_CAPTURE_BPP;
    if (raw != NULL) { *raw = NULL; }
    if (raw_bytes != NULL) { *raw_bytes = 0U; }
    if (raw == NULL || raw_bytes == NULL) { return STATUS_PARAM; }
    if (!cam_init_flag || !cam_dcmi_flag || cam_dcmi_buffer != cam_capture_buffer
        || cam_dcmi_bytes != bytes || bytes > sizeof(cam_capture_buffer)
        || Camera_DcmiGetBusy())
    {
        return STATUS_ERROR;
    }
    // The bytes can be corrupt. This API only permits serial diagnosis after DMA stops.
    *raw = cam_capture_buffer;
    *raw_bytes = bytes;
    return STATUS_OK;
}
#endif

uint32 CAM_GetDroppedFrames(void)
{
#if CAM_ENABLE_STREAM
    return cam_dropped_frames;
#else
    return 0;
#endif
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取当前采集窗口大小
// 参数说明     width           宽度缓存指针，可为 NULL
// 参数说明     height          高度缓存指针，可为 NULL
// 返回参数     void
// 使用示例     CAM_GetImageSize(&w, &h);
// 备注信息     -
//-------------------------------------------------------------------------------------------------------------------
void CAM_GetImageSize (uint16 *width, uint16 *height)
{
    if (NULL != width)
    {
        *width = cam_width;
    }
    if (NULL != height)
    {
        *height = cam_height;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取当前采集一帧所需的缓冲区字节数
// 参数说明     void
// 返回参数     uint32          输出图像字节数（默认 Gray8 = 宽 x 高；RGB565 = 宽 x 高 x 2）
// 使用示例     uint32 size = CAM_GetBufferSize();
// 备注信息     分配缓冲区时应以本函数返回值为准，而不是直接用 CAM_BUFFER_SIZE，
//              因为 CAM_SetImageSize() 可能会改变窗口大小
//-------------------------------------------------------------------------------------------------------------------
uint32 CAM_GetBufferSize (void)
{
    return (uint32)cam_width * cam_height * CAM_BPP;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     关闭摄像头
// 参数说明     void
// 返回参数     status_enum     STATUS_OK 成功
// 使用示例     CAM_DeInit();
// 备注信息     用于初始化失败后的重试：把 DCMI、主时钟、摄像头状态全部恢复，
//              之后可以重新调用 CAM_Init()，不会残留上次的配置。
//              流程与 CAM_Init() 相反：停 DCMI -> 摄像头复位/掉电 -> 关 XCLK。
//-------------------------------------------------------------------------------------------------------------------
status_enum CAM_DeInit (void)
{
    status_enum result = Camera_DcmiDeInit();                    // 停止失败时底层仍持有 DMA 缓冲区

    OV5640_RST_LOW();                                           // 复位有效
    OV5640_PWDN_HIGH();                                         // 进入掉电模式
    clock_xclk_stop();                                          // 复位/掉电后再关闭 XCLK

    cam_init_flag = 0;
    if (STATUS_OK != result)
    {
        return result;                                          // 不能谎报缓冲区已释放，保留绑定以供重试
    }
#if !CAM_ENABLE_STREAM
    cam_dcmi_flag = 0;
    cam_dcmi_buffer = NULL;
    cam_dcmi_bytes = 0;
#endif
#if CAM_ENABLE_STREAM
    cam_stream_started = 0;
    cam_stream_sequence = 0;
    cam_dropped_frames = 0;
#endif
    // 注意：这里【不】清 cam_error，否则上层还没读到就没了

    return STATUS_OK;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取初始化或运行期配置失效的错误码
// 参数说明     void
// 返回参数     cam_error_enum  错误码，CAM_ERR_NONE 表示没有错误
// 使用示例     cam_error_enum e = CAM_GetErrorCode();
// 备注信息     每次 CAM_Init() 开始时会被清零；CAM_DeInit() 不会清除它，
//              所以"初始化失败 -> DeInit -> 打印错误码"的顺序能正常读到原因
//-------------------------------------------------------------------------------------------------------------------
cam_error_enum CAM_GetErrorCode (void)
{
    return cam_error;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     清除错误码
// 参数说明     void
// 返回参数     void
// 使用示例     CAM_ClearError();
// 备注信息     -
//-------------------------------------------------------------------------------------------------------------------
void CAM_ClearError (void)
{
    cam_error = CAM_ERR_NONE;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     错误码转简短英文说明（可直接显示到屏幕）
// 参数说明     err             错误码
// 返回参数     const char *    说明字符串
// 使用示例     LCD_DisplayString(8, 96, (char *)CAM_GetErrorString(e));
// 备注信息     字符串刻意保持简短，适配 240 像素宽的屏幕
//-------------------------------------------------------------------------------------------------------------------
const char *CAM_GetErrorString (cam_error_enum err)
{
    switch (err)
    {
        case CAM_ERR_NONE:          return "OK";
        case CAM_ERR_DCMI_INIT:     return "DCMI INIT FAIL";
        case CAM_ERR_XCLK_INIT:     return "XCLK SRC FAIL";
        case CAM_ERR_XCLK_CFGR:     return "XCLK CONFIG";
        case CAM_ERR_XCLK_PIN:      return "PA8 AF ERROR";
        case CAM_ERR_ID_READ:       return "ID READ FAIL";
        case CAM_ERR_ID_MISMATCH:   return "ID MISMATCH";
        case CAM_ERR_SCCB_IDLE:     return "SCCB BUS LOW";
        case CAM_ERR_NO_ACK:        return "SCCB NO ACK";
        case CAM_ERR_RESET_WRITE:   return "RESET WR FAIL";
        case CAM_ERR_BASE_TABLE:    return "BASE TABLE FAIL";
        case CAM_ERR_GAMMA_TABLE:   return "GAMMA TABLE FAIL";
        case CAM_ERR_CONFIG_TABLE:  return "CONFIG TABLE FAIL";
        case CAM_ERR_FRAMERATE:     return "FRAMERATE FAIL";
        case CAM_ERR_EXPOSURE:      return "EXPOSURE FAIL";
        case CAM_ERR_APPLY_CONFIG:  return "APPLY CFG FAIL";
        case CAM_ERR_SET_SIZE:      return "SET SIZE FAIL";
        default:                    return "UNKNOWN ERROR";
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     错误码对应的排查建议
// 参数说明     err             错误码
// 返回参数     const char *    建议字符串
// 使用示例     LCD_DisplayString(8, 120, (char *)CAM_GetErrorHint(e));
// 备注信息     -
//-------------------------------------------------------------------------------------------------------------------
const char *CAM_GetErrorHint (cam_error_enum err)
{
    switch (err)
    {
        case CAM_ERR_NONE:
            return "";
        case CAM_ERR_DCMI_INIT:
            return "check DCMI/DMA pins";
        case CAM_ERR_XCLK_INIT:
            return "check PA8 XCLK wiring";
        case CAM_ERR_XCLK_CFGR:
            return "Check MCO1 source/div";
        case CAM_ERR_XCLK_PIN:
            return "Check PA8 AF0 mode";
        case CAM_ERR_ID_READ:
            return "Check SCCB read path";
        case CAM_ERR_ID_MISMATCH:
            return "Expected ID 0x5640";
        case CAM_ERR_SCCB_IDLE:
            return "SIO_C/SIO_D shorted?";
        case CAM_ERR_NO_ACK:
            return "Check power/SCCB/XCLK";
        case CAM_ERR_RESET_WRITE:
            return "SCCB bad contact / no pull-up";
        case CAM_ERR_BASE_TABLE:
            return "SCCB unstable: wire/pull-up";
        case CAM_ERR_GAMMA_TABLE:
            return "SCCB unstable: wire/pull-up";
        case CAM_ERR_CONFIG_TABLE:
            return "SCCB unstable: wire/pull-up";
        case CAM_ERR_EXPOSURE:
            return "check exposure SCCB";
        case CAM_ERR_FRAMERATE:
            return "SCCB unstable: wire/pull-up";
        case CAM_ERR_APPLY_CONFIG:
            return "SCCB unstable: wire/pull-up";
        case CAM_ERR_SET_SIZE:
            return "size limit 160x120";
        default:
            return "unknown";
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     按头文件默认参数初始化OV5640（逐飞风格入口）
// 参数说明     void
// 返回参数     uint8           0成功，1失败；详细原因通过CAM_GetErrorCode()获取
// 使用示例     while (ov5640_init()) { DelayMs(500); }
// 备注信息     初始化自动应用OV5640_*_DEF；与CAM_Init共用同一套驱动状态。
//-------------------------------------------------------------------------------------------------------------------
uint8 ov5640_init(void)
{
    return (CAM_Init() == STATUS_OK) ? 0U : 1U;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置固定曝光行数（常用调参接口）
// 参数说明     lines           传感器行数1~65535，按当前VTS减4行限幅
// 返回参数     uint8           0成功，1失败（未初始化/自动曝光开启/零值/通信失败）
// 使用示例     ov5640_set_exposure_lines(153);                 // 60FPS下约2.83ms
// 备注信息     行数不是视频帧数；切帧率保持请求行数并重新限幅，实际时间随行周期改变。
//              先初始化并关闭AEC；自动停流后写入，下一次取图重启，不在中断内调用。
//-------------------------------------------------------------------------------------------------------------------
uint8 ov5640_set_exposure_lines(uint16 lines)
{
    if (!cam_init_flag || !lines) { return 1U; }
    if (ov5640_apply_exposure_lines(lines, cam_frame_rate) != STATUS_OK) { return 1U; }
    cam_requested_exposure_lines = lines;
    cam_exposure_time_us = 0;
    return 0U;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     查询最近成功配置的实际曝光行数（非实时硬件读回）
// 参数说明     void
// 返回参数     uint16          限幅后的行数；未初始化/自动曝光或未设置时返回0
// 使用示例     exposure_lines = ov5640_get_exposure_lines();
//-------------------------------------------------------------------------------------------------------------------
uint16 ov5640_get_exposure_lines(void)
{
    return cam_init_flag ? cam_exposure_lines : 0U;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     单独设置固定曝光时间
// 参数说明     exposure_us     微秒，必须大于0；超过当前帧预算时自动限幅
// 返回参数     uint8           0成功，1失败（未初始化/自动曝光开启/零值/通信失败）
// 使用示例     ov5640_set_exposure_time(3000);                  // 约3ms
// 备注信息     先初始化并关闭AEC；按整行量化，调用getter可查看实际配置us。
//              自动停流再写寄存器；下一次取图自动重启，不在中断内调用。
//-------------------------------------------------------------------------------------------------------------------
uint8 ov5640_set_exposure_time(uint32 exposure_us)
{
    if (!cam_init_flag || !exposure_us) { return 1U; }
    if (ov5640_apply_exposure_time(exposure_us, cam_frame_rate) != STATUS_OK) { return 1U; }
    cam_exposure_time_us = exposure_us;
    cam_requested_exposure_lines = 0;                           // 显式使用us接口后，切帧率保持时间
    return 0U;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     查询最近成功配置的固定曝光时间（非硬件实时测量）
// 参数说明     void
// 返回参数     uint32          微秒；未初始化/自动曝光或未设置时返回0
// 使用示例     exposure_us = ov5640_get_exposure_time();
//-------------------------------------------------------------------------------------------------------------------
uint32 ov5640_get_exposure_time(void)
{
    if (!cam_init_flag || !cam_exposure_lines) { return 0U; }
    return ov5640_exposure_lines_to_time(cam_exposure_lines, cam_frame_rate);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     按FPS数值设置摄像头帧率
// 参数说明     fps             支持传感器15、20、30、50、60FPS；应用实际交付帧率需板测
// 返回参数     uint8           0成功，1失败；不支持的数值不改变当前采集
// 使用示例     ov5640_set_fps(30);
// 备注信息     按行设置时保持请求行数；按us设置时保持请求时间，均按新帧预算限幅。
//              旧CAM_SetFrameRate档位和CAM_SetExposure裸行接口仍保留。
//-------------------------------------------------------------------------------------------------------------------
uint8 ov5640_set_fps(uint16 fps)
{
    uint8 profile;
    if (!cam_init_flag) { return 1U; }
    if (fps == 60U) { profile = CAM_FPS_60; }
    else if (fps == 50U) { profile = CAM_FPS_EXPERIMENT_50; }
    else if (fps == 30U) { profile = CAM_FPS_HIGH; }
    else if (fps == 20U) { profile = CAM_FPS_20; }
    else if (fps == 15U) { profile = CAM_FPS_MID; }
    else { return 1U; }
    return (CAM_SetFrameRate(profile) == STATUS_OK) ? 0U : 1U;
}

#endif /* CAM_SENSOR == CAM_SENSOR_OV5640 */
