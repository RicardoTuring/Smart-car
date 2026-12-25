/*********************************************************************************************************************
* 文件名称          ov5640.h
* 公司名称          中国海洋大学（培训工程）
* 代码风格          与工程既有驱动（Drive/ 目录）保持一致
* 版本信息          V1.0
* 编写作者          沧海一粟
* 编写日期          2026-09-28
* 修改记录
* 功能描述          OV5640 摄像头器件层头文件：完成摄像头上电时序、寄存器配置与取图
* 寄存器表来源      微雪电子 OV5640 Camera Board (B) 官方 F407 例程（OV5640_F407V-C，MY_BSP/ov5640.c、
*                   ov5640cfg.h）与 OmniVision OV5640 数据手册（PRODUCT SPECIFICATION version 2.01），
*                   结合本工程QQVGA RGB565 转 Gray8（默认）或 RGB565 + DCMI 硬件同步方案整理
* 硬件连接          模块 2x9P（Waveshare OV5640 Camera Board (B) 鱼眼版）：
*                      1  3.3V     2  GND       3  SIOC   4  SIOD
*                      5  VSYNC    6  HREF      7  PCLK   8  XCLK
*                      9  D9       10 D8        11 D7     12 D6
*                      13 D5       14 D4        15 D3     16 D2
*                      17 RST      18 PWDN
* 本板连接          SIO_C  -> PD3        SIO_D  -> PD6
*                   RST    -> PD2        PWDN   -> PE0
*                   XCLK   -> PA8（MCO1 输出，16MHz，与 OV7670 共用同一时钟配置，clock.c 不用改）
*                   D2~D9 / PCLK / VSYNC / HREF -> 见 dcmi.h
* 底板 H1（2x9P 排母）实际接线（与 ov7670.h 相同的灰排线方向，按"行位置"对接）：
*   [!] 板上数据线叫 D9..D2（10 位总线的高 8 位），H1 上叫 D7..D0，是同一组 MSB 对齐信号：
*       板 D9→H1 D7（MCU PE6） 板 D8→H1 D6（PE5） 板 D7→H1 D5（PB6） 板 D6→H1 D4（PE4）
*       板 D5→H1 D3（PC9）    板 D4→H1 D2（PC8） 板 D3→H1 D1（PC7） 板 D2→H1 D0（PC6）
*   H1.1=GND(模块2)     H1.2=3V3(模块1)      H1.3=SIOD/PD6(模块4)   H1.4=SIOC/PD3(模块3)
*   H1.5=HREF/PA4(模块6)  H1.6=VSYNC/PB7(模块5)  H1.7=XCLK/PA8(模块8)  H1.8=PCLK/PA6(模块7)
*   H1.9=D8/PE5(模块10)   H1.10=D9/PE6(模块9)   H1.11=D6/PE4(模块12)  H1.12=D7/PB6(模块11)
*   H1.13=D4/PC8(模块14)  H1.14=D5/PC9(模块13)  H1.15=D2/PC6(模块16)  H1.16=D3/PC7(模块15)
*   H1.17=PWDN/PE0(模块18)  H1.18=RST/PD2(模块17)
*   2x9P 灰排线有方向性：模块与 H1 之间两排整体对调，不要按模块脚号直排（会电源反接）。
* 说明              1. 本文件是"器件层"，负责摄像头自身的配置；数据搬运由 DCMI 驱动（dcmi.c）完成。
*                   2. 调用顺序：ov5640_init() -> CAM_CaptureFrame() -> 处理图像
*                   3. 【常用参数在最前面】帧率、曝光行数、YUV/RGB格式，改宏后重新编译。
*                      后面的进阶参数与驱动内部区域已标明，新手不建议修改。
*                   4. OV5640 无 FIFO，必须依靠 DCMI+DMA 实时搬运，不能直接读 IO。
*                   5. 与 OV7670 驱动（ov7670.h）写法保持一致，两者经 cam_select.h 编译期二选一，
*                      不能同时参与编译（CAM_* 门面接口同名）。
*********************************************************************************************************************/

#ifndef _OV5640_H_
#define _OV5640_H_

#include "cam_select.h"

#if (CAM_SENSOR == CAM_SENSOR_OV5640)

#include "common_typedef.h"
#include "sccb.h"
#include "dcmi.h"

/* 已上板确认可切换：0=原数组方向，1=倒装旋转180度（当前用户已验收）。
 * 对交付Gray8数组生效，LCD和算法同向；原始RGB565诊断包不旋转。
 */
#ifndef OV5640_GRAY_ROTATE_180
#define OV5640_GRAY_ROTATE_180     (1)
#endif
#if (OV5640_GRAY_ROTATE_180 != 0) && (OV5640_GRAY_ROTATE_180 != 1)
#error OV5640_GRAY_ROTATE_180 must be 0 or 1
#endif

/* 已验收基线：160x120 Gray8、RGB565总线来源、自动曝光、目标60FPS。
 * 此前实测有效采集约50~53FPS，存在丢帧；目标值不等于有效交付帧率。
 * 显示宏/公开数组见 Code/camera_app.h。仅方向0/180已得到用户画面确认。
 * 以下帧率、曝光、彩色/YUYV、窗口等是实验入口，不等于各组合已板测。
 * 不建议改：PLL/XCLK、PCLK/VSYNC极性、DVP分频、字节序、DMA/帧尾校验、
 * 双原始缓冲所有权、引脚和复位时序。更改这些需重新抓图、测帧率和错误计数。
 */

/*********************************************************************************************************************
*                                      1. 实验参数（默认组合已板测，其他值需重新验证）
*  与 ov7670.h 的集中配置方式一致；ov5640_init() 自动应用。改宏后需要重新编译。
*  曝光单位是传感器"行"，不是视频帧数，也不是微秒。值越大通常越亮，过大会自动限幅。
*  行时间 = HTS / SCLK；当前约 18.484us/行。DVP PCLK 只控制输出字节速率。
*********************************************************************************************************************/
#ifndef OV5640_FPS_DEF
/* 标称帧/秒，可用 15/20/30/50/60；先用 60 测有效帧率，降档对照时复查取帧超时。 */
#define OV5640_FPS_DEF              (50)                        // 传感器目标15/20/30/50/60；当前60档有效约50~53FPS，非稳定60
#endif
#ifndef OV5640_EXP_LINES_DEF
/* 传感器曝光行，1～65535，实际再按帧时序限幅；固定曝光每次试改约 5～10%，增大更亮也更易模糊。 */
#define OV5640_EXP_LINES_DEF        (600)                       // 曝光行数：1~65535；按帧率档位自动限幅（不得超过一帧 VTS 行）
#endif
#ifndef OV5640_AUTO_EXP_DEF
/* 0 固定曝光、1 自动曝光；变更后重测白胶带和底面的灰度。 */
#define OV5640_AUTO_EXP_DEF         (0)                         // Fixed exposure for keypad adjustment.
#endif

// 格式名称常量（不要改数值）；日常切换只改 OV5640_FORMAT_DEF。
#define OV5640_FORMAT_YUV           (0)                         // 返回8位灰度图；总线来源由 OV5640_GRAY_SOURCE_RGB565 选择
#define OV5640_FORMAT_RGB           (1)                         // 传感器RGB565，驱动返回16位彩色图
#ifndef OV5640_FORMAT_DEF
#ifdef CAM_OUTPUT_FORMAT
#define OV5640_FORMAT_DEF           CAM_OUTPUT_FORMAT           // 兼容旧工程的格式覆盖
#else
#define OV5640_FORMAT_DEF           OV5640_FORMAT_YUV           // 默认灰度；彩色改为 OV5640_FORMAT_RGB
#endif
#endif

// 灰度输出与并口格式分开：默认复用微雪 RGB565 配置，在驱动内转为 Gray8。
// 设为0可恢复 YUYV 提Y对照；CAM_CaptureFrame 的 Gray8 长度和显示接口不变。
#ifndef OV5640_GRAY_SOURCE_RGB565
#define OV5640_GRAY_SOURCE_RGB565   (1)
#endif
#if (OV5640_GRAY_SOURCE_RGB565 != 0) && (OV5640_GRAY_SOURCE_RGB565 != 1)
#error OV5640_GRAY_SOURCE_RGB565 must be 0 or 1
#endif

/*********************************************************************************************************************
*                              2. 进阶画面参数（新手不建议修改，先调帧率/曝光）
*********************************************************************************************************************/
#ifndef OV5640_GAIN_DEF
/* 增益码 0～255，0x10 约为 1 倍；增大同时提高亮度和噪声，先按实拍调曝光。 */
#define OV5640_GAIN_DEF             (0x10)                      // 手动增益编码0~255；0x10=1倍增益（0x350A/0x350B，单位1/16倍）
#endif
#define CAM_AGC_CEILING             (5)                         // 自动增益上限档位1~6：2x/4x/8x/16x/32x/64x；OV5640 上限 15.5x 时自动钳位
/* 0/1，切换水平镜像；相机右侧的实物应在画面右侧。 */
#define CAM_DEFAULT_MIRROR          (0)                         // 水平镜像：1开，0关
/* 0/1，切换垂直翻转；近处胶带应出现在画面靠下位置。 */
#define CAM_DEFAULT_FLIP            (1)                         // 保留微雪表中的 3820=46；改变读出方向需一起核对时序
#define CAM_AUTO_WHITE_BALANCE      (0)                         // 固定中性白平衡，避免灰度亮度随AWB漂移
#define CAM_WB_RED_GAIN             (0x80)                      // 以下三个手动增益仅自动白平衡关闭时生效
#define CAM_WB_BLUE_GAIN            (0x80)
#define CAM_WB_GREEN_GAIN           (0x80)
/* 档位 0～8，初期保留 4；增大提高亮度，修改后重测找线阈值。 */
#define CAM_BRIGHTNESS              (4)                         // 亮度：0~8，4为默认
/* 档位 0～6，初期保留 3；增大强化明暗差，过高可能让灰度饱和。 */
#define CAM_CONTRAST                (3)                         // 对比度：0~6，3为默认
#define CAM_COLOR_SATURATION        (3)                         // 饱和度：0~6，3为默认
#define CAM_SHARPNESS               (33)                        // 锐度：0~32 手动，33 为自动
#define CAM_SPECIAL_EFFECT          (0)                         // 特效：0正常，1~6 负片/黑白/偏红等（见 OV5640_EFFECTS_TBL）
#define CAM_DENOISE                 (1)                         // 去噪：1开，0关（保留占位，OV5640 由 ISP 默认去噪）

/* 3. Image window. The sensor provides the complete QQVGA DVP frame. */
#define CAM_SENSOR_WIDTH            (160)                       // ISP 缩放后的整帧宽度；不要单独修改
#define CAM_SENSOR_HEIGHT           (120)                       // ISP 缩放后的整帧高度；不要单独修改
#define CAM_WIDTH                   (160)                       // 默认取完整宽度；调小会裁剪视野
#define CAM_HEIGHT                  (120)                       // 默认取完整高度；调小会裁剪视野

/* Center 3/4 input ROI; the OV5640 ISP enlarges it back to the same DVP size. */

/*********************************************************************************************************************
*                          4. 驱动内部派生区（新手不建议修改）
*  以下格式映射、缓冲大小、时钟档位和寄存器组合由上面的常用参数派生。
*  保留与 ov7670.h 相同的旧覆盖入口：CAM_OUTPUT_FORMAT（50FPS 实验回归在用）。
*********************************************************************************************************************/
#if (OV5640_FPS_DEF != 15) && (OV5640_FPS_DEF != 20) && (OV5640_FPS_DEF != 30) && (OV5640_FPS_DEF != 50) && (OV5640_FPS_DEF != 60)
#error OV5640_FPS_DEF supports only 15, 20, 30, 50 or 60 FPS
#endif
#if (OV5640_EXP_LINES_DEF <= 0) || (OV5640_EXP_LINES_DEF > 65535U)
#error OV5640_EXP_LINES_DEF must be from 1 to 65535 sensor lines
#endif
#if (OV5640_AUTO_EXP_DEF != 0) && (OV5640_AUTO_EXP_DEF != 1)
#error OV5640_AUTO_EXP_DEF must be 0 or 1
#endif
#if (OV5640_GAIN_DEF < 0) || (OV5640_GAIN_DEF > 255)
#error OV5640_GAIN_DEF must be a gain code from 0 to 255
#endif

#define CAM_FORMAT_GRAY8            (0)                         // 调用者缓冲格式：每像素1字节灰度
#define CAM_FORMAT_RGB565           (1)                         // 调用者缓冲格式：每像素2字节彩色
#ifndef CAM_OUTPUT_FORMAT
#define CAM_OUTPUT_FORMAT           OV5640_FORMAT_DEF           // 未显式覆盖时由格式宏派生
#endif
#if (OV5640_FORMAT_DEF != OV5640_FORMAT_YUV) && (OV5640_FORMAT_DEF != OV5640_FORMAT_RGB)
#error OV5640_FORMAT_DEF must be OV5640_FORMAT_YUV or OV5640_FORMAT_RGB
#endif
#if (CAM_OUTPUT_FORMAT != OV5640_FORMAT_DEF)
#error CAM_OUTPUT_FORMAT conflicts with OV5640_FORMAT_DEF
#endif
// 调用者格式与传感器总线格式独立；Gray8 始终每像素1字节。
#if (CAM_OUTPUT_FORMAT == CAM_FORMAT_GRAY8)
#define CAM_BPP                     (1)
#else
#define CAM_BPP                     (2)
#endif
#if (CAM_OUTPUT_FORMAT == CAM_FORMAT_RGB565) || OV5640_GRAY_SOURCE_RGB565
#define CAM_SENSOR_RGB565           (1)
#define CAM_SENSOR_FORMAT_4300      (0x6F)                      // RGB565，低字节在前
#define CAM_SENSOR_FORMAT_501F      (0x01)
#else
#define CAM_SENSOR_RGB565           (0)
#define CAM_SENSOR_FORMAT_4300      (0x30)                      // Y0 U0 Y1 V0
#define CAM_SENSOR_FORMAT_501F      (0x00)
#endif

// F407 DCMI按2字节/像素接收YUV422或RGB565。Gray8模式在驱动内转换，总线原始字节不直接交给显示。
#define CAM_CAPTURE_BPP             (2)
#define CAM_CAPTURE_BUFFER_SIZE     (CAM_WIDTH * CAM_HEIGHT * CAM_CAPTURE_BPP)
#define CAM_Y_BYTE_OFFSET           (0)                         // YUYV亮度位于每对字节的第0字节
#define CAM_BUFFER_SIZE             (CAM_WIDTH * CAM_HEIGHT * CAM_BPP)
#if (CAM_WIDTH == 0) || (CAM_HEIGHT == 0) || ((CAM_WIDTH & 1) != 0)
#error Camera window must have a nonzero even width and nonzero height
#endif
#if (CAM_WIDTH > CAM_SENSOR_WIDTH) || (CAM_HEIGHT > CAM_SENSOR_HEIGHT)
#error Camera window exceeds the QQVGA sensor output
#endif

// 默认严格逐帧校验；实时Ahead路径先重启另一原始缓冲，再转换上一帧和显示。
// 连续双缓冲保留为编译期对照；当前板上连续模式画质尚未验收。
#ifndef CAM_ENABLE_STREAM
#define CAM_ENABLE_STREAM           (0)
#endif
#if CAM_ENABLE_STREAM && (CAM_OUTPUT_FORMAT != CAM_FORMAT_GRAY8)
#error Continuous capture currently requires Gray8 output
#endif
#define CAM_STREAM_TIMEOUT_MAX_MS   (10000U)                    // 本工程168MHz下的DWT超时上限

// XCLK=16MHz：VCO=16MHz/3*124=661.333MHz，低于手册800MHz上限。
// 3034=18使用8-bit时钟分频（Linux DVP同配置），SCLK=VCO/2/2/2=82.666667MHz。
// 默认传感器标称约59.979FPS；实测有效交付约50~53FPS，仍有丢帧。
// 460C=20使用自动PCLK分频；3824=04保留例程值，不把SCLK当实测DVP PCLK。
#define CAM_SENSOR_PLL_3034         (0x18)
#define CAM_SENSOR_PLL_3035         (0x11)
#define CAM_SENSOR_PLL_3036         (0x7C)
#define CAM_SENSOR_PLL_3037         (0x13)
#define CAM_SENSOR_ROOT_3108        (0x01)
#define CAM_SENSOR_SCLK_NOM_HZ      (82666667U)
#define CAM_SENSOR_EXPOSURE_MARGIN  (4U)
#define CAM_SENSOR_VFIFO_CTRL       (0x20)
#define CAM_SENSOR_PCLK_DIV         (4U)
#define CAM_SENSOR_ISP_OFFSET_X     (4U)                        // 微雪 OutSize_Set(4,0,...) 的 ISP 偏移
#define CAM_SENSOR_ISP_OFFSET_Y     (0U)                        // 与 DCMI 输出图像裁剪坐标无关
#define CAM_FPS_HIGH                (0)                         // 帧率档位编号：30FPS
#define CAM_FPS_MID                 (1)                         // 帧率档位编号：15FPS
#define CAM_FPS_LOW                 (2)                         // 帧率档位编号：7.5FPS
#define CAM_FPS_EXPERIMENT_50       (3)                         // 帧率档位编号：约50FPS
#define CAM_FPS_20                  (4)                         // 传感器约20FPS
#define CAM_FPS_60                  (5)                         // 传感器约60FPS，当前有效交付约50~53FPS
#define CAM_FPS_MAX                 CAM_FPS_60
#ifndef CAM_DEFAULT_FRAMERATE
#if (OV5640_FPS_DEF == 60)
#define CAM_DEFAULT_FRAMERATE       CAM_FPS_60
#elif (OV5640_FPS_DEF == 50)
#define CAM_DEFAULT_FRAMERATE       CAM_FPS_EXPERIMENT_50
#elif (OV5640_FPS_DEF == 30)
#define CAM_DEFAULT_FRAMERATE       CAM_FPS_HIGH
#elif (OV5640_FPS_DEF == 20)
#define CAM_DEFAULT_FRAMERATE       CAM_FPS_20
#else
#define CAM_DEFAULT_FRAMERATE       CAM_FPS_MID
#endif
#endif
#if (CAM_DEFAULT_FRAMERATE < CAM_FPS_HIGH) || (CAM_DEFAULT_FRAMERATE > CAM_FPS_MAX)
#error Unsupported default camera frame rate
#endif
#define CAM_AUTO_EXPOSURE           OV5640_AUTO_EXP_DEF         // 派生：自动曝光默认开关
#define CAM_MANUAL_GAIN             OV5640_GAIN_DEF             // 派生：手动增益默认编码
// 新用法：OV5640_EXP_LINES_DEF / ov5640_set_exposure_lines() 均为行数；切帧率保持行数并重新限幅。
// 兼容用法：ov5640_set_exposure_time()仍为us；切帧率重算行数，保持请求的时间。
// 固定帧率下曝光上限为VTS减4行；关闭夜景延帧并清除0x350C/D额外行。

/*===================================================================================================================
 *  5. 上电时序（新手不建议修改；单位ms）
 *==================================================================================================================*/
#define CAM_RESET_HOLD_MS           (10)
#define CAM_RESET_RELEASE_MS        (20)
#define CAM_POWER_UP_MS             (20)
#define CAM_XCLK_SETTLE_MS          (10)
#define CAM_CONFIG_SETTLE_MS        (20)

// 例程层默认时序：初始化失败后的自动重试间隔；等待一帧完整图像的超时
#define CAM_INIT_RETRY_MS           (500)                       // ov5640_init() 失败后重试间隔
#define CAM_FRAME_TIMEOUT_MS        (1000)                      // CAM_CaptureFrame() 等帧超时

/*********************************************************************************************************************
*                                              器件固定参数（新手不建议修改）
*********************************************************************************************************************/

//--------------------------------------------------------- SCCB 器件地址
#define OV5640_DEV_ADDR             (0x78)                      // OV5640 的 SCCB 写地址
#define OV5640_DEV_ADDR_READ        (0x79)                      // OV5640 的 SCCB 读地址

//--------------------------------------------------------- 摄像头控制引脚
#define OV5640_RST_PIN              GPIO_Pin_2                  // RESET 引脚（PD2）
#define OV5640_RST_PORT             GPIOD                       // RESET 端口
#define OV5640_RST_CLK              RCC_AHB1Periph_GPIOD        // RESET 端口时钟

#define OV5640_PWDN_PIN             GPIO_Pin_0                  // PWDN 引脚（PE0）
#define OV5640_PWDN_PORT            GPIOE                       // PWDN 端口
#define OV5640_PWDN_CLK             RCC_AHB1Periph_GPIOE        // PWDN 端口时钟

//--------------------------------------------------------- 常用寄存器地址（16 位地址！与 OV7670 的 8 位不同）
#define OV5640_REG_SYSTEM_CTRL      (0x3008)                    // 系统控制：bit7 软复位，bit6 休眠
#define OV5640_REG_PAD_OUTPUT0      (0x3017)                    // 引脚输出使能（D[9:6]/控制脚）
#define OV5640_REG_PAD_OUTPUT1      (0x3018)                    // 引脚输出使能（D[5:0]/GPIO）
#define OV5640_REG_SCCB_SYS0        (0x3103)                    // bit[1]=1 时系统时钟来自外部 pad
#define OV5640_REG_CHIP_ID_H        (0x300A)                    // 产品 ID 高字节（固定 0x56）
#define OV5640_REG_CHIP_ID_L        (0x300B)                    // 产品 ID 低字节（固定 0x40）
#define OV5640_REG_PLL_CTRL0        (0x3034)                    // PLL 控制 0：bit[3:0] MIPI 位宽
#define OV5640_REG_PLL_CTRL1        (0x3035)                    // bit[7:4] 系统分频（降所有时钟），bit[3:0] MIPI 分频
#define OV5640_REG_PLL_CTRL2        (0x3036)                    // bit[7:0] PLL 倍频（4~252）
#define OV5640_REG_PLL_CTRL3        (0x3037)                    // bit[4] PLL 根分频（1=除2），bit[3:0] PLL 预分频（1/2/3/4/6/8）
#define OV5640_REG_ROOT_DIVIDER     (0x3108)                    // bit[5:4] PCLK 根分频，bit[3:2] SCLK2x，bit[1:0] SCLK
#define OV5640_REG_AEC_EXPO_H       (0x3500)                    // 曝光[19:16]（单位：行x16）
#define OV5640_REG_AEC_EXPO_M       (0x3501)                    // 曝光[15:8]
#define OV5640_REG_AEC_EXPO_L       (0x3502)                    // 曝光[7:0]（bit[3:0] 为行的小数部分）
#define OV5640_REG_AEC_MANUAL       (0x3503)                    // bit0 AEC 手动，bit1 AGC 手动（0=自动，1=手动）
#define OV5640_REG_AEC_GAIN_H       (0x350A)                    // 真实增益 bit[1:0]=gain[9:8]（单位 1/16 倍）
#define OV5640_REG_AEC_GAIN_L       (0x350B)                    // 真实增益 bit[7:0]=gain[7:0]（默认 0x10=1 倍，最大约 64 倍）
#define OV5640_REG_AEC_VTS_H        (0x350C)                    // 额外曝光行 VTS[15:8]（延长帧长用）
#define OV5640_REG_AEC_VTS_L        (0x350D)                    // 额外曝光行 VTS[7:0]
#define OV5640_REG_AWB_R_GAIN_H     (0x3400)                    // AWB R 增益 bit[11:8]（默认 0x0400）
#define OV5640_REG_AWB_R_GAIN_L     (0x3401)                    // AWB R 增益 bit[7:0]
#define OV5640_REG_AWB_G_GAIN_H     (0x3402)                    // AWB G 增益 bit[11:8]
#define OV5640_REG_AWB_G_GAIN_L     (0x3403)                    // AWB G 增益 bit[7:0]
#define OV5640_REG_AWB_B_GAIN_H     (0x3404)                    // AWB B 增益 bit[11:8]
#define OV5640_REG_AWB_B_GAIN_L     (0x3405)                    // AWB B 增益 bit[7:0]
#define OV5640_REG_AWB_MANUAL       (0x3406)                    // bit0=1 手动 AWB（写上面 6 个增益寄存器）
#define OV5640_REG_TIMING_DVPHO_H   (0x3808)                    // 输出宽度[11:8]（ISP 缩放后）
#define OV5640_REG_TIMING_DVPHO_L   (0x3809)                    // 输出宽度[7:0]
#define OV5640_REG_TIMING_DVPVO_H   (0x380A)                    // 输出高度[11:8]
#define OV5640_REG_TIMING_DVPVO_L   (0x380B)                    // 输出高度[7:0]
#define OV5640_REG_TIMING_HOFFSET_H (0x3810)                    // 输出窗口水平偏移[11:8]
#define OV5640_REG_TIMING_HOFFSET_L (0x3811)                    // 输出窗口水平偏移[7:0]
#define OV5640_REG_TIMING_VOFFSET_H (0x3812)                    // 输出窗口垂直偏移[11:8]
#define OV5640_REG_TIMING_VOFFSET_L (0x3813)                    // 输出窗口垂直偏移[7:0]
#define OV5640_REG_TIMING_HTS_H     (0x380C)                    // 行总长 HTS[15:8]（行长，调帧率用）
#define OV5640_REG_TIMING_HTS_L     (0x380D)                    // 行总长 HTS[7:0]
#define OV5640_REG_TIMING_VTS_H     (0x380E)                    // 帧总长 VTS[15:8]（帧长，调帧率/曝光上限用）
#define OV5640_REG_TIMING_VTS_L     (0x380F)                    // 帧总长 VTS[7:0]
#define OV5640_REG_TIMING_TC20      (0x3820)                    // bit[2] ISP 垂直翻转，bit[1] 传感器垂直翻转
#define OV5640_REG_TIMING_TC21      (0x3821)                    // bit[2] ISP 水平镜像，bit[1] 传感器水平镜像，bit[0] 水平 binning
#define OV5640_REG_FORMAT_4300      (0x4300)                    // DVP 输出格式：YUV422=0x30，RGB565=0x6F
#define OV5640_REG_ISP_FORMAT       (0x501F)                    // ISP 输出选择：0=YUV422，1=RGB565
#define OV5640_REG_ISP_TEST         (0x503D)                    // bit[7] 测试图案使能（彩条）
#define OV5640_REG_POLARITY_CTRL    (0x4740)                    // 21 对应本板 VS Low；以实测/参考驱动为准
#define OV5640_REG_PCLK_DIV         (0x3824)                    // DVP 手动分频 [4:0]
#define OV5640_REG_VFIFO_CTRL       (0x460C)                    // bit1=1 使用手动 PCLK 分频
#define OV5640_REG_GROUP_LAUNCH     (0x3212)                    // 参数组：0x03 开始，0x13 结束，0xa3 提交
#define OV5640_REG_AEC_CTRL00       (0x3A00)                    // bit2夜景延帧；固定帧率时关闭
#define OV5640_REG_AEC_MAX60_H      (0x3A02)
#define OV5640_REG_AEC_MAX60_L      (0x3A03)
#define OV5640_REG_AEC_B50_H        (0x3A08)
#define OV5640_REG_AEC_B50_L        (0x3A09)
#define OV5640_REG_AEC_B60_H        (0x3A0A)
#define OV5640_REG_AEC_B60_L        (0x3A0B)
#define OV5640_REG_AEC_MAX_B60      (0x3A0D)
#define OV5640_REG_AEC_MAX_B50      (0x3A0E)
#define OV5640_REG_AEC_MAX50_H      (0x3A14)
#define OV5640_REG_AEC_MAX50_L      (0x3A15)
#define OV5640_REG_AEC_TARGET       (0x3A0F)                    // AEC 稳定区间起点（自动曝光目标）
#define OV5640_REG_GAIN_CEILING_H   (0x3A18)                    // 自动增益上限[9:8]（单位 1/16 倍）
#define OV5640_REG_GAIN_CEILING_L   (0x3A19)                    // 自动增益上限[7:0]（0xF8=15.5 倍）

//--------------------------------------------------------- 位定义（取自 OV5640 数据手册表 7-5/7-7）
#define OV5640_SYSTEM_RESET         (0x82)                      // 0x3008：软复位（写后需延时）
#define OV5640_SYSTEM_SLEEP         (0x42)                      // 0x3008：休眠
#define OV5640_SYSTEM_NORMAL        (0x02)                      // 0x3008：正常工作
#define OV5640_AEC_MANUAL           (0x01)                      // 0x3503 bit0：手动曝光
#define OV5640_AGC_MANUAL           (0x02)                      // 0x3503 bit1：手动增益
#define OV5640_TC20_VFLIP_MASK      (0x06)                      // 0x3820 bit[2:1]：ISP+传感器垂直翻转
#define OV5640_TC21_MIRROR_MASK     (0x06)                      // 0x3821 bit[2:1]：ISP+传感器水平镜像
#define OV5640_AWB_MANUAL_ON        (0x01)                      // 0x3406 bit0：手动 AWB
#define OV5640_TEST_PATTERN_ON      (0x80)                      // 0x503D bit7：彩条测试图案
#define OV5640_GAIN_ONE_X           (0x010)                     // 增益寄存器 1 倍增益编码（单位 1/16 倍）
#define OV5640_GAIN_MAX_X           (0x3F0)                     // 增益寄存器上限（约 63 倍，数据手册最大 64x）
#define OV5640_GAIN_CEILING_MAX     (0x0F8)                     // 自动增益上限寄存器最大值（15.5 倍）

//--------------------------------------------------------- 图像参数编号（供 CAM_SetImageParameter 使用）
#define OV5640_MIRROR               (0)                         // 水平镜像
#define OV5640_FLIP                 (1)                         // 垂直翻转
#define OV5640_BRIGHTNESS           (2)                         // 亮度
#define OV5640_CONTRAST             (3)                         // 对比度
#define OV5640_COLOR_SATURATION     (4)                         // 饱和度
#define OV5640_SHARPNESS            (5)                         // 锐度
#define OV5640_SPECIAL_EFFECT       (6)                         // 特效
#define OV5640_PARAM_RANGE          (6)                         // 参数等级上限

/*********************************************************************************************************************
*                                              驱动错误码
*
*  初始化或运行期配置失效时记录"失败在哪一步"，用 CAM_GetErrorCode() 取出，
*  配合 CAM_GetErrorString() 可直接打印到屏幕/串口，方便定位问题。
*********************************************************************************************************************/

typedef enum
{
    CAM_ERR_NONE            = 0,    // 无错误
    CAM_ERR_DCMI_INIT       = 1,    // DCMI / DMA 初始化失败
    CAM_ERR_XCLK_INIT       = 2,    // XCLK(MCO1) 配置失败（时钟源起不来）
    CAM_ERR_XCLK_CFGR       = 13,   // RCC_CFGR 里 MCO1 的源/分频位没写进去
    CAM_ERR_XCLK_PIN        = 14,   // PA8 没有被配成 AF0(MCO1) 复用
    CAM_ERR_SCCB_IDLE       = 3,    // 释放 SCCB 空闲电平失败（SIO_C/SIO_D 被外部拉死，查短路）
    CAM_ERR_NO_ACK          = 4,    // SCCB 器件无应答（最常见：没接 4.7k 上拉 / 接线错 / 摄像头没供电）
    CAM_ERR_RESET_WRITE     = 5,    // 软复位寄存器(0x3008=0x82)写失败
    CAM_ERR_BASE_TABLE      = 6,    // 基础寄存器表写入失败
    CAM_ERR_GAMMA_TABLE     = 7,    // 伽马表写入失败
    CAM_ERR_CONFIG_TABLE    = 8,    // 附加配置表写入失败
    CAM_ERR_FRAMERATE       = 9,    // 帧率配置失败
    CAM_ERR_APPLY_CONFIG    = 10,   // 曝光/增益/白平衡/画质配置失败
    CAM_ERR_ID_READ         = 15,   // 地址应答，但产品 ID 读取失败
    CAM_ERR_ID_MISMATCH     = 16,   // 产品 ID 不为 OV5640 的 0x5640
    CAM_ERR_EXPOSURE        = 17,   // 固定曝光默认值配置失败
    CAM_ERR_SET_SIZE        = 11,   // 采集窗口设置失败
} cam_error_enum;

/*********************************************************************************************************************
*                                              函数声明
*********************************************************************************************************************/

//================================================声明 OV5640 常用函数（逐飞风格）=====================================
uint8           ov5640_init               (void);              // 应用默认宏初始化；0成功，1失败；详细错误见CAM_GetErrorCode
uint8           ov5640_set_exposure_lines (uint16 lines);       // 手动模式按行调曝光，超过帧预算限幅；0成功，1失败
uint16          ov5640_get_exposure_lines (void);               // 最近成功配置的实际行数；未初始化/自动曝光返回0
uint8           ov5640_set_exposure_time  (uint32 exposure_us); // 初始化后手动模式调用；us>0，超长限幅；0成功，1失败
uint32          ov5640_get_exposure_time  (void);              // 最近成功配置按行数换算的us；未配置/自动模式返回0，非硬件测量
uint8           ov5640_set_fps            (uint16 fps);        // 初始化后设置传感器15/20/30/50/60FPS；行模式保持行数/us模式保持时间；0成功，1失败
// 示例：if (0 == ov5640_init()) { ov5640_set_exposure_lines(600); }
//================================================声明 OV5640 常用函数（逐飞风格）=====================================

status_enum     CAM_Init            (void);                                     // 兼容接口，配置与ov5640_init一致，保留详细status_enum
status_enum     CAM_DeInit          (void);                                     // 关闭摄像头（初始化失败重试前调用）
uint16          CAM_GetSensorId     (void);                                     // 最近一次完整读回的产品 ID（0x5640）
status_enum     CAM_CheckDevice     (void);                                     // 检测摄像头是否在线

status_enum     CAM_SetImageSize    (uint16 width, uint16 height);              // 设置采集窗口大小（不能超过 CAM_SENSOR_*）
status_enum     CAM_SetFrameRate    (uint8 framerate);                          // 设置帧率档（CAM_FPS_LOW / MID / HIGH / EXPERIMENT_50 / 20 / 60）

cam_error_enum  CAM_GetErrorCode    (void);                                     // 读取初始化或运行期配置失效的错误码
void            CAM_ClearError      (void);                                     // 清除错误码
const char *    CAM_GetErrorString  (cam_error_enum err);                       // 错误码转简短英文说明（可直接上屏）
const char *    CAM_GetErrorHint    (cam_error_enum err);                       // 错误码对应的排查建议

status_enum     CAM_SetImageParameter(uint8 param, uint8 value);                // 设置图像参数（镜像/翻转/亮度/对比度/饱和度/锐度/特效）
status_enum     CAM_SetMirror       (uint8 enable);                             // 设置水平镜像
status_enum     CAM_SetFlip         (uint8 enable);                             // 设置垂直翻转
status_enum     CAM_SetAutoExposure (uint8 enable);                             // 开关自动曝光（含 AGC）
status_enum     CAM_SetExposure     (uint8 value);                              // 旧接口，映射为手动曝光行数（value x 4 行），自动模式返回STATUS_PARAM；新代码用上方us函数
status_enum     CAM_SetGain         (uint8 value);                              // 设置增益值 / 自动增益上限档位
status_enum     CAM_SetAutoWhiteBalance(uint8 enable);                          // 开关自动白平衡
status_enum     CAM_SetWhiteBalanceGain(uint8 red, uint8 green, uint8 blue);    // 设置手动白平衡三通道增益
status_enum     CAM_SetColorBar     (uint8 enable);                             // 打开/关闭测试彩条

status_enum     CAM_WriteReg        (uint16 reg_addr, uint8 data);              // 写单个寄存器（16 位寄存器地址）
status_enum     CAM_ReadReg         (uint16 reg_addr, uint8 *data);             // 读单个寄存器（16 位寄存器地址）

// 取图：默认输出逐行连续 Gray8，索引 buffer[y * width + x]，0黑/255白。
// buffer 大小必须 >= CAM_GetBufferSize()；总线原始数据由内部 DMA 工作区保存。
status_enum     CAM_CaptureFrame    (uint8 *buffer, uint32 buffer_size, uint32 timeout_ms);
#if !CAM_ENABLE_STREAM && (CAM_OUTPUT_FORMAT == CAM_FORMAT_GRAY8)
/* Begin arms raw DMA; End validates/stops it, then converts to caller-owned Gray8.
 * End(timeout=0) may leave a pending DMA; retry End or call Camera_DcmiStop.
 * Finish or stop before changing sensor settings, blocking capture or raw UART. */
status_enum CAM_BeginGrayFrame(void);
/* Success leaves the NEXT raw DMA running in a separate buffer. Stop before
 * UART/configuration. Caller Gray8 is stable; only one foreground consumer. */
status_enum CAM_EndGrayFrameAhead(uint8 *gray, uint32 size, uint32 timeout_ms, uint32 *convert_cycles);
status_enum CAM_EndGrayFrame(uint8 *gray, uint32 size, uint32 timeout_ms, uint32 *convert_cycles);

// 诊断：同一次单帧采集返回Gray8及内部原始总线数据，不额外分配帧缓存。
// 成功时DCMI/DMA已停；raw只读，直到下一次采集、初始化或释放前有效。
// raw和raw_bytes必须非空；失败时清零返回视图，禁止发布残帧。
status_enum CAM_CaptureFrameWithRaw(uint8 *gray, uint32 gray_size, const uint8 **raw,
                                    uint32 *raw_bytes, uint32 timeout_ms);
// Diagnostic only: expose the stopped DMA buffer, even after a rejected capture.
// Caller must check the current failure snapshot. Never display it as a valid frame.
status_enum CAM_GetStoppedRawForDiagnostics(const uint8 **raw, uint32 *raw_bytes);
#endif
// 连续模式：返回下一张稳定Gray8，采集在函数返回/LCD显示期间继续；失败不覆盖buffer。
// 修改寄存器或重新初始化前自动停流，下一次取帧重新启动；CAM_DeInit()可显式释放DMA。
uint32          CAM_GetDroppedFrames(void);                    // 已跳过的完整帧，未把重复画面算新帧

// 读取当前采集窗口大小与所需缓冲区字节数
void            CAM_GetImageSize    (uint16 *width, uint16 *height);
uint32          CAM_GetBufferSize   (void);

#endif /* CAM_SENSOR == CAM_SENSOR_OV5640 */

#endif /* _OV5640_H_ */
