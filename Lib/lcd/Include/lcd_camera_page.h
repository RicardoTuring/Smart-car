#ifndef LCD_CAMERA_PAGE_H
#define LCD_CAMERA_PAGE_H

#include <stdint.h>
#include "vision.h"
#include "lcd_spi_154.h"

/* ===================== 可调项 ===================== */
#define CAM_PAGE_PERIOD_MS      500U        /* 运行期实时刷新周期 ms，减少刷屏对取帧速度的影响 */
#define CAM_PAGE_SHOW_IMAGE     1           /* 1=显示 160x120 灰度预览；0=只用文字（可缩短每次刷新耗时） */
#define CAM_PAGE_DRAW_CENTERS   1           /* 1=在预览图上叠加 21 行扫描中心（红点） */
#define CAM_PAGE_IMAGE_ROT      LCD_ROT_0   /* 只支持 LCD_ROT_0 / LCD_ROT_180（90/270 会改变占位尺寸） */

/* 布局（240x240，ASCII_Font16：8x16 像素/字符，每行 30 字符）：
 *   y=0        灰阶统计 + FPS
 *   y=18..137  160x120 灰度预览（x=40 居中）
 *   y=142..237 6 行参数文字（每 16 像素一行）
 */
#define CAM_PAGE_IMG_X          40U
#define CAM_PAGE_IMG_Y          18U

/* 每次刷新由 main 填写的车辆/相机状态 */
typedef struct
{
    uint32_t    sequence;          /* 已成功处理的视觉帧序号 */
    uint32_t    capture_failures;  /* 取帧失败累计 */
    uint32_t    frame_age_ms;      /* 最近一帧距现在的时长 ms */
    uint8_t     mode;              /* 0 READY / 1 RUN / 2 STOP / 3 FAULT */
    const char *fault;             /* 故障名，NULL 按 "NONE" 显示 */
    uint8_t     gyro_cal;          /* 1 = 陀螺零偏校准完成 */
    float       target_l, target_r; /* 左右目标 m/s */
    float       speed_l, speed_r;  /* 左右轮速 m/s */
    float       duty_l, duty_r;    /* 左右占空比 -1~1 */
} CameraPageStatus;

void CameraPage_Init(void);
void CameraPage_Update(uint32_t now_ms, const uint8_t *gray,
                       const VisionContext *ctx,
                       const VisionConfig *cfg, const VisionResult *res,
                       const CameraPageStatus *st);

/* 启动/故障状态页（主要用来监视摄像头初始化是否成功）：
 * 整屏清黑后显示 1 行标题 + 最多 4 行正文。
 *   head：标题，ASCII_Font16（12x24），最多显示 19 个字符；传 NULL 用 "CAMERA MONITOR"。
 *   l1..l4：正文，ASCII_Font16（8x16），每行最多 30 个字符；传 NULL 的行跳过。
 *   head_color / body_color：24 位 RGB888，用 LCD_ 颜色宏（如 LCD_GREEN / LCD_RED）。
 * 返回后字体会恢复为 ASCII_Font16，之后可直接接 CameraPage_Update。 */
void CameraPage_BootScreen(const char *head,
                           const char *l1, const char *l2,
                           const char *l3, const char *l4,
                           uint32_t head_color, uint32_t body_color);

#endif
