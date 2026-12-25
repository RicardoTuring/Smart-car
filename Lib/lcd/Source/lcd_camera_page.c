#include "lcd_camera_page.h"
#include <stdio.h>
#include <string.h>

#define PAGE_CHARS              30U
#define PAGE_LINE_H             16U

static uint16_t s_fps;
static uint32_t s_last_seq;
static uint32_t s_last_fps_ms;
static uint8_t  s_fps_inited;
static uint32_t s_drawn_seq;
static uint8_t  s_drawn;

/* 30 字符定宽输出：不足补空格，覆盖上次的长文本残影 */
static void page_fill_line(uint16_t y, const char *text, uint32_t color)
{
    char buf[PAGE_CHARS + 1U];
    uint32_t i = 0U;
    while (i < PAGE_CHARS && text[i] != '\0') { buf[i] = text[i]; ++i; }
    while (i < PAGE_CHARS) { buf[i++] = ' '; }
    buf[PAGE_CHARS] = '\0';
    LCD_SetColor(color);
    LCD_SetBackColor(LCD_BLACK);
    LCD_DisplayString(0U, y, buf);
}

void CameraPage_Init(void)
{
    SPI_LCD_Init();                 /* 需要 Delay_Init() 已执行；内部会清屏并开背光 */
    LCD_SetDirection(Direction_V);  /* 240x240 竖屏，坐标 0..239 */
    LCD_SetBackColor(LCD_BLACK);
    LCD_SetColor(LCD_WHITE);
    LCD_SetAsciiFont(&ASCII_Font16);
    LCD_Clear();
    s_fps = 0U;
    s_last_seq = 0U;
    s_last_fps_ms = 0U;
    s_fps_inited = 0U;
    s_drawn_seq = 0U;
    s_drawn = 0U;
}

void CameraPage_Update(uint32_t now_ms, const uint8_t *gray,
                       const VisionContext *ctx,
                       const VisionConfig *cfg, const VisionResult *res,
                       const CameraPageStatus *st)
{
    char line[64];
    uint32_t i, total;
    uint16_t vmin = 255U, vmax = 0U;
    uint32_t vsum = 0U, vmean = 0U;
    int err_px, head_deg, ref_x, sl, sr, dl, dr;
    int has_fault;
    const char *fault;
    const char *mode_name;
    uint32_t value_color;
    uint16_t row, sx, sy;

    if (cfg == 0 || res == 0 || st == 0) return;
    /* 保持运行期间实时刷新灰度预览与识别参数，方便现场观察十字/弯道识别状态。 */


    /* FPS：按两次刷新之间成功处理的帧数估计，再一阶平滑 */
    if (!s_fps_inited) {
        s_fps_inited = 1U;
        s_last_seq = st->sequence;
        s_last_fps_ms = now_ms;
    } else if (st->sequence != s_last_seq) {
        uint32_t dt = now_ms - s_last_fps_ms;
        if (dt > 0U) {
            uint32_t f = ((st->sequence - s_last_seq) * 1000U) / dt;
            if (f > 999U) f = 999U;
            s_fps = (uint16_t)((s_fps == 0U) ? f : (((uint32_t)s_fps * 3U + f + 2U) / 4U));
            s_last_seq = st->sequence;
            s_last_fps_ms = now_ms;
        }
    }

    /* 灰度统计：调 threshold 时看胶带与底面的灰度区间 */
    if (gray != 0) {
        total = (uint32_t)VISION_W * (uint32_t)VISION_H;
        for (i = 0U; i < total; ++i) {
            uint8_t v = gray[i];
            if (v < vmin) vmin = v;
            if (v > vmax) vmax = v;
            vsum += v;
        }
        vmean = vsum / total;
    }

#if CAM_PAGE_SHOW_IMAGE
    if (gray != 0 && (st->sequence != s_drawn_seq || !s_drawn)) {
        LCD_DisplayGray8((uint16_t)CAM_PAGE_IMG_X, (uint16_t)CAM_PAGE_IMG_Y,
                                (uint16_t)VISION_W, (uint16_t)VISION_H, gray);
#if CAM_PAGE_DRAW_CENTERS
        if (ctx != 0) {
            LCD_SetColor(LCD_RED);  /* 注意：LCD_DrawPoint 实际使用 LCD.Color，而不是它的 color 参数 */
            for (row = 0U; row < (uint16_t)VISION_ROWS; ++row) {
                if (ctx->center[row] < 0) continue;
                if (CAM_PAGE_IMAGE_ROT == LCD_ROT_180) {
                    sx = (uint16_t)(CAM_PAGE_IMG_X + (VISION_W - 1 - ctx->center[row]));
                    sy = (uint16_t)(CAM_PAGE_IMG_Y + (VISION_H - 1 - (110 - (int)row * 4)));
                } else {
                    sx = (uint16_t)(CAM_PAGE_IMG_X + ctx->center[row]);
                    sy = (uint16_t)(CAM_PAGE_IMG_Y + (110 - (int)row * 4));
                }
                LCD_DrawPoint(sx, sy, LCD_RED);
                LCD_DrawPoint((uint16_t)(sx + 1U), sy, LCD_RED);
                LCD_DrawPoint(sx, (uint16_t)(sy + 1U), LCD_RED);
                LCD_DrawPoint((uint16_t)(sx + 1U), (uint16_t)(sy + 1U), LCD_RED);
            }
        }
#endif
        /* 每隔 3 px 采一列，蓝色小块沿实测中心相接，边缘裁剪到预览区。 */
        if (ctx != 0 && (res->sharp_turn || res->cross_candidate)) {
            int x, px, py;
            LCD_SetColor(LCD_BLUE);
            for (x = 0; x < VISION_W; ++x) {
                if (!ctx->bar_y[x]) continue;
                px = x;
                py = ctx->bar_y[x];
                if (CAM_PAGE_IMAGE_ROT == LCD_ROT_180) {
                    px = VISION_W - 1 - px;
                    py = VISION_H - 1 - py;
                }
                LCD_FillRect((uint16_t)(CAM_PAGE_IMG_X + (px ? px - 1 : 0)),
                             (uint16_t)(CAM_PAGE_IMG_Y + py - 1),
                             (uint16_t)((px == 0 || px == VISION_W - 1) ? 2 : 3), 3U);
            }
        }
        s_drawn_seq = st->sequence;
        s_drawn = 1U;
    }
#else
    (void)ctx;
#endif

    /* 第 0 行：灰度统计 + 帧率 */
    snprintf(line, sizeof(line), "MEAN %u MIN %u MAX %u FPS %u",
             (unsigned)vmean, (unsigned)vmin, (unsigned)vmax, (unsigned)s_fps);
    page_fill_line(0U, line, LCD_CYAN);

    /* 识别结果：无效时变黄，方便一眼看出丢线 */
    err_px = (int)(res->error_x * ((float)VISION_W * 0.5f));
    head_deg = (int)(res->heading * 57.29578f);
    value_color = res->valid ? LCD_WHITE : LCD_YELLOW;

    snprintf(line, sizeof(line), "ROWS %u/%u CONF %u%% ERR %+dpx",
             (unsigned)res->valid_rows, (unsigned)VISION_ROWS,
             (unsigned)(res->confidence * 100.0f), err_px);
    page_fill_line(142U, line, value_color);

    snprintf(line, sizeof(line), "HEAD %+ddeg CRN %u X %u SHRP %d",
             head_deg, (unsigned)res->corner_candidate, (unsigned)res->cross_candidate,
             (int)res->sharp_turn);
    page_fill_line((uint16_t)(142U + PAGE_LINE_H), line, value_color);

    /* 车辆状态：有故障变红，正常为绿 */
    switch (st->mode) {
    case 0U: mode_name = "READY"; break;
    case 1U: mode_name = "RUN";   break;
    case 2U: mode_name = "STOP";  break;
    case 3U: mode_name = "FAULT"; break;
    default: mode_name = "?";     break;
    }
    fault = (st->fault != 0) ? st->fault : "NONE";
    has_fault = (strcmp(fault, "NONE") != 0);
    snprintf(line, sizeof(line), "MODE %s FAULT %s", mode_name, fault);
    page_fill_line((uint16_t)(142U + PAGE_LINE_H * 2U), line, has_fault ? LCD_RED : LCD_GREEN);

    /* 轮速 mm/s 与占空比 x1000 */
    sl = (int)(st->speed_l * 1000.0f);
    sr = (int)(st->speed_r * 1000.0f);
    dl = (int)(st->duty_l * 1000.0f);
    dr = (int)(st->duty_r * 1000.0f);
    snprintf(line, sizeof(line), "SPD %d/%d DUTY %d/%d", sl, sr, dl, dr);
    page_fill_line((uint16_t)(142U + PAGE_LINE_H * 3U), line, LCD_WHITE);

    /* 视觉配置：THR=阈值 WL=白线(1)/黑线(0) W=最小-最大宽度 STEP=最大行间跳变 REF=参考中心 */
    ref_x = (int)(cfg->reference_x + 0.5f);
    if (st->mode == 1U) {
        /* 与上一行 SPD 同一控制周期快照，顺序均为左/右。 */
        snprintf(line, sizeof(line), "TARGET %d/%d mm/s",
                 (int)(st->target_l * 1000.0f), (int)(st->target_r * 1000.0f));
    } else {
        snprintf(line, sizeof(line), "THR%u WL%u W%u-%u STEP%u REF%d",
                 (unsigned)cfg->threshold, (unsigned)cfg->white_line,
                 (unsigned)cfg->min_width, (unsigned)cfg->max_width,
                 (unsigned)cfg->max_step, ref_x);
    }
    page_fill_line((uint16_t)(142U + PAGE_LINE_H * 4U), line, LIGHT_GREY);

    /* 帧计数、失败计数、帧龄、陀螺校准：帧龄超过 120ms 变黄 */
    snprintf(line, sizeof(line), "F %lu FAIL %lu AGE %lums CAL %u",
             (unsigned long)st->sequence, (unsigned long)st->capture_failures,
             (unsigned long)st->frame_age_ms, (unsigned)st->gyro_cal);
    page_fill_line((uint16_t)(142U + PAGE_LINE_H * 5U), line,
                   (st->frame_age_ms > 120U) ? LCD_YELLOW : LCD_WHITE);
}

/* 启动/故障状态页：清屏 -> 标题（12x24）-> 最多 4 行正文（8x16）。
 * 只使用 ASCII 字符；核心板“插线 SPI-LCD”为 3 线 9 位模式时同样走这套 LCD 接口。 */
void CameraPage_BootScreen(const char *head,
                           const char *l1, const char *l2,
                           const char *l3, const char *l4,
                           uint32_t head_color, uint32_t body_color)
{
    const char *body[4];
    char buf[32];
    uint32_t i, n;
    uint16_t y = 84U;

    body[0] = l1; body[1] = l2; body[2] = l3; body[3] = l4;

    LCD_SetBackColor(LCD_BLACK);
    LCD_Clear();

    if (head == 0) head = "CAMERA MONITOR";
    n = 0U;
    while (n < 19U && head[n] != '\0') { buf[n] = head[n]; ++n; }
    buf[n] = '\0';
    LCD_SetAsciiFont(&ASCII_Font16);
    LCD_SetColor(head_color);
    LCD_DisplayString(4U, 24U, buf);

    LCD_SetAsciiFont(&ASCII_Font16);
    LCD_SetColor(body_color);
    for (i = 0U; i < 4U; ++i) {
        if (body[i] == 0) continue;
        page_fill_line(y, body[i], body_color);
        y = (uint16_t)(y + 26U);
    }

    LCD_SetAsciiFont(&ASCII_Font16);
    LCD_SetColor(LCD_WHITE);
}
