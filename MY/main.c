/* 主循环收串口命令、取图和找线；TIM7 中断独立更新两轮 PWM。 */
#include "delay.h"
#include "debug_uart.h"
#include "cam_select.h"
#include "ov5640.h"
#if CAM_SENSOR != CAM_SENSOR_OV5640
#error Select OV5640 for this target.
#endif
#include "board_port.h"
#include "board_config.h"
#include "bmi160.h"
#include "vision.h"
#include "lcd_camera_page.h"
#include <stdio.h>
#include "stm32f4xx.h"
#if CAM_ENABLE_STREAM
#error This example uses snapshot capture; set CAM_ENABLE_STREAM to 0.
#endif

static uint8_t gray[VISION_W * VISION_H];
static VisionContext vision;
/* Non-intrusive diagnostic counters for the SWD monitor. */
volatile uint32_t tune_stats[14];

/* 依次与 VisionConfig 的字段对应：
   white_line：0 黑线，1 白线，蓝底白胶带用 1。
   threshold：灰度级 0～255，取实拍胶带与底面灰度的中间值；白线模式下越大筛得越严。
   min_width、max_width：px，满足 1 ≤ 最小宽度 ≤ 最大宽度 ≤ 159；最小值增大会漏细线，最大值增大会接纳宽线。
   max_step：px，初试 20～36，每次约 4；越大越容易跟上偏移，也越容易跳到旁边的线。
   reference_x：px，0～159，车辆摆正后标定；值增大时，同一条线的计算横偏减小。 */
static const VisionConfig config = {1, 70, 5, 42, 56, 75.17f};

/* 自动启动：连续 AUTO_START_FRAMES 帧有效且置信度达标的识别结果后发车一次。
   设为 0 则只认串口 's' 启动；无论哪种方式，'x' 停车或发生故障后不会自动重启。 */
#define AUTO_START_ON_LINE      1
#define AUTO_START_FRAMES       2U
#define AUTO_START_CONFIDENCE   0.60f

/* LCD 摄像头参数页：1=启用（Lib/lcd 的 CameraPage），0=不初始化屏幕、不占用前台时间。 */
#define CAM_PAGE_ENABLE         1

/* 读数为毫度每秒。建议保留 32 个静止样本和 ±3000 mdps 门槛。
   样本数变大会延长校准；静止门槛变宽会把较大幅度晃动也当作零偏样本。 */
static uint8_t imu_ok, imu_samples;
static int32 imu_sum, imu_bias, imu_rate_mdps;

static void poll_imu(uint32_t now, CarMode mode)
{
    int32 acceleration[3], gyro[3], raw;
    if (!imu_ok || !BMI160_IsDataReady() || BMI160_ReadAll(acceleration, gyro) != STATUS_OK) return;
    raw = gyro[BOARD_GYRO_AXIS];
    if (imu_samples < 32U) {
        if (mode == CAR_RUNNING || raw < -3000 || raw > 3000) {
            imu_samples = 0;
            imu_sum = 0;
            return;
        }
        imu_sum += raw;
        if (++imu_samples == 32U) imu_bias = imu_sum / 32;
    }
    imu_rate_mdps = (raw - imu_bias) * BOARD_GYRO_SIGN;
    if (BOARD_GYRO_HOLD && imu_samples == 32U)
        Board_SubmitGyro(imu_rate_mdps * 0.000017453293f, now);
}

static const char *fault_name(CarFault fault)
{
    switch (fault) {
    case FAULT_FRAME_TIMEOUT: return "FRAME_TIMEOUT";
    case FAULT_LINE_LOST: return "LINE_LOST";
    case FAULT_CROSS_TIMEOUT: return "CROSS_TIMEOUT";
    case FAULT_ENCODER_LEFT: return "ENCODER_LEFT";
    case FAULT_ENCODER_RIGHT: return "ENCODER_RIGHT";
    default: return "NONE";
    }
}

int main(void)
{
    uint8_t ch;
    uint32_t seq = 0, capture_start, now, last_log = 0, capture_failures = 0;
    uint32_t last_page = 0, last_frame_ms = 0;
    uint16_t width, height;
    uint8_t autostart_done = 0U, start_hits = 0U, have_frame = 0U;
    VisionResult result = {0};
    BoardStatus status;
#if CAM_PAGE_ENABLE
    CameraPageStatus page;
    int last_bar = 0, bar_kind;
    uint32_t last_bar_refresh = 0U;
    char lcd_line1[32], lcd_line2[32];
#endif
    CarFault reported_fault = FAULT_NONE;
    status_enum capture_status;
    cam_error_enum cam_err;
    const char *cam_err_str;
    char log_line[220];
    int log_len;
    uint32_t reset_flags = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;
    /* Power-on only. Suppress auto-start after debug or watchdog reset. */
    autostart_done = (uint8_t)((reset_flags & 0xF8000000UL) != RCC_CSR_PORRSTF);
    tune_stats[12] = reset_flags;
    tune_stats[13] = autostart_done;
    Delay_Init(); Delay_us_Init();
    DebugUart_Init();
#if CAM_PAGE_ENABLE
    /* LCD 放在摄像头初始化之前：即使 CAM_Init 失败或分辨率不对，也能把原因显示在 1.54 寸屏上。
       Type-C 旁的 FPC 排线屏使用 SPI3：CLK=PB3，DIO=PB5，CS=PA15，DC=PD13，背光=PD12。 */
    CameraPage_Init();
#if LCD_SPI_3WIRE
    #define LCD_BOOT_TEXT "LCD: SPI3 3WIRE 240x240"
#else
    #define LCD_BOOT_TEXT "LCD: SPI3 FPC 240x240"
#endif
    CameraPage_BootScreen("CAMERA MONITOR", LCD_BOOT_TEXT, "CAM: INITIALIZING...", 0, 0,
                          LCD_CYAN, LCD_YELLOW);
#endif
    Board_Init(); Vision_Init(&vision);
    imu_ok = (uint8_t)(BMI160_Init() == STATUS_OK);
    DebugUart_WriteStartup(imu_ok ? "BMI160 OK; keep car still for gyro zero\r\n" : "BMI160 INIT FAILED; visual control only\r\n");
    if (CAM_Init() != STATUS_OK) {
        cam_err = CAM_GetErrorCode();
        cam_err_str = CAM_GetErrorString(cam_err);
        log_len = snprintf(log_line, sizeof(log_line), "CAM INIT FAILED err=%d %s\r\n",
                           (int)cam_err, cam_err_str);
        if (log_len > 0 && (unsigned)log_len < sizeof(log_line))
            DebugUart_Write(log_line, (uint32_t)log_len);
        else
            DebugUart_WriteStartup("CAM INIT FAILED\r\n");
#if CAM_PAGE_ENABLE
        snprintf(lcd_line1, sizeof(lcd_line1), "ERR CODE %d", (int)cam_err);
        snprintf(lcd_line2, sizeof(lcd_line2), "%s", (cam_err_str != 0) ? cam_err_str : "UNKNOWN ERROR");
        CameraPage_BootScreen("CAMERA INIT FAILED", lcd_line1, lcd_line2,
                              "CHECK CAMERA / WIRES", "SYSTEM HALTED", LCD_RED, LCD_RED);
#endif
        Board_Stop();
        for (;;) { }
    }
    CAM_GetImageSize(&width, &height);
    if (width != VISION_W || height != VISION_H ||
        CAM_GetBufferSize() != sizeof(gray)) {
        DebugUart_WriteStartup("SELECT 160x120 GRAY8\r\n");
#if CAM_PAGE_ENABLE
        snprintf(lcd_line1, sizeof(lcd_line1), "GOT %ux%u GRAY8", (unsigned)width, (unsigned)height);
        snprintf(lcd_line2, sizeof(lcd_line2), "BUF %lu NEED %u",
                 (unsigned long)CAM_GetBufferSize(), (unsigned)sizeof(gray));
        CameraPage_BootScreen("CAMERA SIZE FAILED", lcd_line1, lcd_line2,
                              "SELECT 160x120 GRAY8", "SYSTEM HALTED", LCD_RED, LCD_YELLOW);
#endif
        Board_Stop();
        for (;;) { }
    }
    DebugUart_WriteStartup("CAM INIT OK; waiting for first frame\r\n");
#if CAM_PAGE_ENABLE
    snprintf(lcd_line1, sizeof(lcd_line1), "SIZE %ux%u GRAY8", (unsigned)width, (unsigned)height);
    snprintf(lcd_line2, sizeof(lcd_line2), "BUF %lu BYTES", (unsigned long)CAM_GetBufferSize());
    CameraPage_BootScreen("CAMERA INIT OK", lcd_line1, lcd_line2,
                          "WAIT FIRST FRAME...", 0, LCD_GREEN, LCD_GREEN);
    DebugUart_WriteStartup("LCD CAMERA MONITOR READY\r\n");
#endif
    for (;;) {
        while (DebugUart_Read(&ch)) {
            if (ch == 's') {
                if (Board_Start()) { autostart_done = 1U; DebugUart_Write("RUN\r\n", 5); }
                else DebugUart_Write("WAIT LINE\r\n", 11);
            }
            if (ch == 'x') { autostart_done = 1U; Board_Stop(); }
        }
        /* 等待快照时 TIM7 继续控制。以取图开始时间估算帧龄，成功后才发布结果。 */
        capture_start = Board_Millis();
        capture_status = CAM_CaptureFrame(gray, sizeof(gray), 75U); /* 单次取帧上限 ms，先用 75；增大减轻等待不足，但会推迟前台处理串口。 */
        if (capture_status == STATUS_OK) {
            if (have_frame && capture_start - last_frame_ms > tune_stats[10])
                tune_stats[10] = capture_start - last_frame_ms;
            last_frame_ms = capture_start;
            have_frame = 1U;
            Vision_Process(&vision, &config, gray, ++seq, capture_start, &result);
            Board_SubmitVision(&result);
            if (seq == 1U) {
                static const char ready[] = "FIRST FRAME OK; s=start, x=stop\r\n";
                DebugUart_Write(ready, sizeof(ready) - 1U);
            }
            if (AUTO_START_ON_LINE && !autostart_done && capture_start >= 3000U) {
                if (result.valid && result.confidence >= AUTO_START_CONFIDENCE) {
                    if (start_hits < AUTO_START_FRAMES) ++start_hits;
                    if (start_hits >= AUTO_START_FRAMES) {
                        if (Board_Start()) { autostart_done = 1U; DebugUart_Write("AUTO RUN\r\n", 10); }
                    }
                } else start_hits = 0U;
            }
        } else { ++capture_failures; start_hits = 0U; }
        now = Board_Millis();
        Board_GetStatus(&status);
        poll_imu(now, status.mode);
        tune_stats[0] = now;
        tune_stats[1] = seq;
        tune_stats[2] = capture_failures;
        tune_stats[3] = result.valid_rows;
        tune_stats[4] = (uint32_t)(int32_t)(result.error_x * 8000.0f);
        tune_stats[5] = (uint32_t)(int32_t)(result.heading * 1000.0f);
        tune_stats[6] = status.mode;
        tune_stats[7] = status.fault;
        tune_stats[8] = (uint32_t)(int32_t)(status.duty_l * 1000);
        tune_stats[9] = (uint32_t)(int32_t)(status.duty_r * 1000);
        if (have_frame && now - last_frame_ms > tune_stats[10]) tune_stats[10] = now - last_frame_ms;
        tune_stats[11] = imu_samples;
        tune_stats[13] = autostart_done;

        if (now - last_log >= 500U || status.fault != reported_fault) { /* 日志周期 ms，建议 500 起步；减小会增加串口负担。 */
            log_len = snprintf(log_line, sizeof(log_line),
                "f=%lu fail=%lu rows=%u err=%d head=%d conf=%u mode=%u fault=%s "
                "sl=%d sr=%d dl=%d dr=%d gyro=%ld cal=%u hold=%u cr=%u%u%d\r\n",
                (unsigned long)seq, (unsigned long)capture_failures, (unsigned)result.valid_rows,
                (int)(result.error_x * 100.0f), (int)(result.heading * 100.0f),
                (unsigned)(result.confidence * 100.0f),
                (unsigned)status.mode, fault_name(status.fault),
                (int)(status.speed_l * 1000.0f), (int)(status.speed_r * 1000.0f),
                (int)(status.duty_l * 1000.0f), (int)(status.duty_r * 1000.0f),
                (long)imu_rate_mdps, (unsigned)(imu_samples == 32U), (unsigned)BOARD_GYRO_HOLD,
                (unsigned)result.corner_candidate, (unsigned)result.cross_candidate,
                (int)result.sharp_turn);
            if (log_len > 0 && (unsigned)log_len < sizeof(log_line) &&
                DebugUart_Write(log_line, (uint32_t)log_len)) {
                last_log = now;
                reported_fault = status.fault;
            }
        }
#if CAM_PAGE_ENABLE
        /* 横线初次出现或类型改变时提前显示，限制额外刷新频率。 */
        bar_kind = result.cross_candidate ? 2 : result.sharp_turn;
        if (capture_status == STATUS_OK &&
            (now - last_page >= CAM_PAGE_PERIOD_MS ||
             (bar_kind && bar_kind != last_bar &&
              (last_bar_refresh == 0U || now - last_bar_refresh >= 150U)))) {
            if (bar_kind) last_bar_refresh = now;
            page.sequence = seq;
            page.capture_failures = capture_failures;
            page.frame_age_ms = have_frame ? (now - last_frame_ms) : 0U;
            page.mode = (uint8_t)status.mode;
            page.fault = fault_name(status.fault);
            page.gyro_cal = (uint8_t)(imu_samples == 32U);
            page.target_l = status.target_l;
            page.target_r = status.target_r;
            page.speed_l = status.speed_l;
            page.speed_r = status.speed_r;
            page.duty_l = status.duty_l;
            page.duty_r = status.duty_r;
            CameraPage_Update(now, gray, &vision, &config, &result, &page);
            last_page = now;
        }
        if (capture_status == STATUS_OK) last_bar = bar_kind;
#endif
    }
}
