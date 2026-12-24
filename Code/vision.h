#ifndef CAR_VISION_H_INCLUDED
#define CAR_VISION_H_INCLUDED
#include <stdint.h>
#define VISION_W 160
#define VISION_H 120
#define VISION_ROWS 21
#define VISION_COLS 40
#define VISION_RIGHT_ANGLE_TOL 25.0f /* 度，允许夹角 65～115 度。 */
#define VISION_STEM_MIN_POINTS 3 /* 来路红点至少 3 个才能拟合方向。 */
#define VISION_ANGLE_MEMORY_MS 150U /* ms，仅在同向横线仍可见、红点不足时复用直角判定。 */
#define VISION_COL_X(i) (2 + 4 * (i))
#define VISION_TURN_START_Y 50 /* px，黄点平均纵坐标达到此值才启动直角转向。增大晚转，减小早转。 */
typedef struct {
    uint8_t white_line;
    uint8_t threshold;
    uint8_t min_width;
    uint8_t max_width;
    uint8_t max_step;
    float reference_x;
} VisionConfig;
typedef struct {
    uint32_t sequence, capture_ms;
    float error_x;       /* 归一化横向偏差，胶带在画面右侧为正。 */
    float heading;       /* 近端到远端的方向角，向画面右侧为正，单位为弧度。 */
    float confidence;
    int8_t sharp_turn;   /* +1 右转，-1 左转，0 未到转弯点或无单侧横线。 */
    uint8_t valid, cross_candidate, corner_candidate, valid_rows;
} VisionResult;
typedef struct {
    float last_near_x;
    uint8_t have_previous;
    int16_t center[VISION_ROWS]; /* -1 表示该行没有找到有效窄线。 */
    int16_t lateral_y[VISION_COLS]; /* 逐列横线中心，-1 不显示 */
    int16_t mean_y; /* 屏幕黄点平均纵坐标，-1 无黄点 */
    int16_t angle_deg; /* 画面中来路与出口的夹角，-1 表示无法拟合 */
    int16_t elbow_x, elbow_y;
    int8_t lateral_dir; /* -1 左、+1 右，0 无单侧横线 */
    uint32_t lateral_ms;
    int8_t angle_dir; /* 最近一次实测直角方向，0 表示无记忆 */
    uint32_t angle_ms;
} VisionContext;
void Vision_Init(VisionContext *v);
void Vision_Process(VisionContext *v, const VisionConfig *cfg,
                    const uint8_t *gray, uint32_t seq,
                    uint32_t capture_ms, VisionResult *result);
#endif
