#ifndef CAR_VISION_H_INCLUDED
#define CAR_VISION_H_INCLUDED
#include <stdint.h>
#define VISION_W 160
#define VISION_H 120
#define VISION_ROWS 21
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
    int8_t sharp_turn;   /* +1 右折，-1 左折，0 未识别到急折角。 */
    uint8_t valid, cross_candidate, corner_candidate, valid_rows;
} VisionResult;
typedef struct {
    float last_near_x;
    uint8_t have_previous;
    int16_t center[VISION_ROWS]; /* -1 表示该行没有找到有效窄线。 */
    uint8_t bar_y[VISION_W]; /* 竖扫确认的横线中心，0 表示该列无标记。 */
} VisionContext;
void Vision_Init(VisionContext *v);
void Vision_Process(VisionContext *v, const VisionConfig *cfg,
                    const uint8_t *gray, uint32_t seq,
                    uint32_t capture_ms, VisionResult *result);
#endif
