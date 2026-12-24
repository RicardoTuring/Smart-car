#include "vision.h"
#include <string.h>
#include <math.h>

/* Camera yaw on the centered blue track, median of six captured frames. */
#define STRAIGHT_HEADING_RAD (-0.03315f)
/* 调试快照：cross_rows, left_rows, right_rows, near_count, far_count, sharp_turn, auto_thr */
volatile int32_t vision_dbg[7];
static uint8_t s_thr_inited;
static float s_auto_thr;

/* 基于全图背景中位数 p50 与高分位对比度动态计算白线阈值（耗时极低、抗地板反光与阴影）。 */
static uint8_t compute_adaptive_threshold(const uint8_t *gray, const VisionConfig *c)
{
    uint16_t hist[64];
    uint32_t total = 0U, acc = 0U;
    int y, x, i, p50 = c->threshold, p98 = c->threshold;
    float offset, raw_thr;
    if (!c->white_line) return c->threshold;
    memset(hist, 0, sizeof(hist));
    for (y = 20; y < 116; y += 4) {
        const uint8_t *row_ptr = gray + y * VISION_W;
        for (x = 0; x < VISION_W; x += 4) {
            ++hist[row_ptr[x] >> 2];
            ++total;
        }
    }
    if (total == 0U) return c->threshold;
    for (i = 0; i < 64; ++i) {
        acc += hist[i];
        if (acc * 2U >= total) { p50 = (i << 2) + 2; break; }
    }
    acc = 0U;
    for (i = 0; i < 64; ++i) {
        acc += hist[i];
        if (acc * 100U >= total * 98U) { p98 = (i << 2) + 2; break; }
    }
    /* 基础偏移 +10；强对比/局部反光区自动抬高偏移（最高 +22）。 */
    offset = 10.0f;
    if (p98 - p50 > 20) {
        offset += (float)(p98 - p50 - 20) * 0.25f;
        if (offset > 22.0f) offset = 22.0f;
    }
    raw_thr = (float)p50 + offset;
    if (raw_thr < 50.0f) raw_thr = 50.0f;
    if (raw_thr > 150.0f) raw_thr = 150.0f;
    if (!s_thr_inited) {
        s_auto_thr = raw_thr;
        s_thr_inited = 1U;
    } else {
        s_auto_thr = s_auto_thr * 0.75f + raw_thr * 0.25f;
    }
    return (uint8_t)(s_auto_thr + 0.5f);
}

void Vision_Init(VisionContext *v)
{
    memset(v, 0, sizeof(*v));
    v->last_near_x = 79.5f;
}

static int is_line(uint8_t value, const VisionConfig *c)
{
    return c->white_line ? value >= c->threshold : value <= c->threshold;
}

/* 对称单侧横边检测：+1 右折横边，-1 左折横边，0 非单侧横边。 */
static int horizontal_branch(int begin, int end, float predicted)
{
    float left = predicted - (float)begin;
    float right = (float)end - predicted;
    if (left < -3.0f || right < -3.0f) return 0;
    if (right >= 20.0f && left <= 12.0f) return 1;
    if (left >= 20.0f && right <= 12.0f) return -1;
    return 0;
}

/* 对 y=18..90 全前瞻区间做完全对称的十字 / 左转 / 右转特征统计。 */
static void scan_turn_features(const uint8_t *gray, const VisionConfig *c,
                               float ref_x, int *cross_rows,
                               int *left_rows, int *right_rows)
{
    int y, x, begin, end, width, b;
    *cross_rows = 0;
    *left_rows = 0;
    *right_rows = 0;
    for (y = 90; y >= 18; y -= 4) {
        const uint8_t *row_ptr = gray + y * VISION_W;
        x = 0;
        while (x < VISION_W) {
            while (x < VISION_W && !is_line(row_ptr[x], c)) ++x;
            begin = x;
            while (x < VISION_W && is_line(row_ptr[x], c)) ++x;
            end = x - 1;
            width = x - begin;
            if (width <= c->max_width) continue;
            if (width > c->max_width + 10 &&
                (float)begin < ref_x - 15.0f &&
                (float)end > ref_x + 15.0f) {
                ++(*cross_rows);
            } else {
                b = horizontal_branch(begin, end, ref_x);
                if (b > 0) ++(*right_rows);
                else if (b < 0) ++(*left_rows);
            }
        }
    }
}

void Vision_Process(VisionContext *v, const VisionConfig *c,
                    const uint8_t *gray, uint32_t seq,
                    uint32_t capture_ms, VisionResult *r)
{
    int row, y, x, begin, end, width, best;
    int near_count, far_count, valid_count, first_row, last_row;
    int cross_rows, left_rows, right_rows;
    float predicted, center, score, best_score, ref_turn;
    float near_sum, far_sum, near_y, far_y;
    memset(r, 0, sizeof(*r));
    r->sequence = seq; r->capture_ms = capture_ms;
    if (!gray || c->min_width == 0 || c->max_width < c->min_width ||
        c->max_width >= VISION_W || c->max_step == 0) return;

    /* 使用固定阈值（由 main.c 的 config.threshold 指定）。 */
    vision_dbg[6] = (int32_t)c->threshold;

    predicted = v->have_previous ? v->last_near_x : c->reference_x;
    near_sum = far_sum = near_y = far_y = 0.0f;
    near_count = far_count = valid_count = 0;
    first_row = last_row = -1;

    /* 1. 主巡线扫描：从近到远（y=110..30，21 行）提取窄白线中心。 */
    for (row = 0; row < VISION_ROWS; ++row) {
        y = 110 - row * 4;
        best = -1; best_score = 1.0e9f;
        x = 0;
        while (x < VISION_W) {
            while (x < VISION_W && !is_line(gray[y * VISION_W + x], c)) ++x;
            begin = x;
            while (x < VISION_W && is_line(gray[y * VISION_W + x], c)) ++x;
            end = x - 1; width = x - begin;
            if (width < c->min_width || width > c->max_width) continue;
            center = (begin + end) * 0.5f;
            score = fabsf(center - predicted);
            if (score <= c->max_step && score < best_score) {
                best_score = score; best = (begin + end) / 2;
            }
        }
        v->center[row] = (int16_t)best;
        if (best < 0) continue;
        predicted = (float)best;
        if (first_row < 0) first_row = row;
        last_row = row; ++valid_count;
        if (row < 7) { near_sum += best; near_y += y; ++near_count; }
        if (row >= 14) { far_sum += best; far_y += y; ++far_count; }
    }

    r->valid_rows = (uint8_t)valid_count;
    r->confidence = valid_count / (float)VISION_ROWS;

    /* 2. 对称特征扫描：以近端实测中心（或标定中心）为基准统一检测十字 / 左转 / 右转。 */
    ref_turn = (near_count >= 2) ? (near_sum / (float)near_count) : c->reference_x;
    scan_turn_features(gray, c, ref_turn, &cross_rows, &left_rows, &right_rows);
    vision_dbg[0] = cross_rows;
    vision_dbg[1] = left_rows;
    vision_dbg[2] = right_rows;
    vision_dbg[3] = near_count;
    vision_dbg[4] = far_count;

    /* 3. 决策优先级：十字直行 > 正常巡线+对称左右急转 > 横边兜底 > 全图质心兜底。 */
    if (near_count >= 2 && far_count >= 2 && valid_count >= 8) {
        near_sum /= near_count; near_y /= near_count;
        far_sum /= far_count; far_y /= far_count;
        r->error_x = (near_sum - c->reference_x) / (VISION_W * 0.5f);
        r->heading = atan2f(far_sum - near_sum, near_y - far_y) - STRAIGHT_HEADING_RAD;
        r->valid = 1;
        v->last_near_x = near_sum; v->have_previous = 1;
        r->corner_candidate = (uint8_t)(fabsf(r->heading) > 0.35f);
        r->cross_candidate = (uint8_t)(cross_rows >= 2 && cross_rows <= 12 &&
                                      first_row < 7 && last_row >= 14);
        if (r->cross_candidate) {
            r->corner_candidate = 0;
            r->sharp_turn = 0;
        } else if (cross_rows == 0 && right_rows >= 2 && left_rows == 0) {
            r->corner_candidate = 1;
            r->sharp_turn = 1;
        } else if (cross_rows == 0 && left_rows >= 2 && right_rows == 0) {
            r->corner_candidate = 1;
            r->sharp_turn = -1;
        }
    } else if (near_count >= 2 && cross_rows >= 2 && cross_rows <= 14) {
        /* 远端扫描行被十字横线遮挡时仍识别为十字直行。 */
        near_sum /= near_count;
        r->error_x = (near_sum - c->reference_x) / (VISION_W * 0.5f);
        r->valid = 1;
        r->cross_candidate = 1;
        r->corner_candidate = 0;
        r->sharp_turn = 0;
        if (r->confidence < 0.60f) r->confidence = 0.60f;
        v->last_near_x = near_sum;
        v->have_previous = 1;
    } else if (near_count >= 1 && cross_rows == 0 && (right_rows >= 2 || left_rows >= 2)) {
        /* 对称左右急折角分支：哪个方向横边行更多就向哪个方向转。 */
        near_sum /= near_count;
        r->error_x = (near_sum - c->reference_x) / (VISION_W * 0.5f);
        r->valid = 1;
        r->corner_candidate = 1;
        if (right_rows > left_rows) r->sharp_turn = 1;
        else if (left_rows > right_rows) r->sharp_turn = -1;
        if (r->confidence < 0.60f) r->confidence = 0.60f;
        v->last_near_x = near_sum;
        v->have_previous = 1;
    } else {
        /* 对称全图白像素分布兜底（常规扫描与横边扫描均未命中时启用）。 */
        uint32_t w_total = 0U, w_left = 0U, w_right = 0U;
        uint32_t x_sum = 0U;
        int ry, rx;
        float ref = c->reference_x;
        for (ry = 24; ry < 116; ry += 2) {
            const uint8_t *line_ptr = gray + ry * VISION_W;
            for (rx = 0; rx < VISION_W; rx += 2) {
                if (is_line(line_ptr[rx], c)) {
                    ++w_total;
                    x_sum += (uint32_t)rx;
                    if ((float)rx < ref - 10.0f) ++w_left;
                    else if ((float)rx > ref + 10.0f) ++w_right;
                }
            }
        }
        if (w_total >= 25U) {
            float cx = (float)x_sum / (float)w_total;
            r->valid = 1;
            r->error_x = (cx - ref) / (VISION_W * 0.5f);
            r->confidence = 0.55f;
            if (w_right > w_left + 14U) {
                r->corner_candidate = 1;
                r->sharp_turn = 1;
            } else if (w_left > w_right + 14U) {
                r->corner_candidate = 1;
                r->sharp_turn = -1;
            } else {
                r->corner_candidate = 1;
                r->sharp_turn = 0;
            }
            v->last_near_x = cx;
            v->have_previous = 1;
        } else {
            v->have_previous = 0;
        }
    }
    vision_dbg[5] = r->sharp_turn;
}
