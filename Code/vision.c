#include "vision.h"
#include <string.h>
#include <math.h>

/* Camera yaw on the centered blue track, median of six captured frames. */
#define STRAIGHT_HEADING_RAD (-0.03315f)
/* SWD：横线中心 y（未找到为 -1），左右连续列数，近远行数，急转方向，阈值。 */
volatile int32_t vision_dbg[7];

void Vision_Init(VisionContext *v)
{
    memset(v, 0, sizeof(*v));
    v->last_near_x = 79.5f;
}

static int is_line(uint8_t value, const VisionConfig *c)
{
    return c->white_line ? value >= c->threshold : value <= c->threshold;
}

/* 竖扫以入弯车道为根，横线厚度沿 y 轴量取。 */
#define BAR_MIN_Y       18
#define BAR_MAX_Y       90
#define BAR_MIN_HEIGHT   3
#define BAR_MAX_HEIGHT  24
#define BAR_STEP_X       3
#define BAR_MIN_COLS     7  /* 从车道边缘向外至少 21 px */
#define BAR_MAX_DY       2  /* 相邻采样列中心纵向变化上限 */

#define BAR_ANGLE_TOL_DEG 15.0f /* 画面中相对直角的最大偏差，左右共用。 */
#define STEM_FIT_ROWS 6
#define ARM_FIT_COLS  9
typedef struct { int y, left, right; } Bar;

/* 在指定列中找到包含 y 的完整白段，过厚的纵向车道不算横线。 */
static int column_center(const uint8_t *gray, const VisionConfig *c, int x, int y)
{
    int top = y, bottom = y;
    if (!is_line(gray[y * VISION_W + x], c)) return -1;
    while (top > 0 && y - top < BAR_MAX_HEIGHT &&
           is_line(gray[(top - 1) * VISION_W + x], c)) --top;
    while (bottom < VISION_H - 1 && bottom - top < BAR_MAX_HEIGHT &&
           is_line(gray[(bottom + 1) * VISION_W + x], c)) ++bottom;
    if (bottom - top + 1 < BAR_MIN_HEIGHT || bottom - top + 1 > BAR_MAX_HEIGHT)
        return -1;
    return (top + bottom) / 2;
}

/* 两侧从同一个交点出发，逐列跟踪横线，禁止拼接不同高度的白块。 */
static int trace_arm(const uint8_t *gray, const VisionConfig *c,
                     int edge, int y, int dir, uint8_t *marks)
{
    int x, mid, tolerance, n = 0;
    for (x = edge + dir * BAR_STEP_X; x >= 0 && x < VISION_W; x += dir * BAR_STEP_X) {
        /* 跨过来线时两根起始列相距较远，允许 4 px 高差。 */
        tolerance = n == 0 ? 2 * BAR_MAX_DY : BAR_MAX_DY;
        mid = column_center(gray, c, x, y);
        if (mid < 0 && y >= tolerance)
            mid = column_center(gray, c, x, y - tolerance);
        if (mid < 0 && y + tolerance < VISION_H)
            mid = column_center(gray, c, x, y + tolerance);
        if (mid < 0 || mid - y > tolerance || y - mid > tolerance) break;
        marks[x] = (uint8_t)mid;
        ++n;
        y = mid;
    }
    /* 不显示未达到连续列数门槛的短白段。 */
    if (n < BAR_MIN_COLS) {
        int i;
        for (i = 1; i <= n; ++i)
            marks[edge + dir * BAR_STEP_X * i] = 0;
    }
    return n;
}

/* 等间隔采样，最小二乘拟合因变量对自变量的斜率。 */
static float fit_slope(int n, int step, int sum, int weighted)
{
    return 6.0f * (2 * weighted - (n - 1) * sum) / (step * n * (n * n - 1));
}

/* 用交点下方连续主线中心拟合 dx/dy，避免拿远端弯后的赛道当来线。 */
static int stem_direction(const VisionContext *v, int row, float *slope)
{
    int n, x, sum = 0, weighted = 0;
    for (n = 0; n < STEM_FIT_ROWS && row >= n; ++n) {
        x = v->center[row - n];
        if (x < 0) break;
        sum += x;
        weighted += n * x;
    }
    if (n < 3) return 0;
    *slope = fit_slope(n, 4, sum, weighted);
    return 1;
}

/* 主线向量 (stem,1)，横线向量 (1,arm)。点积与叉积给出偏离直角的角度。 */
static int perpendicular_arm(const VisionContext *v, float stem, int edge, int dir, int count)
{
    int i, y, sum = 0, weighted = 0;
    float arm, delta;
    if (count > ARM_FIT_COLS) count = ARM_FIT_COLS;
    if (count < 3) return 0;
    for (i = 0; i < count; ++i) {
        y = v->bar_y[edge + dir * BAR_STEP_X * (i + 1)];
        sum += y;
        weighted += i * y;
    }
    arm = fit_slope(count, dir * BAR_STEP_X, sum, weighted);
    delta = atan2f(fabsf(stem + arm), fabsf(1.0f - stem * arm));
    return delta <= BAR_ANGLE_TOL_DEG * 0.017453293f;
}

static Bar scan_vertical(const uint8_t *gray, const VisionConfig *c,
                         VisionContext *v, const uint8_t *widths)
{
    Bar bar = {-1, 0, 0};
    float stem;
    int row, side, x, y, mid, left, right, cx, stem_y, k, limit;
    /* 从近到远使用原水平扫描的窄线边界。在左右两列自下向上找横线下沿。
       相邻行间隔 4 px，向上多看 2 px 容许横线轻微倾斜。 */
    for (row = 0; row < VISION_ROWS; ++row) {
        cx = v->center[row];
        if (cx < 0) continue;
        stem_y = 110 - row * 4;
        left = cx - (widths[row] - 1) / 2;
        right = left + widths[row] - 1;
        /* 同一行优先从右侧定位横线，仍检查两侧，同一横线双侧命中判十字。 */
        for (side = 1; side >= -1; side -= 2) {
            x = side < 0 ? left - BAR_STEP_X : right + BAR_STEP_X;
            if (x < 0 || x >= VISION_W) continue;
            y = stem_y - 1;
            /* 最远一行上方不再有水平采样，继续扫到前瞻区上界。 */
            limit = row == VISION_ROWS - 1 ? BAR_MIN_Y : stem_y - 6;
            while (y > limit && !is_line(gray[y * VISION_W + x], c)) --y;
            mid = column_center(gray, c, x, y);
            if (mid < BAR_MIN_Y - BAR_MAX_DY || mid > BAR_MAX_Y + BAR_MAX_DY) continue;
            /* 横线须与下方来线相接，排除孤立横条。 */
            for (k = stem_y; k >= mid + BAR_MAX_DY; --k)
                if (!is_line(gray[k * VISION_W + cx], c)) break;
            if (k >= mid + BAR_MAX_DY) continue;
            for (k = cx; k != x; k += side) {
                if (!is_line(gray[mid * VISION_W + k], c) &&
                    !is_line(gray[(mid + 1) * VISION_W + k], c) &&
                    !is_line(gray[(mid + 2) * VISION_W + k], c)) break;
            }
            if (k != x) continue;
            bar.left = trace_arm(gray, c, left, mid, -1, v->bar_y);
            bar.right = trace_arm(gray, c, right, mid, 1, v->bar_y);
            if (bar.left >= BAR_MIN_COLS || bar.right >= BAR_MIN_COLS) {
                /* 双侧都达到长度时必须共同通过，避免把不合格的十字降为单侧急转。 */
                if (stem_direction(v, row, &stem) &&
                    (bar.left < BAR_MIN_COLS || perpendicular_arm(v, stem, left, -1, bar.left)) &&
                    (bar.right < BAR_MIN_COLS || perpendicular_arm(v, stem, right, 1, bar.right))) {
                    bar.y = mid;
                    return bar;
                }
                /* 最近的连通横线不够垂直，保留普通巡线，避免再从同一弯的远端触发。 */
                memset(v->bar_y, 0, sizeof(v->bar_y));
                return bar;
            }
        }
    }
    bar.left = bar.right = 0;
    return bar;
}

void Vision_Process(VisionContext *v, const VisionConfig *c,
                    const uint8_t *gray, uint32_t seq,
                    uint32_t capture_ms, VisionResult *r)
{
    int row, y, x, begin, end, width, best;
    int near_count, far_count, valid_count;
    uint8_t widths[VISION_ROWS] = {0};
    Bar bar;
    float predicted, center, score, best_score;
    float near_sum, far_sum, near_y, far_y;
    memset(r, 0, sizeof(*r));
    memset(v->bar_y, 0, sizeof(v->bar_y));
    r->sequence = seq; r->capture_ms = capture_ms;
    if (!gray || c->min_width == 0 || c->max_width < c->min_width ||
        c->max_width >= VISION_W || c->max_step == 0) return;

    /* 使用固定阈值（由 main.c 的 config.threshold 指定）。 */
    vision_dbg[6] = (int32_t)c->threshold;

    predicted = v->have_previous ? v->last_near_x : c->reference_x;
    near_sum = far_sum = near_y = far_y = 0.0f;
    near_count = far_count = valid_count = 0;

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
                widths[row] = (uint8_t)width;
            }
        }
        v->center[row] = (int16_t)best;
        if (best < 0) continue;
        predicted = (float)best;
        ++valid_count;
        if (row < 7) { near_sum += best; near_y += y; ++near_count; }
        if (row >= 14) { far_sum += best; far_y += y; ++far_count; }
    }

    r->valid_rows = (uint8_t)valid_count;
    r->confidence = valid_count / (float)VISION_ROWS;

    /* 2. 只有竖扫确认的横线才能产生十字或急转指令。 */
    bar = scan_vertical(gray, c, v, widths);
    vision_dbg[0] = bar.y;
    vision_dbg[1] = bar.left;
    vision_dbg[2] = bar.right;
    vision_dbg[3] = near_count;
    vision_dbg[4] = far_count;

    if (!near_count) memset(v->bar_y, 0, sizeof(v->bar_y));
    if (bar.y >= 0 && near_count >= 1) {
        near_sum /= near_count;
        r->error_x = (near_sum - c->reference_x) / (VISION_W * 0.5f);
        r->valid = 1;
        if (bar.left >= BAR_MIN_COLS && bar.right >= BAR_MIN_COLS) {
            r->cross_candidate = 1;
        } else {
            r->corner_candidate = 1;
            r->sharp_turn = bar.right >= BAR_MIN_COLS ? 1 : -1;
        }
        if (r->confidence < 0.60f) r->confidence = 0.60f;
        v->last_near_x = near_sum;
        v->have_previous = 1;
    } else if (near_count >= 2 && far_count >= 2 && valid_count >= 8) {
        near_sum /= near_count; near_y /= near_count;
        far_sum /= far_count; far_y /= far_count;
        r->error_x = (near_sum - c->reference_x) / (VISION_W * 0.5f);
        r->heading = atan2f(far_sum - near_sum, near_y - far_y) - STRAIGHT_HEADING_RAD;
        r->valid = 1;
        v->last_near_x = near_sum; v->have_previous = 1;
        r->corner_candidate = (uint8_t)(fabsf(r->heading) > 0.35f);
    } else {
        /* 保留白点质心横偏兜底，只减速跟踪，不再按左右白点数决定急转。 */
        uint32_t w_total = 0U;
        uint32_t x_sum = 0U;
        int ry, rx;
        float ref = c->reference_x;
        for (ry = 24; ry < 116; ry += 2) {
            const uint8_t *line_ptr = gray + ry * VISION_W;
            for (rx = 0; rx < VISION_W; rx += 2) {
                if (is_line(line_ptr[rx], c)) {
                    ++w_total;
                    x_sum += (uint32_t)rx;
                }
            }
        }
        if (w_total >= 25U) {
            float cx = (float)x_sum / (float)w_total;
            r->valid = 1;
            r->error_x = (cx - ref) / (VISION_W * 0.5f);
            r->confidence = 0.55f;
            r->corner_candidate = 1;
            v->last_near_x = cx;
            v->have_previous = 1;
        } else {
            v->have_previous = 0;
        }
    }
    vision_dbg[5] = r->sharp_turn;
}
