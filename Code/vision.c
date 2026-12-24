#include "vision.h"
#include <string.h>
#include <math.h>
#include <stdlib.h>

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
    v->mean_y = -1;
    v->angle_deg = -1;
    memset(v->lateral_y, -1, sizeof(v->lateral_y));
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
    if (left < -12.0f || right < -12.0f) return 0;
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

/* 每隔 4px 逐列找上下边缘。由弯心向外延伸，允许中间缺一列。 */
#define ARM_MIN_POINTS 8
#define ARM_TRACK_POINTS 6
#define ARM_MAX_GAP_MS 100U
typedef struct {
    int first, last, count, y;
} Arm;

static Arm trace_arm(VisionContext *v, const VisionConfig *c, const uint8_t *gray,
                     int anchor, int dir, int prior_y)
{
    Arm a = {0,0,0,0};
    int i, y, start, mid, dx, step, best, cost, score;
    int last_y = prior_y, slope = 0, gap = 0;
    for (i = dir > 0 ? 0 : VISION_COLS-1; i >= 0 && i < VISION_COLS; i += dir) {
        int x = VISION_COL_X(i);
        dx = (x - anchor) * dir;
        if (dx < 10) continue; /* 跳过竖线与横线相交的粗白块 */
        if (!a.count && dx > 22) break;
        best = -1;
        cost = 1000;
        y = 0;
        while (y < VISION_H) {
            while (y < VISION_H && !is_line(gray[y*VISION_W+x], c)) ++y;
            start = y;
            while (y < VISION_H && is_line(gray[y*VISION_W+x], c)) ++y;
            if (y-start < 3 || y-start > 26 || start == 0 || y == VISION_H) continue;
            mid = (start+y-1)/2;
            if (!a.count && (mid < 18 || mid > 106)) continue;
            step = mid - last_y;
            if (a.count && (step > 5*(gap+1) || step < -5*(gap+1))) continue;
            score = step - slope*(gap+1);
            if (score < 0) score = -score;
            if (!a.count && prior_y >= 0 && score > 18) continue;
            if (!a.count && prior_y < 0) score = 120-mid;
            if (score < cost) { cost = score; best = mid; }
        }
        if (best < 0) {
            if (a.count && ++gap > 1) break;
            continue;
        }
        if (!a.count) { a.first = i; a.y = best; }
        else {
            slope = (best-last_y)/(gap+1);
            if (gap) v->lateral_y[i-dir] = (int16_t)((best+last_y)/2);
        }
        a.last = i;
        ++a.count;
        v->lateral_y[i] = (int16_t)best;
        last_y = best;
        gap = 0;
    }
    /* 新横线需接近平行于图像横轴，已跟踪的弯允许随车身旋转而倾斜。 */
    if (a.count < (prior_y < 0 ? ARM_MIN_POINTS : ARM_TRACK_POINTS) ||
        (prior_y < 0 && fabsf((float)(last_y-a.y)) > (a.last-a.first)*dir*2.0f)) {
        for (i = 0; i < VISION_COLS; ++i)
            if ((VISION_COL_X(i)-anchor)*dir > 0) v->lateral_y[i] = -1;
        a.count = 0;
    }
    return a;
}

/* 最小二乘拟合来路 x(y) 与出口 y(x)，避开弯心处粘连的白块。 */
static int perpendicular(VisionContext *v, int x, int y, int dir)
{
    int i, n = 0, su = 0, sw = 0, suu = 0, suw = 0;
    float a, b, angle;
    for (i=0; i<VISION_ROWS; ++i) {
        int u = 110-4*i-y, w = v->center[i]-x;
        if (v->center[i]<0 || u<6 || u>46 || abs(w)>20) continue;
        ++n; su+=u; sw+=w; suu+=u*u; suw+=u*w;
    }
    if (n<VISION_STEM_MIN_POINTS || n<2) return 0;
    a = (float)(n*suw-su*sw)/(n*suu-su*su);
    n=su=sw=suu=suw=0;
    for (i=0; i<VISION_COLS; ++i) {
        int u = VISION_COL_X(i)-x, w = v->lateral_y[i]-y;
        if (v->lateral_y[i]<0 || dir*u<=0) continue;
        ++n; su+=u; sw+=w; suu+=u*u; suw+=u*w;
    }
    if (n<ARM_TRACK_POINTS) return 0;
    b = (float)(n*suw-su*sw)/(n*suu-su*su);
    /* 从弯心指向车身和出口的向量为 (a,1)、dir*(1,b)。 */
    angle = atan2f(fabsf(a*b-1.0f),dir*(a+b))*57.29578f;
    v->angle_deg = (int16_t)(angle+0.5f);
    return fabsf(angle-90.0f) <= VISION_RIGHT_ANGLE_TOL;
}

/* 记忆只补足来路方向，出口横线和启动位置必须由本帧检测。 */
static void scan_columns(VisionContext *v, const VisionConfig *c, const uint8_t *gray,
                         VisionResult *r, float ref, int near_count)
{
    int prev = r->capture_ms-v->lateral_ms <= ARM_MAX_GAP_MS ? v->lateral_dir : 0;
    int x = near_count >= 2 ? (int)(ref+0.5f) : v->elbow_x;
    int i, dir, y, joined = 0, sum_y = 0, points = 0;
    Arm left, right;
    if (r->cross_candidate || r->capture_ms-v->angle_ms > VISION_ANGLE_MEMORY_MS)
        v->angle_dir = 0;
    if (!prev && v->angle_dir) prev = v->angle_dir;
    v->lateral_dir = 0;
    if (near_count < 2 && !prev) return;
    /* 转弯时横线会逐渐倾斜并进入近端行，防止将其远端当作新的弯心。 */
    if (prev && abs(x-v->elbow_x) > 14) x = v->elbow_x;
    left = trace_arm(v,c,gray,x,-1,prev < 0 ? v->elbow_y : -1);
    right = trace_arm(v,c,gray,x,1,prev > 0 ? v->elbow_y : -1);
    if (!left.count && !right.count) return;
    if (left.count && right.count) v->angle_dir = 0;
    if (left.count && right.count && abs(left.y-right.y) > 10) {
        memset(v->lateral_y,-1,sizeof(v->lateral_y));
        return;
    }
    dir = left.count ? (right.count ? 0 : -1) : 1;
    if (dir != v->angle_dir) v->angle_dir = 0;
    /* 与屏幕一致，计入单列缺口的插值点；十字只显示均值，不发急转指令。 */
    for (i=0; i<VISION_COLS; ++i) {
        if (v->lateral_y[i] < 0) continue;
        sum_y += v->lateral_y[i];
        ++points;
    }
    if (!points) return;
    v->mean_y = (int16_t)(sum_y/points);
    y = left.count ? left.y : right.y;
    for (i=0; i<VISION_ROWS; ++i) {
        int dy = 110-4*i-y;
        if (dy >= 3 && dy <= 22 && v->center[i] >= 0 && abs(v->center[i]-x) <= 16)
            ++joined;
    }
    if (!joined && !(prev && dir == prev)) return;
    if (dir && r->cross_candidate) return;
    v->elbow_x = (int16_t)x;
    v->elbow_y = (int16_t)y;
    v->lateral_dir = (int8_t)dir;
    v->lateral_ms = r->capture_ms;
    /* 仅实测通过才刷新时间。明确的非直角立即取消旧判定。 */
    if (dir) {
        if (perpendicular(v,x,y,dir)) {
            v->angle_dir = (int8_t)dir;
            v->angle_ms = r->capture_ms;
        } else {
            if (v->angle_deg >= 0) v->angle_dir = 0;
            if (v->angle_dir != dir) return;
        }
    }
    v->last_near_x = (float)x;
    v->have_previous = 1;
    r->error_x = (x-c->reference_x)/(VISION_W*0.5f);
    r->valid = 1;
    if (r->confidence < 0.60f) r->confidence = 0.60f;
    r->cross_candidate = (uint8_t)(dir == 0);
    r->corner_candidate = (uint8_t)(dir != 0);
    /* 横线未到位时按近端竖线纠偏，避免远端横线带偏航向。 */
    if (dir) {
        r->heading = 0.0f;
        if (v->mean_y >= VISION_TURN_START_Y) r->sharp_turn = (int8_t)dir;
    }
}

void Vision_Process(VisionContext *v, const VisionConfig *c,
                    const uint8_t *gray, uint32_t seq,
                    uint32_t capture_ms, VisionResult *r)
{
    int row, y, x, begin, end, width, best;
    int near_count, far_count, valid_count, first_row, last_row;
    int cross_rows, left_rows, right_rows;
    float predicted, center, score, best_score, ref_turn, best_center = 0.0f;
    float near_sum, far_sum, near_y, far_y;
    memset(r, 0, sizeof(*r));
    v->mean_y = -1;
    v->angle_deg = -1;
    memset(v->lateral_y, -1, sizeof(v->lateral_y));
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
            if (score > c->max_step) continue;
            if (score < best_score) {
                best_score = score; best_center = center;
                best = (int)(center+0.5f);
            } else if (score == best_score) {
                /* 同距双候选跳过本行，避免扫描顺序优先选左线。 */
                best = -1;
            }
        }
        v->center[row] = (int16_t)best;
        if (best < 0) continue;
        predicted = best_center;
        if (first_row < 0) first_row = row;
        last_row = row; ++valid_count;
        if (row < 7) { near_sum += best_center; near_y += y; ++near_count; }
        if (row >= 14) { far_sum += best_center; far_y += y; ++far_count; }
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

    /* 行扫描仅做循迹、十字识别和减速。急转统一由列扫描黄点均值触发。 */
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
        /* 仅横边可见时沿近端竖线接近弯心。 */
        near_sum /= near_count;
        r->error_x = (near_sum - c->reference_x) / (VISION_W * 0.5f);
        r->valid = 1;
        r->corner_candidate = 1;
        if (r->confidence < 0.60f) r->confidence = 0.60f;
        v->last_near_x = near_sum;
        v->have_previous = 1;
    } else {
        /* 对称全图白像素分布兜底（常规扫描与横边扫描均未命中时启用）。 */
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
    scan_columns(v, c, gray, r, ref_turn, near_count);
    vision_dbg[5] = r->sharp_turn;
}
