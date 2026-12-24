#include "vision.h"
#include <string.h>
#include <math.h>

void Vision_Init(VisionContext *v)
{
    memset(v, 0, sizeof(*v));
    v->last_near_x = 79.5f;
}
static int is_line(uint8_t value, const VisionConfig *c)
{
    return c->white_line ? value >= c->threshold : value <= c->threshold;
}

/* 横向胶带要接上近端中心，并且只向一侧明显伸出。 */
static int horizontal_branch(int begin, int end, float predicted)
{
    float left = predicted - begin;
    float right = end - predicted;
    if (left < -3.0f || right < -3.0f) return 0;
    /* px，单侧伸出门槛 30、对侧上限 12；提高前者会拒绝更短的直角边，提高后者则容许更宽的反向延伸。 */
    if (right >= 30.0f && left <= 12.0f) return 1;
    if (left >= 30.0f && right <= 12.0f) return -1;
    return 0;
}
void Vision_Process(VisionContext *v, const VisionConfig *c,
                    const uint8_t *gray, uint32_t seq,
                    uint32_t capture_ms, VisionResult *r)
{
    int row, y, x, begin, end, width, best, wide_rows;
    int near_count, far_count, valid_count, first_row, last_row;
    int branch, branch_dir = 0, branch_rows = 0, previous_branch_row = -2;
    float predicted, center, score, best_score;
    float near_sum, far_sum, near_y, far_y;
    memset(r, 0, sizeof(*r));
    r->sequence = seq; r->capture_ms = capture_ms;
    if (!gray || c->min_width == 0 || c->max_width < c->min_width ||
        c->max_width >= VISION_W || c->max_step == 0) return;
    predicted = v->have_previous ? v->last_near_x : c->reference_x;
    near_sum = far_sum = near_y = far_y = 0.0f;
    near_count = far_count = valid_count = wide_rows = 0;
    first_row = last_row = -1;
    for (row = 0; row < VISION_ROWS; ++row) {
        /* 从近处往远处扫，用上一条有效扫描行的中心限制下一行的搜索范围。 */
        /* px，先用起点 110、步长 4；起点越大越靠近画面底部，步长越大采得越稀。y 须在 0～119。 */
        y = 110 - row * 4;
        best = -1; best_score = 1.0e9f;
        x = 0;
        while (x < VISION_W) {
            while (x < VISION_W && !is_line(gray[y * VISION_W + x], c)) ++x;
            begin = x;
            while (x < VISION_W && is_line(gray[y * VISION_W + x], c)) ++x;
            end = x - 1; width = x - begin;
            if (width <= 0) continue;
            center = (begin + end) * 0.5f;
            /* 宽白段跨过预测中心两侧各 20 px 才计入十字候选；门槛越大越难触发。 */
            if (width > c->max_width && begin < predicted - 20.0f &&
                end > predicted + 20.0f) ++wide_rows;
            if (width > c->max_width && row >= 4 && row <= 16 && near_count >= 2) {
                branch = horizontal_branch(begin, end, predicted);
                if (branch != 0) {
                    if (branch != branch_dir || row - previous_branch_row > 1) branch_rows = 0;
                    branch_dir = branch;
                    previous_branch_row = row;
                    ++branch_rows;
                }
            }
            if (width < c->min_width || width > c->max_width) continue;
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
    /* 近处中心给横向偏差，近远中心之差给方向偏差；两段都需要有效扫描行。 */
    if (near_count >= 2 && far_count >= 2 && valid_count >= 8) {
        near_sum /= near_count; near_y /= near_count;
        far_sum /= far_count; far_y /= far_count;
        r->error_x = (near_sum - c->reference_x) / (VISION_W * 0.5f);
        r->heading = atan2f(far_sum - near_sum, near_y - far_y);
        r->valid = 1;
        v->last_near_x = near_sum; v->have_previous = 1;
        r->corner_candidate = (uint8_t)(fabsf(r->heading) > 0.35f);
        r->cross_candidate = (uint8_t)(wide_rows >= 2 && wide_rows <= 8 &&
                                      first_row < 7 && last_row >= 14);
    } else if (near_count >= 4 && far_count < 2 && wide_rows == 0 && branch_rows >= 2) {
        near_sum /= near_count;
        r->error_x = (near_sum - c->reference_x) / (VISION_W * 0.5f);
        r->valid = 1;
        r->corner_candidate = 1;
        r->sharp_turn = (int8_t)branch_dir;
        if (r->confidence < 0.60f) r->confidence = 0.60f;
        v->last_near_x = near_sum;
        v->have_previous = 1;
    } else {
        /* 丢线后放弃旧中心，下帧从标定的参考中心重新搜索。 */
        v->have_previous = 0;
    }
}
