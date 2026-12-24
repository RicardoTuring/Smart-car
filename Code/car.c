#include "car.h"
#include "car_config.h"
#include <string.h>
#include <math.h>

static void zero_output(Car *c)
{
    /* 停车同时清除 PI 积分，下一次起步重新累积。 */
    c->target_l = c->target_r = c->duty_l = c->duty_r = 0.0f;
    c->base_speed = c->omega = 0.0f;
    c->no_feedback_l_ms = c->no_feedback_r_ms = 0U;
    PI_Reset(&c->left_pi); PI_Reset(&c->right_pi);
}
static void fault_stop(Car *c, CarFault fault)
{
    c->mode = CAR_FAULT; c->fault = fault; zero_output(c);
}
void Car_Init(Car *c)
{
    memset(c, 0, sizeof(*c)); c->mode = CAR_READY;
    PI_Init(&c->left_pi, CAR_PI_KP, CAR_PI_KI, CAR_DUTY_MAX);
    PI_Init(&c->right_pi, CAR_PI_KP, CAR_PI_KI, CAR_DUTY_MAX);
}
void Car_SetVision(Car *c, const VisionResult *v)
{
    if (c->have_frame && v->sequence == c->vision.sequence) return;
    c->vision = *v; c->have_frame = 1; c->new_frame = 1;
}
void Car_SetGyro(Car *c, float rate_rad_s, uint32_t now_ms)
{
    c->gyro_rad_s = rate_rad_s;
    c->gyro_ms = now_ms;
    c->gyro_valid = 1;
}

static uint32_t feedback_age(uint32_t age, float target, float duty, int32_t counts)
{
    if (target < CAR_STALL_MIN_SPEED || duty < CAR_STALL_MIN_DUTY || counts > 0) return 0;
    return age + 5U;
}
int Car_Start(Car *c, uint32_t now)
{
    if (c->mode == CAR_RUNNING || !c->have_frame || !c->vision.valid ||
        c->vision.confidence < CAR_MIN_CONFIDENCE ||
        (uint32_t)(now - c->vision.capture_ms) > CAR_FRAME_WARN_MS) return 0;
    zero_output(c);
    c->mode = CAR_RUNNING; c->track = TRACK_NORMAL; c->fault = FAULT_NONE;
    c->last_valid_ms = c->vision.capture_ms;
    c->last_frame_ms = c->vision.capture_ms;
    c->have_derivative = 0; c->derivative = 0.0f;
    c->cross_hits = c->exit_hits = 0;
    c->cooldown_until_m = c->distance_m;
    c->new_frame = 1;
    return 1;
}
void Car_Stop(Car *c) { c->mode = CAR_STOPPED; zero_output(c); }
void Car_Tick5ms(Car *c, int32_t dl, int32_t dr, uint32_t now)
{
    float meters_per_count, vl, vr, desired_speed, dt, error, raw_d;
    uint8_t good, fresh, gyro_fresh;
    /* 编码器增量换算为米每秒，滤波后的轮速供两轮 PI 使用。 */
    meters_per_count = 3.14159265f * CAR_WHEEL_DIAMETER_M / CAR_COUNTS_PER_REV;
    vl = dl * meters_per_count / CAR_DT;
    vr = dr * meters_per_count / CAR_DT;
    /* 轮速滤波系数 α 为无量纲比例 (0,1]，先保留 0.35；减小更平滑，也更滞后。 */
    c->speed_l += 0.35f * (vl - c->speed_l);
    c->speed_r += 0.35f * (vr - c->speed_r);
    c->distance_m += (fabsf(vl) + fabsf(vr)) * 0.5f * CAR_DT;
    if (c->mode != CAR_RUNNING) { zero_output(c); return; }
    if (!c->have_frame || (uint32_t)(now - c->vision.capture_ms) > CAR_FRAME_STOP_MS) {
        fault_stop(c, FAULT_FRAME_TIMEOUT); return;
    }
    good = (uint8_t)(c->vision.valid && c->vision.confidence >= CAR_MIN_CONFIDENCE);
    gyro_fresh = (uint8_t)(c->gyro_valid && now - c->gyro_ms <= CAR_GYRO_MAX_AGE_MS);
    fresh = c->new_frame; c->new_frame = 0;
    /* 十字确认和转向微分只在收到新帧时更新，避免重复计算同一帧。 */
    if (fresh) {
        if (good) c->last_valid_ms = c->vision.capture_ms;
        if (c->track == TRACK_NORMAL) {
            if (good && c->vision.cross_candidate && c->distance_m >= c->cooldown_until_m) {
                if (c->cross_hits == 0) {
                    c->entry_x = c->have_derivative ? c->error_last : c->vision.error_x;
                    c->held_omega = c->omega;
                }
                /* 进路口确认 2 帧，增加帧数使误判更少，也会延后进入。 */
                if (++c->cross_hits >= 2) {
                    c->track = TRACK_CROSS; c->cross_start_ms = now;
                    c->cross_start_m = c->distance_m;
                    c->cross_gyro = gyro_fresh;
                    c->cross_yaw = 0.0f;
                    c->exit_hits = 0;
                }
            } else c->cross_hits = 0;
        } else if (c->track == TRACK_CROSS) {
            if (good && !c->vision.cross_candidate && !c->vision.corner_candidate &&
                fabsf(c->vision.heading) < 0.45f &&
                fabsf(c->vision.error_x - c->entry_x) <= CAR_CROSS_EXIT_ERROR &&
                c->distance_m - c->cross_start_m > CAR_CROSS_ENTRY_FWD_M) {
                /* 出口方向门槛 0.45 rad、确认 3 帧。门槛增大更宽松，帧数增大退出更迟。 */
                if (++c->exit_hits >= 3) {
                    c->track = TRACK_EXIT;
                    c->cooldown_until_m = c->distance_m + CAR_CROSS_COOLDOWN_M;
                }
            } else c->exit_hits = 0;
        } else if (c->distance_m >= c->cooldown_until_m) {
            c->track = TRACK_NORMAL; c->cross_hits = 0;
        }
        if (good) {
            error = c->vision.error_x;
            dt = (uint32_t)(c->vision.capture_ms - c->last_frame_ms) * 0.001f;
            raw_d = 0.0f;
            if (c->have_derivative && dt >= 0.005f && dt <= 0.10f)
                raw_d = Control_Clamp((error - c->error_last) / dt, -10.0f, 10.0f);
            c->derivative = 0.5f * c->derivative + 0.5f * raw_d;
            c->omega = Control_Clamp(-CAR_STEER_KP * error -
                CAR_STEER_KD * c->derivative - CAR_HEADING_KP * c->vision.heading,
                -CAR_OMEGA_MAX, CAR_OMEGA_MAX);
            if (c->vision.sharp_turn != 0)
                c->omega = -CAR_CORNER_OMEGA * c->vision.sharp_turn;
            c->error_last = error; c->have_derivative = 1;
        } else c->have_derivative = 0;
        c->last_frame_ms = c->vision.capture_ms;
    }
    if (c->track == TRACK_CROSS) {
        if ((uint32_t)(now - c->cross_start_ms) > CAR_CROSS_MAX_MS ||
            c->distance_m - c->cross_start_m > CAR_CROSS_MAX_M) {
            fault_stop(c, FAULT_CROSS_TIMEOUT); return;
        }
        /* 路口内沿用进路口时的转向趋势并限幅，同时继续检查视觉出口。 */
        if (!gyro_fresh) c->cross_gyro = 0;
        if (c->cross_gyro) {
            c->cross_yaw += c->gyro_rad_s * CAR_DT;
            c->omega = Control_Clamp(-CAR_GYRO_CROSS_KP * c->cross_yaw, -0.5f, 0.5f);
        } else c->omega = Control_Clamp(c->held_omega, -0.5f, 0.5f);
    }
    /* 十字中心可以短时遮挡，超过时限仍停车。 */
    if (!good && now - c->last_valid_ms >
        (c->track == TRACK_CROSS ? CAR_CROSS_LOST_MS : CAR_LOST_STOP_MS)) {
        fault_stop(c, FAULT_LINE_LOST); return;
    }
    /* 上一拍有正向驱动，本拍仍没有正向脉冲就累加无反馈时间。 */
    c->no_feedback_l_ms = feedback_age(c->no_feedback_l_ms, c->target_l, c->duty_l, dl);
    c->no_feedback_r_ms = feedback_age(c->no_feedback_r_ms, c->target_r, c->duty_r, dr);
    if (c->no_feedback_l_ms >= CAR_STALL_TIMEOUT_MS) { fault_stop(c, FAULT_ENCODER_LEFT); return; }
    if (c->no_feedback_r_ms >= CAR_STALL_TIMEOUT_MS) { fault_stop(c, FAULT_ENCODER_RIGHT); return; }
    desired_speed = CAR_SPEED_STRAIGHT;
    if (c->vision.corner_candidate || fabsf(c->omega) > 1.0f)
        desired_speed = CAR_SPEED_CORNER;
    if (c->track != TRACK_NORMAL) desired_speed = CAR_SPEED_CROSS;
    if (!good || (uint32_t)(now - c->vision.capture_ms) > CAR_FRAME_WARN_MS)
        desired_speed = CAR_SPEED_CORNER;
    c->base_speed = Control_Ramp(c->base_speed, desired_speed,
        desired_speed > c->base_speed ? CAR_ACCEL_MPS2 : CAR_DECEL_MPS2, CAR_DT);
    Control_Mix(c->base_speed, c->omega, CAR_WHEEL_BASE_M, CAR_SPEED_MAX,
                &c->target_l, &c->target_r);
    /* 两轮 PI 每 5 ms 用最新轮速更新一次，沿用最近一次算出的运动目标。 */
    c->duty_l = PI_Step(&c->left_pi, c->target_l, c->speed_l, CAR_DT);
    c->duty_r = PI_Step(&c->right_pi, c->target_r, c->speed_r, CAR_DT);
}
