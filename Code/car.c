#include "car.h"
#include "car_config.h"
#include "board_config.h"
#include <string.h>
#include <math.h>

static void zero_output(Car *c)
{
    /* 停车同时清除 PI 积分，下一次起步重新累积。 */
    c->target_l = c->target_r = c->duty_l = c->duty_r = 0.0f;
    c->base_speed = c->omega = 0.0f;
    c->turn_dir = c->turn_block = 0;
    c->turn_exit_hits = 0;
    c->turn_deg = 0.0f;
    c->no_feedback_l_ms = c->no_feedback_r_ms = 0U;
    c->moved_l = c->moved_r = 0U;
    PI_Reset(&c->left_pi); PI_Reset(&c->right_pi);
}
/* Retained in RAM until power-off/reset. Read with ST-Link before restarting. */
volatile int32_t last_stop[11];
static void fault_stop(Car *c, CarFault fault)
{
    last_stop[0] = fault;
    last_stop[1] = c->target_l*1000;
    last_stop[2] = c->target_r*1000;
    last_stop[3] = c->speed_l*1000;
    last_stop[4] = c->speed_r*1000;
    last_stop[5] = c->duty_l*1000;
    last_stop[6] = c->duty_r*1000;
    last_stop[7] = c->no_feedback_l_ms;
    last_stop[8] = c->no_feedback_r_ms;
    last_stop[9] = c->moved_l;
    last_stop[10] = c->moved_r;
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
/* Do not let a single edge cancel the per-wheel startup ramp.
   A reverse edge cancels assistance. Never boost past the drive limit. */
static uint8_t launch_count(uint8_t n, int32_t delta)
{
    if (delta < 0 || n == 255U) return 255U;
    if (n >= 4 || delta >= 4-n) return 4;
    return (uint8_t)(n+delta);
}
static float first_drive(float duty, float target, uint32_t elapsed, uint8_t n, uint32_t age)
{
    float floor;
    if (n == 255U) return duty;
    if (age >= CAR_ASSIST_BEGIN_MS && target >= CAR_STALL_MIN_SPEED) {
        float min_drive = 0.06f + 0.0005f * (age - CAR_ASSIST_BEGIN_MS);
        return Control_Clamp(duty > min_drive ? duty : min_drive, 0, CAR_DUTY_MAX);
    }
    if (n >= 4 || target < 0.02f || elapsed > 550U) return duty;
    floor = 0.055f + 0.00045f * (float)(elapsed > 200U ? 200U : elapsed);
    return Control_Clamp(duty > floor ? duty : floor, 0, CAR_DUTY_MAX);
}
int Car_Start(Car *c, uint32_t now)
{
    if (c->mode == CAR_RUNNING || !c->have_frame || !c->vision.valid ||
        c->vision.confidence < CAR_MIN_CONFIDENCE ||
        (uint32_t)(now - c->vision.capture_ms) > CAR_FRAME_WARN_MS) return 0;
    zero_output(c);
    c->launch_ms = 0U;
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
/* 视觉决定进弯方向，TIM7 每 5 ms 按最近的 Z 轴角速度积分。
   只在真实横边触发时进入辅助，55% 的质心兜底仍沿用单帧视觉。 */
static void turn_assist(Car *c, uint32_t now, uint8_t fresh, uint8_t good, uint8_t gyro_fresh)
{
    const VisionResult *v = &c->vision;
    int8_t dir = good ? v->sharp_turn : 0;
    uint8_t straight = good && !dir && !v->corner_candidate && !v->cross_candidate &&
                       v->confidence >= 0.60f && fabsf(v->heading) < 0.35f;
    if (c->track != TRACK_NORMAL || v->cross_candidate) {
        c->turn_dir = c->turn_block = 0;
        c->turn_exit_hits = 0;
        return;
    }
    if (c->turn_block) {
        if (fresh && dir == -c->turn_block) c->turn_block = 0;
        else if (fresh && straight) {
            if (++c->turn_exit_hits >= 2U) c->turn_block = 0;
        } else if (fresh) c->turn_exit_hits = 0;
        if (c->turn_block) return;
        c->turn_exit_hits = 0;
    }
    if (c->turn_dir) {
        if (!gyro_fresh || (fresh && dir == -c->turn_dir && v->confidence >= 0.60f)) {
            c->turn_dir = 0;
            c->turn_exit_hits = 0;
            if (!fresh || !good) c->omega = 0.0f;
        } else {
            /* 俯视逆时针为正，视觉右转标志为正，所以取反。 */
            c->turn_deg -= c->turn_dir * c->gyro_rad_s * (CAR_DT * 57.29578f);
            if (fresh) {
                if (c->turn_deg >= CAR_TURN_SEARCH_DEG && straight) ++c->turn_exit_hits;
                else c->turn_exit_hits = 0;
            }
            if (c->turn_exit_hits >= 2U || c->turn_deg >= CAR_TURN_END_DEG ||
                c->turn_deg < -5.0f || now - c->turn_start_ms >= CAR_TURN_TIMEOUT_MS) {
                c->turn_block = c->turn_exit_hits >= 2U ? 0 : c->turn_dir;
                c->turn_dir = 0;
                c->turn_exit_hits = 0;
                c->have_derivative = 0;
                c->derivative = 0.0f;
                if (!fresh || !good || dir) c->omega = 0.0f;
                return;
            }
        }
    }
    if (!c->turn_dir && fresh && dir && BOARD_GYRO_TURN && gyro_fresh &&
        v->confidence >= 0.60f && now - v->capture_ms <= CAR_FRAME_WARN_MS) {
        c->turn_dir = dir;
        c->turn_start_ms = now;
        c->turn_deg = 0.0f;
        c->turn_exit_hits = 0;
    }
    if (c->turn_dir) dir = c->turn_dir;
    if (dir && (fresh || c->turn_dir))
        c->omega = dir > 0 ? -CAR_RIGHT_CORNER_OMEGA : CAR_CORNER_OMEGA;
}

void Car_Tick5ms(Car *c, int32_t dl, int32_t dr, uint32_t now)
{
    float circumference, vl, vr, desired_speed, dt, error, raw_d;
    float previous_l, previous_r;
    int8_t turn;
    uint8_t good, fresh, gyro_fresh;
    /* 编码器增量换算为米每秒，滤波后的轮速供两轮 PI 使用。 */
    circumference = 3.14159265f * CAR_WHEEL_DIAMETER_M;
    vl = dl * circumference / CAR_COUNTS_LEFT / CAR_DT;
    vr = dr * circumference / CAR_COUNTS_RIGHT / CAR_DT;
    /* 轮速滤波系数 α 为无量纲比例 (0,1]，见 CAR_SPEED_ALPHA；减小更平滑，也更滞后。 */
    c->speed_l += CAR_SPEED_ALPHA * (vl - c->speed_l);
    c->speed_r += CAR_SPEED_ALPHA * (vr - c->speed_r);
    c->distance_m += (fabsf(vl) + fabsf(vr)) * 0.5f * CAR_DT;
    if (c->mode != CAR_RUNNING) { zero_output(c); return; }
#if CAR_ENABLE_SAFETY_FAULTS
    if (!c->have_frame || (uint32_t)(now - c->vision.capture_ms) > CAR_FRAME_STOP_MS) {
        fault_stop(c, FAULT_FRAME_TIMEOUT); return;
    }
#else
    if (!c->have_frame || (uint32_t)(now - c->vision.capture_ms) > 250U) {
        zero_output(c);
        return;
    }
#endif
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
                    c->held_omega = 0.0f;
                }
                /* 进路口确认 2 帧，增加帧数使误判更少，也会延后进入。 */
                if (++c->cross_hits >= 2) {
                    c->track = TRACK_CROSS; c->cross_start_ms = now;
                    c->cross_start_m = c->distance_m;
                    c->cross_gyro = BOARD_GYRO_HOLD && gyro_fresh;
                    c->cross_yaw = 0.0f;
                    c->exit_hits = 0;
                    c->omega = 0.0f;
                }
            } else c->cross_hits = 0;
        } else if (c->track == TRACK_CROSS) {
            if (good && !c->vision.cross_candidate && !c->vision.corner_candidate &&
                fabsf(c->vision.heading) < 0.65f &&
                c->distance_m - c->cross_start_m > CAR_CROSS_ENTRY_FWD_M) {
                /* 放宽退出条件：连续 2 帧看到非十字直行线即可退出，避免死锁在 TRACK_CROSS。 */
                if (++c->exit_hits >= 2) {
                    c->track = TRACK_NORMAL;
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
            /* 检测到十字候选时立刻抑制转向，防止在确认阶段就被横线带偏。 */
            if (c->vision.cross_candidate)
                c->omega = Control_Clamp(c->omega, -0.12f, 0.12f);
            c->error_last = error; c->have_derivative = 1;
        } else c->have_derivative = 0;
        c->last_frame_ms = c->vision.capture_ms;
    }
    turn_assist(c, now, fresh, good, gyro_fresh);
    if (c->track == TRACK_CROSS) {
        if ((uint32_t)(now - c->cross_start_ms) > CAR_CROSS_MAX_MS ||
            c->distance_m - c->cross_start_m > CAR_CROSS_MAX_M) {
#if CAR_ENABLE_SAFETY_FAULTS
            fault_stop(c, FAULT_CROSS_TIMEOUT); return;
#else
            /* 关闭保护时必须自动退出回正常循迹，否则会永久死锁 omega=0 不再转弯。 */
            c->track = TRACK_NORMAL;
            c->cross_hits = c->exit_hits = 0;
            c->cooldown_until_m = c->distance_m + CAR_CROSS_COOLDOWN_M;
#endif
        }
        /* 路口内无陀螺仪保持时强制直行，避免把进路口瞬间的偏航放大成左转/右转。 */
        if (!gyro_fresh) c->cross_gyro = 0;
        if (c->cross_gyro) {
            c->cross_yaw += c->gyro_rad_s * CAR_DT;
            c->omega = Control_Clamp(-CAR_GYRO_CROSS_KP * c->cross_yaw, -0.5f, 0.5f);
        } else c->omega = 0.0f;
    }
    /* 十字中心可以短时遮挡，超过时限仍停车。 */
#if CAR_ENABLE_SAFETY_FAULTS
    if (!good && now - c->last_valid_ms >
        (c->track == TRACK_CROSS ? CAR_CROSS_LOST_MS : CAR_LOST_STOP_MS)) {
        fault_stop(c, FAULT_LINE_LOST); return;
    }
#else
    /* 识别不到线时短时保留转向能力过急弯盲区，超过 300ms 立刻归零停稳，绝不无限疯转。 */
    if (!good) {
        if ((uint32_t)(now - c->last_valid_ms) > 300U) {
            zero_output(c);
            return;
        }
        /* 陀螺仪仍在引导直角时维持原差速，退出辅助后恢复丢线限幅。 */
        if (!c->turn_dir) c->omega = Control_Clamp(c->omega, -2.4f, 2.4f);
    }
#endif
    /* 上一拍有正向驱动，本拍仍没有正向脉冲就累加无反馈时间。 */
    if (c->launch_ms < 600U) c->launch_ms += 5U;
    c->moved_l = launch_count(c->moved_l, dl);
    c->moved_r = launch_count(c->moved_r, dr);
    c->no_feedback_l_ms = feedback_age(c->no_feedback_l_ms, c->target_l, c->duty_l, dl);
    c->no_feedback_r_ms = feedback_age(c->no_feedback_r_ms, c->target_r, c->duty_r, dr);
#if CAR_ENABLE_SAFETY_FAULTS
    if (c->no_feedback_l_ms >= (c->moved_l >= 4 ? CAR_STALL_TIMEOUT_MS : CAR_FIRST_FEEDBACK_MS)) { fault_stop(c, FAULT_ENCODER_LEFT); return; }
    if (c->no_feedback_r_ms >= (c->moved_r >= 4 ? CAR_STALL_TIMEOUT_MS : CAR_FIRST_FEEDBACK_MS)) { fault_stop(c, FAULT_ENCODER_RIGHT); return; }
#endif
    desired_speed = CAR_SPEED_STRAIGHT;
    if (c->vision.corner_candidate || fabsf(c->omega) > 1.0f)
        desired_speed = CAR_SPEED_CORNER;
    if (c->track != TRACK_NORMAL) desired_speed = CAR_SPEED_CROSS;
    if (!good || (uint32_t)(now - c->vision.capture_ms) > CAR_FRAME_WARN_MS)
        desired_speed = CAR_SPEED_CORNER;
    c->base_speed = Control_Ramp(c->base_speed, desired_speed,
        desired_speed > c->base_speed ? CAR_ACCEL_MPS2 : CAR_DECEL_MPS2, CAR_DT);
    previous_l = c->target_l;
    previous_r = c->target_r;
    Control_Mix(c->base_speed, c->launch_ms < 250U ? c->omega * c->launch_ms / 250.0f : c->omega, CAR_WHEEL_BASE_M, CAR_SPEED_MAX,
                &c->target_l, &c->target_r);
    /* 陀螺仪辅助优先，纯视觉急转按独立置信度门槛触发。 */
    turn = c->turn_dir;
    if (!turn && good && c->vision.confidence >= CAR_REVERSE_CONFIDENCE &&
        now - c->vision.capture_ms <= CAR_FRAME_WARN_MS)
        turn = c->vision.sharp_turn;
    if (CAR_TURN_REVERSE_RATIO > 0.0f && c->launch_ms >= 250U &&
        c->track == TRACK_NORMAL && !c->turn_block && !c->vision.cross_candidate) {
        /* 使用限速后的外轮目标值，负号表示反向，实际转速由编码器闭环调节。 */
        float ratio = Control_Clamp(CAR_TURN_REVERSE_RATIO, 0.0f, 1.0f);
        if (turn > 0) c->target_r = -ratio * c->target_l;
        if (turn < 0) c->target_l = -ratio * c->target_r;
    }
    /* 换向时清除原方向的积分，避免反转被抵消或出弯时拖轮。 */
    if (previous_l * c->target_l < 0.0f) PI_Reset(&c->left_pi);
    if (previous_r * c->target_r < 0.0f) PI_Reset(&c->right_pi);
    /* 两轮 PI 每 5 ms 用最新轮速更新一次，沿用最近一次算出的运动目标。 */
    c->duty_l = PI_Step(&c->left_pi, c->target_l, c->speed_l, CAR_DT);
    c->duty_r = PI_Step(&c->right_pi, c->target_r, c->speed_r, CAR_DT);
    if (good && (uint32_t)(now - c->vision.capture_ms) <= CAR_FRAME_WARN_MS) {
        c->duty_l = first_drive(c->duty_l, c->target_l, c->launch_ms, c->moved_l, c->no_feedback_l_ms);
        c->duty_r = first_drive(c->duty_r, c->target_r, c->launch_ms, c->moved_r, c->no_feedback_r_ms);
    }
}
