#include "control.h"
#include "car_config.h"
#include <math.h>

float Control_Clamp(float x, float low, float high)
{
    return x < low ? low : (x > high ? high : x);
}
float Control_Ramp(float old_value, float target, float rate, float dt)
{
    return old_value + Control_Clamp(target - old_value, -rate * dt, rate * dt);
}
void PI_Init(SpeedPI *p, float kp, float ki, float limit)
{
    p->kp = kp; p->ki = ki; p->integral = 0.0f; p->limit = limit;
}
void PI_Reset(SpeedPI *p) { p->integral = 0.0f; }
float PI_Step(SpeedPI *p, float target, float measured, float dt)
{
    float error, next_i, raw, bias, neg_limit;
    /* 双向差速 PI：限制反转占空比上限为 -0.12f，避免内侧轮剧烈倒转；正转仍可用到 +limit。 */
    if (fabsf(target) < 0.005f) { PI_Reset(p); return 0.0f; }
    neg_limit = p->limit < 0.24f ? -p->limit : -0.24f;
    bias = target > 0.0f ? CAR_START_BIAS : -0.08f;
    error = target - measured;
    next_i = p->integral + p->ki * error * dt;
    raw = bias + p->kp * error + next_i;
    if ((raw <= p->limit && raw >= neg_limit) || (raw > p->limit && error < 0) ||
        (raw < neg_limit && error > 0)) {
        p->integral = Control_Clamp(next_i, neg_limit, p->limit);
    }
    return Control_Clamp(bias + p->kp * error + p->integral, neg_limit, p->limit);
}
void Control_Mix(float speed, float omega, float wheel_base,
                 float max_speed, float *left, float *right)
{
    float diff, max_diff, largest, scale;
    speed = Control_Clamp(speed, 0.0f, max_speed);
    /* 允许内侧轮适度反转最多 -0.06 m/s，既转得动又不剧烈倒转。 */
    max_diff = speed + 0.06f;
    diff = Control_Clamp(omega * wheel_base * 0.5f, -max_diff, max_diff);
    *left = speed - diff;
    *right = speed + diff;
    largest = fabsf(*left) > fabsf(*right) ? fabsf(*left) : fabsf(*right);
    if (largest > max_speed) {
        scale = max_speed / largest;
        *left *= scale; *right *= scale;
    }
}


