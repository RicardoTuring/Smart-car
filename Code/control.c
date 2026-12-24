#include "control.h"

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
    float error, next_i, raw;
    error = target - measured;
    next_i = p->integral + p->ki * error * dt;
    raw = p->kp * error + next_i;
    /* 输出饱和时停止同方向的积分，允许反向误差把积分拉回。 */
    if ((raw <= p->limit && raw >= -p->limit) ||
        (raw > p->limit && error < 0.0f) ||
        (raw < -p->limit && error > 0.0f)) {
        p->integral = Control_Clamp(next_i, -p->limit, p->limit);
    }
    return Control_Clamp(p->kp * error + p->integral, -p->limit, p->limit);
}
void Control_Mix(float speed, float omega, float wheel_base,
                 float max_speed, float *left, float *right)
{
    float diff, largest, scale;
    speed = Control_Clamp(speed, 0.0f, max_speed);
    /* 限制差速量，保证两个车轮的目标速度都大于或等于零。 */
    diff = Control_Clamp(omega * wheel_base * 0.5f, -speed, speed);
    *left = speed - diff;
    *right = speed + diff;
    largest = *left > *right ? *left : *right;
    if (largest > max_speed) {
        scale = max_speed / largest;
        *left *= scale; *right *= scale;
    }
}
