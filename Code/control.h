#ifndef CONTROL_H
#define CONTROL_H
typedef struct {
    float kp, ki, integral, limit;
} SpeedPI;
/* 轮速目标和实测值用米每秒；PI_Step 返回有符号的占空比。 */
float Control_Clamp(float x, float low, float high);
float Control_Ramp(float old_value, float target, float rate, float dt);
void PI_Init(SpeedPI *p, float kp, float ki, float limit);
float PI_Step(SpeedPI *p, float target, float measured, float dt, float signed_bias);
void PI_Reset(SpeedPI *p);
void Control_Mix(float speed, float omega, float wheel_base,
                 float max_speed, float *left, float *right);
#endif
