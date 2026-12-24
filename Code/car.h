#ifndef CAR_H
#define CAR_H
#include <stdint.h>
#include "control.h"
#include "vision.h"
typedef enum { CAR_READY, CAR_RUNNING, CAR_STOPPED, CAR_FAULT } CarMode;
typedef enum { TRACK_NORMAL, TRACK_CROSS, TRACK_EXIT } TrackMode;
typedef enum { FAULT_NONE, FAULT_FRAME_TIMEOUT, FAULT_LINE_LOST,
               FAULT_CROSS_TIMEOUT, FAULT_ENCODER_LEFT, FAULT_ENCODER_RIGHT } CarFault;
typedef struct {
    CarMode mode;
    TrackMode track;
    CarFault fault;
    SpeedPI left_pi, right_pi;
    VisionResult vision;
    uint32_t last_frame_ms, last_valid_ms, cross_start_ms;
    uint8_t have_frame, new_frame, have_derivative;
    uint8_t cross_hits, exit_hits;
    uint8_t gyro_valid, cross_gyro;
    uint32_t gyro_ms, no_feedback_l_ms, no_feedback_r_ms;
    float speed_l, speed_r, distance_m, cross_start_m, cooldown_until_m;
    float error_last, derivative, omega, held_omega, base_speed;
    float target_l, target_r, duty_l, duty_r;
    float entry_x, gyro_rad_s, cross_yaw;
    uint8_t moved_l, moved_r;
    uint32_t launch_ms;
    int8_t turn_dir, turn_block; /* +1 右，-1 左。退出后阻止同一横线重复触发。 */
    uint8_t turn_exit_hits;
    uint32_t turn_start_ms;
    float turn_deg; /* 沿当前转向累计的角度，左右转正常时都递增。 */
} Car;
void Car_Init(Car *car);
/* 前台经 Board_SubmitVision() 在短临界区发布结果；Car_Tick5ms() 由 TIM7 调用。 */
void Car_SetVision(Car *car, const VisionResult *vision);
void Car_SetGyro(Car *car, float rate_rad_s, uint32_t now_ms);
int Car_Start(Car *car, uint32_t now_ms);
void Car_Stop(Car *car);
void Car_Tick5ms(Car *car, int32_t delta_l, int32_t delta_r, uint32_t now_ms);
#endif
