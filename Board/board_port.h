#ifndef BOARD_PORT_H
#define BOARD_PORT_H
#include "car.h"
void Board_Init(void);
uint32_t Board_Millis(void);
void Board_SubmitVision(const VisionResult *result);
void Board_SubmitGyro(float rate_rad_s, uint32_t sample_ms);
int Board_Start(void);
void Board_Stop(void);
/* 前台读取中断状态的快照，包含模式、故障、左右轮速和占空比。 */
typedef struct {
    CarMode mode;
    CarFault fault;
    float speed_l, speed_r, duty_l, duty_r;
    float target_l, target_r;
} BoardStatus;
void Board_GetStatus(BoardStatus *status);
#endif
