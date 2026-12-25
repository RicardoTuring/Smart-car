#ifndef MOTOR_AT8236_H
#define MOTOR_AT8236_H
void Motor8236_Init(void);
/* U6/U7 的有符号有效占空比，范围 -1～1，零表示制动。 */
void Motor8236_Set(float channel1, float channel2);
#endif
