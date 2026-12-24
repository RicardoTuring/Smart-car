#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H
/* 通道 1 对应 U6/TIM5，通道 2 对应 U7/TIM1。架空车轮确认左右和正方向。 */
#define BOARD_LEFT_CHANNEL  1 /* 只用 1 或 2；切换会交换左右轮逻辑映射。 */
#define BOARD_MOTOR1_SIGN   -1 /* 只用 ±1；翻转通道 1 的电机驱动方向。 */
#define BOARD_MOTOR2_SIGN   1 /* 只用 ±1；翻转通道 2 的电机驱动方向。 */
#define BOARD_ENCODER1_SIGN -1 /* 只用 ±1；翻转通道 1 计数符号，手动前拨应为正。 */
#define BOARD_ENCODER2_SIGN -1 /* 只用 ±1；翻转通道 2 计数符号，手动前拨应为正。 */
/* 车体逆时针转时应为正。先从串口核对轴与符号，再启用十字航向反馈。 */
#define BOARD_GYRO_AXIS       2 /* 只用 0/1/2，对应 X/Y/Z；选安装后与车体竖直方向同轴的一项。 */
#define BOARD_GYRO_SIGN       1 /* 只用 ±1；翻转角速度符号，俯视逆时针旋转时串口 gyro 应为正。 */
#define BOARD_GYRO_HOLD       0 /* 仅控制十字航向反馈。 */
#define BOARD_GYRO_TURN       1 /* 1 开启左右直角辅助，0 恢复纯视觉急转。 */
#endif
