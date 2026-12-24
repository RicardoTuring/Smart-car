#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H

/* 低速联调初值。轮径、轮距和每圈计数由实车标定。 */
#define CAR_DT                 0.005f /* s，固定与 TIM7 的 5 ms 同步；单改会造成测速和积分比例错误。 */
#define CAR_WHEEL_DIAMETER_M    0.040f /* m，填实测正值；越大，按同样脉冲估算的速度和里程越大。 */
#define CAR_WHEEL_BASE_M        0.100f /* m，填两轮接地中心的实测间距；越大，相同转向指令的差速越大。 */
#define CAR_COUNTS_PER_REV      280.0f /* 计数/轮圈，填实测正值；越大，同样脉冲算出的速度和里程越小。 */
/* 速度用米每秒，加减速用米每二次方秒，占空比用 0～1 的比例。 */
/* 以下建议值仅用于低速试调，须按实车结果调整。 */
#define CAR_SPEED_STRAIGHT      0.12f /* m/s，首跑低速 0.10～0.12；跑稳后再升到 0.15～0.20。 */
#define CAR_SPEED_CORNER        0.08f /* m/s，首跑 0.08；减小给折角纠偏留更多时间，过低可能爬不动。 */
#define CAR_SPEED_CROSS         0.08f /* m/s，首跑 0.08；减小更从容，过低可能先触发十字超时。 */
#define CAR_SPEED_MAX           0.25f /* m/s，首跑上限 0.20～0.25；越大，两轮混合后允许的最高目标越高。 */
#define CAR_ACCEL_MPS2          0.30f /* m/s²，建议 0.20～0.40；越大起步越快，过大易打滑。 */
#define CAR_DECEL_MPS2          0.80f /* m/s²，建议 0.50～1.00；越大降档越快，故障停车另行处理。 */
#define CAR_DUTY_MAX            0.35f /* 0～1，架空初试 0.10～0.15；越大驱动力越强。低于无反馈占空比门槛时该保护无法触发。 */
#define CAR_PI_KP               1.0f /* 占空比/(m/s)，初试 0.5～1.0；越大响应越快，过高易抖动。 */
#define CAR_PI_KI               2.0f /* 占空比/m，先置 0，再试 0～2.0；越大消除稳态误差越快，过大易超调。 */
#define CAR_STEER_KP            3.0f /* rad/s 每单位归一化横偏，初试 1.5～3.0；越大纠偏越强，过高易左右摆。 */
#define CAR_STEER_KD            0.08f /* rad 每单位归一化横偏，先置 0，再试 0.02～0.10；越大阻尼越强，也更易受图像跳变影响。 */
#define CAR_HEADING_KP          1.5f /* s⁻¹，建议 0.5～1.5；越大越跟随前方胶带方向，过大可能追错远端线。 */
#define CAR_OMEGA_MAX           2.0f /* rad/s，普通转向初试 1.0～2.0；越大允许纠偏越急，急折角另设。 */
/* 帧龄从取图时戳算起；丢线时限从上一帧有效识别的时戳算起。 */
#define CAR_FRAME_WARN_MS       70U   /* ms，先保留 70 且低于停车时限；越大越晚降速，也允许用更旧的帧发车。 */
#define CAR_FRAME_STOP_MS       120U  /* ms，先保留 120；越大会延后掉帧停车，按实测帧龄与停车距离复核。 */
#define CAR_LOST_STOP_MS        100U  /* ms，先保留 100；越大允许丢线更久，也会延后停车。 */
#define CAR_CROSS_MAX_MS        1800U /* ms，先保留 1800；越大允许通过更久，和里程限值任一超限即停车。 */
#define CAR_CROSS_MAX_M         0.25f /* m，先保留 0.25；越大允许在十字模式下走更远，按实际路口标定。 */
#define CAR_CROSS_COOLDOWN_M    0.08f /* m，先保留 0.08；越大越能防同一路口重复触发，也可能漏掉紧邻的路口。 */
#define CAR_MIN_CONFIDENCE      0.35f /* 0～1，首跑放宽到 0.35 便于起步/少误停；稳定后建议 0.40～0.55。 */
#define CAR_CROSS_EXIT_ERROR    0.20f /* 归一化横偏，建议 0.15～0.25（约 12～20 px）；越大越容易接受偏离的出口。 */
#define CAR_CROSS_ENTRY_FWD_M   0.015f /* m，先保留 0.015；越大越晚开始确认出口。 */
#define CAR_CROSS_LOST_MS       250U  /* ms，先保留 250；越大越能容忍十字遮挡，但无有效线时走得更久。 */
#define CAR_STALL_MIN_DUTY      0.12f /* 0～1，先保留 0.12，须低于有效驱动限幅；越大越不容易开始累计无反馈时间。 */
#define CAR_STALL_MIN_SPEED     0.06f /* m/s，先保留 0.06；越大越多低速工况不纳入无反馈检测。 */
#define CAR_STALL_TIMEOUT_MS    500U  /* ms，先保留 500；越大越宽容起步，也越晚识别无反馈。 */
#define CAR_GYRO_MAX_AGE_MS     80U   /* ms，先保留 80；越大越晚回退到视觉，但可能使用偏旧的陀螺读数。 */
#define CAR_GYRO_CROSS_KP       3.0f  /* s⁻¹，启用后初试 1.0～3.0；越大航向纠正越强，过高易摆动。 */
#define CAR_CORNER_OMEGA        2.0f  /* rad/s，急折角初试 1.0～2.0；越大转得越急，配合折角速度调。 */
#endif
