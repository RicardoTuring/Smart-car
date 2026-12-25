#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H

/* 低速联调初值。轮径、轮距和每圈计数由实车标定。 */
#define CAR_DT                 0.005f /* s，固定与 TIM7 的 5 ms 同步；单改会造成测速和积分比例错误。 */
#define CAR_WHEEL_DIAMETER_M    0.040f /* m，填实测正值；越大，按同样脉冲估算的速度和里程越大。 */
#define CAR_WHEEL_BASE_M        0.100f /* m，填两轮接地中心的实测间距；越大，相同转向指令的差速越大。 */
#define CAR_COUNTS_LEFT       280.0f /* TIM5, hand test 282 */
#define CAR_COUNTS_RIGHT      140.0f /* TIM1, hand test 140 */
#define CAR_SPEED_ALPHA        0.30f  /* 高速下提高测速响应速度。 */
#define CAR_START_BIAS         0.10f  /* 双轮正向基础前馈。 */
#define CAR_RIGHT_INNER_MPS    0.12f  /* 急右转时右轮反向速度幅值，m/s。 */
#define CAR_RIGHT_LEFT_EXTRA_KP  0.50f /* 急右转左轮欠速补偿，每慢 0.10 m/s 加 5 个百分点。 */
#define CAR_RIGHT_LEFT_EXTRA_MAX 0.10f /* 额外补偿上限，仍受总占空比限制。 */
/* 按车轮和内外侧分别设置前馈倍率。只乘基础前馈，不乘编码器反馈或 PI。
   急右转左外轮基础前馈 0.10 × 2.00，普通右弯按幅度渐入。 */
#define CAR_LEFT_OUTER_FF       2.50f
#define CAR_LEFT_INNER_FF       1.00f
#define CAR_RIGHT_OUTER_FF      1.00f
#define CAR_RIGHT_INNER_FF      1.00f
#define CAR_REVERSE_BIAS        0.08f /* 反转基础前馈幅值 */
#define CAR_TURN_FF_START       1.00f /* rad/s，直道小修正不额外补偿 */
/* 速度用米每秒，加减速用米每二次方秒，占空比用 0～1 的比例。 */
/* 以下建议值仅用于低速试调，须按实车结果调整。 */
#define CAR_SPEED_STRAIGHT      0.35f /* m/s，大胆提至 0.35 高速巡线。 */
#define CAR_SPEED_CORNER        0.22f /* m/s，高速流畅过弯。 */
#define CAR_SPEED_CROSS         0.25f /* m/s，快速直行过十字。 */
#define CAR_SPEED_MAX           0.55f /* m/s，高速差速外轮上限。 */
#define CAR_ACCEL_MPS2          0.85f /* m/s²，加速干脆。 */
#define CAR_DECEL_MPS2          1.20f /* m/s²，入弯降速更利落。 */
#define CAR_DUTY_MAX            0.70f /* 0～1，大胆放开正转动力上限；反转锁 -0.24。 */
#define CAR_ENABLE_SAFETY_FAULTS 0    /* 0=临时关闭全部故障停车保护用于试跑；1=恢复堵转/丢线/超时保护。 */
#define CAR_LEFT_PI_KP         0.40f
#define CAR_LEFT_PI_KI         2.00f
#define CAR_RIGHT_PI_KP        0.40f
#define CAR_RIGHT_PI_KI        2.00f
#define CAR_STEER_KP            4.0f /* rad/s 每单位归一化横偏，匹配高速转向响应。 */
#define CAR_STEER_KD            0.16f /* rad 每单位归一化横偏，加大阻尼防高速画龙更丝滑。 */
#define CAR_HEADING_KP          1.8f /* s⁻¹，适当预判前方胶带方向。 */
#define CAR_OMEGA_MAX           3.4f /* rad/s，高速普通弯道角速度上限。 */
/* 帧龄从取图时戳算起；丢线时限从上一帧有效识别的时戳算起。 */
#define CAR_FRAME_WARN_MS       70U   /* ms，先保留 70 且低于停车时限；越大越晚降速，也允许用更旧的帧发车。 */
#define CAR_FRAME_STOP_MS       120U  /* ms，先保留 120；越大会延后掉帧停车，按实测帧龄与停车距离复核。 */
#define CAR_LOST_STOP_MS        100U  /* ms，先保留 100；越大允许丢线更久，也会延后停车。 */
#define CAR_CROSS_MAX_MS        900U  /* ms，缩短十字强制直行最长时间，防止锁死转向。 */
#define CAR_CROSS_MAX_M         0.18f /* m，超过 18cm 自动退出十字模式恢复正常寻线。 */
#define CAR_CROSS_COOLDOWN_M    0.12f /* m，退出十字后的防重复触发冷却距离。 */
#define CAR_MIN_CONFIDENCE      0.35f /* 0～1，首跑放宽到 0.35 便于起步/少误停；稳定后建议 0.40～0.55。 */
#define CAR_CROSS_EXIT_ERROR    0.20f /* 归一化横偏，建议 0.15～0.25（约 12～20 px）；越大越容易接受偏离的出口。 */
#define CAR_CROSS_ENTRY_FWD_M   0.015f /* m，先保留 0.015；越大越晚开始确认出口。 */
#define CAR_CROSS_LOST_MS       250U  /* ms，先保留 250；越大越能容忍十字遮挡，但无有效线时走得更久。 */
#define CAR_STALL_MIN_DUTY      0.06f /* 0～1，须低于有效驱动限幅；越大越不容易开始累计无反馈时间。 */
#define CAR_STALL_MIN_SPEED     0.06f /* m/s，先保留 0.06；越大越多低速工况不纳入无反馈检测。 */
/* 起步时仅对仍未产生正向脉冲的轮子限时补偿。 */
#define CAR_FIRST_FEEDBACK_MS   400U
#define CAR_ASSIST_BEGIN_MS     50U
#define CAR_ASSIST_FULL_MS      200U
#define CAR_STALL_TIMEOUT_MS    300U  /* ms，先保留 300；越大越宽容起步，也越晚识别无反馈。 */
#define CAR_GYRO_MAX_AGE_MS     80U   /* ms，先保留 80；越大越晚回退到视觉，但可能使用偏旧的陀螺读数。 */
#define CAR_GYRO_CROSS_KP       3.0f  /* s⁻¹，启用后初试 1.0～3.0；越大航向纠正越强，过高易摆动。 */
#define CAR_CORNER_OMEGA        3.8f  /* rad/s，高速急折角干脆转向。 */
#endif
