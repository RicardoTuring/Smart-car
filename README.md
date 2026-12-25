# SmartCar BlueWhite Trial

STM32F407VE 微缩赛道循迹工程。硬件为 OV5640、BMI160、AT8236 和 1.54 寸 ST7789 屏幕，赛道为蓝底白线。

## 当前工程结构

| 目录 | 内容 |
| --- | --- |
| `MY/` | `main.c`，初始化、取图、视觉调用、启停和调试显示 |
| `Code/vision.c` | 纵向扫描、横向扫描、直角判断 |
| `Code/car.c` | 转向、陀螺仪辅助、左右轮目标速度、速度闭环 |
| `Code/control.c` | 轮速 PI 和左右轮差速混合 |
| `Board/` | TIM7 控制中断、编码器、电机映射和 BMI160 配置 |
| `Lib/` | 摄像头、屏幕、陀螺仪、编码器和 STM32 驱动 |
| `Project/STM32F407.uvprojx` | Keil 工程 |

## 视觉巡线

摄像头输出 160×120 Gray8。当前白线识别参数定义在 `MY/main.c`。

```c
static const VisionConfig config = {1, 66, 5, 42, 56, 75.17f};
```

| 参数 | 当前值 | 说明 |
| --- | ---: | --- |
| `white_line` | 1 | 识别亮色白线 |
| `threshold` | 66 | 灰度大于等于此值视为白线 |
| `min_width` | 5 px | 纵向扫描允许的最小线宽 |
| `max_width` | 42 px | 纵向扫描允许的最大线宽 |
| `max_step` | 56 px | 相邻扫描行中心的最大跳变 |
| `reference_x` | 75.17 px | 车辆直行参考中心 |

视觉同时进行两种扫描。

- 逐行扫描从近端到远端提取纵向白线，计算横向误差和道路方向。屏幕上用红点显示。
- 逐列扫描从弯心向左右追踪横向白线，计算黄色点平均纵坐标 `mean_y` 和红黄两条线的拟合夹角。屏幕上用黄点显示。

直角转弯需要满足横线单侧延伸、红黄两条线夹角在 65°～115°、黄色点平均纵坐标达到 `Y=50`。如果红色来路线暂时不足，保留同方向直角判定 150ms。

```c
#define VISION_RIGHT_ANGLE_TOL 25.0f
#define VISION_STEM_MIN_POINTS 3
#define VISION_ANGLE_MEMORY_MS 150U
#define VISION_TURN_START_Y 50
```

普通弯道继续使用纵向扫描结果。双侧横线按十字路口处理，不触发左右急转。

## 转向和直角控制

普通循迹使用横向误差、误差变化率和道路方向计算角速度。

直角转弯由视觉方向和 BMI160 角速度共同决定。当前陀螺仪直角辅助已开启。

```c
#define BOARD_GYRO_TURN 1
#define CAR_CORNER_OMEGA 3.8f
#define CAR_RIGHT_CORNER_OMEGA 5.2f
#define CAR_TURN_SEARCH_DEG 85.0f
#define CAR_TURN_END_DEG 90.0f
#define CAR_TURN_TIMEOUT_MS 700U
```

右转使用更大的角速度。直角时外轮前进，内轮反转。内轮反转目标速度按外轮目标速度的 60% 计算。

```c
#define CAR_TURN_REVERSE_RATIO 0.60f
#define CAR_REVERSE_CONFIDENCE 0.50f
```

普通弯道不会使用内轮反转。十字路口也不会触发直角反转。

## 速度闭环

TIM7 每5ms调用一次控制更新。左右轮分别使用编码器测速和 PI 调节，最终输出到 AT8236。

| 参数 | 当前值 |
| --- | ---: |
| 轮径 | 0.040 m |
| 轮距 | 0.100 m |
| 左轮计数系数 | 280 |
| 右轮计数系数 | 140 |
| 速度滤波 `CAR_SPEED_ALPHA` | 0.30 |
| 起步偏置 `CAR_START_BIAS` | 0.40 |
| 直道速度 | 0.35 m/s |
| 弯道速度 | 0.32 m/s |
| 十字速度 | 0.25 m/s |
| 最高目标速度 | 0.65 m/s |
| PI 比例项 | 0.40 |
| PI 积分项 | 2.00 |
| 正向占空比上限 | 0.70 |

## 启停和保护

- 上电后等待3秒。
- 连续20帧有效识别且置信度达到60%后自动发车。
- 串口发送小写 `s` 可请求启动，发送小写 `x` 停车。
- `CAR_ENABLE_SAFETY_FAULTS` 当前为0，堵转和丢线故障状态机关闭。
- 图像失效超过300ms时输出归零。
- 图像帧过期时按弯道速度运行，取图持续失败时最终归零。

## 屏幕字段

| 字段 | 含义 |
| --- | --- |
| `ROWS` | 纵向扫描有效行数 |
| `CONF` | 视觉置信度 |
| `ERR` | 横向误差 |
| `H` | 纵向扫描得到的道路方向 |
| `A` | 红黄两线拟合夹角，`-1` 表示拟合失败 |
| `X` | 十字候选 |
| `Y` | 黄色点平均纵坐标和启动阈值 |
| `SHRP` | 当前直角方向，右转为1，左转为-1 |
| `DUTY` | 左右轮占空比乘1000 |

## 编译和烧录

Keil 工程为 `Project/STM32F407.uvprojx`。编译生成的 HEX 位于 `Project/Objects/STM32F407.hex`。

也可以运行：

```bash
python build.py
```

烧录前保持车轮架空，第一次试车先观察屏幕上的 `A`、`Y` 和 `SHRP`，再确认左右轮方向和内轮反转方向。

## 当前调参入口

- 视觉阈值、扫描宽度和直角触发条件在 `MY/main.c`、`Code/vision.h`、`Code/vision.c`。
- 速度、PI、转向、直角差速和反转比例在 `Code/car_config.h`。
- 电机方向、编码器符号和陀螺仪轴向在 `Board/board_config.h`。

README 记录的是源码当前值。实车调参后，以代码中的实际值为准。
