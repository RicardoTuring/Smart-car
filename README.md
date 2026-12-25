# SmartCar · BlueWhite_Trial

基于 STM32F407VE 的蓝底白胶带巡线智能车。OV5640 提供 160×120 灰度图，固定阈值提取白线并给出横偏、方向；竖向扫描识别横线、直角和十字；TIM7 每 5 ms 执行一次转向、双轮速度闭环和 AT8236 输出。ST7789 屏幕实时显示取图与状态，USART1 用于串口命令和日志。

> **当前试跑配置（与 2026-12-25 源码一致）**
>
> - 固定阈值 **70**（`white_line = 1`），线宽 5–42 px，`max_step = 56 px`，`reference_x = 75.17 px`。
> - 冷启动自动发车：上电计时 ≥ 3 s 后，连续 **2 帧**有效且置信度 ≥ 60% 即发车；每次上电只自动发一次。
> - **`CAR_ENABLE_SAFETY_FAULTS = 0`**：故障停车保护临时关闭，帧超时/丢线改为输出归零的软处理。试跑前请架空车轮，并准备好随时切断动力电。
> - README 参数取自当前源码；实车调参后以 `MY/main.c`、`Code/*.h`、`Board/*.h` 的实际值为准。

## 硬件

| 模块 | 配置 |
| --- | --- |
| 主控 | STM32F407VE，Keil MDK 工程 `Project/STM32F407.uvprojx` |
| 摄像头 | OV5640，DCMI 抓取 160×120 Gray8，单帧采集超时 75 ms |
| 陀螺仪 | BMI160，SPI2；`BOARD_GYRO_AXIS = 2`（Z 轴）、`BOARD_GYRO_SIGN = 1` |
| 电机驱动 | AT8236 × 2，PWM 20 kHz：左轮 TIM3 CH3/CH4（PB0/PB1），右轮 TIM9 CH1/CH2（PA2/PA3） |
| 编码器 | 左轮 TIM5 CH1/CH2（PA0/PA1），右轮 TIM1 CH1/CH2（PE9/PE11），16 位回绕差分 |
| 显示屏 | ST7789 240×240，SPI3：CLK PB3，DIO PB5，CS PA15，DC PD13，背光 PD12 |
| 调试串口 | USART1 PA9(TX)/PA10(RX)，115200 baud |
| 赛道 | 蓝底白胶带，包含直道、弯道、十字与 90° 直角 |

## 工程结构

| 路径 | 作用 |
| --- | --- |
| `MY/main.c` | 初始化、取图 → 视觉 → 提交结果、自动发车、串口日志、LCD 刷新 |
| `Code/vision.[ch]` | 水平巡线、竖向横线扫描、直角/十字候选、白点质心兜底 |
| `Code/car.[ch]`、`Code/car_config.h` | 车辆模式、转向与速度策略、全部调参值 |
| `Code/control.[ch]` | 速度斜坡、差速混合、双轮 PI |
| `Board/board_port.[ch]` | TIM7 5 ms 中断、视觉/陀螺提交、启停与状态快照 |
| `Board/board_config.h` | 左右通道、电机与编码器符号、陀螺轴向和使能 |
| `Board/motor_at8236.[ch]` | AT8236 PWM 输出与方向 |
| `Lib/` | OV5640/DCMI、BMI160、编码器、ST7789 等外设驱动 |
| `Project/` | Keil MDK 工程与 Keil 构建产物 |
| `Firmware/` | `build.py` 生成的 `BlueWhite.elf` / `.hex` / `.bin` |
| `tests/vertical_scan_test.c` | 宿主机回归测试（视觉几何 + 控制逻辑） |
| `build.py`、`f407.ld`、`syscalls.c` | ARM GCC 构建脚本、链接脚本和系统桩 |
| `Flash.cmd` | OpenOCD 通过 ST-Link SWD 烧录 `Firmware/BlueWhite.hex` |

## 控制链路

```text
OV5640 ─ CAM_CaptureFrame() ─ Vision_Process() ─ Board_SubmitVision()
                                                     │ 短临界区
                                                     ▼
TIM7 5 ms 中断 ─ Car_Tick5ms() ─ Control_Mix() ─ PI_Step() ─ Motor8236_Set() ─ AT8236
                     ▲                                       ▲
           TIM5/TIM1 编码器增量                        BMI160（可选航向保持）

前台主循环：取图 → 视觉 → 串口日志（500 ms）→ ST7789 预览（500 ms）
```

`VisionResult` 带帧序号 `sequence` 和取图起始时戳 `capture_ms`。视觉结果通过 `Board_SubmitVision()` 在短临界区交给 TIM7 中断；同一帧的微分、十字计数只在 `new_frame` 时更新，不会被重复累计。

## 视觉识别

摄像头输出 160×120 Gray8。`Vision_Process()` 由 `MY/main.c` 每帧调用，`VisionConfig` 也定义在那里：

```c
static const VisionConfig config = {1, 70, 5, 42, 56, 75.17f};
```

| 字段 | 当前值 | 说明 |
| --- | ---: | --- |
| `white_line` | 1 | 1 = 识别亮色白线（灰度 ≥ 阈值） |
| `threshold` | 70 | 固定阈值，`is_line = value >= threshold` |
| `min_width` | 5 px | 水平扫描允许的最小线宽 |
| `max_width` | 42 px | 水平扫描允许的最大线宽 |
| `max_step` | 56 px | 相邻扫描行中心的最大跳变 |
| `reference_x` | 75.17 px | 车辆摆正时的参考中心；`error_x` 以它为零点 |

### 水平巡线（主巡线）

- 从近到远扫描 21 行：`y = 110, 106, …, 30`（步长 4 px）。每行找连续亮段，只保留宽度在 `min_width..max_width`（5–42 px）内的段；在预测中心 `±max_step`（56 px）内选择离预测最近的段作为本行中心，并作为下一行的预测。第一行预测来自上一帧的近端中心，没有历史时用 `reference_x`。
- `valid_rows` 为找到窄线的行数，`confidence = valid_rows / 21`。近端行是 row 0–6，远端行是 row 14–20。
- 普通巡线要求近端 ≥ 2 行、远端 ≥ 2 行、有效行 ≥ 8：
  - `error_x = (近端平均中心 - reference_x) / 80`，胶带在画面右侧为正；
  - `heading = atan2(far_sum - near_sum, near_y - far_y) - STRAIGHT_HEADING_RAD`，`STRAIGHT_HEADING_RAD = -0.03315 rad`；向画面右侧为正；
  - `corner_candidate = |heading| > 0.35 rad`，只用于降速到弯道速度，不等同于 `sharp_turn`。
- 没有有效横线结果，且近端/远端行数不满足普通巡线条件时，进入白点质心兜底：以 2 px 步长统计 y=24–114 的亮像素，数量 ≥ 25 则 `valid = 1`、`confidence = 0.55`，用质心算 `error_x` 并置 `corner_candidate = 1`；该兜底不会产生 `sharp_turn`。不足 25 个则本帧无效。

### 竖向扫描：横线、直角与十字

只有竖向扫描确认的横线才会产生直角或十字指令。扫描从水平巡线得到的窄线左右边界出发（每行先右后左），沿列以 3 px 步长向外追踪，要求：

- 横线中心 y 在 18–90（边界容差 ±2 px），纵向厚度 3–24 px；
- 横线与下方来线相连，横向追踪的每一采样列也都是完整白段；相邻采样列中心纵向变化 ≤ 2 px，跨过来线的第一个采样允许 4 px；
- 单侧连续 ≥ 7 个采样列（≥ 21 px）才算该侧命中；
- **角度校验**：用交点下方连续 3–6 个主线中心拟合来线方向，对达到 7 列的每一侧取靠近交点的最多 9 个竖扫中心拟合横线方向。两方向须在直角 ±15° 内，即 75°–105°（`BAR_ANGLE_TOL_DEG = 15.0f`）。双侧都达到 7 列时必须分别通过。来线点不足 3 个或角度不合格时清空 `bar_y`，本帧不显示蓝色横线、不产生 `sharp_turn` / `cross_candidate`。

判定结果：

| 竖扫结果 | `VisionResult` |
| --- | --- |
| 仅右侧 ≥ 7 列 | `sharp_turn = +1`（右转），`corner_candidate = 1` |
| 仅左侧 ≥ 7 列 | `sharp_turn = -1`（左转），`corner_candidate = 1` |
| 双侧均 ≥ 7 列 | `cross_candidate = 1`，`sharp_turn = 0` |

横线有效（`bar.y >= 0` 且近端至少 1 行）时，`error_x` 改用近端各行的平均中心计算，`valid = 1`，且 `confidence` 至少提升到 0.60。

### 视觉调参项

`Code/vision.c` 顶部：`BAR_MIN_Y=18`、`BAR_MAX_Y=90`、`BAR_MIN_HEIGHT=3`、`BAR_MAX_HEIGHT=24`、`BAR_STEP_X=3`、`BAR_MIN_COLS=7`、`BAR_MAX_DY=2`、`BAR_ANGLE_TOL_DEG=15`、`STEM_FIT_ROWS=6`、`ARM_FIT_COLS=9`。

## 运动控制

### 转向

`Car_Tick5ms()` 每 5 ms 用最新一帧视觉结果计算角速度：

```text
omega = clamp(-4.0*error_x - 0.16*derivative - 1.8*heading, -3.4, +3.4)  // rad/s
```

- `CAR_STEER_KP = 4.0`，`CAR_STEER_KD = 0.16`，`CAR_HEADING_KP = 1.8`；`derivative` 为帧间横偏变化率（帧间隔需 5–100 ms，限幅 ±10，再做 0.5 的一阶平滑）。
- `sharp_turn != 0` 时直接覆盖为 `omega = -3.8 * sharp_turn`（`CAR_CORNER_OMEGA = 3.8`）；`cross_candidate` 时（包括十字确认阶段）把 `omega` 限幅到 ±0.12 rad/s。
- 发车后的前 250 ms，转向角速度按 `launch_ms / 250` 线性渐入；首 250 ms 内的转向不会满额施加。

速度档位与加速度（`Code/car_config.h`）：

| 工况 | 目标速度 |
| --- | ---: |
| 直道默认 | `CAR_SPEED_STRAIGHT = 0.35 m/s` |
| `corner_candidate` 或 `fabs(omega) > 1.0` | `CAR_SPEED_CORNER = 0.22 m/s` |
| 十字 `TRACK_CROSS` | `CAR_SPEED_CROSS = 0.25 m/s` |
| 当前帧无效或帧龄 > 70 ms | 回落到弯道速度 `0.22 m/s` |
| 差速外轮上限 | `CAR_SPEED_MAX = 0.55 m/s` |
| 加 / 减速 | `CAR_ACCEL_MPS2 = 0.85` / `CAR_DECEL_MPS2 = 1.20 m/s²` |

差速由 `Control_Mix()` 完成：`diff = clamp(omega * CAR_WHEEL_BASE_M / 2, ±(speed + 0.06))`，`target_l = speed - diff`，`target_r = speed + diff`；若单轮绝对值超过 `CAR_SPEED_MAX` 则等比缩放。内侧轮目标最低可到 `-0.06 m/s`。

转向前馈/补偿（只在 `good && TRACK_NORMAL && !cross_candidate && 帧龄 ≤ 70 ms` 时施加）：

- 普通弯按 `|omega|` 从 `CAR_TURN_FF_START = 1.0` 到 `CAR_CORNER_OMEGA = 3.8` 渐入 `turn`；`sharp_turn` 时 `turn = 1`。
- 左外轮前馈倍率 `CAR_LEFT_OUTER_FF = 2.5`（右转时左轮为外轮）；其余三个倍率 `CAR_LEFT_INNER_FF`、`CAR_RIGHT_OUTER_FF`、`CAR_RIGHT_INNER_FF` 当前均为 1.0。前馈只乘基础偏置，不改 PI 反馈。
- 基础偏置：正向 `CAR_START_BIAS = 0.10`，反向 `CAR_REVERSE_BIAS = 0.08`，按左右轮各自的前馈倍率放大。
- **急右转**（`sharp_turn = +1`）把右内轮目标设为 `-CAR_RIGHT_INNER_MPS * steer_scale = -0.12 * steer_scale m/s`，左外轮的额外偏置为 `weight * clamp(0.5 * (target_l - speed_l), 0, 0.10)`（急右转时 `weight = steer_scale`，普通弯时 `weight = turn`）。**急左转**没有对应的额外内轮反转或外轮欠速补偿。

### 速度闭环与电机输出

| 参数 | 当前值 |
| --- | ---: |
| 控制周期 | 5 ms（TIM7 更新中断） |
| 轮径 `CAR_WHEEL_DIAMETER_M` | 0.040 m |
| 轮距 `CAR_WHEEL_BASE_M` | 0.100 m |
| 每圈计数（标定）左 / 右 | 280 / 140 |
| 轮速滤波 `CAR_SPEED_ALPHA` | 0.30 |
| 双轮 PI `KP` / `KI` | 0.40 / 2.00 |
| 占空比上限 | +0.70；负向锁 −0.24 |
| 起步偏置 / 反转偏置 | 0.10 / 0.08 |

编码器增量在 TIM7 中断中按 16 位回绕做差，换算为轮速（m/s）后做一阶滤波；左右轮各跑一个 PI，积分有抗饱和处理。占空比最终再按 ±`CAR_DUTY_MAX` 限幅后写入 TIM3/TIM9 的预装载比较寄存器。`distance_m` 用两轮绝对速度的平均值积分，用于十字计时、超距和冷却判定。

起步时 `first_drive()` 会给仍未产生正向反馈的轮子加最低占空比补偿：前 4 个正向计数内按起步时间渐升；50 ms 后按该轮无反馈时间继续提高最小驱动，仍受 `CAR_DUTY_MAX = 0.70` 限制。检测到反转会取消该轮补偿。

### 十字状态机

- **进入**：`TRACK_NORMAL` 下，当前帧 `good`（valid 且 confidence ≥ `CAR_MIN_CONFIDENCE = 0.35`）、`cross_candidate` 为真且已超过冷却距离时累计 `cross_hits`；**连续 2 帧**满足后进入 `TRACK_CROSS`。
- **路口内**：默认 `BOARD_GYRO_HOLD = 0`，不启用陀螺航向保持，`omega` 被强制为 0，按 `CAR_SPEED_CROSS = 0.25 m/s` 直行。若把 `BOARD_GYRO_HOLD` 设为 1，则在陀螺有效（80 ms 内）时积分 `cross_yaw += gyro * 0.005`，并用 `omega = clamp(-3.0 * cross_yaw, ±0.5)` 做航向纠正。
- **退出**：连续 2 帧 `good`、不是十字/直角候选、`|heading| < 0.65 rad`，且距进入点 > `CAR_CROSS_ENTRY_FWD_M = 0.015 m` 后回到 `TRACK_NORMAL`，随后有 0.12 m 冷却（`CAR_CROSS_COOLDOWN_M`）。
- **兜底**：`CAR_ENABLE_SAFETY_FAULTS = 0` 时，若在十字内超过 `CAR_CROSS_MAX_MS = 900 ms` 或 `CAR_CROSS_MAX_M = 0.18 m`，会自动退回普通巡线并进入 0.12 m 冷却，避免永久锁死转向。

## 启停、串口与保护

### 冷启动自动发车

`MY/main.c`：`AUTO_START_ON_LINE = 1`、`AUTO_START_FRAMES = 2`、`AUTO_START_CONFIDENCE = 0.60`。

- 读取 `RCC->CSR` 的复位标志：**只有复位原因恰好是上电复位 `RCC_CSR_PORRSTF`** 时才允许自动发车；调试复位、看门狗复位等都会把 `autostart_done` 置位，抑制自动发车。
- 上电计时（`Board_Millis()`）达到 3000 ms 后，连续 2 帧 `valid` 且 `confidence ≥ 60%` 才调用 `Board_Start()`；任何无效帧、低置信度帧或取帧失败都会把 `start_hits` 清零。
- `Board_Start()` 还会再检查一帧：有有效视觉结果、`confidence ≥ 0.35`、`capture_ms` 距当前 ≤ 70 ms。
- 每次上电只自动发一次。自动发车成功后、串口 `s` 启动成功后，或串口 `x` 停车后，本次上电的自动发车都会取消；之后只能用 `s` 手动启动。
- 上电前把车头对正白线、清空前方。首次试车请架空车轮确认方向和自动发车逻辑；`AUTO RUN` 出现在串口表示自动发车已触发。

### 串口命令（USART1，115200 baud）

| 字符 | 行为 |
| --- | --- |
| `s` | 立即请求启动；成功回 `RUN`，当前没有有效且够新的线则回 `WAIT LINE` |
| `x` | 立即停车，输出归零，并取消本次上电的自动发车 |

命令是小写 ASCII，直接发送字符即可，不需要回车。启动后串口还会输出 `AUTO RUN`、`RUN` 等提示。

### 保护逻辑

当前 `CAR_ENABLE_SAFETY_FAULTS = 0`（试跑模式），`fault_stop()` 的故障状态机不启用，超时按下面的软处理：

| 条件 | `SAFETY_FAULTS = 0` 时的行为 |
| --- | --- |
| 无帧或 `now - capture_ms > 250 ms` | `zero_output()`：目标、占空比、PI 清零；`mode` 仍是 `RUNNING` |
| `!good` 且距上一次 `good` 帧 > 300 ms | 输出归零；300 ms 内保留转向并把 `omega` 限到 ±2.4 rad/s |
| 十字内 > 900 ms 或 > 0.18 m | 自动退出 `TRACK_CROSS`，进入 0.12 m 冷却（不是 FAULT） |
| `now - capture_ms > 70 ms` 或当前帧无效 | 目标速度降到弯道速度，前馈/额外补偿暂停 |

`CAR_ENABLE_SAFETY_FAULTS = 1` 可恢复完整故障停车：帧超时 `CAR_FRAME_STOP_MS = 120 ms`、丢线 `CAR_LOST_STOP_MS = 100 ms`（十字内 250 ms）、十字超时、编码器无反馈（起步 400 ms，正常 300 ms）都会进入 `CAR_FAULT` 并把 `target/speed/duty/no_feedback` 等写入 RAM 的 `last_stop[11]` 供 ST-Link 读取。

## 显示屏（ST7789 240×240）

`CAM_PAGE_ENABLE = 1`；`CAM_PAGE_PERIOD_MS = 500`，运行期每 500 ms 刷新，检测到横线状态变化时会提前刷新（最小间隔 150 ms）。上方显示 160×120 灰度预览：红点为 21 行水平巡线中心，蓝块为竖向扫描确认的横线（仅在 `sharp_turn` 或 `cross_candidate` 时绘制；角度不合格时 `bar_y` 已被清空，不会显示）。

| 行 | 字段 | 含义 |
| --- | --- | --- |
| 0 | `MEAN … MIN … MAX … FPS …` | 灰度均值/最小/最大、帧率 |
| 1 | `ROWS 21/21 CONF 100% ERR +0px` | 有效行数、置信度、横偏像素（`error_x × 80`） |
| 2 | `HEAD +0deg CRN 0 X 0 SHRP 0` | 来线方向、`corner_candidate`、`cross_candidate`、`sharp_turn`（-1 左 / +1 右） |
| 3 | `MODE RUN FAULT NONE` | 车辆模式与故障名（有故障变红） |
| 4 | `SPD 350/350 DUTY 280/280` | 轮速 mm/s、占空比 ×1000（左/右） |
| 5 | `TARGET 350/350 mm/s`；非 RUN 时 `THR70 WL1 W5-42 STEP56 REF75` | RUN 时显示左右目标速度，否则显示当前视觉配置 |
| 6 | `F 123 FAIL 0 AGE 5ms CAL 1` | 帧序号、取帧失败累计、帧龄、陀螺零偏是否校准完成 |

初始化失败（摄像头初始化失败或分辨率不是 160×120）时，启动页会显示错误并在 `Board_Stop()` 后进入死循环。

## 调试接口

### 串口日志

主循环每 500 ms 或故障状态变化时输出一行，例如：

```text
f=1234 fail=0 rows=21 err=-12 head=0 conf=100 mode=1 fault=NONE sl=350 sr=351 dl=280 dr=281 gyro=0 cal=1 hold=0 cr=000
```

`f` 帧序号，`fail` 取帧失败数，`rows` 有效行数，`err = error_x × 100`，`head = heading × 100 rad`，`conf` 置信度百分比，`mode` 0–3，`fault` 故障名；`sl/sr` 左右轮速 mm/s，`dl/dr` 占空比 ×1000；`gyro` mdps，`cal` 陀螺零偏是否已校准，`hold = BOARD_GYRO_HOLD`；`cr` 依次是 `corner_candidate`、`cross_candidate`、`sharp_turn`。

### SWD 调试数组

`volatile int32_t vision_dbg[7]`（`Code/vision.c`）：

| 下标 | 内容 |
| --- | --- |
| 0 | 横线中心 y（未找到为 -1） |
| 1 / 2 | 左侧 / 右侧连续列数 |
| 3 / 4 | 近端 / 远端有效行数 |
| 5 | `sharp_turn`（-1 左 / +1 右 / 0 无） |
| 6 | 当前灰度阈值（70） |

`volatile uint32_t tune_stats[14]`（`MY/main.c`）：`[0]` now ms、`[1]` seq、`[2]` 取帧失败数、`[3]` valid_rows、`[4]` error_x×8000、`[5]` heading×1000、`[6]` mode、`[7]` fault、`[8]/[9]` duty_l/duty_r×1000、`[10]` 观测到的最大帧龄 ms、`[11]` imu_samples、`[12]` reset_flags、`[13]` autostart_done。

陀螺仪上电需保持静止，累计 32 个静止样本（原始值须在 ±3000 mdps 内）完成零偏校准（`CAL=1`）。默认 `BOARD_GYRO_HOLD = 0`，只采样校准，不参与十字航向控制；改成 1 才使用上面的十字 yaw 反馈。

## 编译、烧录与测试

### Keil MDK

打开 `Project/STM32F407.uvprojx`，器件为 STM32F407VE。编译输出在 `Project/Objects/STM32F407.axf`、`STM32F407.hex`。

### ARM GCC（`build.py`）

要求 PATH 中有 `arm-none-eabi-gcc`。脚本从 uvprojx 读取源文件和头文件路径，按 Cortex-M4 hard-float、`-Os` 链接 `f407.ld`，生成：

```text
Firmware/BlueWhite.elf
Firmware/BlueWhite.hex
Firmware/BlueWhite.bin
```

```bash
python build.py
```

脚本还会断言向量表栈顶、复位向量和 `AUTO RUN` 字符串。当前仓库里的 `Firmware/BlueWhite.*` 已用该脚本从当前源码重新生成。

### 烧录

先断开电机电源并架空车轮，再执行 `Flash.cmd`，或手动运行 OpenOCD：

```bash
openocd -f interface/stlink.cfg -c "transport select swd" -f target/stm32f4x.cfg \
       -c "adapter speed 1000" \
       -c "program Firmware/BlueWhite.hex verify reset exit"
```

### 回归测试

`tests/vertical_scan_test.c` 是宿主机测试，不依赖 STM32 外设：

```bash
gcc -std=c11 -O2 -ICode tests/vertical_scan_test.c Code/vision.c Code/car.c Code/control.c -lm -o vertical_scan_test.exe
./vertical_scan_test.exe
```

覆盖 3996 组矩形/倾角/厚度场景、74 组角度与圆弧场景，以及转向、急右转内轮反转、左外轮补偿、PI 与十字状态机等控制用例。本次提交前在 WinLibs GCC 16.2 下全部通过（`0 failed out of 3996`）。

## 调参入口

- 视觉阈值、线宽、跳变、参考中心：`MY/main.c` 的 `VisionConfig config`。
- 横线尺寸与角度校验：`Code/vision.c` 的 `BAR_*`、`BAR_ANGLE_TOL_DEG`、`STEM_FIT_ROWS`、`ARM_FIT_COLS`。
- 速度、加速度、PI、转向增益、前馈倍率、保护时限：`Code/car_config.h`。
- 左右通道、电机/编码器符号、陀螺轴向与使能：`Board/board_config.h`。
- 自动发车帧数/置信度：`MY/main.c` 的 `AUTO_START_*`。
- 屏幕刷新周期与显示项：`Lib/lcd/Include/lcd_camera_page.h`、`Lib/lcd/Source/lcd_camera_page.c`。

> 旧文件 `使用说明.txt` 记录的是早期 0.12 m/s、15% 占空比的试跑说明，与当前源码不一致；以本 README 和源码为准。
