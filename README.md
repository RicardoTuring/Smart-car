# SmartCar — BlueWhite_Trial (thr=72)

STM32F407VE 智能车循迹工程（OV5640 + BMI160 + AT8236 + ST7789），当前分支保存为**固定阈值 `72` 水平巡线 + 垂直扫线版本**。

## 硬件配置
| 项目 | 参数 |
| --- | --- |
| 主控 | STM32F407VE |
| 摄像头 | OV5640（160×120 灰度） |
| 陀螺仪 | BMI160 |
| 电机驱动 | AT8236（TIM3/TIM9, 20kHz） |
| 显示屏 | ST7789（运行期每 500ms 实时预览） |
| 赛道 | 蓝底白胶带微缩闭环赛道（含十字、90° 直角、120° 六边形） |

## 关键控制参数快照
- **视觉 (`MY/main.c` / `Code/vision.c`)**：
  - 固定阈值：`72`（`white_line = 1`）
  - 线宽范围：`5 ~ 42 px`，`max_step = 56 px`，`reference_x = 75.17f`
  - 保留 y=110～30 的 21 行水平巡线，用选中的窄线边界定位左右竖扫列。横线中心 y=18～90（边界容差 2 px），厚度 3～24 px。从来线边缘每隔 3 px 向外检查，连续至少 7 列才算该侧有横线。参数见 Code/vision.c 的 BAR_*。
  - 仅左侧命中时左转，仅右侧命中时右转，双侧命中为十字候选，连续两帧确认后直行。无横线时使用原近远端巡线或白点质心横偏，白点数量差不触发急转。
  - SWD 的 vision_dbg[0..6] 依次为横线 y（未命中为 -1）、左列数、右列数、近端行数、远端行数、急转方向和灰度阈值。
- **速度与动力 (`Code/car_config.h` / `Code/control.c`)**：
  - `CAR_SPEED_STRAIGHT = 0.35f` m/s
  - `CAR_SPEED_CORNER = 0.22f` m/s
  - `CAR_SPEED_CROSS = 0.25f` m/s
  - `CAR_SPEED_MAX = 0.55f` m/s
  - `CAR_ACCEL_MPS2 = 0.85f` / `CAR_DECEL_MPS2 = 1.20f`
  - `CAR_DUTY_MAX = 0.70f`，内轮反转上限 `-0.24f`，`max_diff = speed + 0.06f`
- **闭环与转向**：
  - `CAR_PI_KP = 0.40f`，`CAR_PI_KI = 2.00f`，`CAR_SPEED_ALPHA = 0.30f`
  - `CAR_STEER_KP = 4.0f`，`CAR_STEER_KD = 0.16f`，`CAR_HEADING_KP = 1.8f`
  - `CAR_OMEGA_MAX = 3.4f`，`CAR_CORNER_OMEGA = 3.8f`，`CAR_MIN_CONFIDENCE = 0.35f`
- **保护逻辑 (`Code/car.c`)**：
  - `CAR_ENABLE_SAFETY_FAULTS = 0`（试跑模式下已改为软停车）
  - 丢线 `300ms` / 帧超时 `250ms` 自动归零停稳；十字 `900ms` / `0.18m` 自动退出

## 编译与烧录
```bash
python build.py
```
生成 `Firmware/BlueWhite.hex` / `BlueWhite.elf` / `BlueWhite.bin`，通过 `Flash.cmd` 或 OpenOCD SWD 烧录：
```bash
openocd -f interface/stlink.cfg -c "transport select swd" -f target/stm32f4x.cfg -c "adapter speed 1000" -c "program Firmware/BlueWhite.hex verify reset exit"
```
> 仅在完全断电冷启动（`RCC_CSR_PORRSTF`）后等待 3 秒并连续识别白线 20 帧（置信度 ≥ 60%）自动发车。
