# 1.54 寸 240×240 ST7789 SPI 液晶屏驱动移植说明

参考例程：`F407VET6\【1】参考例程\标准库\彩色液晶屏驱动-基于1.54寸240x240分辨率`
移植目标：本工程 `Drive` 文件夹（StdPeriph 标准库 / Keil MDK / microlib）

## 一、新增的文件

| 位置 | 文件 | 说明 |
|------|------|------|
| `Drive\Include` | `lcd_spi_154.h` `lcd_fonts.h` `lcd_image.h` | 驱动头文件 |
| `Drive\Source`  | `lcd_spi_154.c` `lcd_fonts.c` `lcd_image.c` | 驱动源文件（字模、图片数据） |
| `MY`            | `LCD_Test.c` `LCD_Test.h` | 测试程序，验证通过后可删除 |

Keil 工程（`Project\STM32F407.uvprojx`）已做两处改动：
1. `Drive` 组加入上面 6 个文件；
2. `STM32` 组加入 `stm32f4xx_spi.c`（SPI 库，必须加，否则链接报错）。

## 二、接线（与核心板网络名一致，未改动任何引脚）

| 屏幕 | STM32 | 备注 |
|------|-------|------|
| SCK  | PB3   | SPI3_SCK，复用功能 AF6 |
| SDA  | PB5   | SPI3_MOSI，复用功能 AF6 |
| CS   | PA15  | 普通 GPIO 输出 |
| DC   | PD13  | 普通 GPIO 输出 |
| BLK  | PD12  | 高电平点亮 |
| RES  | —     | 模块自带复位电路，驱动不控制（板上 LCD_RST_PC2 网络未使用） |

- SPI3 挂在 APB1（42MHz），2 分频 → **21MHz**，与原例程一致。
- PB3/PA15 复位后是 JTAG 引脚，被本驱动占用后只能用 **SWD** 调试（本工程本来就用 SWD，无影响）。
- 与 LED（PC0）、PWM（PC6）无引脚冲突。

## 三、调用顺序（重要）

```c
Delay_Init();        // 必须先初始化 SysTick 毫秒延时
Delay_us_Init();
LED_Init();
SPI_LCD_Init();      // 屏幕初始化，内部用 Delay_ms() 做 5ms / 120ms 复位延时
LCD_xxx(...);        // 之后才能显示
```

驱动把原例程里"空循环凑时间"的 `LCD_Delay()` 换成了工程统一的 `Delay_ms()`：
原例程的 `LCD_Delay(120)` 实际只有约 18ms，达不到 ST7789 要求的 120ms 复位时间；
**如果没先执行 `Delay_Init()` 就调用 `SPI_LCD_Init()`，程序会卡死在 `Delay_ms()` 的 while 循环里（无任何输出）。**

## 四、显示中文的注意事项（重要）

`LCD_DisplayChinese()` 是把字符串的 GBK 双字节编码和字模表里的索引**逐字节比较**，所以：

1. **含中文的 .c/.h 文件必须保存成 GBK / ANSI(936) 编码**，用 UTF-8 保存会导致中文完全不显示；
2. 只能显示字模表里已有的汉字（见 `lcd_fonts.c`）：
   - `CH_Font12/16/20/24/32` 目前都只有 5 个预置汉字（鹿、小、班、科、技，实际字模数组为 `Chinese_1212/1616/2020/2424/3232`，第一维大小 5）；
   要显示别的汉字，需要自己往 `lcd_fonts.c` 的字模表里加。
3. **显示中文前必须先 `LCD_SetTextFont(&CH_Font24)`**：`SPI_LCD_Init()` 只默认设置了 ASCII 字体，
   没设置中文字体就调用 `LCD_DisplayText()` 显示中文，`LCD_CHFonts` 是空指针，会直接硬件异常。

## 五、移植时修正的两处原例程缺陷

代码里都用中文注释 `移植修正：...` 标注了，原例程的其它逻辑未改动。

1. **`LCD_DrawImage()` 缓冲区溢出**（`lcd_spi_154.c`）
   原来按 `height` 计算缓冲区行数：`Buff_Height = 1024 / height`，一次写入 `width*Buff_Height` 个元素。
   只要图片**宽大于高**就会写穿 `LCD_Buff[1024]`（例：100×50 → 20×100 = 2000 个元素）。
   现改为按 `width` 计算，并增加 `width/height == 0` 的保护。

2. **`LCD_DisplayChinese()` 未找到汉字时的越界访问**（`lcd_spi_154.c`）
   原来字模表里没有该汉字时，`addr` 未赋值就用来取字模（地址随机，可能硬件异常），且比较循环会多读一行字模表。
   现改为：找不到直接返回（该字位置留空），并修正越界判断。

这两处测试程序都用不到，但显示任意中文/任意尺寸图片时会踩到。

## 六、验证情况

Keil 全编译（Rebuild）：**0 Error(s), 0 Warning(s)**
`Code=11298  RO-data=30738  RW-data=156  ZI-data=3092`
≈ Flash 42KB / 512KB，RAM 3.2KB / 128KB，余量充足。

`main()` 目前只做最小验证：黑底白字，在屏幕中央显示 **hello**（32×16 ASCII 字体，坐标 80,104）。
想跑完整测试：把 `main.c` 第 47 行的 `//	LCD_Test_Run();` 取消注释即可，它会循环播放 7 组测试：
刷屏（8 种背景色）→ 字符（ASCII 5 种字号 + 中文 5 种字号）→ 整数/小数/补空格/补 0 →
颜色（RGB 渐变条 + 深浅色块）→ 图形（直线/矩形/圆/椭圆）→ 图片（4 张 83×83）→ 四个显示方向。

> 说明：不调用 `LCD_Test_Run()` 时，链接器会自动删掉没用到的字模表和图片（Flash 只占约 13.6KB）；
> 取消注释后会回到约 42KB，这是链接器的正常行为，不是报错。

## 七、验证完想删掉测试程序

删除 `MY\LCD_Test.c`、`MY\LCD_Test.h`，再去掉 `main.c` 里的
`#include "LCD_Test.h"` 和 `LCD_Test_Run();` 两行即可，驱动本身不受影响。
原来的 LED 呼吸灯三种模式（`Breath_LED_GPIOmode/PWMmode/TimerMode`）都还在，取消注释即可恢复。

## 八、顺带发现（与本次移植无关的工程遗留问题）

- **下载算法不对**：`Project\STM32F407.uvoptx` 里 ST-Link 的 Flash 算法是 `STM32F4xx_1024.FLM`（1MB 版），
  而芯片是 512KB 的 STM32F407VET6。如果下载报错，去
  `Options for Target → Debug → Settings → Flash Download` 换成 `STM32F4xx_512.FLM`。
- **输出文件名**是 `STM32F429.axf`（工程从 F429 例程复制而来），不影响运行，可在 Target → Output 里改名。
- **`Drive\Include\GPIO.h`** 里 `LED_ON/LED_OFF/LED_Toggle` 用了未定义的 `LED1_PORT/LED1_PIN`，
  目前没人用所以能编译，一旦使用就会报错。

---

## 九、核心板“插线 SPI-LCD” 5 针接口（备用方案，3 线 9 位模式）

核心板 USB-C 旁边的黄色 5 针排针（丝印 CLK / DIO / CS / GND / +5V）用于插线连接 1.54 寸 240x240 ST7789 小屏。它只有 3 根信号线，没有 DC 和背光引脚，所以走 ST7789 的 3 线 9 位串行接口：每个字节 = 1 位 D/C（0=命令，1=数据）+ 8 位数据，高位在前。

接线（直插，无需改线）：

| 插线屏 5 针 | STM32 | 说明 |
|---|---|---|
| CLK | PB3 | SPI3_SCK（AF6），21MHz |
| DIO | PB5 | SPI3_MOSI（AF6），单线只发 |
| CS | PA15 | 普通 GPIO 输出，低有效 |
| GND | GND | 地 |
| +5V | +5V | 模块电源（排针丝印 +5V） |

驱动开关在 `Lib/lcd/Include/lcd_spi_154.h`：

```c
#define LCD_SPI_3WIRE   1   /* 1=插线 5 针 3 线 9 位（默认）；0=旧 FPC 4 线（要 DC=PD13、BLK=PD12） */
```

实现要点（`lcd_spi_154.c`）：

- `LCD_3Wire_SendByte(dc, data)`：STM32F4 的 SPI 只有 8/16 位帧，用 8 位 SPI 连发 2 个字节 = `(dc<<7)|(data>>1)`、`data<<7`，取前 9 个时钟作为 9 位帧；发完立刻拉高 CS，把多余 7 个时钟丢掉。命令、参数、画点走这个“单字节模式”。
- `LCD_3Wire_PackData8()`：把 8 个数据字节拼成 9 个线上字节（8 x 9bit = 72bit）连续发送，CS 全程拉低，用于清屏、填充、字符和灰度图批量刷屏，速度接近单字节模式的 1.8 倍。
- 插线屏没有 RES 引脚：`SPI_LCD_Init()` 先等 50ms，发 `0x01`（SWRESET）后再等 150ms，然后执行原初始化序列。
- 3 线模式下适配了常用接口：`SPI_LCD_Init`、`LCD_Clear`、`LCD_ClearRect`、`LCD_FillRect`、`LCD_DisplayString`（ASCII 字库）、`LCD_DrawPoint`、`LCD_DisplayGray8`、`LCD_DisplayGray8Rotated`；带 DMA 的 `LCD_Display*Lines` / `*Edges` 接口仍是 4 线专用，本工程没有调用。
- 3 线模式不配置也不使用 DC(PD13)、BLK(PD12)，不占其它 IO。

### 摄像头初始化监视（MY/main.c + lcd_camera_page.c）

上电顺序改为：`Delay_Init -> DebugUart_Init -> CameraPage_Init（LCD）-> Board_Init -> BMI160 -> CAM_Init`。LCD 先初始化，所以摄像头出问题时屏幕也能直接显示：

| 屏幕显示 | 含义 |
|---|---|
| `CAMERA MONITOR` / `LCD: SPI3 3WIRE 240x240` / `CAM: INITIALIZING...` | LCD 已工作，正在初始化摄像头 |
| `CAMERA INIT OK` / `SIZE 160x120 GRAY8` / `WAIT FIRST FRAME...` | 摄像头初始化成功，等待第一帧（随后自动切到参数页） |
| `CAMERA INIT FAILED` / `ERR CODE nn` / 错误名（如 `SCCB NO ACK`、`ID MISMATCH`）/ `SYSTEM HALTED`（红色） | 摄像头初始化失败，停在此页；串口同时打印 `CAM INIT FAILED err=...` |
| `CAMERA SIZE FAILED` / `GOT ...` / `BUF ... NEED 19200` / `SELECT 160x120 GRAY8`（红色） | 摄像头已应答，但输出尺寸/格式不是 160x120 Gray8 |

初始化成功后主循环每 200ms 调 `CameraPage_Update()` 显示原来的摄像头参数页（灰度预览 + 21 行中心红点 + ROWS/CONF/ERR/HEAD/MODE/SPD/THR/帧龄/校准）；只要看到这一页，就说明摄像头初始化已经成功。

`CameraPage_BootScreen(head, l1..l4, head_color, body_color)` 可随时在 main 里复用，显示 1 行标题（最多 19 字符）+ 4 行正文（每行最多 30 字符），全是 ASCII。

### 上电看不到屏幕内容时排查顺序（3 线 5 针屏）

1. 确认 5 根线顺序：排针丝印 `CLK / DIO / CS / GND / +5V`，屏幕模块同名对接（模块 SCL 接 CLK，SDA/DIN 接 DIO，VCC 接 +5V，GND 接 GND）。插反、错位会白屏或不亮。
2. 断电用万用表通断档确认核心板 CLK<->PB3、DIO<->PB5、CS<->PA15 没有接反/断路；若核心板 5 针座实际走了别的 IO，以实测为准改 `lcd_spi_154.h` 里的引脚宏。
3. 本节方案要求 `LCD_SPI_3WIRE` 为 1 且屏幕是 5 针 3 线 9 位屏；8 针 4 线屏见第十章（当前实车默认）。
4. 屏幕完全不亮先看背光：插线屏背光由模块自己常亮，不亮查 +5V/GND。
5. 背光亮但白屏/花屏：先把 `SPI_BaudRatePrescaler_2`（21MHz）改成 `SPI_BaudRatePrescaler_4` 降速验证；再核对模块是否为 ST7789 240x240、3 线 9 位。

---

---

## 十、实车最终接线：鹿小班 1.54 寸屏 10 针 FPC 直插核心板（当前默认，LCD_SPI_3WIRE = 0）

### 10.1 实车连接方式（2026-12-23 第二次核对照片）

- 屏幕背面是“鹿小班 LUXIAOBAN”转接板，顶部有 8 个未焊排针的测试焊盘，丝印为：**3V3 / GND / SCL / GND / SDA / DC / CS / BL**（没有 RES，两个 GND，标准 4 线 SPI）。
- 转接板下方是 10 针 FPC 座（丝印 10..1），白色 10 芯 FPC 排线另一端直接插在**核心板的白色 FPC 座“SPI-LCD”**上。这才是这套核心板/屏幕的原生连接方式，10 根线里已经包含 3V3、GND、SCL、SDA、DC、CS、BL 等全部信号，**不需要再飞线**。
- 核心板黄色 5 针排针（CLK/DIO/CS/GND/+5V）是同一组 SPI 信号的另一种插线引出方式，FPC 方案不用它。
- 底板 H1（2x9）仍然是摄像头 DCMI 接口；实拍里车上的 8 根彩虹线是原有摄像头线束，保持不动。屏幕转接板顶部的 8 个测试焊盘没有焊排针，屏幕只通过 10 针 FPC 连接。

### 10.2 信号与引脚对应（与原厂驱动 LXB 一致）

| 屏幕信号（转接板焊盘丝印） | STM32 引脚 | 说明 |
|---|---|---|
| SCL | PB3 | SPI3_SCK，AF6 |
| SDA | PB5 | SPI3_MOSI，AF6，单线只发 |
| CS | PA15 | 普通 GPIO，低有效 |
| DC | PD13 | 普通 GPIO，0=命令 1=数据 |
| BL | PD12 | 高电平开背光（初始化末尾拉高） |
| 3V3 | 3.3V | 由核心板 FPC 座供电 |
| GND | GND | 由核心板 FPC 座供电 |

- 这 5 个 IO 在底板原理图 P1 上都是悬空的（无底板网络冲突），只在核心板 FPC 座内部走线。
- 屏幕没有 RES 引脚：`SPI_LCD_Init()` 开头 50ms 等待 + SWRESET(0x01) + 150ms 软件复位。

### 10.3 之前不亮的原因

1. 第一次改造按“5 针 3 线 9 位”写（`LCD_SPI_3WIRE = 1`），没有驱动 DC，而这块 10 针 FPC 屏是 4 线 SPI（需要 DC）。
2. 第二次改造按“8 针排线飞线”把 DC/BLK 改到了 PC10/PC11，但实际屏是通过 10 针 FPC 直插核心板 SPI-LCD 座，DC/BLK 走的是 PD13/PD12，所以仍不会亮。
3. 正确配置：`LCD_SPI_3WIRE = 0` + 原厂引脚 SCK=PB3、SDA=PB5、CS=PA15、DC=PD13、BL=PD12。

### 10.4 本轮代码改动

- `lcd_spi_154.h`：`LCD_SPI_3WIRE = 0`；DC=PD13、BLK=PD12（恢复原厂引脚）；SCK=PB3、SDA=PB5、CS=PA15。
- `lcd_spi_154.c`：SPI3 分频 4（10.5MHz，跑通后可改回 `SPI_BaudRatePrescaler_2` 21MHz）；`SPI_LCD_Init()` 开头统一 50ms + 拉低 CS + SWRESET(0x01) + 150ms；初始化末尾 `LCD_Backlight_ON`（PD12）。
- `MY/main.c`：启动页第二行 `LCD: SPI3 4WIRE 240x240`。

### 10.5 10 针 FPC 直插后的上电检查顺序

1. 确认 FPC 排线两端都插到底、锁扣压紧、蓝边/金手指方向没有插反或错位（核心板座和屏幕座各有一个锁扣）；断电万用表量 FPC 的 3V3 与 GND 不短路。
3. 上电：背光应先亮（PD12 被拉高），屏幕出现 `CAMERA MONITOR / LCD: SPI3 4WIRE 240x240 / CAM: INITIALIZING...`，随后因摄像头未接显示红色 `CAMERA INIT FAILED ... SYSTEM HALTED`——能显示这一页就说明 LCD 已通。
4. 若背光不亮：检查 FPC 是否插反/错位，量 PD12 是否有高电平输出（或 FPC 对应 BL 脚）。
5. 若背光亮但全黑/花屏：确认 FPC 方向、确认屏幕确实是 ST7789 240x240；可把分频改为 `SPI_BaudRatePrescaler_8` 再试。
6. 若画面方向或颜色不对：调 `LCD_SetDirection()` 或初始化里的 0x36 / 0x21 指令，不影响“摄像头初始化成功”的监视功能。
