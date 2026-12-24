# 本节课代码位置

本节课学习屏幕、编码器和 BMI160 的初始化、数据读取与屏幕显示。

- `MY/main.c`：初始化外设、读取结果、显示数值。
- `Lib/lcd/Source/lcd_spi_154.c`：屏幕初始化和文字、数字绘制。
- `Lib/motor/Source/encoder.c`：硬件编码器计数、5 ms 采样、100 ms 汇总。
- `Lib/imu/Source/bmi160.c`：BMI160 初始化、六轴读取与单位换算。
- `Lib/system/Source/delay.c`：初始化所需延时与主循环刷新等待。

当前课堂应用直接写在 `MY/main.c`，`Code/` 暂无参与编译的源文件。
