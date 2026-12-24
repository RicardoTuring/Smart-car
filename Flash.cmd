@echo off
cd /d "%~dp0"
title STM32F407VE - BlueWhite_Trial
echo Flash Firmware\BlueWhite.hex via ST-Link SWD. Disconnect motor power first.
echo AUTO START on white line after power cycle. Keep wheels clear.
choice /C YN /N /M "Replace firmware on the connected STM32F407VE? [Y/N] "
if errorlevel 2 exit /b
if not exist Firmware\BlueWhite.hex exit /b 1
openocd -f interface/stlink.cfg -c "transport select swd" -f target/stm32f4x.cfg -c "adapter speed 1000" -c "gdb port disabled" -c "telnet port disabled" -c "tcl port disabled" -c "program Firmware/BlueWhite.hex verify reset exit"
if errorlevel 1 (echo FLASH FAILED - check probe and power) else (echo FLASH AND VERIFY OK)
pause
