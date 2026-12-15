# step2 点灯

## 工程

`check01_LED/` —— 板载 LED（PA8）1Hz 闪烁。

## 接线

只接 ST-Link：3V3、GND、DIO、CLK，**不接电池**。

## 烧录

1. Keil 打开 `check01_LED/gc.uvprojx`
2. Device=STM32F103RC，启动文件 `startup_stm32f10x_hd.s`
3. F7 编译 → F8 下载

## 现象

- 板子上的 LED1（PA8）亮 0.5 秒、灭 0.5 秒
- 电源灯 PWR 常亮

## 用途

确认：供电、复位、时钟、SWD 下载、GPIO 输出都正常。

