# 固件说明

## 目录

- `step0_led/` —— 最小验证：PA8 板载 LED 闪烁

## 为什么只有这一步

主控新板在途（旧板已退货）。这一步只验证三件事：

1. 板子供电正常（PWR 灯亮）
2. 时钟、复位正常（程序能跑起来）
3. SWD 下载链路正常（能烧进去）

灯闪 = 以上三条全部通过。

## 怎么编译

1. 用卖家提供的“点亮板载 LED”例程工程作为模板（Keil MDK，标准库）
2. 工程设置改成 RCT6：
   - `Options for Target → Device`：**STM32F103RC**
   - `C/C++ → Define`：`USE_STDPERIPH_DRIVER, STM32F10X_HD`
   - 启动文件换成 `startup_stm32f10x_hd.s`
   - Flash 算法选 256K
3. 把 `step0_led/main.c` 覆盖工程里的 `User/main.c`
4. 编译、下载

## 接线

| 信号 | 接 |
|---|---|
| SWDIO | J1 的 PA13 |
| SWCLK | J1 的 PA14 |
| 3V3 | J1 的 3V3 |
| GND | J1 的 GND |

用 ST-Link 的 3.3V 供电即可，不需要电池。

## 第二段：test_motor（固定车控）

文件：`stm32f103rct6/user/main.c`，替换工程里的 main.c 即可。

- 两轮前进 50%（2s）→ 停 1s → 后退 50%（2s）→ 停 1s，循环
- 只用 TIM2 CH1/CH2（PA0/PA1）和方向脚（PA4/PA5、PB0/PB1）
- STBY 必须外部接 3.3V
- 轮子方向反了：把该电机 1/6 脚对调，或改代码里的方向电平

## 现象

- PA8 的 D1 灯以约 2.5Hz 闪烁（亮 200ms、灭 200ms）
- 电源灯 D2 常亮

## 失败排查

| 现象 | 原因 |
|---|---|
| 完全不亮 | 下载没成功、ST-Link 接线错、BOOT0 被拉高 |
| 只有电源灯亮 | 程序没跑起来，检查 Device/宏/启动文件 |
| 灯常亮不闪 | 时钟配置错或卡在延时里 |

