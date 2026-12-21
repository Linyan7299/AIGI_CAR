# AEAI 小车 · 最终地面站与底盘控制

无人机方向嵌入式软件组终轮考核项目。

载体：R3X 四轮两驱底盘；主控：STM32F103RCT6；无线：HC-05；执行：TB6612；
姿态：MPU6050；显示：0.96 寸 OLED。

> **最终版在 `delivery/step11_最终版/`。**
> 之前的 `step08_地面站与模拟`（Tkinter 旧地面站 + 模拟 + 手机端）和
> `step09_整车固件`（旧固件）保留为开发历史；最终通信协议、界面和操作方式
> 以 step11 为准。

## 最终版（step11）

| 内容 | 位置 |
|---|---|
| 桌面地面站源码与说明 | `delivery/step11_最终版/groundstation/` |
| 可直接运行的桌面程序 | `delivery/step11_最终版/groundstation/dist/AEAI_GroundStation/AEAI_GroundStation.exe` |
| Keil 整车固件 | `delivery/step11_最终版/car/gc.uvprojx` |
| 已编译 hex | `delivery/step11_最终版/firmware.hex` |
| 最终版说明 | `delivery/step11_最终版/README.md` |
| 引脚核对与 ST-Link 接线 | `delivery/step11_最终版/引脚对应检查.md` |
| 软件侧自检记录 | `delivery/step11_最终版/自检记录.md` |

### 已完成

- 桌面地面站改为蓝色 / 浅黄色玻璃拟态界面，大字号，不堆提示小字。
- 串口 COM7 @ 9600，启动自动连接；打不开或打开后 3 秒无遥测会自动重开；通信帧带 CRC8。
- 6×6m 地图，起始 `(1,1)m`，车头为地图右上 45°；实时轨迹和到点导航。
- 显示车速、航向、俯仰、横滚、位置、编码器实测平均轮轴转速、模式和连接状态。
- W/A/D 沿用原操作：点一下开始、再点一下停；A/D 互斥；W+A 或 W+D 画弧。
- 前进速度 0.10～1.00 m/s；转向角速度 5～120 °/s，独立于前进速度。
- 直行 5m 按钮、急停锁存/解除、地图点击到点。
- 固件：中断发送串口、有界协议解析、速度/航向闭环、5m 前非阻塞陀螺校准、
  链路看门狗、串口看门狗、独立看门狗、异常复位。

### 待实车验证

- 5m 直线在 0.1 / 0.5 / 1.0 m/s 下的横向偏差与 PID 整定。
- 实车编码器方向、左右转向方向确认。
- ST-Link 烧录与 COM7 蓝牙链路。
- 最终演示视频。

详细状态和验证步骤见 `delivery/step11_最终版/README.md`。

## 硬件

| 部件 | 型号 | 备注 |
|---|---|---|
| 主控 | STM32F103RCT6 最小系统板 | 256K Flash，HD 启动 |
| 驱动 | TB6612 绿色 44×44 | 3V3 给主控和编码器 |
| 电机 | MG513XP28_12V ×2 | 1:28，霍尔编码器 13 线 |
| 底盘 | R3X 四轮两驱 | 2 驱动 + 2 万向轮 |
| 电池 | 12V 锂电池 | 接 TB6612 Vin+ |
| 姿态 | MPU6050 | PB10/PB11 软件 I2C |
| 显示 | 0.96 寸 OLED | PB8/PB9 软件 I2C |
| 无线 | HC-05 | USART2 PA2/PA3，VCC 需 5V |
| 下载 | ST-Link V2 | J1：PA13 SWDIO / PA14 SWCLK / GND；电池供电时不接 3V3，BOOT0 保持低 |

## 编译与烧录

1. Keil MDK 打开 `delivery/step11_最终版/car/gc.uvprojx`。
2. Device = STM32F103RC，启动文件 `startup_stm32f10x_hd.s`。
3. 工程已配置 ST-Link / SW 调试和 High-density Flash loader。
4. F7 编译，F8 下载；也可以直接使用 `delivery/step11_最终版/firmware.hex`。
5. 如果 ST-Link 连接失败，检查驱动、SWD 接线和目标板供电。
6. ST-Link 的 J1 具体接法、BOOT0 电平以及旧接线图的供电/波特率差异，见 `delivery/step11_最终版/引脚对应检查.md`。

## 串口

- COM7，**9600**，8N1。
- 蓝牙串口由 HC-05 提供，设备管理器里为「蓝牙链接上的标准串行」。
- 车端上电并连上 HC-05 后，地面站会自动打开 COM7。

## 最终协议

`AA 55 | LEN | TYPE | PAYLOAD | CRC8(poly=0x07, init=0)`

| TYPE | 方向 | 载荷 | 说明 |
|---|---|---|---|
| 0x02 | 车下行 | x_mm、y_mm、speed_mms | 到点导航 |
| 0x03 | 车下行 | 无 | 急停并锁存 |
| 0x07 | 车下行 | dist_mm、speed_mms | 直线（5m 按钮） |
| 0x08 | 车下行 | v_mms、yaw_rate_dps | 手动直行 + 转向 |
| 0x09 | 车下行 | 无 | 心跳 |
| 0x0A | 车下行 | 无 | 解除急停 |
| 0x10 | 车上行 | 18 字节遥测 | 位置、姿态、速度、RPM、模式、flags、seq |

旧 step08 的 `DRIVE(0x04) / SPIN(0x05) / POSE(0x01) / STATUS(0x09 上行)` 不再用于最终固件。

## 目录结构

```
delivery/
├─ step01_硬件与接线/       [README](delivery/step01_硬件与接线/README.md) 接线、硬件说明
├─ step02_点灯/             [README](delivery/step02_点灯/README.md) check01_LED
├─ step03_电机/             [README](delivery/step03_电机/README.md) check02、check03
├─ step04_编码器/           [README](delivery/step04_编码器/README.md) check04_encoder
├─ step05_姿态/             [README](delivery/step05_姿态/README.md) check05、check08
├─ step06_直线行驶/         [README](delivery/step06_直线行驶/README.md) check06
├─ step07_蓝牙/             [README](delivery/step07_蓝牙/README.md) check07
├─ step08_地面站与模拟/     [README](delivery/step08_地面站与模拟/README.md) 旧版 Tkinter 地面站、模拟、手机端
├─ step09_整车固件/         [README](delivery/step09_整车固件/README.md) 旧版整车固件
├─ step10_调试花絮/         [README](delivery/step10_调试花絮/README.md) 调试过程视频
├─ step11_最终版/           [README](delivery/step11_最终版/README.md) 最终地面站 + 最终固件
├─ 最终交付清单.md
├─ 视频拍摄脚本.md
└─ 视频口播脚本.md
```

## 提交

- 仓库：https://github.com/Linyan7299/AIGI_CAR
- 任务书要求把仓库 URL 发送至：3412142826@qq.com
- 最终视频尚未录制；新的镜头与口播见
  `delivery/step11_最终版/验证视频脚本.md`。根目录的旧拍摄/口播脚本对应
  step08/09，已不适用于 step11。
