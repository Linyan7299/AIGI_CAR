# step9 整车固件

> 历史版本：最终固件已改为 `step11_最终版/car`（新协议、非阻塞校准、看门狗等）。
> 本目录保留为旧版记录。

## 工程

`car/` —— 最终整车固件（Keil MDK 工程 `gc.uvprojx`）。

## 功能

| 模块 | 说明 |
|---|---|
| 速度环 | 编码器测速 + PID（Kp 0.7 / Ki 0.15），PWM 输出 |
| 航向 | MPU6050 + 互补滤波，陀螺/加速度一阶低通去噪 |
| 到点导航 | Nav：方位角 + 差速，距离 < 60mm 停车 |
| 直线行驶 | STRAIGHT 帧，MPU 航向 + 编码器里程闭环，起步前静止时重校陀螺零偏 |
| 手动遥控 | DRIVE 帧（W 前进闭环、A 左转、D 右转）；点一下开始、再点一下停，A/D 互斥 |
| 原地转 | SPIN 帧，MPU 闭环，6.0/420，3° 容差，5s 超时 |
| 遥测 | POSE 帧 20Hz：位置、航向、速度；STATUS 帧 5Hz：模式/收指令计数/校准 |
| 电机/编码器自校准 | 上电短转 350ms；电机没电读不到计数时标记未校准，空闲每秒重试；收到运动指令也会先补校 |
| MPU 容错 | 初始化失败也继续，降级为无航向 |

## 串口

- USART2（PA2/PA3），**9600**
- HC-05 VCC 需 5V

## OLED

```
YAW +0000  N/M/G/S    ← 模式：N 待机/导航 M 手动 G 直线 S 原地转
VL +00000
VR +00000
X+0123 Y-0456
```

## 操作

| 按键 | 说明 |
|---|---|
| 地面站/手机 W/A/D | W 前进（闭环）、A 左转、D 右转；点按锁存，A/D 互斥 |
| J/K | 原地左/右转 360° |
| 空格 / 急停 | 停车 |

## 调参

`user/main.c`：

```c
PID_Init(&pidL, 0.7f, 0.15f, 0.0f, 100.0f, 40.0f);  // Kp, Ki, Kd
static float vLf, vRf;                              // 速度低通
```

`Hardware/Attitude.c`：

```c
#define GYRO_LPF  0.35f   // 陀螺低通
#define ACC_LPF   0.20f   // 加速度低通
```

`Hardware/Nav.c`：

```c
#define ARRIVE_MM   60.0f
#define HALF_TRACK  70.0f
#define KP_HEAD     2.2f
```

## 烧录

1. Keil 打开 `gc.uvprojx`
2. Device=STM32F103RC，启动文件 `startup_stm32f10x_hd.s`
3. ST-Link，Port=SW，Flash 算法 High-density 256K
4. F7 → F8

## 已知限制

- PID 增益未在实车上最终整定（建议先试 1.2/0.3）
- YAW 长时间会漂（陀螺积分原理限制）
- 上电会短暂自检转动（电机/编码器校准）；若自检时电机没电，空闲会自动重试
- 当前 `SWAP_LR=0`（A 左 D 右）

