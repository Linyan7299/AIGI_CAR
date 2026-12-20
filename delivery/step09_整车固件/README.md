# step9 整车固件

## 工程

`car/` —— 最终整车固件（Keil MDK 工程 `gc.uvprojx`）。

## 功能

| 模块 | 说明 |
|---|---|
| 速度环 | 编码器测速 + PID（Kp 0.7 / Ki 0.15），PWM 输出 |
| 航向 | MPU6050 + 互补滤波，陀螺/加速度一阶低通去噪 |
| 到点导航 | Nav：方位角 + 差速，距离 < 60mm 停车 |
| 手动遥控 | DRIVE 帧（W 前进、A 左转、D 右转），持续到 STOP/急停/新指令 |
| 原地转 | SPIN 帧，MPU 闭环，6.0/420，3° 容差，5s 超时 |
| 遥测 | POSE 帧 20Hz：位置、航向、速度 |
| 电机自校准 | 上电短转 350ms，按编码器方向自动纠正 |
| MPU 容错 | 初始化失败也继续，降级为无航向 |

## 串口

- USART2（PA2/PA3），**9600**
- HC-05 VCC 需 5V

## OLED

```
YAW +0000  N/M/S      ← 模式：N 待机 M 手动 S 原地转
VL +00000
VR +00000
X+0123 Y-0456
```

## 操作

| 按键 | 说明 |
|---|---|
| 地面站/手机 W/A/S/D | 手动前后、差速转向 |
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
- W/S 反转为直接电机反转，可能有轻微抖动
- 上电会短暂自检转动（电机校准）

