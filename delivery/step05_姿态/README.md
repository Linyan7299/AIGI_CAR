# step5 姿态

## 工程

| 工程 | 内容 |
|---|---|
| `check05_mpu6050/` | 显示 ID 与六轴原始值（轮换 AX/AY、AZ/GX、GY/GZ） |
| `check08_mpu_filter/` | 原始值 vs 低通滤波值对比（去噪演示） |

## 接线

- MPU6050：VCC → 3.3V，GND，SCL → PB10，SDA → PB11
- 模块 AD0 悬空 = 0x68
- 上电静止后读数

## check05 现象

```
MPU6050 TEST
ID:0x68
AX: +xxxx   AY: +xxxx
→ AZ … GX … → GY … GZ …
```

- 平放静止：AX/AY/AZ 在 ±1000~16000 量级
- 快速转动：GX/GY/GZ 跳到几百以上

## check08 现象

```
RAW GZ: xxxxx   （抖动）
LPF GZ: xxxxx   （平滑）
RAW AX: xxxxx
```

低通系数在 `main.c`：

```c
#define GYRO_LPF   0.35f   // 越小越平滑
#define ACC_LPF    0.20f
```

## 说明

- I2C 驱动采用带超时的版本（源自 STM Mission4 工程）
- 模块必须 3.3V 供电，5V 会烧

