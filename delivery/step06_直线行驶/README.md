# step6 直线行驶

## 工程

`check06_straight_line/` —— MPU6050 航向闭环直行（PWM 微调）。

## 原理

上电静止校准后记录初始航向为目标角度，直行中偏了就差速修正：

```
err = target_yaw - yaw
u   = YAW_SIGN × KP_YAW × err     （限幅 MAX_CORR）
左轮 = base - u
右轮 = base + u
```

## 操作

| 按键 | 作用 |
|---|---|
| **K2（PC8）** | 启动 / 停止 |
| **K1（PC9）** | 基础速度 20→30→…→70 循环 |

屏幕显示：

```
V14  IMU OK      RUN/STOP
Y 航向   E 误差
L 左轮   R 右轮
GZ 原始角速度
```

## 调参（`user/main.c` 顶部）

```c
#define KP_YAW      1.2f
#define YAW_SIGN    (-1.0f)   // 画圈就改成 1.0f
#define MAX_CORR    25.0f
#define BASE_DEF    40
```

| 现象 | 改法 |
|---|---|
| 画圈 | `YAW_SIGN` 取反 |
| 慢慢偏 | 加大 `KP_YAW` |
| 左右摆头 | 减小 `KP_YAW` |
| 不修 | MPU 没读到（屏幕显示 IMU FAIL） |

## 使用

1. 上电后**别碰车**，等校准完成
2. 按 K2 启动

## 注意

- 这是最早的直行版本，整车固件（step9）用的是速度环 + 导航
- MPU 驱动为带超时版本

