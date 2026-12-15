# step3 电机

## 工程

| 工程 | 内容 |
|---|---|
| `check02_left_motor/` | 左轮 正转 2s → 停 1s → 反转 2s，循环 |
| `check03_both_motors/` | 左右轮同时正反转 |

## 接线

- 电池 → TB6612 Vin+ / GND
- TB6612 3V3 → RCT6 3V3，GND 共地
- 左电机 → Motor_A，右电机 → Motor_B
- **STBY 必须接 3.3V**（不接电机不转）

烧录时 ST-Link 只接 GND/DIO/CLK。

## 现象

- `check02`：只有左轮正反转
- `check03`：两轮同时向前 2s → 停 → 同时向后 2s

## 方向不对

把该电机 6 芯插头的 1、6 两根（M+ / M−）对调即可。

## 注意

开环测试（相同 PWM），两轮速度不会完全一样，偏航属正常现象；
闭环由后续 step6/step9 解决。

