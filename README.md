# AEAI 小车 · 地面站与底盘控制

无人机方向嵌入式软件组终轮考核项目。载体为 R3X 四轮两驱底盘，主控 STM32F103RCT6，
通过蓝牙与电脑地面站通信：车上回传位置、姿态、速度，地面站点击任意点下发目标，
并支持键盘 W/S 手动驾驶、J/K 原地转圈。

## 目录

| 路径 | 内容 |
|---|---|
| `firmware/car/` | **整车固件**（速度环 + 到点导航 + 手动遥控 + 遥测） |
| `firmware/checks/check01_LED` | 板载 LED（PA8）闪灯 |
| `firmware/checks/check02_left_motor` | 左轮正反转 |
| `firmware/checks/check03_both_motors` | 双轮正反转 |
| `firmware/checks/check04_encoder` | 编码器计数（OLED 显示） |
| `firmware/checks/check05_mpu6050` | MPU6050 六轴读数 |
| `firmware/checks/check06_straight_line` | 航向闭环直行（PWM 微调） |
| `firmware/checks/check07_ble_led_pwm` | 蓝牙控制板载 LED 亮度（PWM） |
| `firmware/checks/check08_mpu_filter` | MPU6050 去噪（原始 vs 低通） |
| `groundstation/` | 电脑地面站（tkinter）+ 手机网页遥控 |
| `manue/` | 步骤文档与接线图（Word + PNG） |
| `Step1/` | 车体组装与硬件确认 |

## 进度（2026-12-15）

| 步骤 | 状态 | 结论 |
|---|---|---|
| 硬件选型与焊线 | ✅ | 电池 → TB6612 3V3 → RCT6 3V3 |
| 1 点灯 | ✅ | PA8 1Hz 闪 |
| 2 串口 | ⏭ 跳过 | 板载 CH340 口被电池挡住 |
| 3 单轮 | ✅ | 左轮正反转正常 |
| 4 双轮 | ✅ | 两轮同向 |
| 5 编码器 | ✅ | OLED 显示计数，一圈约 1456 |
| 6 MPU6050 | ✅ | ID=0x68，六轴变化正常 |
| 7 蓝牙 | ✅ | COM7 @ **9600**，串口透明传输 |
| 8 航向直行 | ✅ | 航向闭环可走直 |
| 10 蓝牙调光 | ✅ | 地面站滑块控制 LED 亮度 |
| 整车 W/S 手动 | ⏳ 待测 | 固件已烧，等实车验证 |
| 点击到点导航 | ⏳ 待测 | 需在实车上联调 |
| 5m 直线 δ<1.0° | ⏳ 未测 | 待测量与录像 |

## 硬件

| 部件 | 型号 | 备注 |
|---|---|---|
| 主控 | STM32F103RCT6 最小系统板 | 256K Flash，HD 启动文件 |
| 驱动 | TB6612 绿色 44×44 | 板上 3V3 给主控和编码器 |
| 电机 | MG513XP28_12V ×2 | 1:28，霍尔编码器，13 线 |
| 底盘 | R3X 四轮两驱 | 2 驱动 + 2 万向轮 |
| 电池 | 12V 锂电池 | 接 TB6612 Vin+ |
| 姿态 | MPU6050 | PB10/PB11 软件 I2C |
| 显示 | 0.96 寸 OLED | PB8/PB9 软件 I2C |
| 无线 | HC-05 | USART2 PA2/PA3，**需 5V 供电** |
| 下载 | ST-Link V2 | J1：3V3/GND/DIO/CLK |

接线细节见 [`manue/AEAI接线图.docx`](manue/AEAI接线图.docx) 和两张 PNG。

## 编译与烧录

1. Keil MDK 打开对应 `gc.uvprojx`
2. Device 必须是 `STM32F103RC`，启动文件 `startup_stm32f10x_hd.s`
3. Build（F7）→ Download（F8）
4. Debugger 用 **ST-Link**，Port=SW；Flash 算法用 STM32F10x High-density

## 串口参数

- 波特率：**9600**（HC-05 出厂默认）
- 数据位 8，无校验，1 停止位
- 电脑端用设备管理器里“蓝牙链接上的标准串行”中能打开的那个口（本机为 COM7）

## 地面站

```bash
python app.py
```

- 选串口、波特率 9600 → 连接
- 画布点击：下发目标点（到点导航）
- 按 W/A/S/D：前进/左转/后退/右转；J/K：原地转 360°；R：绕前端画弧 180°
- 滑块：板载 LED 亮度（配合 check07_ble_led_pwm 测试）
- 右上角急停、清轨迹、导出 CSV

手机遥控（同一 Wi-Fi / 手机热点）：

```bash
python phone_control.py
```

浏览器打开控制台打印的地址即可。

## 已知问题与处理

| 现象 | 原因 | 处理 |
|---|---|---|
| 主控接 5V 不亮 | 驱动板 5V 针不是输出 | 改接 TB6612 3V3 → RCT6 3V3 |
| HC-05 灯不亮/搜不到 | 3.3V 供电不足 | VCC 改接 5V |
| WK-UP 按键无响应 | 按键故障 | 改用 K2 启动、K1 调参 |
| 蓝牙 COM4/COM8 打不开或卡死 | 蓝牙虚拟串口阻塞 | 用能连上的口（COM7），连接放后台线程 |
| 闭环打转 | 电机/编码器方向不一致 | 上电自校准自动纠正 |
| YAW 长时间漂移 | 陀螺积分固有漂移 | 5 米内影响小；长距离需更优融合 |

## 说明

本文档按实际调试过程记录：做了什么、测到什么、结论是什么。
失败的尝试与原因一并保留，不做事后美化。





