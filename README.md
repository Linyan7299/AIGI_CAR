# AEAI 小车 · 地面站与底盘控制

无人机方向嵌入式软件组终轮考核项目。

载体：R3X 四轮两驱底盘；主控：STM32F103RCT6；无线：HC-05 蓝牙；
电脑地面站（Python/tkinter）显示轨迹、遥测，并支持点击到点、键盘 W/A/D、手机网页/倾角遥控。

## 目录结构（按步骤）

```
delivery/
├─ step01_硬件与接线/       [README](delivery/step01_硬件与接线/README.md) 接线图、硬件说明、车体组装
├─ step02_点灯/             [README](delivery/step02_点灯/README.md) check01_LED
├─ step03_电机/             [README](delivery/step03_电机/README.md) check02、check03
├─ step04_编码器/           [README](delivery/step04_编码器/README.md) check04_encoder
├─ step05_姿态/             [README](delivery/step05_姿态/README.md) check05、check08
├─ step06_直线行驶/         [README](delivery/step06_直线行驶/README.md) check06_straight_line
├─ step07_蓝牙/             [README](delivery/step07_蓝牙/README.md) check07_ble_led_pwm
├─ step08_地面站与模拟/     [README](delivery/step08_地面站与模拟/README.md) groundstation + sim
├─ step09_整车固件/         [README](delivery/step09_整车固件/README.md) car（最终固件）
└─ step10_调试花絮/        [README](delivery/step10_调试花絮/README.md) 调试过程视频
```

## 完成情况

| 步骤 | 状态 | 结论 |
|---|---|---|
| 硬件与接线 | ✅ | 电池 → TB6612 3V3 → RCT6 3V3 |
| 点灯 | ✅ | PA8 1Hz 闪 |
| 电机 | ✅ | 单轮、双轮正反转正常 |
| 编码器 | ✅ | OLED 显示计数，一圈约 1456 |
| 姿态 | ✅ | MPU6050 ID=0x68，六轴正常；含去噪演示 |
| 直线行驶 | ✅ | 航向闭环可走直 |
| 蓝牙 | ✅ | HC-05 透传，9600，LED 调光验证通过 |
| 地面站 | ✅ | 轨迹/遥测/到点/WAD/速度/急停/5m直线测试 |
| 手机端 | ✅ | 按钮 + 倾角体感（HTTPS）+ 5m直线测试，可控制模拟车 |
| 整车固件 | ✅ | 0 error 0 warning |
| 5m 直线 δ<1.0° | 🔄 | 固件已实现“5m直线测试”，待实测/录像 |
| 视频/邮件 | 🔄 | 脚本已备，晚上拍摄 |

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
| 无线 | HC-05 | USART2 PA2/PA3，**需 5V 供电** |
| 下载 | ST-Link V2 | J1：3V3/GND/DIO/CLK |

## 编译与烧录

1. Keil MDK 打开对应 `gc.uvprojx`
2. Device=STM32F103RC，启动文件 `startup_stm32f10x_hd.s`
3. Build(F7) → Download(F8)
4. Debugger=ST-Link，Port=SW，Flash 算法 High-density 256K

## 串口参数

- 波特率 **9600**（HC-05 出厂默认）
- 8N1
- 蓝牙口在设备管理器「蓝牙链接上的标准串行」里，本机为 **COM7**（port.txt 可改）

## 地面站（桌面）

```
delivery\step08_地面站与模拟\groundstation\run_station.bat
```

- 串口：COM7 + 9600
- 画布点击 → 到点导航
- W/A/D 手动（前进/左转/右转），J/K 原地转 360°，空格急停
- 速度滑块 60~600 mm/s
- 模拟模式可脱离小车

通信协议：`AA 55 | LEN | TYPE | payload | CRC8(0x07)`

| 类型 | 方向 | 作用 |
|---|---|---|
| 0x01 | 车上行 | POSE：x,y(mm) yaw(0.1°) v(mm/s) |
| 0x02 | 车下行 | TARGET：x,y(mm) |
| 0x03 | 车下行 | STOP |
| 0x04 | 车下行 | DRIVE：左右轮目标速度 |
| 0x05 | 车下行 | SPIN：原地转指定角度 |
| 0x06 | 车下行 | LED（测试用） |
| 0x07 | 车下行 | STRAIGHT：距离(mm) + 速度(mm/s)，航向保持直行 |
| 0x09 | 车上行 | STATUS：模式/编码器方向/校准位/接收指令计数/轮速目标 |

## 手机端

- `run_phone.bat`：连真车（COM7，9600）
- `run_phone_sim.bat`：控制电脑里的模拟车（先开地面站并选「模拟」）
- 手机打开控制台打印的 `https://IP:8443`（体感必须 https）
- 横放使用：前后倾=速度，左右倾=转向角
- 页面开关：横放、前后反向、左右反向、平放校准、方向校准
- 速度滑块 60~600 mm/s，满速倾角 60°

## 交付文档

- [最终交付清单](delivery/最终交付清单.md)
- [视频拍摄脚本](delivery/视频拍摄脚本.md)\n\n## 调试花絮

- `delivery/step10_调试花絮/调试花絮1.mp4`
- `delivery/step10_调试花絮/调试花絮2.mp4`
- `delivery/step10_调试花絮/调试花絮3.mp4`
- `delivery/step10_调试花絮/调试花絮4.mp4`

## 说明（最新）

- 方向：W 前进（航向闭环）、A 左转、D 右转；A/D 互斥，点一下开始、再点一下停
- 当前 `SWAP_LR=0`（A 左 D 右）；若改电机/编码器接线，需重新校向
- 地图 6×6m；串口连接自动清旧轨迹
- 转向速度固定 150mm/s，不受速度滑块影响
- 手机体感：开启→平放校准→前倾点“方向校准”→左倾点“方向校准”
- 后退、绕前端功能已删除
- 5m 直线：桌面“5m 直线”按钮（快捷键 G）、手机“5m 直线测试”按钮，或 `STRAIGHT` 帧（5000mm@250mm/s）
- 编码器方向校准：上电没读到会自动重试；地面站底部状态栏显示 模式/收指令计数/编码器是否已校准\n\n## 已知问题

| 现象 | 原因 | 处理 |
|---|---|---|
| 主控 5V 不亮 | 驱动板 5V 非输出 | 3V3 → RCT6 3V3 |
| HC-05 搜不到 | 3.3V 供电不足 | VCC 接 5V |
| WK-UP 键无反应 | 按键坏 | 用 K2 启动、K1 调参 |
| 蓝牙口打不开 | 占位口/被占用 | 用 port.txt 指定的 COM7 |
| 闭环打转 | 电机/编码器方向 | 上电自校准自动纠正 |
| YAW 漂移 | 陀螺积分 | 5m 内可接受 |

## 说明

按实际调试过程记录：做了什么、测到什么、结论是什么；失败尝试也保留。





