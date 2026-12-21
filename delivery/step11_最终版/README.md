# step11 最终版：桌面地面站 + 整车固件

这是本次终轮考核的最终整合版本。前期的 `step08_地面站与模拟`、`step09_整车固件`
保留作开发记录；最终代码建议直接看本目录。

```
step11_最终版/
├─ groundstation/     新桌面地面站（pywebview + HTML/CSS/JS）
│  ├─ app.py
│  ├─ serial_link.py
│  ├─ protocol.py
│  ├─ web/            蓝色 / 浅黄色玻璃拟态界面
│  └─ dist/           可直接双击的 AEAI_GroundStation.exe
├─ car/               Keil MDK 整车固件工程
├─ firmware.hex       由本目录固件编译得到
├─ 验证视频脚本.md     最终演示视频的镜头与口播
├─ 引脚对应检查.md     固件引脚、J1/ST-Link、供电与波特率差异核对
├─ 自检记录.md         软件侧交叉自检结果与待实车项
└─ README.md
```

## 当前状态

| 项目 | 状态 |
|---|---|
| Keil 编译 | 0 error / 0 warning |
| 地面站打包 | 已生成 `groundstation/dist/AEAI_GroundStation/AEAI_GroundStation.exe`，可启动 |
| 本地 HTTP / 界面 | 已通过本机服务、Edge 页面和桌面窗口启动检查；前端键盘/按钮锁存、A/D 互斥、5m、急停、地图点击已用自动化浏览器交互测试验证（测试用假链路，不随产品发布） |
| 协议编解码 | CRC8、遥测解析、串口解析、心跳门控、无遥测重开链路单元检查通过 |
| 软件侧自检 | 见 `自检记录.md`；修掉 OLED 速度单位覆盖和串口假在线两个问题 |
| 引脚核对 | 信号引脚与参考固件/接线图一致；J1、供电和 9600 波特率的旧文档差异见 `引脚对应检查.md` |
| ST-Link 烧录 | 本工作环境当前没有识别到 ST-Link，待接入后执行 |
| COM7 真车通信 | HC-05 已配对，COM7 存在；打开报“信号灯超时”，待车端上电/蓝牙连接后联调 |
| 0.1～1.0 m/s、5m 直线 | 已在固件和地面站实现，待实车测量与 PID 整定 |
| 最终视频 | 待录制；镜头/口播见 `验证视频脚本.md` |

## 地面站

直接运行：

```
groundstation\dist\AEAI_GroundStation\AEAI_GroundStation.exe
```

或从源码运行：

```powershell
cd groundstation
pip install -r requirements.txt
python app.py
```

- 串口固定为 **COM7 @ 9600 8N1**，启动后自动连接；打不开或打开后连续 3 秒无遥测会自动重开 COM7 并重试。
- 界面：蓝色深底、浅黄色强调、玻璃面板；仅保留必要的大字信息。
- 地图：6×6m，左下角为原点 `(0,0)`；上电起始坐标 `(1,1)m`，车头方向为地图右上 45°。
- 显示：轨迹、位置、航向、俯仰、横滚、车速、平均轮轴转速、目标点、模式和连接状态。
- 键盘 `W / A / D`：沿用原车的“点一下开始、再点一下停”，A/D 互斥；W 与 A 或 D 可组合画弧。
- 只开 A 或 D、不开 W：原地慢转。
- 前进速度 `0.10～1.00 m/s`，步进 0.01 m/s；转向角速度 `5～120 °/s`，不受前进速度影响。
- `直行 5m`：按当前前进速度执行 5000mm 直线。
- `急停`：停车并锁存，按钮变为“解除急停”；再次点击才能解除。未连接时解除只清地面站本地锁存；连接恢复后若车端仍急停，界面会重新提示。
- 点击地图任意点：清理当前手动锁存，下发绝对坐标到点导航。
- 转速显示为编码器实测的两轮平均轮轴转速（RPM），PWM 只作控制量。
- 没有模拟模式；没有手机端依赖。

更完整的运行、协议字段和坐标约定见 `groundstation/README.md`。

## 整车固件

工程：`car/gc.uvprojx`（STM32F103RCT6，Keil MDK）。

主要行为：

- 串口 USART2，PA2/PA3，**9600**。
- 速度环 PID 输出 PWM；航向由 MPU6050 航向角和 yaw 角速度闭环修正。
- 手动 MOVE 帧提供 `(v_mms, yaw_rate_dps)`；W 只开直行时锁存当前航向，
  转向时用 MPU yaw 角速度闭环，转向速率与前进速度解耦。
- 5m 直线：起步前异步做 500ms 陀螺零偏校准，再以设定速度直行；
  航向误差 + 左右里程差闭环，到 5000mm 停止。
- 到点导航：方位角转向、前进、距离 <60mm 停车。
- 遥测：20Hz，包含 x/y、地图航向、roll/pitch、车速、RPM、模式、flags、序号。
- OLED：`RPM`、`V m/s`、`YAW`、`X/Y`；急停时显示 `E-STOP`。

安全与防卡死：

- UART 发送改为 256 字节中断环形缓冲区，主循环不等待 TXE。
- 协议每轮最多解析 32 字节、只交付一帧；命令循环不做无界读取。
- 5m 起步前校准拆成非阻塞状态机，不阻塞急停和串口。
- 上电只做一次短促的电机/编码器方向自检（约 350ms），不做空闲重试，避免旧版本反复自检导致控制失效。
- 约 2s 独立看门狗；HardFault/MemManage/BusFault/UsageFault 直接复位。
- 超过 600ms 无任何有效指令（含心跳）自动停车；手动 MOVE 超过 250ms 未刷新自动停止。
- 急停锁存，必须发 CLEAR_ESTOP 才能解除。

注意：上电会让车轮短促转一下，车会轻动一小段。先让它完成自检和随后的陀螺校准，直到 OLED 回到 `RPM / V / YAW / X/Y` 正常界面；此时地图仍以 `(1,1)`、45° 记录当前位置和车头。若之后要把车挪到 5m 起点，请只平移、不要转动车头；若转动过车头，地图航向会跟着变，想恢复 45° 需要重新上电定零。上电时车轮最好能自由转动，自检只做一次，失败不会重试。

## 通信协议

`AA 55 | LEN | TYPE | PAYLOAD | CRC8(0x07, init=0)`

| TYPE | 方向 | 载荷 | 说明 |
|---|---|---|---|
| 0x02 | 下行 | x_mm, y_mm, speed_mms | 到点导航 |
| 0x03 | 下行 | 无 | 急停并锁存 |
| 0x07 | 下行 | dist_mm, speed_mms | 直线（5m 按钮） |
| 0x08 | 下行 | v_mms, yaw_rate_dps | 手动直行 + 转向 |
| 0x09 | 下行 | 无 | 心跳 |
| 0x0A | 下行 | 无 | 解除急停 |
| 0x10 | 上行 | 18 字节遥测 | 位置/姿态/速度/RPM/模式/标志/序号 |

旧的 step08 协议（DRIVE 0x04 / SPIN 0x05 / POSE 0x01 / STATUS 0x09 上行）
与最终固件不兼容；旧的桌面 Tkinter 地面站和手机端保留在 step08 作历史版本。

## 构建与烧录

固件：

1. Keil MDK 打开 `car/gc.uvprojx`。
2. 目标芯片 STM32F103RC，启动文件 `startup_stm32f10x_hd.s`。
3. 工程使用 ST-Link / SW；调试选项里预先配置了已验证的 ST-Link Flash loader。
4. F7 编译，F8 下载；或直接用 `firmware.hex`。
5. ST-Link 接 J1：PA13=SWDIO、PA14=SWCLK、GND；电池供电时 J1 的 3V3 不接；BOOT0 保持低。详见 `引脚对应检查.md`。
6. 若 ST-Link 连接失败，先检查驱动、SWD 接线与目标供电。

地面站重新打包（本机已装 pywebview / pyserial / PyInstaller）：

```powershell
cd groundstation
pyinstaller --noconfirm --clean --windowed --name AEAI_GroundStation `
  --icon web\assets\emblem.ico --add-data "web;web" `
  --collect-all webview --hidden-import webview.platforms.edgechromium `
  --hidden-import webview.platforms.winforms --hidden-import serial.tools.list_ports app.py
```

## 实车联调待办

1. 接入 ST-Link，烧录本目录固件。
2. 车端接 12V 电池，确认 HC-05 上电并连上 COM7。
3. 架空车轮确认：W 两轮同向、A 左转、D 右转、OLED 有 RPM。
4. 落地分别用 0.1 / 0.5 / 1.0 m/s 跑 5m，量横向偏差。
5. 验证原地转、弧线、急停、点击到点、断链自动停车。
6. 根据实车结果调整速度环 PID 和直行航向增益。
