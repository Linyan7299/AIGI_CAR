# step8 地面站与模拟

> 历史版本：这里的 Tkinter 地面站、模拟器和手机端沿用旧协议，与最终版
> `step11_最终版` 不兼容。最终桌面地面站和固件以 step11 为准。

## 目录

```
groundstation/
├─ app.py            桌面地面站（tkinter）
├─ protocol.py       帧协议（AA55 + CRC8）
├─ sources.py        数据源：SimSource / SerialSource
├─ phone_control.py  手机网页遥控（HTTP 8000 / HTTPS 8443）
├─ phone_cert.py     自签名证书生成（首次运行自动）
├─ port.txt          指定蓝牙串口（默认 COM7）
├─ run_station.bat   启动桌面地面站
├─ run_phone.bat     手机遥控真车（串口）
└─ run_phone_sim.bat 手机遥控电脑模拟车
sim/
└─ sim_car.py        离线运动模型（调 PID / 轮距用）
```

## 桌面地面站

双击 `run_station.bat`：

- 选择 **模拟** 或 **串口**
- 串口：COM7，波特率 9600，点连接
- 画布显示轨迹；遥测显示 X/Y/航向/朝向/速度/距目标
- 画布点击 → 下发目标点（到点导航）
- W/A/D 手动（点一下开始、再点一下停；A/D 互斥）；J/K 原地转 360°；空格急停
- 底部状态栏显示小车模式、收指令计数、编码器是否已校准
- 速度滑块 60~600 mm/s
- 急停、清轨迹、导出 CSV、日志
- **5m 直线**按钮（快捷键 G）：航向保持直行 5000mm 自动停

## 手机端

| 启动 | 用途 |
|---|---|
| `run_phone.bat` | 真车（串口 COM7，9600） |
| `run_phone_sim.bat` | 控制电脑地面站里的模拟车（不占串口） |

- 手机与电脑同一网络（手机热点或同一 Wi-Fi）
- 地址：`https://电脑IP:8443`（体感必须 https；首次提示证书不安全 → 高级 → 继续访问）
- 页面功能：W/A/D 大按钮（点按锁存、A/D 互斥）、速度滑块、J/K 原地转、体感倾角、
  平放校准、方向校准、横放、前后反向、左右反向、急停
- 体感映射：前后倾=速度；左右倾=转向角（车不动时不给转向）
- 满速倾角 60°，死区 6°

## 协议

```
AA 55 | LEN | TYPE | payload | CRC8(poly=0x07, init=0)
```

| TYPE | 方向 | 载荷 | 说明 |
|---|---|---|---|
| 0x01 POSE | 车上行 | 8B | x,y(mm) int16；yaw(0.1°) int16；v(mm/s) int16 |
| 0x02 TARGET | 车下行 | 4B | x,y(mm) int16 |
| 0x03 STOP | 车下行 | 0 | 急停 |
| 0x04 DRIVE | 车下行 | 4B | 左右轮目标速度 int16 |
| 0x05 SPIN | 车下行 | 2B | 原地转角度 int16（度） |
| 0x06 LED | 车下行 | 1B | 亮度 0~100（测试用） |
| 0x07 STRAIGHT | 车下行 | 4B | 距离(mm) + 速度(mm/s)，直线走指定距离 |
| 0x09 STATUS | 车上行 | 10B | 模式、编码器方向、标志、收指令计数、左右轮目标 |

## 模拟模式

- `run_phone_sim.bat` 把指令转发到 `127.0.0.1:8123`（由桌面地面站提供）
- 必须先打开地面站并保持「模拟」模式
- 模拟车同样支持 DRIVE / SPIN / STRAIGHT / TARGET

## 注意

- 电脑连手机热点时 IP 为 `172.20.10.x`，换网络后要重启手机服务并看新 IP
- 蓝牙串口被占用时换 `port.txt`
- 证书在每次启动时重新生成（`cert.pem` / `key.pem`，已在 .gitignore）

