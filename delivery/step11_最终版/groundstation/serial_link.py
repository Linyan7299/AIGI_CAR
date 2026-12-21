"""COM7 蓝牙串口链路层。

读线程负责：
  - 打开/重连 COM7 @ 9600
  - 解析 AA55 帧
  - 在收到遥测后发送 10Hz 心跳（遥测断开则不再发心跳，让车端自动停车）

写线程安全：所有写操作经过 _write_lock；JSON API 线程可调用控制方法。
"""
from __future__ import annotations

import logging
import math
import struct
import threading
import time
from typing import Optional

import serial

from protocol import (
    HEAD,
    TYPE_CLEAR_ESTOP,
    TYPE_HEARTBEAT,
    TYPE_MOVE,
    TYPE_STRAIGHT,
    TYPE_TARGET,
    TYPE_STOP,
    TYPE_TELEMETRY,
    build_frame,
    crc8,
    parse_telemetry,
)

log = logging.getLogger("aeai.link")

TELEMETRY_LINK_MS = 500.0
HEARTBEAT_INTERVAL_S = 0.10
RECONNECT_DELAY_S = 0.35
UI_LIVENESS_S = 2.0
SILENCE_RECONNECT_S = 3.0


class SerialLink:
    def __init__(self, port: str = "COM7", baud: int = 9600):
        self.port = port
        self.baud = baud

        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._state_lock = threading.RLock()
        self._write_lock = threading.Lock()
        self._ser: Optional[serial.Serial] = None

        self._rx = bytearray()
        self._port_open = False
        self._port_opened_at = 0.0
        self._last_telemetry = None
        self._telemetry_count = 0
        self._last_heartbeat = 0.0
        self._last_ui_poll = 0.0
        self._last_error = ""

        self._x_m = 1.0
        self._y_m = 1.0
        self._yaw_deg = 45.0
        self._roll_deg = 0.0
        self._pitch_deg = 0.0
        self._speed_mps = 0.0
        self._rpm = 0
        self._mode = 0
        self._flags = 0
        self._seq = 0
        self._firmware_estop = False

        self._station_estop = False
        self._target = None

    # ----------------------------- 生命周期 -----------------------------
    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run, name="serial-link", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        self._close_serial()
        if self._thread:
            self._thread.join(timeout=1.5)

    def _run(self) -> None:
        while not self._stop_event.is_set():
            with self._state_lock:
                ser = self._ser
            if ser is None:
                if not self._open():
                    self._stop_event.wait(RECONNECT_DELAY_S)
                    continue
                with self._state_lock:
                    ser = self._ser
                if ser is None:
                    continue

            # 蓝牙 SPP 可能在链路已断时仍表现为“端口打开但再也读不到字节”。
            # 若打开后较长时间没有任何遥测，主动重开一次 COM7，避免只能重启地面站。
            if self._silent_too_long():
                log.info("%s 超过 %.1f 秒没有遥测，重新打开串口", self.port, SILENCE_RECONNECT_S)
                self._close_serial()
                self._stop_event.wait(0.15)
                continue

            try:
                waiting = int(getattr(ser, "in_waiting", 0) or 0)
                data = ser.read(waiting if waiting > 0 else 1)
                if data:
                    self._feed(data)
                self._maybe_heartbeat()
            except (serial.SerialException, OSError, ValueError) as exc:
                self._set_error(f"串口读写失败: {exc}")
                self._close_serial()
                self._stop_event.wait(0.15)

    def _open(self) -> bool:
        try:
            ser = serial.Serial(
                port=self.port,
                baudrate=self.baud,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.02,
                write_timeout=0.05,
            )
            with self._state_lock:
                self._ser = ser
                self._port_open = True
                self._port_opened_at = time.monotonic()
                self._rx.clear()
                self._last_telemetry = None
                self._last_heartbeat = 0.0
                self._last_error = ""
            log.info("已打开 %s @ %s", self.port, self.baud)
            return True
        except (serial.SerialException, OSError, ValueError) as exc:
            self._set_error(f"打不开 {self.port}: {exc}")
            return False

    def _close_serial(self) -> None:
        with self._state_lock:
            ser = self._ser
            self._ser = None
            self._port_open = False
            self._port_opened_at = 0.0
            self._last_telemetry = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
            log.info("串口已关闭")

    def _silent_too_long(self) -> bool:
        """端口已打开但连一帧遥测都没等到，或遥测中断超过阈值。"""
        with self._state_lock:
            if self._ser is None:
                return False
            start = self._last_telemetry if self._last_telemetry is not None else self._port_opened_at
            if start <= 0.0:
                return False
            return (time.monotonic() - start) > SILENCE_RECONNECT_S

    def _set_error(self, text: str) -> None:
        with self._state_lock:
            if text != self._last_error:
                self._last_error = text
            else:
                return
        log.warning(text)

    # ----------------------------- 读/解析 -----------------------------
    def _feed(self, data: bytes) -> None:
        self._rx.extend(data)
        while True:
            idx = self._rx.find(HEAD)
            if idx < 0:
                # 保留最后一个可能作为帧头的字节
                if len(self._rx) > 1:
                    del self._rx[:-1]
                return
            if idx > 0:
                del self._rx[:idx]
            if len(self._rx) < 3:
                return

            length = self._rx[2]
            total = length + 5
            if total > 255 + 5:
                del self._rx[0]
                continue
            if len(self._rx) < total:
                return

            frame = bytes(self._rx[:total])
            del self._rx[:total]

            if frame[3] == TYPE_TELEMETRY and length == 18:
                # CRC 校验
                if crc8(frame[2:4 + length]) != frame[-1]:
                    continue
                payload = frame[4:4 + length]
                telemetry = parse_telemetry(payload)
                if telemetry:
                    self._apply_telemetry(telemetry)

    def _apply_telemetry(self, data: dict) -> None:
        with self._state_lock:
            self._x_m = data["x_m"]
            self._y_m = data["y_m"]
            self._yaw_deg = data["yaw_deg"]
            self._roll_deg = data["roll_deg"]
            self._pitch_deg = data["pitch_deg"]
            self._speed_mps = data["speed_mps"]
            self._rpm = data["rpm"]
            self._mode = data["mode"]
            self._flags = data["flags"]
            self._seq = data["seq"]
            self._firmware_estop = bool(data["flags"] & 0x02)
            self._last_telemetry = time.monotonic()
            self._telemetry_count += 1

    def _readable_state(self) -> dict:
        with self._state_lock:
            now = time.monotonic()
            self._last_ui_poll = now
            age_ms = None if self._last_telemetry is None else (now - self._last_telemetry) * 1000.0
            link_ok = bool(self._port_open and age_ms is not None and age_ms <= TELEMETRY_LINK_MS)
            # 车端急停状态只在遥测新鲜时可信；链路断开后不能用旧帧把界面永远锁在急停。
            estop = bool(self._station_estop or (link_ok and self._firmware_estop))
            return {
                "port": self.port,
                "baud": self.baud,
                "port_open": self._port_open,
                "link_ok": link_ok,
                "telemetry_age_ms": None if age_ms is None else round(age_ms, 1),
                "telemetry_count": self._telemetry_count,
                "imu_ok": bool(self._flags & 0x01),
                "estop": estop,
                "firmware_estop": self._firmware_estop,
                "station_estop": self._station_estop,
                "mode": self._mode,
                "x_m": self._x_m,
                "y_m": self._y_m,
                "yaw_deg": self._yaw_deg,
                "roll_deg": self._roll_deg,
                "pitch_deg": self._pitch_deg,
                "speed_mps": self._speed_mps,
                "rpm": self._rpm,
                "seq": self._seq,
                "flags": self._flags,
                "target": self._target,
                "last_error": self._last_error,
            }

    def snapshot(self) -> dict:
        return self._readable_state()

    def _can_control(self) -> bool:
        with self._state_lock:
            now = time.monotonic()
            if not self._port_open or self._last_telemetry is None:
                return False
            if (now - self._last_telemetry) * 1000.0 > TELEMETRY_LINK_MS:
                return False
            if self._station_estop or self._firmware_estop:
                return False
            return True

    def _can_auto(self) -> bool:
        with self._state_lock:
            flags = self._flags
        return self._can_control() and bool(flags & 0x01)

    # ----------------------------- 写 -----------------------------
    def _write_frame(self, frame: bytes) -> bool:
        with self._write_lock:
            with self._state_lock:
                ser = self._ser
                port_open = self._port_open
            if ser is None or not port_open:
                return False
            try:
                ser.write(frame)
                return True
            except (serial.SerialException, OSError, ValueError) as exc:
                self._set_error(f"串口发送失败: {exc}")
                self._close_serial()
                return False

    def _maybe_heartbeat(self) -> None:
        with self._state_lock:
            now = time.monotonic()
            last = self._last_telemetry
            due = (last is not None and (now - last) * 1000.0 <= TELEMETRY_LINK_MS and
                   (now - self._last_ui_poll) <= UI_LIVENESS_S and
                   (now - self._last_heartbeat) >= HEARTBEAT_INTERVAL_S)
        if due:
            if self._write_frame(build_frame(TYPE_HEARTBEAT)):
                with self._state_lock:
                    self._last_heartbeat = time.monotonic()

    # ----------------------------- 控制 API -----------------------------
    def move(self, v_mms: int, w_dps: int) -> bool:
        if not self._can_control():
            return False
        v_mms = max(0, int(round(v_mms)))
        w_dps = int(round(w_dps))
        if self._write_frame(build_frame(TYPE_MOVE, struct.pack("<hh", v_mms, w_dps))):
            if v_mms != 0 or w_dps != 0:
                with self._state_lock:
                    self._target = None
            return True
        return False

    def straight_5m(self, speed_mms: int) -> bool:
        if not self._can_auto():
            return False
        speed_mms = int(round(speed_mms))
        if speed_mms <= 0:
            return False
        ok = self._write_frame(build_frame(TYPE_STRAIGHT, struct.pack("<hh", 5000, speed_mms)))
        if ok:
            with self._state_lock:
                self._target = None
        return ok

    def goto_target(self, x_m: float, y_m: float, speed_mms: int) -> bool:
        if not self._can_auto():
            return False
        if not (math.isfinite(x_m) and math.isfinite(y_m)):
            return False
        x_mm = int(round(max(0.0, min(6.0, x_m)) * 1000.0))
        y_mm = int(round(max(0.0, min(6.0, y_m)) * 1000.0))
        speed_mms = int(round(speed_mms))
        if speed_mms <= 0:
            return False
        ok = self._write_frame(build_frame(TYPE_TARGET, struct.pack("<hhh", x_mm, y_mm, speed_mms)))
        if ok:
            with self._state_lock:
                self._target = {"x_m": x_mm / 1000.0, "y_m": y_mm / 1000.0}
        return ok

    def emergency_stop(self) -> bool:
        with self._state_lock:
            self._station_estop = True
            self._target = None
        # 连续发两次，降低单帧丢失概率；蓝牙链路下比等待 ACK 更直接
        ok1 = self._write_frame(build_frame(TYPE_STOP))
        ok2 = self._write_frame(build_frame(TYPE_STOP))
        return ok1 or ok2

    def clear_estop(self) -> bool:
        """解除急停。

        地面站本地锁存必须无条件清掉，否则 COM7 断开时会出现“按下急停后
        永远无法解除”的假死状态。车端的 CLEAR_ESTOP 仍然只在串口可用时发送；
        连接恢复后若车端本身还锁在急停，下一帧遥测会让界面重新显示急停，
        需要在线再解除一次。
        """
        ok = self._write_frame(build_frame(TYPE_CLEAR_ESTOP))
        with self._state_lock:
            self._station_estop = False
        if not ok:
            log.info("串口未连接：已清除地面站本地急停锁存，未向车端发送 CLEAR_ESTOP")
        return ok
