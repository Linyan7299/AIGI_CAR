# -*- coding: utf-8 -*-
"""数据源：模拟器 / 串口。两者对外接口一致，界面只认 on_pose。"""
import math
import queue
import random
import threading
import time

from protocol import (FrameParser, TYPE_POSE, TYPE_LED, TYPE_STATUS,
                     decode_pose, decode_status, encode_drive,
                     encode_led, encode_pivot, encode_spin, encode_stop, encode_target,
                     encode_straight)


class SimSource:
    """虚拟小车：朝目标点走，带一点噪声，用于没有硬件时调界面。"""

    name = "模拟"

    def __init__(self):
        self.q = queue.Queue()
        self.x = 3000.0
        self.y = 3000.0
        self.yaw = 0.0
        self.v = 0.0
        self.target = None
        self.vl = 0.0
        self.vr = 0.0
        self.spin_remain = 0.0
        self.pivot_remain = 0.0
        self.straight_remain = 0.0
        self.straight_speed = 0.0
        self.straight_yaw = 0.0
        self._run = False
        self._th = None
        self.status = None
        self._rx = 0

    def start(self):
        self._run = True
        self._straight_until = 0.0
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()

    def stop(self):
        self._run = False

    def _mark(self, mode):
        self._rx += 1
        self.status = {"mode": mode, "sgnL": 1, "sgnR": 1, "flags": 3,
                       "rx": self._rx, "tvL": int(self.vl), "tvR": int(self.vr),
                       "cal_ok": True, "imu_ok": True, "manual_hold": False}

    def send_target(self, x_mm, y_mm):
        if self.straight_remain > 0.5:
            return                    # 走直线期间，鼠标点选的导航目标优先级更低
        self.target = (float(x_mm), float(y_mm))
        self._mark(4)

    def send_spin(self, deg):
        self.target = None
        self.vl = self.vr = 0.0
        self.pivot_remain = 0.0
        self.spin_remain = float(deg)
        self._mark(3)

    def send_led(self, duty):
        pass

    def send_pivot(self, deg):
        self.target = None
        self.vl = self.vr = 0.0
        self.spin_remain = 0.0
        self.pivot_remain = float(deg)

    def send_straight(self, dist_mm, speed_mms=250.0):
        """直线走 dist_mm，航向保持。"""
        self.target = None
        self.vl = self.vr = 0.0
        self.spin_remain = 0.0
        self.pivot_remain = 0.0
        self.straight_remain = float(dist_mm)
        self.straight_speed = float(speed_mms)
        self.straight_yaw = self.yaw
        self._mark(2)

    def send_drive(self, vl, vr):
        """手动遥控：给定左右轮线速度 mm/s。"""
        self.vl = float(vl)
        self.vr = float(vr)
        self.target = None
        self.spin_remain = 0.0
        self.pivot_remain = 0.0
        self.straight_remain = 0.0
        self._mark(1 if (vl or vr) else 0)

    def emergency_stop(self):
        self.straight_remain = 0.0
        self.target = None
        self.v = 0.0
        self.vl = self.vr = 0.0
        self.spin_remain = 0.0
        self.pivot_remain = 0.0
        self._mark(0)

    def _loop(self):
        dt = 0.02
        while self._run:
            if abs(self.straight_remain) > 0.5:
                self.yaw = self.straight_yaw
                self.v = self.straight_speed
                self.x += self.v * math.cos(math.radians(self.yaw)) * dt
                self.y += self.v * math.sin(math.radians(self.yaw)) * dt
                self.straight_remain -= self.v * dt
                if self.straight_remain <= 0.0:
                    self.straight_remain = 0.0
                    self.v = 0.0
            elif self.target:
                dx = self.target[0] - self.x
                dy = self.target[1] - self.y
                dist = math.hypot(dx, dy)
                if dist < 40:
                    self.target = None
                    self.v = 0.0
                else:
                    want = math.degrees(math.atan2(dy, dx))
                    err = (want - self.yaw + 540) % 360 - 180
                    turn = max(-120.0, min(120.0, err * 3.0))
                    self.yaw = (self.yaw + turn * dt) % 360
                    self.v = min(300.0, 60.0 + dist * 0.6) * max(0.15, 1 - abs(err) / 120)
                    self.x += self.v * math.cos(math.radians(self.yaw)) * dt
                    self.y += self.v * math.sin(math.radians(self.yaw)) * dt
            elif abs(self.pivot_remain) > 0.5:
                # 绕前端画弧：v = w*L，左右 = v -/+ w*d
                w = max(-90.0, min(90.0, 3.0 * self.pivot_remain))
                wr = math.radians(w)
                v = wr * 140.0
                vl = v - wr * 70.0
                vr = v + wr * 70.0
                self.v = v
                self.vl, self.vr = vl, vr
                d = self.yaw
                self.yaw = (self.yaw + w * dt + 180.0) % 360.0 - 180.0
                self.x += v * math.cos(math.radians(self.yaw)) * dt
                self.y += v * math.sin(math.radians(self.yaw)) * dt
                self.pivot_remain -= w * dt
                if abs(self.pivot_remain) < 3.0:
                    self.pivot_remain = 0.0
                    self.vl = self.vr = 0.0
            elif abs(self.spin_remain) > 0.5:
                u = max(-420.0, min(420.0, 6.0 * self.spin_remain))
                w_dps = math.degrees(2.0 * u / 140.0)
                self.yaw = (self.yaw + w_dps * dt + 180.0) % 360.0 - 180.0
                self.v = 0.0
                self.spin_remain -= w_dps * dt
                self.vl = -u
                self.vr = u
                if abs(self.spin_remain) < 3.0:
                    self.spin_remain = 0.0
                    self.vl = self.vr = 0.0
            elif self.vl or self.vr:
                self.v = (self.vl + self.vr) * 0.5
                self.yaw = (self.yaw + math.degrees((self.vr - self.vl) / 140.0) * dt + 180.0) % 360.0 - 180.0
                self.x += self.v * math.cos(math.radians(self.yaw)) * dt
                self.y += self.v * math.sin(math.radians(self.yaw)) * dt
            else:
                self.v *= 0.9

            self.x = max(0, min(6000, self.x + random.uniform(-0.1, 0.1)))
            self.y = max(0, min(6000, self.y + random.uniform(-0.1, 0.1)))

            self.q.put({"x": self.x, "y": self.y, "yaw": self.yaw, "v": self.v})
            time.sleep(dt)


class SerialSource:
    """真实串口：解析 POSE，发送 TARGET / STOP。"""

    name = "串口"

    def __init__(self, port, baud=115200):
        import serial
        self.q = queue.Queue()
        self.ser = serial.Serial(port, baud, timeout=0.05, write_timeout=0.05)
        self.parser = FrameParser()
        self.txq = queue.Queue()
        self._run = True
        self._straight_until = 0.0
        self.status = None
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()
        self._tw = threading.Thread(target=self._writer, daemon=True)
        self._tw.start()

    def _writer(self):
        while self._run:
            try:
                data = self.txq.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                self.ser.write(data)
            except Exception:
                pass

    def _send(self, frame):
        try:
            while self.txq.qsize() > 8:
                self.txq.get_nowait()
            self.txq.put(frame)
        except Exception:
            pass

    def _loop(self):
        while self._run:
            try:
                data = self.ser.read(256)
            except Exception:
                time.sleep(0.2)
                continue
            if not data:
                continue
            for ftype, payload in self.parser.feed(data):
                if ftype == TYPE_POSE and len(payload) == 8:
                    self.q.put(decode_pose(payload))
                elif ftype == TYPE_LED and len(payload) == 1:
                    self.q.put({"led": payload[0]})
                elif ftype == TYPE_STATUS and len(payload) == 10:
                    try:
                        self.status = decode_status(payload)
                    except Exception:
                        pass

    def send_target(self, x_mm, y_mm):
        self._send(encode_target(x_mm, y_mm))

    def send_drive(self, vl, vr):
        self._send(encode_drive(vl, vr))

    def send_spin(self, deg):
        self._send(encode_spin(deg))

    def send_pivot(self, deg):
        self._send(encode_pivot(deg))

    def send_led(self, duty):
        self._send(encode_led(duty))

    def send_straight(self, dist_mm, speed_mms=250.0):
        self._send(encode_straight(dist_mm, speed_mms))

    def emergency_stop(self):
        self._straight_until = 0.0
        self._send(encode_stop())

    def stop(self):
        self._run = False
        try:
            self.ser.close()
        except Exception:
            pass



