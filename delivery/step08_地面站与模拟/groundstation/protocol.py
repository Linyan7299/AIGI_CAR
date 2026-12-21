# -*- coding: utf-8 -*-
"""通信协议：帧头 AA 55 + 长度 + 类型 + 载荷 + CRC8。

与 STM32 端约定：
    上行 POSE   : x(mm) y(mm) yaw(0.1°) v(mm/s)   各 int16，共 8 字节
    下行 TARGET : x(mm) y(mm)                      各 int16，共 4 字节
    下行 STOP   : 无载荷
"""
import struct

HEAD = b"\xAA\x55"

TYPE_POSE = 0x01
TYPE_TARGET = 0x02
TYPE_STOP = 0x03
TYPE_DRIVE = 0x04
TYPE_SPIN = 0x05
TYPE_LED = 0x06
TYPE_STRAIGHT = 0x07
TYPE_PIVOT = 0x08
TYPE_STATUS = 0x09

TYPE_NAMES = {TYPE_STATUS: "STATUS", TYPE_POSE: "POSE", TYPE_TARGET: "TARGET", TYPE_STOP: "STOP", TYPE_DRIVE: "DRIVE", TYPE_SPIN: "SPIN", TYPE_LED: "LED", TYPE_PIVOT: "PIVOT"}


def crc8(data: bytes, poly: int = 0x07, init: int = 0x00) -> int:
    """CRC-8/ATM，多项式 0x07，初值 0。"""
    crc = init
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ poly) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def build_frame(ftype: int, payload: bytes = b"") -> bytes:
    if len(payload) > 255:
        raise ValueError("payload too long")
    body = bytes([len(payload), ftype]) + payload
    return HEAD + body + bytes([crc8(body)])


def encode_pose(x_mm: int, y_mm: int, yaw_ddeg: int, v_mms: int) -> bytes:
    return build_frame(TYPE_POSE, struct.pack("<hhhh", int(x_mm), int(y_mm),
                                              int(yaw_ddeg), int(v_mms)))


def encode_target(x_mm: int, y_mm: int) -> bytes:
    return build_frame(TYPE_TARGET, struct.pack("<hh", int(x_mm), int(y_mm)))


def encode_stop() -> bytes:
    return build_frame(TYPE_STOP, b"")


def encode_pivot(angle_deg: int) -> bytes:
    """绕前端（万向轮着地点）画弧转向，两轮不反转。"""
    return build_frame(TYPE_PIVOT, struct.pack("<h", int(angle_deg)))


def encode_straight(dist_mm: int, speed_mms: int = 250) -> bytes:
    """直线走指定距离（航向保持）。"""
    return build_frame(TYPE_STRAIGHT, struct.pack("<hh", int(dist_mm), int(speed_mms)))


def encode_led(duty: int) -> bytes:
    """设置板载 LED 亮度：0~100。"""
    duty = max(0, min(100, int(duty)))
    return build_frame(TYPE_LED, bytes([duty]))


def encode_spin(angle_deg: int) -> bytes:
    """原地旋转：正=逆时针，负=顺时针，单位度。"""
    return build_frame(TYPE_SPIN, struct.pack("<h", int(angle_deg)))


def encode_drive(vl_mms: int, vr_mms: int) -> bytes:
    """手动遥控：左右轮目标线速度（mm/s），带符号。"""
    return build_frame(TYPE_DRIVE, struct.pack("<hh", int(vl_mms), int(vr_mms)))


def decode_status(payload: bytes) -> dict:
    """0x09：模式、编码器方向、标志、收帧计数、左右轮目标。"""
    mode, sgn_l, sgn_r, flags, rx, tv_l, tv_r = struct.unpack("<BbbBHhh", payload)
    return {"mode": mode, "sgnL": sgn_l, "sgnR": sgn_r, "flags": flags,
            "rx": rx, "tvL": tv_l, "tvR": tv_r,
            "cal_ok": bool(flags & 1), "imu_ok": bool(flags & 2),
            "manual_hold": bool(flags & 4)}


def decode_pose(payload: bytes) -> dict:
    x, y, yaw, v = struct.unpack("<hhhh", payload)
    return {"x": x, "y": y, "yaw": yaw / 10.0, "v": v}


class FrameParser:
    """流式解析，自动找帧头、校验、错帧重同步。"""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data: bytes):
        self.buf.extend(data)
        frames = []
        while True:
            i = self.buf.find(HEAD)
            if i < 0:
                if len(self.buf) > 4096:
                    self.buf.clear()
                break
            if i > 0:
                del self.buf[:i]
            if len(self.buf) < 4:
                break
            length = self.buf[2]
            ftype = self.buf[3]
            need = 5 + length
            if len(self.buf) < need:
                break
            body = bytes(self.buf[2:4 + length])
            if crc8(body) != self.buf[need - 1]:
                self.bad += 1
                del self.buf[:2]
                continue
            frames.append((ftype, bytes(self.buf[4:4 + length])))
            del self.buf[:need]
        return frames

