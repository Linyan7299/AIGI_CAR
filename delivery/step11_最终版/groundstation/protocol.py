"""AEAI 地面站 / STM32 通信协议。

帧格式：AA 55 | LEN | TYPE | PAYLOAD[LEN] | CRC8
CRC8 多项式 0x07，初始值 0，覆盖 LEN、TYPE、PAYLOAD。
"""
from __future__ import annotations

import struct

HEAD = b"\xAA\x55"

# 上行
TYPE_POSE = 0x01
TYPE_TELEMETRY = 0x10
PROTOCOL_VERSION = 1

# 下行
TYPE_TARGET = 0x02
TYPE_STOP = 0x03
TYPE_STRAIGHT = 0x07
TYPE_MOVE = 0x08
TYPE_HEARTBEAT = 0x09
TYPE_CLEAR_ESTOP = 0x0A

TELEMETRY_FORMAT = "<BhhhhhhhBBB"
TELEMETRY_LENGTH = struct.calcsize(TELEMETRY_FORMAT)  # 18


def crc8(data: bytes) -> int:
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def build_frame(frame_type: int, payload: bytes = b"") -> bytes:
    if len(payload) > 255:
        raise ValueError("payload too long")
    body = bytes((len(payload), frame_type)) + payload
    return HEAD + body + bytes((crc8(body),))


def parse_frame(frame: bytes):
    """校验完整帧并返回 (type, payload)；无效返回 None。"""
    if len(frame) < 5 or frame[:2] != HEAD:
        return None
    length = frame[2]
    total = length + 5
    if len(frame) != total:
        return None
    if crc8(frame[2:4 + length]) != frame[-1]:
        return None
    return frame[3], frame[4:4 + length]


def parse_telemetry(payload: bytes):
    if len(payload) != TELEMETRY_LENGTH:
        return None
    values = struct.unpack(TELEMETRY_FORMAT, payload)
    if values[0] != PROTOCOL_VERSION:
        return None
    version, x_mm, y_mm, yaw_ddeg, roll_ddeg, pitch_ddeg, speed_mms, rpm, mode, flags, seq = values
    return {
        "version": version,
        "x_m": x_mm / 1000.0,
        "y_m": y_mm / 1000.0,
        "yaw_deg": yaw_ddeg / 10.0,
        "roll_deg": roll_ddeg / 10.0,
        "pitch_deg": pitch_ddeg / 10.0,
        "speed_mps": speed_mms / 1000.0,
        "rpm": rpm,
        "mode": mode,
        "flags": flags,
        "seq": seq,
    }
