# -*- coding: utf-8 -*-
"""蓝牙测试：给 check07_ble_led_pwm 发 LED 亮度帧。

用法：
    python send_led.py COM7 50        # 发一帧 50%
    python send_led.py COM7          # 依次发 0/25/50/75/100
"""
import sys
import time

import serial


def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def frame(duty):
    body = bytes([1, 0x06, duty & 0xFF])
    return b"\xAA\x55" + body + bytes([crc8(body)])


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return
    port = sys.argv[1]
    duties = [int(sys.argv[2])] if len(sys.argv) > 2 else [0, 25, 50, 75, 100]

    s = serial.Serial(port, 9600, timeout=0.3, write_timeout=0.3)
    for d in duties:
        f = frame(d)
        s.write(f)
        print("TX", d, "%", f.hex())
        time.sleep(0.25)
        r = s.read(16)
        if r:
            print("   RX", r.hex())
    s.close()


if __name__ == "__main__":
    main()
