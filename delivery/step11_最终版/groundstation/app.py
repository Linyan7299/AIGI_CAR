#!/usr/bin/env python3
"""AEAI 地面站桌面入口。

同一套后端既可由 pywebview 的桌面窗口打开，也可通过 --no-window 只起
本地 HTTP 服务（开发/截图用）。UI 轮询 /api/state，串口由独立线程管理。
"""
from __future__ import annotations

import argparse
import json
import logging
import math
import os
import sys
import threading
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from logging.handlers import RotatingFileHandler
from pathlib import Path

from serial_link import SerialLink

log = logging.getLogger("aeai.app")

BASE_DIR = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))
WEB_DIR = BASE_DIR / "web"
EMBLEM_ICO = WEB_DIR / "assets" / "emblem.ico"


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} 不是数字")
    if not math.isfinite(float(value)):
        raise ValueError(f"{name} 非有限数")
    return float(value)


class Handler(SimpleHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    link: SerialLink
    web_dir = WEB_DIR

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(self.web_dir), **kwargs)

    def log_message(self, fmt, *args):
        return

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def _send_json(self, obj, status=200):
        data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _read_json(self):
        raw_length = self.headers.get("Content-Length", "0") or "0"
        try:
            length = int(raw_length)
        except ValueError as exc:
            raise ValueError("Content-Length 无效") from exc
        if length < 0 or length > 4096:
            raise ValueError("请求体过大")
        if length == 0:
            return {}
        body = self.rfile.read(length)
        try:
            data = json.loads(body.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise ValueError("JSON 无效") from exc
        if not isinstance(data, dict):
            raise ValueError("JSON 必须是对象")
        return data

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path == "/api/state":
            self._send_json(self.link.snapshot())
            return
        if path.startswith("/api/"):
            self._send_json({"ok": False, "error": "unknown api"}, 404)
            return
        super().do_GET()

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        if not path.startswith("/api/"):
            self._send_json({"ok": False, "error": "not found"}, 404)
            return

        try:
            body = self._read_json()
        except ValueError as exc:
            self._send_json({"ok": False, "error": str(exc)}, 400)
            return

        ok = False
        try:
            if path == "/api/move":
                v = _number(body.get("v_mms"), "v_mms")
                w = _number(body.get("w_dps"), "w_dps")
                ok = self.link.move(v, w)

            elif path == "/api/straight5":
                speed_mps = _number(body.get("speed_mps"), "speed_mps")
                ok = self.link.straight_5m(speed_mps * 1000.0)

            elif path == "/api/target":
                x_m = _number(body.get("x_m"), "x_m")
                y_m = _number(body.get("y_m"), "y_m")
                speed_mps = _number(body.get("speed_mps"), "speed_mps")
                ok = self.link.goto_target(x_m, y_m, speed_mps * 1000.0)

            elif path == "/api/estop":
                ok = self.link.emergency_stop()

            elif path == "/api/clear_estop":
                ok = self.link.clear_estop()

            else:
                self._send_json({"ok": False, "error": "unknown api"}, 404)
                return
        except ValueError as exc:
            self._send_json({"ok": False, "error": str(exc)}, 400)
            return
        except Exception:
            log.exception("API 处理失败: %s", path)
            self._send_json({"ok": False, "error": "internal error"}, 500)
            return

        self._send_json({"ok": bool(ok), "state": self.link.snapshot()}, 200 if ok else 409)


class AppServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def start_http_server(port: int, link: SerialLink):
    handler = type("BoundHandler", (Handler,), {"link": link, "web_dir": WEB_DIR})
    server = AppServer(("127.0.0.1", port), handler)
    thread = threading.Thread(target=server.serve_forever, name="http-api", daemon=True)
    thread.start()
    return server, server.server_address[1]


def parse_args():
    parser = argparse.ArgumentParser(description="AEAI 地面站")
    parser.add_argument("--serial-port", default="COM7", help="蓝牙串口，默认 COM7")
    parser.add_argument("--port", type=int, default=0, help="本地 HTTP 端口，0=自动")
    parser.add_argument("--no-window", action="store_true", help="只启动本地服务（开发用）")
    parser.add_argument("--debug", action="store_true", help="打开 WebView 调试")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    formatter = logging.Formatter("%(asctime)s %(levelname)s %(name)s: %(message)s")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")

    # 桌面程序没有控制台，日志落到本地文件，方便排查 COM7 / 蓝牙问题
    try:
        log_dir = Path(os.environ.get("LOCALAPPDATA", str(Path.home()))) / "AEAI GroundStation"
        log_dir.mkdir(parents=True, exist_ok=True)
        file_handler = RotatingFileHandler(
            log_dir / "groundstation.log",
            maxBytes=1_000_000,
            backupCount=2,
            encoding="utf-8",
        )
        file_handler.setFormatter(formatter)
        logging.getLogger().addHandler(file_handler)
    except OSError:
        pass

    link = SerialLink(args.serial_port, 9600)
    link.start()

    server, port = start_http_server(args.port, link)
    url = f"http://127.0.0.1:{port}/"
    server_thread = None  # start_http_server 内部已 daemon

    try:
        if args.no_window:
            print(url, flush=True)
            try:
                threading.Event().wait()
            except KeyboardInterrupt:
                pass
            return 0

        import webview  # 延迟导入，开发/截图不需要桌面窗口

        webview.create_window(
            "AEAI 地面站",
            url,
            width=1420,
            height=850,
            min_size=(1160, 720),
            background_color="#06172E",
            text_select=False,
            confirm_close=False,
            resizable=True,
            zoomable=False,
        )
        webview.start(debug=args.debug, icon=str(EMBLEM_ICO))
        return 0
    finally:
        link.stop()
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
    raise SystemExit(main())
