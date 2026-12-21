# -*- coding: utf-8 -*-
"""AEAI 小车地面站 v1 —— tkinter 实时轨迹 / 遥测 / 点击到点。"""
import csv
import math
import os
import queue
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import sources

BG = "#eef1f6"
PANEL = "#ffffff"
INK = "#1f2937"
MUTED = "#6b7280"
ACCENT = "#1f3864"
GREEN = "#2e7d32"
RED = "#c62828"
BLUE = "#1565c0"
GRID = "#dbe2ec"
GRID_MAJOR = "#b9c4d4"

WORLD_MM = 6000.0          # 场地 6m × 6m（要能装下 5m 直线测试）
CANVAS_PAD = 46


class GroundStation(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("AEAI 小车地面站 v1")
        self.geometry("1220x980")
        self.minsize(1060, 900)
        self.configure(bg=BG)

        self.source = None
        self.poses = queue.Queue()
        self.trail = []
        self._last_trail = None
        self._got_pose = False
        self._fx = None
        self._fy = None
        self.target = None
        self.pose = {"x": 3000.0, "y": 3000.0, "yaw": 0.0, "v": 0.0}
        self.scale = 0.2
        self.off_x = 0.0
        self.off_y = 0.0
        self._frame_count = 0
        self._fps = 0.0
        self._fps_t0 = time.time()
        self._state = {"x": 3000, "y": 3000, "yaw": 0, "v": 0}

        self.keys = set()
        self._rawdown = set()
        self._drive_job = None
        self._build_ui()
        self._conn_cancel = False
        self.after(400, self._auto_connect)
        self._start_remote()
        self.focus_set()
        for k, name in (("W", "up"), ("A", "left"), ("D", "right"),
                        ("Up", "up"),
                        ("Left", "left"), ("Right", "right"),
                        ("w", "up"), ("a", "left"), ("d", "right")):
            self.bind_all("<KeyPress-%s>" % k, lambda e, n=name: self._key(n, True))
            self.bind_all("<KeyRelease-%s>" % k, lambda e, n=name: self._key(n, False))
        self.bind_all("<KeyPress-j>", lambda e: self._spin(360))
        self.bind_all("<KeyPress-J>", lambda e: self._spin(360))
        self.bind_all("<KeyPress-k>", lambda e: self._spin(-360))
        self.bind_all("<KeyPress-K>", lambda e: self._spin(-360))
        self.bind_all("<KeyPress-space>", lambda e: self._estop())
        self.after(40, self._tick)

    # ---------------- UI ----------------
    def _build_ui(self):
        head = tk.Frame(self, bg=ACCENT, height=56)
        head.pack(fill="x")
        head.pack_propagate(False)
        tk.Label(head, text="AEAI 小车地面站", bg=ACCENT, fg="white",
                 font=("Microsoft YaHei", 15, "bold")).pack(side="left", padx=18)
        tk.Label(head, text="位置 · 姿态 · 速度 · 轨迹 · 点击到点", bg=ACCENT,
                 fg="#c7d2e8", font=("Microsoft YaHei", 9)).pack(side="left")

        body = tk.Frame(self, bg=BG)
        body.pack(fill="both", expand=True, padx=12, pady=12)

        left = tk.Frame(body, bg=PANEL, highlightbackground="#d5dce8",
                        highlightthickness=1)
        left.pack(side="left", fill="both", expand=True)
        self.canvas = tk.Canvas(left, bg=PANEL, highlightthickness=0, cursor="crosshair")
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda e: self._redraw())
        self.canvas.bind("<Button-1>", self._on_click)

        right = tk.Frame(body, bg=BG, width=330)
        right.pack(side="right", fill="y", padx=(12, 0))
        right.pack_propagate(False)
        self._build_panel(right)

        self.status = tk.Label(self, text="就绪", anchor="w", bg=BG, fg=MUTED,
                               font=("Microsoft YaHei", 9))
        self.status.pack(fill="x", padx=14, pady=(0, 6))

    def _build_panel(self, p):
        card = tk.Frame(p, bg=PANEL, highlightbackground="#d5dce8", highlightthickness=1)
        card.pack(fill="x")

        tk.Label(card, text="连接", bg=PANEL, fg=ACCENT,
                 font=("Microsoft YaHei", 10, "bold")).pack(anchor="w", padx=12, pady=(10, 2))

        row = tk.Frame(card, bg=PANEL)
        row.pack(fill="x", padx=12)
        self.mode = tk.StringVar(value="serial")
        tk.Radiobutton(row, text="模拟", variable=self.mode, value="sim",
                       command=self._on_mode, bg=PANEL, font=("Microsoft YaHei", 9)).pack(side="left")
        tk.Radiobutton(row, text="串口", variable=self.mode, value="serial",
                       command=self._on_mode, bg=PANEL, font=("Microsoft YaHei", 9)).pack(side="left", padx=8)

        row2 = tk.Frame(card, bg=PANEL)
        row2.pack(fill="x", padx=12, pady=6)
        self.port = ttk.Combobox(row2, width=12, state="readonly", values=self._ports())
        self.port.pack(side="left")
        self.baud = ttk.Combobox(row2, width=7, state="readonly",
                                 values=["9600", "115200"])
        self.port.set(self._default_port())
        self.baud.set("9600")
        self.baud.pack(side="left", padx=(4, 0))
        tk.Button(row2, text="刷新", command=self._refresh_ports, relief="flat",
                  bg="#e7ecf5", font=("Microsoft YaHei", 9)).pack(side="left", padx=4)
        self.btn_conn = tk.Button(row2, text="连接", command=self._toggle_conn,
                                  relief="flat", bg=ACCENT, fg="white",
                                  font=("Microsoft YaHei", 9, "bold"), width=6)
        self.btn_conn.pack(side="left")
        self.port.configure(state="readonly")
        tk.Label(card, text="", bg=PANEL, height=1).pack()

        tel = tk.Frame(p, bg=PANEL, highlightbackground="#d5dce8", highlightthickness=1)
        tel.pack(fill="x", pady=(12, 0))
        tk.Label(tel, text="遥测", bg=PANEL, fg=ACCENT,
                 font=("Microsoft YaHei", 10, "bold")).pack(anchor="w", padx=12, pady=(10, 4))
        self.vals = {}
        for key, label, unit in [("x", "X", "mm"), ("y", "Y", "mm"),
                                 ("yaw", "航向", "°"), ("dir", "朝向", ""),
                                 ("v", "速度", "mm/s"), ("dist", "距目标", "mm")]:
            r = tk.Frame(tel, bg=PANEL)
            r.pack(fill="x", padx=12, pady=3)
            tk.Label(r, text=label, bg=PANEL, fg=MUTED, width=6, anchor="w",
                     font=("Microsoft YaHei", 11, "bold")).pack(side="left")
            v = tk.Label(r, text="--", bg=PANEL, fg=ACCENT, anchor="e",
                         font=("Consolas", 17, "bold"))
            v.pack(side="right")
            tk.Label(r, text=unit, bg=PANEL, fg=MUTED, width=4, anchor="w",
                     font=("Microsoft YaHei", 10)).pack(side="right")
            self.vals[key] = v
        tk.Label(tel, text="", bg=PANEL, height=1).pack()

        ops = tk.Frame(p, bg=BG)
        ops.pack(fill="x", pady=(12, 0))
        tk.Button(ops, text="急停", command=self._estop, relief="flat", bg=RED, fg="white",
                  font=("Microsoft YaHei", 10, "bold")).pack(side="left", fill="x", expand=True)
        tk.Button(ops, text="清轨迹", command=self._clear, relief="flat", bg="#e7ecf5",
                  font=("Microsoft YaHei", 9)).pack(side="left", padx=6)
        tk.Button(ops, text="导出", command=self._export, relief="flat", bg="#e7ecf5",
                  font=("Microsoft YaHei", 9)).pack(side="left")
        tk.Button(ops, text="5m 直线", command=self._straight, relief="flat", bg="#4ade80",
                  font=("Microsoft YaHei", 9, "bold")).pack(side="left", padx=(6, 0))

        tip = tk.Frame(p, bg=PANEL, highlightbackground="#d5dce8", highlightthickness=1)
        tip.pack(fill="x", pady=(12, 0))
        tk.Label(tip, text="键盘遥控", bg=PANEL, fg=ACCENT,
                 font=("Microsoft YaHei", 10, "bold")).pack(anchor="w", padx=12, pady=(8, 2))
        tk.Label(tip, text="W/↑ 前进   A/← 左转   D/→ 右转（按一下走，再按一下停）", bg=PANEL, fg=INK,
                 font=("Microsoft YaHei", 9)).pack(anchor="w", padx=12)
        tk.Label(tip, text="（方向键同样可用）", bg=PANEL, fg=MUTED,
                 font=("Microsoft YaHei", 8)).pack(anchor="w", padx=12)
        tk.Label(tip, text="J 原地左转 360°   K 原地右转 360°", bg=PANEL, fg=GREEN,
                 font=("Microsoft YaHei", 9)).pack(anchor="w", padx=12, pady=(4, 0))
        tk.Label(tip, text="空格 = 急停   方向键按一下开始/再按一下停", bg=PANEL, fg=MUTED,
                 font=("Microsoft YaHei", 8)).pack(anchor="w", padx=12, pady=(0, 8))

        tk.Label(tip, text="速度", bg=PANEL, fg=ACCENT,
                 font=("Microsoft YaHei", 9, "bold")).pack(anchor="w", padx=12)
        self.speed = tk.IntVar(value=220)
        self.speed_label = tk.Label(tip, text="220 mm/s", bg=PANEL, fg=INK,
                                    font=("Consolas", 10, "bold"))
        self.speed_label.pack(anchor="e", padx=12)
        tk.Scale(tip, from_=60, to=600, orient="horizontal", variable=self.speed,
                 showvalue=False, bg=PANEL, highlightthickness=0,
                 command=self._on_speed).pack(fill="x", padx=8)

        # D-PAD：鼠标按住驱动，不依赖键盘焦点
        dp = tk.Frame(tip, bg=PANEL)
        dp.pack(fill="x", padx=12, pady=(0, 8))
        tk.Label(dp, text="屏幕按钮（点一下开始，再点一下停）", bg=PANEL, fg=MUTED,
                 font=("Microsoft YaHei", 8)).grid(row=0, column=0, columnspan=3, sticky="w")
        for r, c, text, name in ((1, 1, "W", "up"), (2, 0, "A", "left"),
                                 (2, 2, "D", "right")):
            b = tk.Button(dp, text=text, width=6, bg="#e7ecf5", relief="flat",
                          font=("Microsoft YaHei", 11, "bold"))
            b.grid(row=r, column=c, padx=2, pady=2)
            b.bind("<ButtonPress-1>", lambda e, n=name: self._key(n, True))
            b.bind("<ButtonRelease-1>", lambda e, n=name: self._key(n, False))
        tk.Button(dp, text="J 原地左转", bg="#dbe7ff", relief="flat",
                  font=("Microsoft YaHei", 9),
                  command=lambda: self._spin(360)).grid(row=1, column=2, padx=2, pady=2)

        logf = tk.Frame(p, bg=PANEL, highlightbackground="#d5dce8", highlightthickness=1)
        logf.pack(fill="both", expand=True, pady=(12, 0))
        tk.Label(logf, text="日志", bg=PANEL, fg=ACCENT,
                 font=("Microsoft YaHei", 10, "bold")).pack(anchor="w", padx=12, pady=(8, 2))
        self.logbox = tk.Text(logf, height=8, relief="flat", bg=PANEL, fg=MUTED,
                              font=("Consolas", 8), state="disabled", wrap="none")
        self.logbox.pack(fill="both", expand=True, padx=10, pady=(0, 8))

    # ---------------- 本机远程控制（手机模拟用） ----------------
    def _start_remote(self):
        """在 127.0.0.1:8123 开一个口，手机页发来的指令转给当前数据源。"""
        import threading
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        from urllib.parse import urlparse, parse_qs

        app = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _ok(self):
                body = b'{"ok": true}'
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                u = urlparse(self.path)
                q = parse_qs(u.query)

                if u.path == "/state":
                    import json as _json
                    body = _json.dumps(app._state).encode()
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return

                def g(k, d=0):
                    try:
                        return int(float(q.get(k, [d])[0]))
                    except Exception:
                        return d

                def act():
                    if not app.source:
                        return
                    try:
                        if u.path == "/drive":
                            app.source.send_drive(g("vl"), g("vr"))
                        elif u.path == "/straight":
                            app.source.send_straight(g("dist", 5000), g("speed", 250))
                        elif u.path == "/spin":
                            app.source.send_spin(g("deg", 360))
                        elif u.path == "/stop":
                            app.source.emergency_stop()
                    except Exception:
                        pass

                app.after(0, act)
                self._ok()

        try:
            srv = ThreadingHTTPServer(("127.0.0.1", 8123), H)
            threading.Thread(target=srv.serve_forever, daemon=True).start()
        except Exception:
            pass

    # ---------------- 数据源 ----------------
    def _ports(self):
        """蓝牙会有两个口，硬件 ID 全 0 的占位口打不开，排到最后。"""
        try:
            from serial.tools import list_ports
            ports = list(list_ports.comports())

            def score(p):
                hwid = (p.hwid or "").upper()
                desc = (p.description or "").upper()
                bt = "BTHENUM" in hwid or "BLUETOOTH" in desc
                fake = "000000000000" in hwid
                if bt and not fake:
                    return 0
                if "CH340" in desc or "USB-SERIAL" in desc:
                    return 1
                if bt:
                    return 3
                return 2

            items = [p.device for p in sorted(ports, key=score)
                     if "000000000000" not in (p.hwid or "")]
            return items or ["（无）"]
        except Exception:
            return ["（无）"]

    def _default_port(self):
        ports = self._ports()
        want = ""
        try:
            cfg = os.path.join(os.path.dirname(os.path.abspath(__file__)), "port.txt")
            with open(cfg, encoding="utf-8") as f:
                want = f.read().strip()
        except Exception:
            pass
        if want in ports:
            return want
        return ports[0] if ports else ""

    def _refresh_ports(self):
        vals = self._ports()
        self.port["values"] = vals
        if self.port.get() not in vals:
            self.port.set(self._default_port())
        self._log("已刷新端口列表")

    def _on_mode(self):
        if self.mode.get() == "serial":
            self.port.configure(state="readonly")
        else:
            self.port.configure(state="disabled")

        if self.mode.get() == "sim":
            self._cancel_connect()
            if self.source is not None and not isinstance(self.source, sources.SimSource):
                self._stop_source()
                self.btn_conn.configure(text="连接", bg=ACCENT)
                self._log("切换到模拟，已断开串口")
        else:
            if isinstance(self.source, sources.SimSource):
                self._stop_source()
                self.btn_conn.configure(text="连接", bg=ACCENT)
                self._log("切换到串口，已停止模拟")

    def _cancel_connect(self):
        if getattr(self, "_connecting", False):
            self._conn_cancel = True
            self._connecting = False
            self.btn_conn.configure(text="连接", bg=ACCENT)
            self._log("已取消连接")

    def _auto_connect(self):
        if self.source is None and self.mode.get() == "serial":
            self._toggle_conn()

    def _start_sim(self):
        self._stop_source()
        self.source = sources.SimSource()
        self.source.start()
        self._log("模拟模式已启动")

    def _stop_source(self):
        if self.source:
            try:
                self.source.stop()
            except Exception:
                pass
            self.source = None

    def _toggle_conn(self):
        if self.source:
            self._stop_source()
            self.btn_conn.configure(text="连接", bg=ACCENT)
            self._log("已断开")
            return
        if self.mode.get() == "sim":
            self._start_sim()
            self.btn_conn.configure(text="断开", bg=RED)
            return
        if getattr(self, "_connecting", False):
            self._conn_cancel = True
            self._connecting = False
            self.btn_conn.configure(text="连接", bg=ACCENT)
            self._log("已取消连接")
            return

        self._conn_cancel = False
        port = self.port.get() or self._default_port()
        if not port or port.startswith("（"):
            messagebox.showwarning("提示", "没有可用串口")
            return

        baud = int(self.baud.get())
        self._connecting = True
        self.btn_conn.configure(text="连接中…", bg="#9ca3af")
        self._log("正在连接 %s @%d ..." % (port, baud))
        import threading
        threading.Thread(target=self._open_serial, args=(port, baud), daemon=True).start()

    def _open_serial(self, port, baud):
        """最多 60 秒重试：HC-05 刚上电时 Windows 蓝牙 SPP 要几秒才就绪。"""
        t0 = time.time()
        last = None
        last_log = -9.0
        while time.time() - t0 < 60.0:
            if getattr(self, "_conn_cancel", False):
                return
            try:
                src = sources.SerialSource(port, baud)
                if getattr(self, "_conn_cancel", False):
                    try:
                        src.stop()
                    except Exception:
                        pass
                    return
                self.after(0, self._conn_ok, port, baud, src)
                return
            except Exception as exc:
                last = exc
                if time.time() - t0 - last_log > 2.5:
                    last_log = time.time() - t0
                    self.after(0, self._log, "等待 HC-05 就绪… %s" % str(exc)[:40])
                time.sleep(0.5)
        self.after(0, self._conn_fail, ["%s: %s" % (port, last)])

    def _conn_ok(self, port, baud, src):
        # 新连接：清掉旧轨迹，避免模拟/上次的轨迹连到真车位置上
        self.trail.clear()
        self._last_trail = None
        self._fx = None
        self._fy = None
        self.pose = {"x": 3000.0, "y": 3000.0, "yaw": 0.0, "v": 0.0}
        self._fx = None
        self._fy = None
        self._state = dict(self.pose)
        self._got_pose = False
        self._log("串口已打开，等待小车遥测…")
        self.focus_set()
        self._connecting = False
        self.source = src
        self.btn_conn.configure(text="断开", bg=RED)
        self._log("已连接 %s @%d" % (port, baud))

    def _conn_fail(self, errs):
        self._connecting = False
        self.btn_conn.configure(text="连接", bg=ACCENT)
        messagebox.showerror("串口打不开", "\n".join(errs))

    # ---------------- 键盘遥控 ----------------
    def _key(self, name, down):
        names = {"up": "前进", "down": "后退", "left": "左转", "right": "右转"}
        if down:
            if name in self._rawdown:
                return                      # 按住时系统自动重复，忽略
            self._rawdown.add(name)
            if name in self.keys:
                self.keys.discard(name)
                self._log("停止 " + names.get(name, name))
            else:
                self.keys.add(name)
                self._log("开始 " + names.get(name, name))
            if self.keys and self._drive_job is None:
                self._drive_tick()
            elif not self.keys and self._drive_job is not None:
                self.after_cancel(self._drive_job)
                self._drive_job = None
                self._send_drive(0, 0)
                self._log("停")
        else:
            self._rawdown.discard(name)

    def _drive_tick(self):
        v = 0.0
        w = 0.0
        if "up" in self.keys:
            v += self.speed.get()
        if "left" in self.keys:
            w += 150.0        # 转向速度固定，不受速度滑块影响
        if "right" in self.keys:
            w -= 150.0
        self._send_drive(int(v - w), int(v + w))
        self._drive_job = self.after(50, self._drive_tick)

    def _on_speed(self, val):
        self.speed_label.configure(text="%d mm/s" % int(float(val)))


    def _straight(self, dist=5000, speed=250):
        if not self.source:
            return
        self._halt_drive()
        try:
            self.source.send_straight(dist, speed)
            self._log("5m 直线测试：%dmm @%dmm/s" % (dist, speed))
        except Exception as exc:
            self._log("直线测试发送失败：%s" % exc)

    def _spin(self, deg):
        if not self.source:
            return
        self._halt_drive()
        try:
            self.source.send_spin(deg)
            self._log("特技：原地转 %+d°" % deg)
        except Exception as exc:
            self._log("特技发送失败：%s" % exc)

    def _send_drive(self, vl, vr):
        if not self.source:
            return
        try:
            self.source.send_drive(vl, vr)
        except Exception:
            pass

    # ---------------- 交互 ----------------
    def _halt_drive(self):
        """清掉锁存的 W/A/D 和 50ms 发送循环，让直线/转圈/导航能接管。"""
        self.keys.clear()
        self._rawdown.clear()
        if self._drive_job is not None:
            self.after_cancel(self._drive_job)
            self._drive_job = None

    def _on_click(self, event):
        self.focus_force()
        if not self.source:
            return
        x_mm, y_mm = self._to_world(event.x, event.y)
        if not (0 <= x_mm <= WORLD_MM and 0 <= y_mm <= WORLD_MM):
            return
        self._halt_drive()
        self.target = (x_mm, y_mm)
        self.source.send_target(x_mm, y_mm)
        self._log(f"下发目标 ({x_mm:.0f}, {y_mm:.0f}) mm")
        self._redraw()

    def _estop(self):
        self._halt_drive()
        if self.source:
            self.source.emergency_stop()
        self.target = None
        self._log("急停")
        self._redraw()

    def _clear(self):
        self.trail.clear()
        self._redraw()
        self._log("轨迹已清空")

    def _export(self):
        if not self.trail:
            messagebox.showinfo("导出", "还没有轨迹")
            return
        path = filedialog.asksaveasfilename(defaultextension=".csv",
                                            filetypes=[("CSV", "*.csv")],
                                            initialfile="trajectory.csv")
        if not path:
            return
        with open(path, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["t", "x_mm", "y_mm", "yaw_deg"])
            for t, x, y, yaw in self.trail:
                w.writerow([f"{t:.3f}", f"{x:.1f}", f"{y:.1f}", f"{yaw:.2f}"])
        self._log(f"已导出 {len(self.trail)} 点")

    # ---------------- 坐标 ----------------
    def _update_transform(self):
        w = max(self.canvas.winfo_width(), 10)
        h = max(self.canvas.winfo_height(), 10)
        self.scale = min((w - 2 * CANVAS_PAD) / WORLD_MM,
                         (h - 2 * CANVAS_PAD) / WORLD_MM)
        self.off_x = (w - WORLD_MM * self.scale) / 2
        self.off_y = (h - WORLD_MM * self.scale) / 2

    def _to_canvas(self, x_mm, y_mm):
        return (self.off_x + x_mm * self.scale,
                self.canvas.winfo_height() - self.off_y - y_mm * self.scale)

    def _to_world(self, cx, cy):
        x = (cx - self.off_x) / self.scale
        y = (self.canvas.winfo_height() - self.off_y - cy) / self.scale
        return x, y

    # ---------------- 绘制 ----------------
    def _redraw(self):
        c = self.canvas
        self._update_transform()
        c.delete("all")

        for i in range(0, int(WORLD_MM) + 1, 500):
            x0, y0 = self._to_canvas(i, 0)
            x1, y1 = self._to_canvas(i, WORLD_MM)
            c.create_line(x0, y0, x1, y1,
                          fill=GRID_MAJOR if i % 1000 == 0 else GRID)
            x0, y0 = self._to_canvas(0, i)
            x1, y1 = self._to_canvas(WORLD_MM, i)
            c.create_line(x0, y0, x1, y1,
                          fill=GRID_MAJOR if i % 1000 == 0 else GRID)
        for i in range(0, int(WORLD_MM) + 1, 1000):
            x0, y0 = self._to_canvas(i, 0)
            c.create_text(x0, y0 + 14, text=f"{i/1000:.0f}m", fill=MUTED,
                          font=("Microsoft YaHei", 7))

        if len(self.trail) > 1:
            pts = []
            for _, x, y, _ in self.trail[-2000:]:
                pts.extend(self._to_canvas(x, y))
            c.create_line(*pts, fill=GREEN, width=2, smooth=False)

        if self.target:
            tx, ty = self._to_canvas(*self.target)
            c.create_oval(tx - 7, ty - 7, tx + 7, ty + 7, outline=RED, width=2)
            c.create_line(tx - 12, ty, tx + 12, ty, fill=RED)
            c.create_line(tx, ty - 12, tx, ty + 12, fill=RED)

        rx, ry = self._to_canvas(self.pose["x"], self.pose["y"])
        a = math.radians(self.pose["yaw"])
        L, W = 130 * self.scale, 70 * self.scale
        pts = [(rx + L * math.cos(a), ry - L * math.sin(a)),
               (rx - W * 0.6 * math.sin(a), ry - W * 0.6 * math.cos(a)),
               (rx + W * 0.6 * math.sin(a), ry + W * 0.6 * math.cos(a))]
        c.create_polygon(*[v for p in pts for v in p], fill=ACCENT, outline="white", width=2)

    # ---------------- 主循环 ----------------
    def _tick(self):
        if self.source:
            drained = 0
            while True:
                try:
                    p = self.source.q.get_nowait()
                except queue.Empty:
                    break
                if "led" in p:
                    self._log("LED 确认 %d%%" % p["led"])
                    continue
                # 位置平滑，去里程毛刺
                if self._fx is None:
                    self._fx, self._fy = p["x"], p["y"]
                else:
                    self._fx += 0.35 * (p["x"] - self._fx)
                    self._fy += 0.35 * (p["y"] - self._fy)
                p = {"x": self._fx, "y": self._fy, "yaw": p["yaw"], "v": p["v"]}
                if not getattr(self, "_got_pose", False):
                    self._got_pose = True
                    self._log("收到小车遥测，已就绪")
                self.pose = p
                self._state = {"x": p["x"], "y": p["y"], "yaw": p["yaw"], "v": p["v"]}
                if (self._last_trail is None or
                        math.hypot(p["x"] - self._last_trail[0], p["y"] - self._last_trail[1]) > 6.0):
                    self.trail.append((time.time(), p["x"], p["y"], p["yaw"]))
                    self._last_trail = (p["x"], p["y"])
                if len(self.trail) > 6000:
                    del self.trail[:1000]
                drained += 1
            if drained:
                self._frame_count += drained
                self._update_labels()
                self._redraw()

        now = time.time()
        if now - self._fps_t0 >= 1.0:
            self._fps = self._frame_count / (now - self._fps_t0)
            self._frame_count = 0
            self._fps_t0 = now
            self.status.configure(
                text=f"{self.source.name if self.source else '未连接'} ｜ 帧率 {self._fps:.0f} Hz ｜ "
                     f"轨迹 {len(self.trail)} 点 ｜ 场地 6×6 m")
        self.after(40, self._tick)

    def _update_labels(self):
        p = self.pose
        yaw = p["yaw"] % 360
        self.vals["x"].configure(text=f"{p['x']:.0f}")
        self.vals["y"].configure(text=f"{p['y']:.0f}")
        self.vals["yaw"].configure(text=f"{yaw:.0f}")
        self.vals["dir"].configure(text=("前" if yaw < 45 or yaw >= 315 else
                                         "左" if yaw < 135 else
                                         "后" if yaw < 225 else "右"))
        self.vals["v"].configure(text=f"{p['v']:.0f}")
        if self.target:
            d = math.hypot(self.target[0] - p["x"], self.target[1] - p["y"])
            self.vals["dist"].configure(text=f"{d:.0f}")
        else:
            self.vals["dist"].configure(text="--")

    def _log(self, msg):
        self.logbox.configure(state="normal")
        self.logbox.insert("end", time.strftime("%H:%M:%S ") + msg + "\n")
        lines = int(self.logbox.index("end-1c").split(".")[0])
        if lines > 200:
            self.logbox.delete("1.0", "50.0")
        self.logbox.see("end")
        self.logbox.configure(state="disabled")


if __name__ == "__main__":
    app = GroundStation()
    app.mainloop()

