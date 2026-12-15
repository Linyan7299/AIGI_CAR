# -*- coding: utf-8 -*-
"""AEAI 小车运动模型模拟器（离线调参用，不连车）

用途：调速度环 PID、轮距、绕前端半径等数值。
按键：W/A/S/D 手动，J/K 原地转 360°，R 绕前端 180°，空格停车。
"""
import math
import time
import tkinter as tk
from tkinter import ttk

BG = "#eef1f6"
PANEL = "#ffffff"
INK = "#1f2937"
MUTED = "#6b7280"
ACCENT = "#1f3864"
GREEN = "#2e7d32"
BLUE = "#1565c0"
RED = "#c62828"
GRID = "#dbe2ec"

WORLD = 3000.0


class SimCar(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("AEAI 小车运动模型（离线）")
        self.geometry("1180x800")
        self.configure(bg=BG)

        # ---- 状态 ----
        self.x = 500.0
        self.y = 500.0
        self.yaw = 0.0
        self.vL = 0.0
        self.vR = 0.0
        self.pwm = [0.0, 0.0]
        self.integral = [0.0, 0.0]
        self.prev_err = [0.0, 0.0]
        self.keys = set()
        self.mode = "manual"
        self.remain = 0.0
        self.last_yaw = 0.0
        self.last_t = time.time()
        self.trail = []
        self._job = None
        self._drive_job = None

        # ---- 可调参数 ----
        self.track = tk.DoubleVar(value=140.0)    # 轮距 mm
        self.arm = tk.DoubleVar(value=140.0)      # 轴到万向轮距离 L
        self.kp = tk.DoubleVar(value=0.7)
        self.ki = tk.DoubleVar(value=0.15)
        self.tau = tk.DoubleVar(value=0.12)       # 电机惯性 s
        self.gain_r = tk.DoubleVar(value=1.0)     # 右侧电机弱一点
        self.vmax = tk.DoubleVar(value=900.0)     # 100% PWM 对应 mm/s

        self._build()

        for k, name in (("w", "up"), ("s", "down"), ("a", "left"), ("d", "right")):
            self.bind_all("<KeyPress-%s>" % k, lambda e, n=name: self._key(n, True))
            self.bind_all("<KeyRelease-%s>" % k, lambda e, n=name: self._key(n, False))
        self.bind_all("<KeyPress-r>", lambda e: self._trigger("pivot", 180))
        self.bind_all("<KeyPress-j>", lambda e: self._trigger("spin", 360))
        self.bind_all("<KeyPress-k>", lambda e: self._trigger("spin", -360))
        self.bind_all("<KeyPress-space>", lambda e: self._key("stop", True))

        self.focus_set()
        self._loop()

    # ---------------- UI ----------------
    def _build(self):
        head = tk.Frame(self, bg=ACCENT, height=52)
        head.pack(fill="x")
        head.pack_propagate(False)
        tk.Label(head, text="AEAI 小车运动模型（离线调参）", bg=ACCENT, fg="white",
                 font=("Microsoft YaHei", 14, "bold")).pack(side="left", padx=16)

        body = tk.Frame(self, bg=BG)
        body.pack(fill="both", expand=True, padx=10, pady=10)
        self.canvas = tk.Canvas(body, bg=PANEL, highlightthickness=0)
        self.canvas.pack(side="left", fill="both", expand=True)

        side = tk.Frame(body, bg=BG, width=330)
        side.pack(side="right", fill="y", padx=(10, 0))
        side.pack_propagate(False)

        card = tk.Frame(side, bg=PANEL, highlightbackground="#d5dce8", highlightthickness=1)
        card.pack(fill="x")
        tk.Label(card, text="模型参数", bg=PANEL, fg=ACCENT,
                 font=("Microsoft YaHei", 10, "bold")).pack(anchor="w", padx=12, pady=(8, 4))

        rows = [("轮距 mm", self.track, 80, 240),
                ("绕前端 L mm", self.arm, 60, 220),
                ("速度环 Kp", self.kp, 0.1, 2.0),
                ("速度环 Ki", self.ki, 0.0, 1.0),
                ("电机惯性 τ s", self.tau, 0.02, 0.5),
                ("右轮增益", self.gain_r, 0.6, 1.0),
                ("满 PWM 速度 mm/s", self.vmax, 400, 1200)]
        for text, var, lo, hi in rows:
            r = tk.Frame(card, bg=PANEL)
            r.pack(fill="x", padx=10, pady=2)
            tk.Label(r, text=text, bg=PANEL, fg=MUTED, width=16, anchor="w",
                     font=("Microsoft YaHei", 9)).pack(side="left")
            val = tk.Label(r, text="", bg=PANEL, fg=INK, width=6, anchor="e",
                           font=("Consolas", 9, "bold"))
            val.pack(side="right")
            sc = tk.Scale(card, from_=lo, to=hi, resolution=(hi - lo) / 100.0,
                          orient="horizontal", variable=var, showvalue=False,
                          bg=PANEL, highlightthickness=0)
            sc.pack(fill="x", padx=10)
            var.trace_add("write", lambda *a, v=var, l=val: l.configure(text="%.2f" % v.get()))
            val.configure(text="%.2f" % var.get())

        tel = tk.Frame(side, bg=PANEL, highlightbackground="#d5dce8", highlightthickness=1)
        tel.pack(fill="x", pady=(10, 0))
        tk.Label(tel, text="状态", bg=PANEL, fg=ACCENT,
                 font=("Microsoft YaHei", 10, "bold")).pack(anchor="w", padx=12, pady=(8, 4))
        self.vals = {}
        for key, label in (("x", "X mm"), ("y", "Y mm"), ("yaw", "航向 °"),
                           ("v", "速度 mm/s"), ("vL", "左轮 mm/s"),
                           ("vR", "右轮 mm/s"), ("pwm", "PWM %"), ("mode", "模式")):
            r = tk.Frame(tel, bg=PANEL)
            r.pack(fill="x", padx=12, pady=1)
            tk.Label(r, text=label, bg=PANEL, fg=MUTED, width=10, anchor="w",
                     font=("Microsoft YaHei", 9)).pack(side="left")
            v = tk.Label(r, text="--", bg=PANEL, fg=INK, anchor="e",
                         font=("Consolas", 10, "bold"))
            v.pack(side="right")
            self.vals[key] = v
        tk.Label(tel, text="", bg=PANEL, height=1).pack()

        tip = tk.Frame(side, bg=PANEL, highlightbackground="#d5dce8", highlightthickness=1)
        tip.pack(fill="x", pady=(10, 0))
        tk.Label(tip, text="操作", bg=PANEL, fg=ACCENT,
                 font=("Microsoft YaHei", 10, "bold")).pack(anchor="w", padx=12, pady=(8, 2))
        for line in ("W A S D  手动", "J / K  原地转 360°", "R  绕前端 180°", "空格  停车"):
            tk.Label(tip, text=line, bg=PANEL, fg=INK,
                     font=("Microsoft YaHei", 9)).pack(anchor="w", padx=12)
        tk.Label(tip, text="", bg=PANEL).pack()

        self.status = tk.Label(self, text="就绪", bg=BG, fg=MUTED,
                               font=("Microsoft YaHei", 9), anchor="w")
        self.status.pack(fill="x", padx=12, pady=(0, 4))

    # ---------------- 输入 ----------------
    def _key(self, name, down):
        if name == "stop":
            self.keys.clear()
            self.mode = "manual"
            self.remain = 0.0
            return
        if down:
            self.keys.add(name)
        else:
            self.keys.discard(name)

    def _trigger(self, mode, angle):
        self.mode = mode
        self.remain = float(angle)
        self.last_yaw = self.yaw
        self.keys.clear()

    # ---------------- 物理 ----------------
    def _step(self, dt):
        kp, ki, tau = self.kp.get(), self.ki.get(), max(self.tau.get(), 0.01)
        track = self.track.get()
        arm = self.arm.get()

        if self.mode == "manual":
            v, w = 0.0, 0.0
            if "up" in self.keys:
                v += 220.0
            if "down" in self.keys:
                v -= 220.0
            if "left" in self.keys:
                w += 150.0
            if "right" in self.keys:
                w -= 150.0
            tgtL, tgtR = v - w, v + w
        elif self.mode == "spin":
            d = self.yaw - self.last_yaw
            d = (d + 180) % 360 - 180
            self.last_yaw = self.yaw
            self.remain -= d
            if abs(self.remain) < 3 or abs(self.remain) > 720:
                self.mode = "manual"
                tgtL = tgtR = 0.0
            else:
                u = max(-260.0, min(260.0, 4.0 * self.remain))
                tgtL, tgtR = -u, u
        else:  # pivot
            d = self.yaw - self.last_yaw
            d = (d + 180) % 360 - 180
            self.last_yaw = self.yaw
            self.remain -= d
            if abs(self.remain) < 3:
                self.mode = "manual"
                tgtL = tgtR = 0.0
            else:
                wd = max(-90.0, min(90.0, 3.0 * self.remain))
                wr = math.radians(wd)
                v = wr * arm
                tgtL, tgtR = v - wr * (track / 2), v + wr * (track / 2)

        # 速度环 PID → PWM
        tgt = [tgtL, tgtR]
        meas = [self.vL, self.vR]
        for i in (0, 1):
            err = tgt[i] - meas[i]
            self.integral[i] = max(-60.0, min(60.0, self.integral[i] + err * dt))
            self.pwm[i] = max(-100.0, min(100.0, kp * err + ki * self.integral[i]))

        # 电机一阶响应：PWM → 速度
        vmax = self.vmax.get()
        targets = [self.pwm[0] / 100.0 * vmax,
                   self.pwm[1] / 100.0 * vmax * self.gain_r.get()]
        self.vL += (targets[0] - self.vL) * min(1.0, dt / tau)
        self.vR += (targets[1] - self.vR) * min(1.0, dt / tau)

        v = (self.vL + self.vR) * 0.5
        w = (self.vR - self.vL) / track
        self.yaw = (self.yaw + math.degrees(w) * dt) % 360
        if self.yaw > 180:
            self.yaw -= 360
        self.x += v * math.cos(math.radians(self.yaw)) * dt
        self.y += v * math.sin(math.radians(self.yaw)) * dt

        self.trail.append((self.x, self.y))
        if len(self.trail) > 3000:
            del self.trail[:500]

    # ---------------- 主循环 ----------------
    def _loop(self):
        now = time.time()
        dt = min(0.05, max(0.001, now - self.last_t))
        self.last_t = now
        self._step(dt)
        self._draw()
        self._labels()
        self._job = self.after(30, self._loop)

    def _draw(self):
        c = self.canvas
        w, h = c.winfo_width(), c.winfo_height()
        if w < 20 or h < 20:
            return
        pad = 40
        sc = min((w - 2 * pad) / WORLD, (h - 2 * pad) / WORLD)

        def to_c(x, y):
            return (pad + x * sc, h - pad - y * sc)

        c.delete("all")
        for i in range(0, int(WORLD) + 1, 500):
            c.create_line(*to_c(i, 0), *to_c(i, WORLD), fill=GRID)
            c.create_line(*to_c(0, i), *to_c(WORLD, i), fill=GRID)
            if i % 1000 == 0:
                c.create_text(*to_c(i, 0), text="%dm" % (i / 1000), fill=MUTED)

        if len(self.trail) > 1:
            pts = []
            for x, y in self.trail[-1500:]:
                pts.extend(to_c(x, y))
            c.create_line(*pts, fill=GREEN, width=2)

        cx, cy = to_c(self.x, self.y)
        a = math.radians(self.yaw)
        L, W = 130 * sc, 70 * sc
        pts = [(cx + L * math.cos(a), cy - L * math.sin(a)),
               (cx - W * 0.6 * math.sin(a), cy - W * 0.6 * math.cos(a)),
               (cx + W * 0.6 * math.sin(a), cy + W * 0.6 * math.cos(a))]
        c.create_polygon(*[v for p in pts for v in p], fill=ACCENT, outline="white", width=2)

    def _labels(self):
        self.vals["x"].configure(text="%.0f" % self.x)
        self.vals["y"].configure(text="%.0f" % self.y)
        self.vals["yaw"].configure(text="%.1f" % self.yaw)
        self.vals["v"].configure(text="%.0f" % ((self.vL + self.vR) / 2))
        self.vals["vL"].configure(text="%.0f" % self.vL)
        self.vals["vR"].configure(text="%.0f" % self.vR)
        self.vals["pwm"].configure(text="%.0f / %.0f" % (self.pwm[0], self.pwm[1]))
        self.vals["mode"].configure(text=self.mode)
        self.status.configure(text="模型：轮距 %.0f mm ｜ L %.0f mm ｜ Kp %.2f ｜ Ki %.2f ｜ τ %.2f s"
                              % (self.track.get(), self.arm.get(), self.kp.get(),
                                 self.ki.get(), self.tau.get()))


if __name__ == "__main__":
    SimCar().mainloop()
