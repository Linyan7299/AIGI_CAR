# -*- coding: utf-8 -*-
"""AEAI 手机遥控：电脑开一个网页服务，手机连同一 Wi-Fi 打开就能控制小车。

电脑通过串口（HC-05 蓝牙虚拟串口）连小车，手机只负责发指令。

用法：
    python phone_control.py [COM口] [端口]
    不写 COM 口就自动找第一个可用串口（通常就是 HC-05 的）。
"""
import io
import json
import os
import socket
import ssl
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import serial
from serial.tools import list_ports

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from protocol import encode_drive, encode_spin, encode_stop, encode_straight
import phone_cert   # noqa: E402

PORT = 8000
SIM_MODE = False
HTTPS_PORT = 8443
SER = None
LOCK = threading.Lock()
LAST = {"vl": 0, "vr": 0, "t": 0.0}

def forward(path, **params):
    """把指令转给电脑上的地面站（127.0.0.1:8123，模拟模式）。"""
    import urllib.request
    import urllib.parse
    url = "http://127.0.0.1:8123" + path
    if params:
        url += "?" + urllib.parse.urlencode(params)
    try:
        urllib.request.urlopen(url, timeout=0.5).read()
    except Exception:
        pass


PAGE = """<!doctype html>
<html lang="zh"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>AEAI 小车遥控</title>
<style>
  * { -webkit-tap-highlight-color: transparent; }
  body { margin:0; font-family:-apple-system,"Microsoft YaHei",sans-serif;
         background:#0f172a; color:#e2e8f0; user-select:none; }
  header { background:#1f3864; padding:14px; text-align:center;
           font-size:18px; font-weight:700; letter-spacing:1px; }
  #stat { text-align:center; font-size:13px; color:#94a3b8; padding:8px; }
  .pad { display:grid; grid-template-columns:repeat(3,1fr); gap:10px;
         padding:16px; max-width:420px; margin:0 auto; }
  button { border:0; border-radius:14px; height:86px; font-size:20px;
           font-weight:700; color:#0f172a; background:#7dd3fc;
           box-shadow:0 4px 0 #0284c7; }
  button:active { transform:translateY(2px); box-shadow:0 2px 0 #0284c7; }
  .empty { visibility:hidden; }
  .speed { max-width:420px; margin:0 auto 10px; padding:0 16px; }
  .speedhead { display:flex; justify-content:space-between; font-size:14px;
               color:#94a3b8; margin-bottom:6px; }
  #speed { width:100%; height:32px; }
  .trick { max-width:420px; margin:0 auto; display:grid;
           grid-template-columns:1fr 1fr; gap:10px; padding:0 16px; }
  .trick button { height:64px; font-size:16px; background:#fbbf24;
                  box-shadow:0 4px 0 #b45309; }
  .tiltbox { max-width:420px; margin:16px auto 0; padding:0 16px; text-align:center; }
  .tiltbox button { width:100%; height:60px; font-size:17px; background:#a78bfa;
                    box-shadow:0 4px 0 #6d28d9; }
  #tiltinfo { font-size:13px; color:#94a3b8; padding:8px 0; }
  #stop { max-width:420px; margin:16px auto; padding:0 16px; }
  #stop button { width:100%; height:70px; background:#ef4444; color:#fff;
                 box-shadow:0 4px 0 #991b1b; font-size:20px; }
</style></head>
<body>
<header>AEAI 小车遥控 <span style="font-size:12px;color:#c7d2e8">v3</span></header>
<div id="stat">连接中…</div>

<div class="pad">
  <button class="empty"></button>
  <button id="up">W 前进</button>
  <button class="empty"></button>
  <button id="left">A 左转</button>
  <button class="empty"></button>
  <button id="right">D 右转</button>
</div>

<div class="speed">
  <div class="speedhead"><span>速度</span><b id="speedval">220 mm/s</b></div>
  <input id="speed" type="range" min="60" max="600" step="10" value="220">
</div>

<div class="trick">
  <button id="spinL">J 原地左转 360°</button>
  <button id="spinR">K 原地右转 360°</button>
  <button id="straight" class="wide">5m 直线测试</button>
</div>

<div class="tiltbox">
  <button id="tilt">开启体感（倾角控制）</button>
  <button id="calib" style="margin-top:8px;height:48px;font-size:15px;background:#fbbf24;box-shadow:0 4px 0 #b45309;">平放校准</button>
  <button id="calvec" style="margin-top:6px;height:48px;font-size:15px;background:#34d399;box-shadow:0 4px 0 #059669;">方向校准</button>
  <label style="display:inline-block;font-size:13px;color:#94a3b8;margin-top:6px;margin-right:14px;"><input type="checkbox" id="invfb"> 前后反向</label>
  <label style="display:inline-block;font-size:13px;color:#94a3b8;margin-top:6px;"><input type="checkbox" id="invlr"> 左右反向</label>
  <label style="display:block;font-size:13px;color:#94a3b8;"><input type="checkbox" id="landscape" checked> 横放（默认）</label>
  <div id="tiltinfo">未开启</div>
</div>

<div id="stop"><button id="estop">急停</button></div>

<script>
let V = 220;
let keys = new Set(), timer = null;

function send(vl, vr) {
  fetch('/drive?vl=' + vl + '&vr=' + vr).catch(() => {});
}

function tick() {
  let v = 0, w = 0;
  if (keys.has('up')) v += V;
  if (keys.has('left')) w += 150;
  if (keys.has('right')) w -= 150;
  send(Math.round(v - w), Math.round(v + w));
}

function start() {
  if (!timer) { tick(); timer = setInterval(tick, 120); }
}

function stop() {
  keys.clear();
  if (timer) { clearInterval(timer); timer = null; }
  send(0, 0);
}

let lastPress = 0;
function toggleKey(name) {
  if (keys.has(name)) { keys.delete(name); if (!keys.size) stop(); }
  else { keys.add(name); start(); }
}
function pressAux(name) {
  if (!keys.has(name)) { keys.add(name); start(); }
}
function releaseAux(name) {
  if (keys.has(name)) { keys.delete(name); if (!keys.size) stop(); }
}
function bind(id, name) {
  const el = document.getElementById(id);
  if (name === 'up') {
    el.addEventListener('touchstart', e => { e.preventDefault(); lastPress = Date.now(); toggleKey(name); });
    el.addEventListener('mousedown', e => {
      e.preventDefault();
      if (Date.now() - lastPress < 600) return;
      toggleKey(name);
    });
  } else {
    el.addEventListener('touchstart', e => { e.preventDefault(); lastPress = Date.now(); pressAux(name); });
    el.addEventListener('touchend', e => { e.preventDefault(); releaseAux(name); });
    el.addEventListener('mousedown', e => {
      e.preventDefault();
      if (Date.now() - lastPress < 600) return;
      pressAux(name);
    });
    el.addEventListener('mouseup', e => { e.preventDefault(); releaseAux(name); });
    el.addEventListener('mouseleave', () => releaseAux(name));
  }
}

bind('up', 'up'); bind('left', 'left'); bind('right', 'right');

function haltMotion() {
  stop();
  if (tiltOn) stopTilt();
}
document.getElementById('spinL').onclick = () => { haltMotion(); fetch('/spin?deg=360'); };
document.getElementById('spinR').onclick = () => { haltMotion(); fetch('/spin?deg=-360'); };
document.getElementById('straight').onclick = () => { haltMotion(); fetch('/straight?dist=5000&speed=250'); };
document.getElementById('speed').oninput = e => {
  V = parseInt(e.target.value, 10);
  document.getElementById('speedval').textContent = V + ' mm/s';
};
document.getElementById('estop').onclick = () => { stop(); if (tiltOn) stopTilt(); fetch('/stop'); };

setInterval(() => {
  fetch('/status').then(r => r.json()).then(st => {
    document.getElementById('stat').textContent =
      (st.sim ? '模拟模式' : (st.serial ? '串口 ' + st.port : '串口未打开')) +
      ' ｜ 最近指令 ' + st.vl + ',' + st.vr +
      (st.age >= 0 ? '（' + st.age + 's 前）' : '');
  }).catch(() => {});
}, 1000);

// ---------- 体感（陀螺仪/加速度倾角） ----------
let tiltOn = false, tiltBaseB = null, tiltBaseG = null;
let lastB = 0, lastG = 0;
let fwdVec = null, leftVec = null;     // 由“方向校准”学习得到，单位向量
let tiltLatest = {v:0, w:0}, tiltTimer = null;
const clamp = (x,a,b) => Math.max(a, Math.min(b, x));

function startTilt() {
  const enable = () => {
    tiltOn = true;
    tiltBaseB = tiltBaseG = null;
    fwdVec = leftVec = null;
    document.getElementById('tilt').textContent = '关闭体感';
    document.getElementById('tiltinfo').textContent = '已开启：请先平放，再点“平放校准”';
    window.addEventListener('deviceorientation', onTilt);
    tiltTimer = setInterval(() => {
      send(Math.round(tiltLatest.v - tiltLatest.w), Math.round(tiltLatest.v + tiltLatest.w));
    }, 100);
  };

  if (typeof DeviceOrientationEvent !== 'undefined' &&
      typeof DeviceOrientationEvent.requestPermission === 'function') {
    DeviceOrientationEvent.requestPermission().then(p => {
      if (p === 'granted') enable();
      else alert('需要允许“动作与方向”权限');
    }).catch(err => alert('体感权限失败：' + err));
  } else if (typeof DeviceOrientationEvent === 'undefined') {
    alert('此浏览器不支持体感');
  } else {
    enable();
  }
}

function stopTilt() {
  tiltOn = false;
  window.removeEventListener('deviceorientation', onTilt);
  if (tiltTimer) { clearInterval(tiltTimer); tiltTimer = null; }
  tiltLatest = {v:0, w:0};
  fwdVec = leftVec = null;
  send(0, 0);
  document.getElementById('tilt').textContent = '开启体感（倾角控制）';
  document.getElementById('tiltinfo').textContent = '未开启';
}

function deltaVec() {
  return [lastB - (tiltBaseB || 0), lastG - (tiltBaseG || 0)];
}

function unit(v) {
  const m = Math.hypot(v[0], v[1]);
  return m > 1e-6 ? [v[0] / m, v[1] / m] : null;
}

function onTilt(e) {
  const b = e.beta || 0, g = e.gamma || 0;
  lastB = b; lastG = g;

  if (tiltBaseB === null) { tiltBaseB = b; tiltBaseG = g; return; }

  const d = deltaVec();
  let f, s;

  if (fwdVec && leftVec) {
    // 投影到现场学习到的“前进/向左”方向
    f = d[0] * fwdVec[0] + d[1] * fwdVec[1];
    s = d[0] * leftVec[0] + d[1] * leftVec[1];
  } else {
    // 还没校准：按横/竖握法给个估计，仅用于看数值
    const land = document.getElementById('landscape').checked;
    if (land) { f = d[1]; s = d[0]; } else { f = d[0]; s = d[1]; }
  }

  const sFb = document.getElementById('invfb').checked ? -1 : 1;
  const sLr = document.getElementById('invlr').checked ? -1 : 1;
  f *= sFb; s *= sLr;

  const dz = 6;
  const v = Math.abs(f) > dz ? clamp(f / 60, 0, 1) * V : 0;
  const steer = Math.abs(s) > dz ? clamp(s / 60, -1, 1) : 0;
  const w = steer * 150;   // 转向速度固定，不受速度影响
  tiltLatest = {v, w};

  document.getElementById('tiltinfo').textContent =
    '前倾 ' + f.toFixed(0) + '°  侧倾 ' + s.toFixed(0) + '°  →  转向角 ' +
    (steer * 30).toFixed(0) + '°  ' + Math.round(v) + ' mm/s';
}

document.getElementById('tilt').onclick = () => (tiltOn ? stopTilt() : startTilt());

document.getElementById('calib').onclick = () => {
  if (!tiltOn) { alert('先开启体感'); return; }
  tiltBaseB = lastB; tiltBaseG = lastG;
  fwdVec = leftVec = null;
  send(0, 0);
  document.getElementById('tiltinfo').textContent =
    '已平放清零 → 把手机向前倾，点“方向校准”';
};

document.getElementById('calvec').onclick = () => {
  if (!tiltOn) { alert('先开启体感'); return; }
  if (tiltBaseB === null) { alert('先点“平放校准”'); return; }

  const d = deltaVec();
  const mag = Math.hypot(d[0], d[1]);

  if (!fwdVec) {
    if (mag < 10) { alert('请把手机向前倾斜约 30° 再点'); return; }
    fwdVec = unit(d);
    document.getElementById('tiltinfo').textContent =
      '前进方向已记录 → 现在把手机向左倾，再点“方向校准”';
    return;
  }

  if (!leftVec) {
    if (mag < 10) { alert('请把手机向左倾斜约 30° 再点'); return; }
    let u = unit(d);
    const dot = u[0] * fwdVec[0] + u[1] * fwdVec[1];
    u = [u[0] - dot * fwdVec[0], u[1] - dot * fwdVec[1]];
    leftVec = unit(u) || [-fwdVec[1], fwdVec[0]];
    document.getElementById('tiltinfo').textContent = '方向校准完成，可以控制';
    return;
  }

  // 再点一次 = 重新校准
  fwdVec = leftVec = null;
  document.getElementById('tiltinfo').textContent = '重来：向前倾，点“方向校准”';
};

window.addEventListener('keydown', e => {
  const m = {w:'up', a:'left', d:'right'};
  const k = m[e.key.toLowerCase()];
  if (k && !e.repeat) { if (k === 'up') toggleKey(k); else pressAux(k); }
  if (e.key === 'j') fetch('/spin?deg=360');
  if (e.key === 'k') fetch('/spin?deg=-360');
  if (e.key === ' ') { stop(); fetch('/stop'); }
});
window.addEventListener('keyup', e => {
  const m = {w:'up', a:'left', d:'right'};
  const k = m[e.key.toLowerCase()];
  if (k && k !== 'up') releaseAux(k);
});
</script>
</body></html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json"):
        data = body.encode() if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
        self.send_header("Pragma", "no-cache")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)

        if u.path == "/":
            return self._send(200, PAGE, "text/html; charset=utf-8")

        if u.path == "/status":
            return self._send(200, json.dumps({
                "sim": SIM_MODE,
                "serial": SER is not None,
                "port": getattr(SER, "port", ""),
                "vl": LAST["vl"], "vr": LAST["vr"],
                "age": round(time.time() - LAST["t"], 1) if LAST["t"] else -1,
            }))

        if u.path == "/drive":
            vl = int(float(q.get("vl", ["0"])[0]))
            vr = int(float(q.get("vr", ["0"])[0]))
            if SIM_MODE:
                forward("/drive", vl=vl, vr=vr)
            with LOCK:
                if SER and not SIM_MODE:
                    SER.write(encode_drive(vl, vr))
                if SIM_MODE:
                    LAST.update(vl=vl, vr=vr, t=time.time())
            print("DRIVE vl=%4d vr=%4d" % (vl, vr))
            return self._send(200, json.dumps({"ok": True, "vl": vl, "vr": vr}))

        if u.path == "/spin":
            deg = int(float(q.get("deg", ["360"])[0]))
            if SIM_MODE:
                forward("/spin", deg=deg)
            with LOCK:
                if SER and not SIM_MODE:
                    SER.write(encode_spin(deg))
            print("SPIN %d" % deg)
            return self._send(200, json.dumps({"ok": True, "deg": deg}))

        if u.path == "/straight":
            dist = int(float(q.get("dist", ["5000"])[0]))
            speed = int(float(q.get("speed", ["250"])[0]))
            if SIM_MODE:
                forward("/straight", dist=dist, speed=speed)
            with LOCK:
                if SER and not SIM_MODE:
                    SER.write(encode_straight(dist, speed))
            print("STRAIGHT %d mm @%d" % (dist, speed))
            return self._send(200, json.dumps({"ok": True, "dist": dist, "speed": speed}))

        if u.path == "/stop":
            if SIM_MODE:
                forward("/stop")
            with LOCK:
                if SER and not SIM_MODE:
                    SER.write(encode_stop())
            return self._send(200, json.dumps({"ok": True}))

        return self._send(404, json.dumps({"ok": False}))


def local_ips():
    """列出本机所有可用的 IPv4 地址（热点、Wi-Fi、有线都会列出来）。"""
    ips = []
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except Exception:
        pass
    if not ips:
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("8.8.8.8", 80))
            ips.append(s.getsockname()[0])
            s.close()
        except Exception:
            ips = ["127.0.0.1"]
    return ips
def pick_ports():
    """候选串口，按可信度排序。

    Windows 蓝牙会同时出现两个口：
      - 硬件 ID 里全是 0 的“占位口”，打不开（PermissionError）
      - 带真实设备 MAC 的口，才是 HC-05
    """
    ports = list(list_ports.comports())

    def score(p):
        hwid = (p.hwid or "").upper()
        desc = (p.description or "").upper()
        bt = "BTHENUM" in hwid or "BLUETOOTH" in desc
        fake = "000000000000" in hwid
        if bt and not fake:
            return 0
        if "CH340" in desc or "USB-SERIAL" in desc or "USB 串行" in desc:
            return 1
        if bt:
            return 3
        return 2

    names = [p.device for p in sorted(ports, key=score)]

    # 优先用 port.txt 里写的口（HC-05 的传出端口，通常是 COM7）
    try:
        import os as _os
        cfg = _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "port.txt")
        if _os.path.exists(cfg):
            want = io.open(cfg, encoding="utf-8").read().strip()
            if want:
                return [want]          # 指定了就只用它，失败会明确报错
    except Exception:
        pass
    return names


def main():
    global SER, PORT, SIM_MODE
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    SIM_MODE = "--sim" in sys.argv
    if len(args) > 1:
        PORT = int(args[1])

    if SIM_MODE:
        print("模拟模式：不打开串口，指令转给电脑地面站（需先打开地面站并选模拟）")
        print("手机打开控制台打印的地址即可，手机倾斜/按钮都会驱动电脑上的模拟小车")
    else:
        cands = [args[0]] if len(args) > 1 else pick_ports()
        if not cands:
            print("没找到串口，请先配对 HC-05，或手动指定：python phone_control.py COM4")
            return

        port_name = None
        for name in cands:
            try:
                SER = serial.Serial(name, 9600, timeout=0.05)
                port_name = name
                break
            except Exception as exc:
                print("尝试 %s 失败：%s" % (name, exc))

        if SER is None:
            print("所有串口都打不开。先把占用串口的程序关掉（地面站 / 串口助手 / Keil 的串口窗口），再运行。")
            return

    if SIM_MODE:
        print("串口：无（模拟模式）")
    else:
        print("串口：%s @9600" % port_name)
    print("手机和电脑连同一个网络（同一 Wi-Fi，或电脑连手机热点）")

    # HTTPS：iOS 的陀螺仪接口必须在 HTTPS 下才能用
    phone_cert.ensure_cert(os.path.join(os.path.dirname(os.path.abspath(__file__)), "cert.pem"),
                           os.path.join(os.path.dirname(os.path.abspath(__file__)), "key.pem"),
                           force=True)

    print("手机浏览器打开下面任意一个地址：")
    for ip in local_ips():
        print("    http://%s:%d" % (ip, PORT))
        print("    https://%s:%d   ← 体感控制用这个" % (ip, HTTPS_PORT))
    print("首次打开 HTTPS 会提示证书不安全，选“高级 → 继续访问”即可")
    print("按 Ctrl+C 退出")

    httpd = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()

    httpsd = ThreadingHTTPServer(("0.0.0.0", HTTPS_PORT), Handler)
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(os.path.join(os.path.dirname(os.path.abspath(__file__)), "cert.pem"),
                        os.path.join(os.path.dirname(os.path.abspath(__file__)), "key.pem"))
    httpsd.socket = ctx.wrap_socket(httpsd.socket, server_side=True)
    httpsd.serve_forever()


if __name__ == "__main__":
    main()



