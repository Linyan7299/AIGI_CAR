(function () {
  "use strict";

  const MAP_M = 6.0;
  const MODE_LABELS = {
    0: "待机",
    1: "手动",
    2: "准备直行",
    3: "直行 5m",
    4: "导航",
    5: "急停",
    6: "链路中断",
  };

  const $ = (id) => document.getElementById(id);
  const el = {
    modeChip: $("mode-chip"),
    connChip: $("conn-chip"),
    connText: $("conn-text"),
    xValue: $("x-value"),
    yValue: $("y-value"),
    speedValue: $("speed-value"),
    rpmValue: $("rpm-value"),
    yawValue: $("yaw-value"),
    pitchValue: $("pitch-value"),
    rollValue: $("roll-value"),
    speedSet: $("speed-set"),
    turnSet: $("turn-set"),
    speedSlider: $("speed-slider"),
    turnSlider: $("turn-slider"),
    speedMinus: $("speed-minus"),
    speedPlus: $("speed-plus"),
    turnMinus: $("turn-minus"),
    turnPlus: $("turn-plus"),
    keyW: $("key-w"),
    keyA: $("key-a"),
    keyD: $("key-d"),
    straightBtn: $("straight-btn"),
    estopBtn: $("estop-btn"),
    map: $("map"),
    mapStage: $("map-stage"),
  };

  const keyByCode = { KeyW: "w", KeyA: "a", KeyD: "d" };
  const keyElements = { w: el.keyW, a: el.keyA, d: el.keyD };
  const DEFAULTS = { speed: 0.5, turn: 30 };

  let snapshot = null;
  let linkOk = false;
  let portOpen = false;
  let estop = false;
  let imuOk = false;
  let telemetryCount = 0;

  let currentSpeed = DEFAULTS.speed;
  let currentTurn = DEFAULTS.turn;
  const manualKeys = new Set();
  let manualSent = false;

  let target = null;
  let trajectory = [];
  let lastSeq = null;
  let lastTrajPoint = null;

  let commandGeneration = 0;
  let commandChain = Promise.resolve();

  let prevEstop = false;
  let prevLinkOk = false;
  let pollTimer = null;
  let drawing = false;
  let layout = null;
  let estopBusy = false;
  let estopCooldownUntil = 0;

  const canvas = el.map;
  const ctx = canvas.getContext("2d");

  // ----------------------------- 通用网络 -----------------------------
  async function fetchWithTimeout(url, options, timeoutMs) {
    const controller = new AbortController();
    const timer = window.setTimeout(() => controller.abort(), timeoutMs || 800);
    try {
      return await fetch(url, Object.assign({}, options, {
        signal: controller.signal,
        cache: "no-store",
      }));
    } finally {
      window.clearTimeout(timer);
    }
  }

  function enqueueCommand(path, payload) {
    const generation = commandGeneration;
    commandChain = commandChain.then(async () => {
      if (generation !== commandGeneration) return;
      try {
        const res = await fetchWithTimeout(path, {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(payload),
        }, 650);
        await res.text();
      } catch (err) {
        // 拉取链路上的超时不会阻塞下一次轮询；由车辆端超时机制兜底
      }
    }).catch(() => {});
    return commandChain;
  }

  function cancelQueuedCommands() {
    commandGeneration += 1;
    commandChain = Promise.resolve();
  }

  async function postNow(path, payload) {
    try {
      const res = await fetchWithTimeout(path, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload || {}),
      }, 1000);
      const data = await res.json();
      if (data && data.state) applyState(data.state);
      return data;
    } catch (err) {
      return null;
    }
  }

  // ----------------------------- 手动键状态 -----------------------------
  function canDriveNow() {
    return Boolean(linkOk && !estop);
  }

  function canAutoNow() {
    return Boolean(linkOk && !estop && imuOk);
  }

  function updateKeyVisual() {
    keyElements.w.classList.toggle("is-active", manualKeys.has("w"));
    keyElements.a.classList.toggle("is-active", manualKeys.has("a"));
    keyElements.d.classList.toggle("is-active", manualKeys.has("d"));
  }

  function clearManualKeys(sendRelease) {
    const wasActive = manualKeys.size > 0 || manualSent;
    manualKeys.clear();
    updateKeyVisual();
    if (sendRelease && wasActive) {
      manualSent = false;
      enqueueCommand("/api/move", { v_mms: 0, w_dps: 0 });
    } else {
      manualSent = false;
    }
  }

  function sendManualNow() {
    if (manualKeys.size === 0) return;
    if (!canDriveNow()) {
      clearManualKeys(false);
      return;
    }

    const v = manualKeys.has("w") ? Math.round(currentSpeed * 1000) : 0;
    const w = (manualKeys.has("a") ? currentTurn : 0) - (manualKeys.has("d") ? currentTurn : 0);
    manualSent = true;
    enqueueCommand("/api/move", { v_mms: v, w_dps: w });
  }

  /*
   * W/A/D 沿用小车上原来的操作习惯：点一下开始，再点一下停。
   * A/D 互斥，避免同时锁住互相抵消；W 可分别与 A 或 D 组合成弧线。
   */
  function toggleManualKey(key) {
    if (!canDriveNow()) return;

    if (key === "a" || key === "d") {
      if (manualKeys.has(key)) {
        manualKeys.delete(key);
      } else {
        manualKeys.delete(key === "a" ? "d" : "a");
        manualKeys.add(key);
      }
    } else if (manualKeys.has("w")) {
      manualKeys.delete("w");
    } else {
      manualKeys.add("w");
    }

    updateKeyVisual();

    if (manualKeys.size === 0) {
      if (manualSent) {
        manualSent = false;
        enqueueCommand("/api/move", { v_mms: 0, w_dps: 0 });
      }
    } else {
      sendManualNow();
    }
  }

  // ----------------------------- 数值/状态渲染 -----------------------------
  function updateControlsAvailability() {
    const drive = canDriveNow();
    const auto = canAutoNow();

    el.keyW.disabled = !drive;
    el.keyA.disabled = !drive;
    el.keyD.disabled = !drive;
    el.straightBtn.disabled = !auto;
    el.map.style.cursor = auto ? "crosshair" : "default";

    if (!drive) clearManualKeys(false);
  }

  function updateSliderFill(slider) {
    const min = parseFloat(slider.min);
    const max = parseFloat(slider.max);
    const value = parseFloat(slider.value);
    const pct = max === min ? 0 : ((value - min) / (max - min)) * 100;
    slider.style.setProperty("--fill", Math.max(0, Math.min(100, pct)).toFixed(1) + "%");
  }

  function updateSpeedControls() {
    currentSpeed = parseFloat(el.speedSlider.value);
    currentTurn = parseFloat(el.turnSlider.value);
    el.speedSet.textContent = currentSpeed.toFixed(2);
    el.turnSet.textContent = Math.round(currentTurn).toString();
    updateSliderFill(el.speedSlider);
    updateSliderFill(el.turnSlider);
  }

  function nudgeSlider(slider, delta) {
    const min = parseFloat(slider.min);
    const max = parseFloat(slider.max);
    const step = parseFloat(slider.step);
    let value = parseFloat(slider.value) + delta;
    value = Math.min(max, Math.max(min, value));
    value = Math.round(value / step) * step;
    slider.value = value.toFixed(step < 1 ? 2 : 0);
    updateSpeedControls();
  }

  function updatePositionValues(s) {
    if (s && s.telemetry_count > 0) {
      el.xValue.textContent = s.x_m.toFixed(2);
      el.yValue.textContent = s.y_m.toFixed(2);
    } else {
      el.xValue.textContent = "—";
      el.yValue.textContent = "—";
    }
  }

  function updateTelemetryValues(s) {
    if (s && s.telemetry_count > 0) {
      el.speedValue.textContent = s.speed_mps.toFixed(2);
      el.rpmValue.textContent = Math.round(s.rpm).toString();
      el.yawValue.textContent = s.yaw_deg.toFixed(1);
      el.pitchValue.textContent = s.pitch_deg.toFixed(1);
      el.rollValue.textContent = s.roll_deg.toFixed(1);
    } else {
      el.speedValue.textContent = "0.00";
      el.rpmValue.textContent = "0";
      el.yawValue.textContent = "0.0";
      el.pitchValue.textContent = "0.0";
      el.rollValue.textContent = "0.0";
    }
  }

  function updateModeAndConnection(s) {
    const port = (s && s.port) ? s.port : "COM7";

    if (linkOk) {
      el.connChip.classList.remove("is-waiting", "is-offline");
      el.connChip.classList.add("is-online");
      el.connText.textContent = port + " · 已连接";
    } else if (portOpen) {
      el.connChip.classList.remove("is-online", "is-offline");
      el.connChip.classList.add("is-waiting");
      el.connText.textContent = port + " · 等待";
    } else {
      el.connChip.classList.remove("is-online", "is-waiting");
      el.connChip.classList.add("is-offline");
      el.connText.textContent = port + " · 未连接";
    }

    let label = "等待";
    let isEstop = false;
    let isRun = false;
    let isOffline = false;

    if (estop) {
      label = "急停";
      isEstop = true;
    } else if (!linkOk) {
      label = portOpen ? "等待" : "离线";
      isOffline = true;
    } else if (!imuOk) {
      label = "MPU 故障";
      isOffline = true;
    } else {
      label = MODE_LABELS[s ? s.mode : 0] || "待机";
      isRun = Boolean(s && s.mode >= 1 && s.mode <= 4);
    }

    el.modeChip.textContent = label;
    el.modeChip.classList.toggle("is-estop", isEstop);
    el.modeChip.classList.toggle("is-run", isRun);
    el.modeChip.classList.toggle("is-offline", isOffline);

    el.estopBtn.textContent = estop ? "解除急停" : "急停";
    el.estopBtn.classList.toggle("is-latched", estop);
    el.estopBtn.disabled = estopBusy;
    document.body.classList.toggle("is-estop", estop);
  }

  function appendTelemetryPoint(s) {
    const seq = s.seq;
    if (lastSeq !== null && seq === lastSeq) return;

    if (lastSeq !== null) {
      const wrapped = lastSeq > 250 && seq < 5;
      if (seq < lastSeq && !wrapped) {
        trajectory = [];
        lastTrajPoint = null;
      }
    }

    if (lastTrajPoint) {
      const dx = s.x_m - lastTrajPoint[0];
      const dy = s.y_m - lastTrajPoint[1];
      if (Math.hypot(dx, dy) > 1.0) {
        trajectory = [];
        lastTrajPoint = null;
      }
    }

    if (!lastTrajPoint) {
      trajectory.push([s.x_m, s.y_m]);
      lastTrajPoint = [s.x_m, s.y_m];
    } else {
      const dx = s.x_m - lastTrajPoint[0];
      const dy = s.y_m - lastTrajPoint[1];
      if (Math.hypot(dx, dy) > 0.0025) {
        trajectory.push([s.x_m, s.y_m]);
        lastTrajPoint = [s.x_m, s.y_m];
        if (trajectory.length > 6000) trajectory.shift();
      }
    }

    lastSeq = seq;
    scheduleDraw();
  }

  function applyState(s) {
    snapshot = s;
    linkOk = Boolean(s.link_ok);
    portOpen = Boolean(s.port_open);
    estop = Boolean(s.estop);
    imuOk = Boolean(s.imu_ok);
    telemetryCount = Number(s.telemetry_count || 0);

    if (estop && !prevEstop) {
      cancelQueuedCommands();
      clearManualKeys(false);
    }
    if (!linkOk && prevLinkOk) {
      cancelQueuedCommands();
      clearManualKeys(false);
    }

    if (telemetryCount > 0) appendTelemetryPoint(s);
    target = (s.target && typeof s.target.x_m === "number") ? s.target : null;

    updatePositionValues(s);
    updateTelemetryValues(s);
    const sForMode = s;
    updateModeAndConnection(sForMode);
    updateControlsAvailability();

    prevEstop = estop;
    prevLinkOk = linkOk;
    scheduleDraw();
  }

  function markBackendUnavailable() {
    linkOk = false;
    portOpen = false;
    telemetryCount = 0;
    cancelQueuedCommands();
    clearManualKeys(false);
    updatePositionValues(null);
    updateTelemetryValues(null);
    updateModeAndConnection(snapshot);
    updateControlsAvailability();
    scheduleDraw();
  }

  // ----------------------------- 状态轮询 -----------------------------
  async function pollOnce() {
    try {
      const res = await fetchWithTimeout("/api/state", {}, 1200);
      if (!res.ok) throw new Error("bad state response");
      const s = await res.json();
      applyState(s);
    } catch (err) {
      markBackendUnavailable();
    } finally {
      window.clearTimeout(pollTimer);
      pollTimer = window.setTimeout(pollOnce, 50);
    }
  }

  // ----------------------------- 动作 -----------------------------
  async function onStraight5m() {
    if (!canAutoNow()) return;
    const targetSpeed = currentSpeed;

    clearManualKeys(true);
    enqueueCommand("/api/straight5", { speed_mps: targetSpeed });
  }

  async function onEstopClick() {
    const now = performance.now();
    if (estopBusy || now < estopCooldownUntil) return;

    estopBusy = true;
    el.estopBtn.disabled = true;
    estopCooldownUntil = now + 450;

    if (!estop) {
      clearManualKeys(false);
      cancelQueuedCommands();
      await postNow("/api/estop", {});
    } else {
      await postNow("/api/clear_estop", {});
    }

    estopBusy = false;
    el.estopBtn.disabled = false;
  }

  function mapPointFromEvent(event) {
    if (!layout) return null;
    const rect = canvas.getBoundingClientRect();
    const px = event.clientX - rect.left;
    const py = event.clientY - rect.top;
    const x0 = layout.x0;
    const y0 = layout.y0;
    const size = layout.size;
    if (size <= 0) return null;
    if (px < x0 || px > x0 + size || py < y0 || py > y0 + size) return null;
    const x = ((px - x0) / size) * MAP_M;
    const y = (1 - (py - y0) / size) * MAP_M;
    return { x: Math.max(0, Math.min(MAP_M, x)), y: Math.max(0, Math.min(MAP_M, y)) };
  }

  function onMapClick(event) {
    if (!canAutoNow()) return;
    const point = mapPointFromEvent(event);
    if (!point) return;

    // 地图点击同样接管当前手动/锁存状态
    clearManualKeys(true);
    enqueueCommand("/api/target", {
      x_m: point.x,
      y_m: point.y,
      speed_mps: currentSpeed,
    });
  }

  // ----------------------------- 画布 -----------------------------
  function scheduleDraw() {
    if (drawing) return;
    drawing = true;
    window.requestAnimationFrame(() => {
      drawing = false;
      drawMap();
    });
  }

  function mapToScreen(x, y, l) {
    return {
      x: l.x0 + (x / MAP_M) * l.size,
      y: l.y0 + (1 - y / MAP_M) * l.size,
    };
  }

  function drawMap() {
    const stageRect = el.mapStage.getBoundingClientRect();
    const cssW = Math.max(1, Math.round(stageRect.width));
    const cssH = Math.max(1, Math.round(stageRect.height));
    const dpr = window.devicePixelRatio || 1;
    const pixelW = Math.round(cssW * dpr);
    const pixelH = Math.round(cssH * dpr);

    if (canvas.width !== pixelW || canvas.height !== pixelH) {
      canvas.width = pixelW;
      canvas.height = pixelH;
    }

    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, cssW, cssH);

    const padL = 38;
    const padR = 15;
    const padT = 14;
    const padB = 31;
    const innerW = cssW - padL - padR;
    const innerH = cssH - padT - padB;
    const size = Math.max(40, Math.min(innerW, innerH));
    const x0 = padL + Math.max(0, (innerW - size) / 2);
    const y0 = padT + Math.max(0, (innerH - size) / 2);
    layout = { x0, y0, size, cssW, cssH };

    const mapGradient = ctx.createLinearGradient(x0, y0, x0 + size, y0 + size);
    mapGradient.addColorStop(0, "rgba(22, 72, 131, 0.25)");
    mapGradient.addColorStop(0.55, "rgba(8, 40, 79, 0.18)");
    mapGradient.addColorStop(1, "rgba(3, 22, 48, 0.26)");
    ctx.fillStyle = mapGradient;
    ctx.fillRect(x0, y0, size, size);

    const fontPx = Math.max(13, Math.min(16, size * 0.023));
    ctx.font = `500 ${fontPx}px "Segoe UI", "Microsoft YaHei UI", "Microsoft YaHei", sans-serif`;
    ctx.textBaseline = "middle";

    // 0.5m 细网格
    ctx.lineWidth = 1;
    ctx.strokeStyle = "rgba(146, 205, 255, 0.045)";
    ctx.beginPath();
    for (let i = 1; i < MAP_M * 2; i += 1) {
      if (i % 2 === 0) continue;
      const x = x0 + (i / (MAP_M * 2)) * size;
      const y = y0 + (i / (MAP_M * 2)) * size;
      ctx.moveTo(x, y0);
      ctx.lineTo(x, y0 + size);
      ctx.moveTo(x0, y);
      ctx.lineTo(x0 + size, y);
    }
    ctx.stroke();

    // 1m 主网格与坐标数字
    ctx.strokeStyle = "rgba(145, 205, 255, 0.15)";
    ctx.beginPath();
    for (let i = 0; i <= MAP_M; i += 1) {
      const x = x0 + (i / MAP_M) * size;
      const y = y0 + (i / MAP_M) * size;
      ctx.moveTo(x, y0);
      ctx.lineTo(x, y0 + size);
      ctx.moveTo(x0, y);
      ctx.lineTo(x0 + size, y);
    }
    ctx.stroke();

    ctx.fillStyle = "rgba(192, 228, 255, 0.58)";
    ctx.textAlign = "center";
    for (let i = 0; i <= MAP_M; i += 1) {
      const x = x0 + (i / MAP_M) * size;
      ctx.fillText(String(i), x, y0 + size + 17);
    }
    ctx.textAlign = "right";
    for (let i = 0; i <= MAP_M; i += 1) {
      const y = y0 + (1 - i / MAP_M) * size;
      ctx.fillText(String(i), x0 - 13, y);
    }

    // 外框
    ctx.strokeStyle = "rgba(158, 218, 255, 0.32)";
    ctx.lineWidth = 1;
    ctx.strokeRect(x0, y0, size, size);

    ctx.save();
    ctx.beginPath();
    ctx.rect(x0, y0, size, size);
    ctx.clip();

    if (target) {
      const p = mapToScreen(target.x_m, target.y_m, layout);
      ctx.save();
      ctx.strokeStyle = "rgba(255, 227, 155, 0.92)";
      ctx.lineWidth = 1.6;
      ctx.setLineDash([5, 5]);
      ctx.shadowColor = "rgba(255, 220, 140, 0.28)";
      ctx.shadowBlur = 12;
      ctx.beginPath();
      ctx.arc(p.x, p.y, 11, 0, Math.PI * 2);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.moveTo(p.x - 17, p.y);
      ctx.lineTo(p.x - 5, p.y);
      ctx.moveTo(p.x + 5, p.y);
      ctx.lineTo(p.x + 17, p.y);
      ctx.moveTo(p.x, p.y - 17);
      ctx.lineTo(p.x, p.y - 5);
      ctx.moveTo(p.x, p.y + 5);
      ctx.lineTo(p.x, p.y + 17);
      ctx.stroke();
      ctx.restore();
    }

    if (trajectory.length > 1) {
      ctx.save();
      ctx.lineCap = "round";
      ctx.lineJoin = "round";

      ctx.beginPath();
      for (let i = 0; i < trajectory.length; i += 1) {
        const p = mapToScreen(trajectory[i][0], trajectory[i][1], layout);
        if (i === 0) ctx.moveTo(p.x, p.y);
        else ctx.lineTo(p.x, p.y);
      }

      ctx.strokeStyle = "rgba(255, 222, 145, 0.12)";
      ctx.lineWidth = 9;
      ctx.shadowColor = "rgba(255, 220, 140, 0.24)";
      ctx.shadowBlur = 16;
      ctx.stroke();

      ctx.strokeStyle = "rgba(255, 232, 174, 0.96)";
      ctx.lineWidth = 2.2;
      ctx.shadowBlur = 0;
      ctx.stroke();
      ctx.restore();
    }

    if (snapshot && telemetryCount > 0) {
      const p = mapToScreen(snapshot.x_m, snapshot.y_m, layout);
      const yawRad = (snapshot.yaw_deg * Math.PI) / 180;

      ctx.save();
      ctx.translate(p.x, p.y);

      const halo = ctx.createRadialGradient(0, 0, 2, 0, 0, 28);
      halo.addColorStop(0, "rgba(125, 222, 255, 0.20)");
      halo.addColorStop(1, "rgba(125, 222, 255, 0)");
      ctx.fillStyle = halo;
      ctx.beginPath();
      ctx.arc(0, 0, 28, 0, Math.PI * 2);
      ctx.fill();

      ctx.save();
      ctx.rotate(-yawRad);
      ctx.shadowColor = "rgba(255, 222, 145, 0.52)";
      ctx.shadowBlur = 14;
      ctx.beginPath();
      ctx.moveTo(20, 0);
      ctx.lineTo(2, 9.5);
      ctx.lineTo(6, 0);
      ctx.lineTo(2, -9.5);
      ctx.closePath();
      ctx.fillStyle = "#ffe39b";
      ctx.fill();
      ctx.shadowBlur = 0;
      ctx.lineWidth = 1.1;
      ctx.strokeStyle = "rgba(255, 250, 224, 0.9)";
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(-1, 0, 3.4, 0, Math.PI * 2);
      ctx.fillStyle = "#0a315e";
      ctx.fill();
      ctx.restore();

      ctx.restore();
    }

    ctx.restore();
  }

  // ----------------------------- 事件绑定 -----------------------------
  function bindEvents() {
    window.addEventListener("keydown", (event) => {
      if (event.ctrlKey || event.metaKey || event.altKey) return;
      const key = keyByCode[event.code];
      if (!key) return;
      event.preventDefault();
      if (event.repeat) return;
      toggleManualKey(key);
    });

    window.addEventListener("keyup", (event) => {
      const key = keyByCode[event.code];
      if (!key) return;
      event.preventDefault();
      // 点按锁存：松开不动作，再次按下才切换
    });

    window.addEventListener("blur", () => {
      if (manualKeys.size > 0) clearManualKeys(true);
    });

    document.addEventListener("visibilitychange", () => {
      if (document.hidden && manualKeys.size > 0) clearManualKeys(true);
    });

    Object.keys(keyElements).forEach((key) => {
      const button = keyElements[key];
      button.addEventListener("click", () => {
        if (button.disabled) return;
        toggleManualKey(key);
      });
      button.addEventListener("contextmenu", (event) => event.preventDefault());
    });

    el.map.addEventListener("click", onMapClick);
    el.straightBtn.addEventListener("click", onStraight5m);
    el.estopBtn.addEventListener("click", onEstopClick);

    el.speedSlider.addEventListener("input", updateSpeedControls);
    el.turnSlider.addEventListener("input", updateSpeedControls);
    el.speedMinus.addEventListener("click", () => nudgeSlider(el.speedSlider, -0.05));
    el.speedPlus.addEventListener("click", () => nudgeSlider(el.speedSlider, 0.05));
    el.turnMinus.addEventListener("click", () => nudgeSlider(el.turnSlider, -5));
    el.turnPlus.addEventListener("click", () => nudgeSlider(el.turnSlider, 5));

    if ("ResizeObserver" in window) {
      const resizeObserver = new ResizeObserver(scheduleDraw);
      resizeObserver.observe(el.mapStage);
    }
    window.addEventListener("resize", scheduleDraw);
  }

  function init() {
    updateSpeedControls();
    updateKeyVisual();
    updateControlsAvailability();
    updateModeAndConnection(null);
    bindEvents();
    scheduleDraw();

    window.setInterval(() => {
      if (manualKeys.size === 0) return;
      if (!canDriveNow()) {
        clearManualKeys(false);
        return;
      }
      sendManualNow();
    }, 50);

    pollOnce();
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", init);
  } else {
    init();
  }
})();
