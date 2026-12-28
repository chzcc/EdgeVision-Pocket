"use strict";

const $ = (id) => document.getElementById(id);
const scene = $("scene").getContext("2d");
const hud = $("hud").getContext("2d");
const stream = $("stream");
const rotate = $("rotate");
const view = {mode: null, telemetry: null, epoch: -1, state: "OBSERVE", ready: false, live: null, online: false};
const tracks = new Map();
const directions = [...document.querySelectorAll(".dpad button")];
const width = 640;
const height = 360;
let motion = null;
let follow = null;
let sequence = 0;
let telemetryAt = 0;
let checkingStream = false;
let retryStreamAt = 0;
const snapshots = [];
const perfHistory = [], axisHistory = [];
let armEpoch = null;
let livePending = false;
let revoking = false;
let recordPending = false;
let snapshotPending = false;

async function request(path, body, options = {}) {
  const response = await fetch(path, {
    cache: "no-store",
    ...(body === undefined ? {} : {
      method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body),
    }),
    ...options,
  });
  if (!response.ok) {
    const failure = await response.json().catch(() => ({}));
    throw new Error(failure.error || `HTTP ${response.status}`);
  }
  return response;
}

function notice(message, error = false) {
  $("notice").textContent = message;
  $("notice").dataset.error = error;
}

function number(value, digits = 1, suffix = "") {
  return Number.isFinite(value) ? `${value.toFixed(digits)}${suffix}` : "—";
}

function syncGimbal(state, epoch, ready = view.ready) {
  if (epoch < view.epoch) return;
  view.epoch = epoch;
  view.state = state;
  view.ready = ready;
  const observing = state === "OBSERVE";
  if (state !== "ARMED" || motion?.epoch !== epoch) discardMotion();
  if (follow && (follow.epoch !== epoch || (state !== "FOLLOW" && (state !== "ARMED" || follow.accepted)))) {
    discardFollow();
  }
  const enabled = view.online && view.live === "LIVE" && !livePending && !revoking;
  const manual = enabled && state === "ARMED" && !follow;
  $("gimbal-state").textContent = state;
  $("gimbal-state").dataset.active = !observing;
  $("arm").textContent = observing ? "解锁台架" : "撤销授权";
  $("arm").disabled = !enabled || (observing && !ready);
  $("recenter").disabled = !manual;
  directions.forEach(button => { button.disabled = !manual; });
  $("follow").setAttribute("aria-pressed", Boolean(follow) || state === "FOLLOW");
  $("follow").disabled = !enabled || !(follow || state === "FOLLOW" ||
    (manual && !motion && ready && view.telemetry?.camera.fresh && view.telemetry.subject_id != null));
}

function closeStream() {
  stream.hidden = true;
  stream.removeAttribute("src");
}

function syncLive(state) {
  const changed = state !== view.live;
  view.live = state;
  const live = state === "LIVE";
  $("live-toggle").textContent = live ? "停止实时画面" : "开启实时画面";
  $("live-toggle").disabled = !view.online || livePending;
  $("standby-card").hidden = state !== "STANDBY";
  $("standby-start").disabled = !view.online || livePending;
  $("standby-guide").textContent = view.mode === "mock" ? "开启模拟画面，体验选角与视觉跟拍" : "板子与云台已上电？点击开启实时画面";
  $("view-mode").hidden = $("view-subject").hidden = !live;
  $("snapshot").disabled = !view.online || !live || livePending || snapshotPending || !view.telemetry?.camera.fresh;
  $("record").disabled = !view.online || !live || livePending || recordPending ||
    !(view.telemetry?.camera.fresh || view.telemetry?.record.active);
  $("cancel").disabled = !view.online || !live || livePending;
  if (!live) {
    closeStream();
    $("servo-hud").hidden = $("rec-clock").hidden = true;
  }
  if (changed) {
    if (!live) {
      perfHistory.length = axisHistory.length = 0;
      sparkline("perf-spark", perfHistory, [[0, 40], [0, 35]]);
      sparkline("axis-spark", axisHistory, [[-25, 25], [-15, 15]]);
    }
    void refreshRecordings();
  }
}

const telemetryFields = [
  ["capture_fps", t => number(t.camera.capture_fps, 2, " FPS")],
  ["bpu_ms", t => t.bpu.enabled ? number(t.bpu.bpu_ms, 2, " ms") : "—"],
  ["FrameLease 借 / 还", t => t.camera.borrowed === undefined ? "—" : `${t.camera.borrowed} / ${t.camera.returned}`],
  ["FD", t => t.system.fd ?? "—"],
  ["RSS", t => number(t.system.rss_kib, 0, " KiB")],
  ["SoC 温度", t => number(t.system.temp_c, 2, " °C")],
  ["磁盘剩余", t => number(t.system.disk_mib, 0, " MiB")],
  ["valid_ratio", t => number(t.gimbal.valid_ratio == null ? null : 100 * t.gimbal.valid_ratio, 1, "%")],
  ["p95_ms · 100 Hz", t => number(t.gimbal.p95_ms, 2, " ms")],
  ["ctrl_hex", t => t.gimbal.ctrl_hex],
  ["mode / hw_err", t => `${t.gimbal.mode ?? "—"} / ${t.gimbal.hw_err ?? "—"}`],
  ["nonzero_cmds", t => t.gimbal.nonzero_cmds],
];
const telemetryValues = telemetryFields.map(([label]) => {
  const tile = document.createElement("div");
  const key = document.createElement("span");
  const value = document.createElement("strong");
  key.textContent = label;
  value.textContent = "—";
  tile.append(key, value);
  $("telemetry").append(tile);
  return value;
});

function showTelemetry(data) {
  if (data.gimbal.epoch < view.epoch) return;
  if (view.mode !== data.mode) {
    view.mode = data.mode;
    rotate.checked = view.mode === "x5";
    stream.classList.toggle("flipped", rotate.checked);
  }
  const wasRecording = view.telemetry?.record.active;
  view.telemetry = data;
  view.online = true;
  syncLive(data.live_state);
  $("mode").textContent = data.live_state === "STANDBY" ? "STANDBY" : data.mode === "x5" ? "X5 LIVE" : "OFFLINE MOCK";
  $("connection").textContent = data.live_state === "STANDBY" ? "实时画面待机" :
    data.mode === "mock" ? "本地模拟 · 100 Hz 云台状态" :
    data.camera.fresh ? "X5 媒体桥接在线 · 100 Hz UART" : "等待 X5 媒体桥接";
  $("view-mode").textContent = data.mode === "mock" ? "MOCK / CANVAS" :
    stream.hidden ? "X5 / 等待画面" : "X5 / MJPEG";
  const subject = data.subject_id;
  $("view-subject").textContent = subject == null ? "未锁定" : `主角 #${subject}`;
  $("view-subject").dataset.locked = subject != null;
  $("sharpness").textContent = `Y 清晰度 ${number(data.sharpness.laplacian_var)}`;
  if (data.sharpness.label) $("sharpness").title = data.sharpness.label;
  const trackSelect = $("subject-track");
  const ids = data.tracks.map(track => track.track_id);
  if ([...trackSelect.options].slice(1).map(o => Number(o.value)).join() !== ids.join()) {
    trackSelect.replaceChildren(new Option("选择主角", ""), ...ids.map(id => new Option(`主角 #${id}`, id)));
  }
  trackSelect.value = subject ?? "";
  trackSelect.disabled = ids.length === 0;
  const active = data.record.active;
  $("record").dataset.recording = active;
  $("record-label").textContent = active ? "停止录像" : "开始录像";
  $("rec-clock").hidden = !active;
  if (active) {
    const seconds = Math.floor(data.record.elapsed_s || 0);
    $("rec-clock").textContent = `REC ${String(Math.floor(seconds / 60)).padStart(2, "0")}:${String(seconds % 60).padStart(2, "0")}`;
  } else if (wasRecording) {
    void refreshRecordings();
  }
  const g = data.gimbal;
  syncGimbal(g.state, g.epoch, g.ready);
  const plan = data.servo;
  const servoLabel = $("servo-hud");
  servoLabel.hidden = subject == null || !data.camera.fresh || !plan || plan.status === "idle";
  if (!servoLabel.hidden) {
    const mode = g.state === "FOLLOW" ? "FOLLOW" : "DRY-RUN";
    servoLabel.textContent = `${mode} · Δ ${number(plan.yaw_err_deg, 1, "°")} / ${number(plan.pitch_err_deg, 1, "°")} · ${number(plan.planned_yaw_dps)} / ${number(plan.planned_pitch_dps)} °/s`;
    servoLabel.title = `${plan.status} · ${plan.calibration_id} · 标称内参`;
  }
  $("yaw-angle").textContent = number(g.mtr_yaw, 2, "°");
  $("pitch-angle").textContent = number(g.mtr_pitch, 2, "°");
  $("yaw-limit").value = g.mtr_yaw ?? 0;
  $("pitch-limit").value = g.mtr_pitch ?? 0;
  $("cam-roll").textContent = number(g.cam_roll, 2, "°");
  $("cam-pitch").textContent = number(g.cam_pitch, 2, "°");
  $("cam-yaw").textContent = number(g.cam_yaw, 2, "°");
  const reasons = {
    "dead-man timeout": "心跳已超时，授权已撤销。", "encoder soft limit": "编码器软限位，授权已撤销。",
    "recenter timed out": "6 秒内未进入回中容差。", "emergency stop": "急停已撤权。",
    "feedback or bridge lost": "反馈或桥接丢失，授权已撤销。", "missed UART tick": "UART 漏 tick，授权已撤销。",
    "follow observation unavailable": "跟拍观测失效，授权已撤销。", "subject changed": "主角已变更，授权已撤销。",
  };
  $("gimbal-note").textContent = g.state === "RECENTERING" ? "回中中 · 90 90 00" :
    g.state === "FOLLOW" ? "视觉跟拍中 · ±6 °/s" :
    reasons[g.reason] || (g.recenter_result === "centered" && !g.reason ? "已回中 · |mtr_yaw| ≤ 1.5°" : "按住点动，松开归零。");
  telemetryFields.forEach(([, value], index) => { telemetryValues[index].textContent = value(data); });
  if (view.live === "LIVE") {
    perfHistory.push([data.camera.fresh ? data.camera.capture_fps : null, data.bpu.enabled ? data.bpu.bpu_ms : null]);
    axisHistory.push([g.ready ? g.mtr_yaw : null, g.ready ? g.mtr_pitch : null]);
    if (perfHistory.length > 60) perfHistory.shift();
    if (axisHistory.length > 60) axisHistory.shift();
    sparkline("perf-spark", perfHistory, [[0, 40], [0, 35]]);
    sparkline("axis-spark", axisHistory, [[-25, 25], [-15, 15]]);
  }
  for (const id of tracks.keys()) if (!ids.includes(id)) tracks.delete(id);
  for (const track of data.tracks) {
    const entry = tracks.get(track.track_id);
    if (entry) entry.next = track;
    else tracks.set(track.track_id, {next: track, draw: {...track}});
  }
}

function sparkline(id, values, ranges) {
  const canvas = $(id);
  const ctx = canvas.getContext("2d");
  const w = canvas.width, h = canvas.height;
  ctx.clearRect(0, 0, w, h);
  ctx.strokeStyle = "#333e48";
  ctx.beginPath();
  ctx.moveTo(0, h / 2);
  ctx.lineTo(w, h / 2);
  ctx.stroke();
  ["#c5ee8f", "#8de3df"].forEach((color, series) => {
    const [low, high] = ranges[series];
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.beginPath();
    let gap = true;
    values.forEach((value, i) => {
      if (!Number.isFinite(value[series])) { gap = true; return; }
      const x = (60 - values.length + i) * (w - 2) / 59 + 1;
      const y = h - 3 - Math.max(0, Math.min(1, (value[series] - low) / (high - low))) * (h - 6);
      if (gap) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
      gap = false;
    });
    ctx.stroke();
  });
}

async function probeStream() {
  if (view.mode !== "x5" || view.live !== "LIVE" || !view.telemetry?.camera.fresh ||
      checkingStream || !stream.hidden || Date.now() < retryStreamAt) return;
  checkingStream = true;
  retryStreamAt = Date.now() + 1800;
  try {
    const response = await request("/api/stream.mjpg", undefined, {signal: AbortSignal.timeout(1500)});
    await response.body.cancel();
    if (view.live === "LIVE" && view.online && !livePending) stream.src = `/api/stream.mjpg?t=${Date.now()}`;
  } catch {
    stream.hidden = true;
  } finally {
    checkingStream = false;
  }
}

stream.addEventListener("load", () => { stream.hidden = view.live !== "LIVE"; });
stream.addEventListener("error", closeStream);
rotate.addEventListener("change", () => stream.classList.toggle("flipped", rotate.checked));

async function pollTelemetry() {
  try {
    const response = await request("/api/telemetry", undefined, {signal: AbortSignal.timeout(900)});
    showTelemetry(await response.json());
    telemetryAt = performance.now();
    if (!view.telemetry.camera.fresh && view.mode === "x5") closeStream();
    void probeStream();
  } catch {
    $("connection").textContent = "遥测已断开";
    view.online = false;
    telemetryAt = 0;
    closeStream();
    if (motion || follow || view.state !== "OBSERVE") void revoke("disarm", true);
    syncLive(view.live);
    syncGimbal(view.state, view.epoch, false);
  } finally {
    setTimeout(pollTelemetry, document.hidden ? 350 : 100);
  }
}

function fill(ctx, color, x, y, w, h) {
  ctx.fillStyle = color;
  ctx.fillRect(x, y, w, h);
}

function ellipse(ctx, color, x, y, rx, ry) {
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.ellipse(x, y, rx, ry, 0, 0, Math.PI * 2);
  ctx.fill();
}

function mockScene() {
  const light = scene.createRadialGradient(320, 110, 30, 320, 110, 390);
  light.addColorStop(0, "#4a5a60");
  light.addColorStop(1, "#161f26");
  fill(scene, light, 0, 0, width, height);
  fill(scene, "#242c33", 0, 282, width, 78);
  fill(scene, "#55636a", 0, 281, width, 1);
  scene.strokeStyle = "#354047";
  scene.beginPath();
  for (let x = -180; x < 850; x += 95) {
    scene.moveTo(x, 360);
    scene.lineTo(width / 2 + (x - width / 2) * 0.48, 282);
  }
  scene.moveTo(0, 320);
  scene.lineTo(width, 320);
  scene.stroke();
  fill(scene, "#141d24", 33, 47, 180, 150);
  fill(scene, "#252f3b", 38, 52, 170, 140);
  for (let i = 0; i < 5; i++) {
    fill(scene, "#3a4c57", 58, 75 + i * 19, 110 - i * 8, 5);
  }
  fill(scene, "#8da86d", 57, 74, 26, 7);
  fill(scene, "#182229", 534, 193, 72, 97);
  fill(scene, "#2e393f", 528, 189, 84, 8);
  ellipse(scene, "#778c69", 571, 158, 24, 10);
  ellipse(scene, "#526d56", 552, 173, 17, 7);
  ellipse(scene, "#5d795b", 588, 172, 16, 8);
  for (const {draw: t} of tracks.values()) {
    const x = (t.x1 + t.x2) * width / 2;
    const y = t.y1 * height;
    const end = t.y2 * height;
    ellipse(scene, "#11171ba0", x, end, 42, 8);
    fill(scene, "#202936", x - 21, end - 51, 18, 50);
    fill(scene, "#202936", x + 3, end - 51, 18, 50);
    const jacket = t.track_id === 7 ? "#767c59" : "#556880";
    ellipse(scene, jacket, x, end - 102, 39, 45);
    fill(scene, jacket, x - 27, end - 105, 54, 65);
    ellipse(scene, "#bb967c", x, y + 31, 23, 29);
    ellipse(scene, "#35312e", x - 1, y + 20, 24, 18);
    ellipse(scene, "#bb967c", x + 1, y + 37, 20, 19);
    fill(scene, "#332b29", x - 10, y + 35, 5, 2);
    fill(scene, "#332b29", x + 6, y + 35, 5, 2);
  }
}

function displayBox(t) {
  return rotate.checked ? {x1: 1 - t.x2, y1: 1 - t.y2, x2: 1 - t.x1, y2: 1 - t.y1} : t;
}

function drawErrorVector(anchor, refX, refY) {
  const [x, y] = anchor.map((value, i) => (rotate.checked ? 1 - value : value) * (i ? height : width));
  const angle = Math.atan2(y - refY, x - refX);
  hud.strokeStyle = "#c5ee8f";
  hud.lineWidth = 1.5;
  if (Math.hypot(x - refX, y - refY) > 6) {
    hud.beginPath();
    hud.moveTo(refX, refY);
    hud.lineTo(x, y);
    for (const side of [-1, 1]) {
      hud.moveTo(x, y);
      hud.lineTo(x - 9 * Math.cos(angle + side * 0.45), y - 9 * Math.sin(angle + side * 0.45));
    }
    hud.stroke();
  }
  ellipse(hud, "#c5ee8f", x, y, 3, 3);
}

function drawFrame() {
  const data = view.telemetry;
  const live = view.live === "LIVE";
  const fresh = live && view.online && performance.now() - telemetryAt < 1200 && data?.camera.fresh;
  for (const {next, draw} of tracks.values()) {
    for (const key of ["x1", "x2", "y1", "y2"]) {
      draw[key] = view.mode === "mock" ? draw[key] + 0.30 * (next[key] - draw[key]) : next[key];
    }
    draw.score = next.score;
  }
  scene.clearRect(0, 0, width, height);
  hud.clearRect(0, 0, width, height);
  if (fresh && view.mode === "mock") {
    scene.save();
    if (rotate.checked) {
      scene.translate(width, height);
      scene.rotate(Math.PI);
    }
    mockScene();
    scene.restore();
  } else if (live && stream.hidden) {
    fill(scene, "#12191f", 0, 0, width, height);
    scene.fillStyle = "#a4aeb7";
    scene.font = "15px sans-serif";
    scene.textAlign = "center";
    scene.fillText("等待实时画面", width / 2, height / 2);
  }
  if (fresh) {
    const upright = rotate.checked === (view.mode === "x5");
    const ref = data.framing.reference_y ?? 0.35;
    const line = (upright ? ref : 1 - ref) * height;
    const center = width / 2;
    hud.strokeStyle = "#e4edeb90";
    hud.lineWidth = 1;
    hud.setLineDash([5, 5]);
    hud.beginPath();
    hud.moveTo(18, line);
    hud.lineTo(width - 18, line);
    hud.stroke();
    hud.setLineDash([]);
    hud.beginPath();
    hud.moveTo(center - 9, line);
    hud.lineTo(center + 9, line);
    hud.moveTo(center, line - 9);
    hud.lineTo(center, line + 9);
    hud.stroke();
    hud.font = "11px monospace";
    hud.fillStyle = "#e5ece8";
    hud.fillText("眼线参考", 19, line - 6);
    for (const {draw} of tracks.values()) {
      const t = displayBox(draw);
      const x = t.x1 * width;
      const y = t.y1 * height;
      const locked = data.subject_id === draw.track_id;
      const color = locked ? "#c5ee8f" : "#8de3df";
      hud.strokeStyle = color;
      hud.lineWidth = locked ? 2.5 : 1.2;
      hud.strokeRect(x, y, (t.x2 - t.x1) * width, (t.y2 - t.y1) * height);
      const label = `#${draw.track_id} · ${Math.round(draw.score * 100)}%`;
      fill(hud, "#111a20eb", x, Math.max(0, y - 16), hud.measureText(label).width + 10, 16);
      hud.fillStyle = color;
      hud.fillText(label, x + 5, Math.max(12, y - 4));
    }
    if (data.framing.anchor) drawErrorVector(data.framing.anchor, center, line);
  }
  requestAnimationFrame(drawFrame);
}

async function post(path, body = {}, options) {
  return (await request(`/api/${path}`, body, options)).json();
}

function discardMotion() {
  if (!motion) return;
  clearInterval(motion.timer);
  motion.button.classList.remove("held");
  motion = null;
}

function discardFollow() {
  if (!follow) return;
  clearInterval(follow.timer);
  follow = null;
}

async function followHeartbeat(command) {
  if (follow !== command || command.busy) return;
  command.busy = true;
  try {
    const result = await post("gimbal/follow", {enable: true, epoch: command.epoch, sequence: ++sequence},
      {signal: AbortSignal.timeout(350)});
    if (follow !== command) return;
    command.accepted = result.gimbal_state === "FOLLOW";
    syncGimbal(result.gimbal_state, result.epoch);
  } catch (error) {
    if (follow === command) {
      notice(error.message, true);
      void revoke("disarm", true);
    }
  } finally {
    command.busy = false;
  }
}

async function toggleFollow() {
  if (follow || view.state === "FOLLOW") {
    const epoch = view.epoch;
    discardFollow();
    revoking = true;
    syncGimbal("OBSERVE", epoch, false);
    try {
      const result = await post("gimbal/follow", {enable: false, epoch, sequence: ++sequence},
        {keepalive: true, signal: AbortSignal.timeout(450)});
      syncGimbal(result.gimbal_state, result.epoch, false);
    } catch (error) {
      revoking = false;
      void revoke("disarm", true);
      notice(error.message, true);
    } finally {
      revoking = false;
    }
  } else if (!$("follow").disabled) {
    discardMotion();
    const command = {epoch: view.epoch, busy: false, accepted: false, timer: null};
    follow = command;
    syncGimbal(view.state, view.epoch);
    command.timer = setInterval(() => void followHeartbeat(command), 150);
    void followHeartbeat(command);
  }
}

async function jog(command, yaw, pitch) {
  return post("gimbal/jog", {yaw_dps: yaw, pitch_dps: pitch, epoch: command.epoch, sequence: ++sequence},
    {signal: AbortSignal.timeout(350), keepalive: !yaw && !pitch});
}

async function heartbeat(command) {
  if (motion !== command || command.busy) return;
  command.busy = true;
  try {
    const result = await jog(command, command.yaw, command.pitch);
    if (motion === command) syncGimbal(result.gimbal_state, result.epoch);
  } catch (error) {
    if (motion === command) {
      notice(error.message, true);
      void revoke("disarm", true);
    }
  } finally {
    command.busy = false;
  }
}

function press(button) {
  if (motion || follow || button.disabled || view.state !== "ARMED") return;
  const speed = Number($("speed").value);
  const command = {button, yaw: speed * Number(button.dataset.yaw), pitch: speed * Number(button.dataset.pitch),
    epoch: view.epoch, busy: false, timer: null};
  motion = command;
  button.classList.add("held");
  syncGimbal(view.state, view.epoch);
  command.timer = setInterval(() => void heartbeat(command), 150);
  void heartbeat(command);
}

function release(button) {
  if (!motion || motion.button !== button) return;
  const command = motion;
  discardMotion();
  syncGimbal(view.state, view.epoch);
  void jog(command, 0, 0).catch(() => {
    if (view.epoch === command.epoch) void revoke("disarm", true);
  });
}

async function revoke(action, quiet = false) {
  discardMotion();
  discardFollow();
  if (revoking && action === "disarm") return;
  revoking = true;
  const stamp = view.epoch;
  syncGimbal("OBSERVE", stamp, false);
  try {
    const result = await post(`gimbal/${action}`, {}, {keepalive: true, signal: AbortSignal.timeout(900)});
    syncGimbal(result.gimbal_state, result.epoch, false);
    if (action === "estop" && !quiet) notice("急停已撤权，主角选择已清除。");
  } catch (error) {
    if (!quiet) notice(error.message, true);
  } finally {
    revoking = false;
  }
}

async function toggleLive() {
  if (livePending || !view.online) return;
  const stopping = view.live === "LIVE";
  livePending = true;
  if (stopping) {
    discardMotion();
    discardFollow();
    closeStream();
  }
  syncLive(view.live);
  syncGimbal(view.state, view.epoch, false);
  try {
    const result = await post(stopping ? "live/stop" : "live/start");
    const data = await (await request("/api/telemetry")).json();
    syncGimbal(result.gimbal_state, result.epoch, false);
    showTelemetry(data);
  } catch (error) {
    notice(error.message, true);
  } finally {
    livePending = false;
    syncLive(view.live);
    syncGimbal(view.state, view.epoch);
  }
}
$("live-toggle").addEventListener("click", () => void toggleLive());
$("standby-start").addEventListener("click", () => void toggleLive());
$("follow").addEventListener("click", () => void toggleFollow());

for (const button of directions) {
  button.addEventListener("pointerdown", event => {
    if (event.button !== 0 || !event.isPrimary) return;
    button.setPointerCapture(event.pointerId);
    press(button);
  });
  for (const type of ["pointerup", "pointercancel", "lostpointercapture", "blur"]) {
    button.addEventListener(type, () => release(button));
  }
  button.addEventListener("keydown", event => {
    if (event.code === "Enter" && !event.repeat) { event.preventDefault(); press(button); }
  });
  button.addEventListener("keyup", event => { if (event.code === "Enter") release(button); });
}

$("arm").addEventListener("click", () => {
  if (view.state !== "OBSERVE") void revoke("disarm");
  else {
    armEpoch = view.epoch;
    $("arm-dialog").returnValue = "";
    $("arm-dialog").showModal();
  }
});
$("arm-dialog").addEventListener("close", async () => {
  const epoch = armEpoch;
  armEpoch = null;
  if ($("arm-dialog").returnValue !== "confirm" || $("arm").disabled || epoch !== view.epoch) return;
  try {
    const result = await post("gimbal/arm", {confirm: true, epoch});
    syncGimbal(result.gimbal_state, result.epoch);
    notice("已解锁台架点动。");
  } catch (error) { notice(error.message, true); }
});
$("recenter").addEventListener("click", async () => {
  discardMotion();
  try {
    const result = await post("gimbal/recenter", {epoch: view.epoch});
    syncGimbal(result.gimbal_state, result.epoch);
  } catch (error) { notice(error.message, true); }
});
$("estop").addEventListener("click", () => void revoke("estop"));
const arrowButtons = {ArrowUp: "up", ArrowDown: "down", ArrowLeft: "left", ArrowRight: "right"};
document.addEventListener("keydown", event => {
  if (event.code === "Space" || event.code === "Escape") {
    event.preventDefault();
    if (event.repeat) return;
    if ($("arm-dialog").open) $("arm-dialog").close("cancel");
    if (event.code === "Escape" && $("snapshot-dialog").open) $("snapshot-dialog").close();
    void revoke("estop");
    return;
  }
  if (event.defaultPrevented || $("live").hidden || $("arm-dialog").open || $("snapshot-dialog").open ||
      event.target.matches("input, select, textarea, [contenteditable]") ||
      event.ctrlKey || event.altKey || event.metaKey) return;
  const arrow = arrowButtons[event.code];
  if (arrow && view.state === "ARMED") {
    event.preventDefault();
    if (!event.repeat) press(document.querySelector(`.dpad .${arrow}`));
  } else if (!event.repeat) {
    if (event.code === "KeyF") { rotate.checked = !rotate.checked; rotate.dispatchEvent(new Event("change")); }
    if (event.code === "KeyS") $("snapshot").click();
    if (event.code === "KeyR" && view.state === "ARMED") $("recenter").click();
  }
});
document.addEventListener("keyup", event => {
  const arrow = arrowButtons[event.code];
  if (arrow && motion?.button.classList.contains(arrow)) release(motion.button);
});
function leaveControls() {
  if ($("arm-dialog").open) $("arm-dialog").close("cancel");
  if (view.state !== "OBSERVE" || motion || follow) void revoke("disarm", true);
}
window.addEventListener("blur", leaveControls);
window.addEventListener("pagehide", leaveControls);
document.addEventListener("visibilitychange", () => { if (document.hidden) leaveControls(); });

async function selectSubject(body) {
  if (follow || view.state === "FOLLOW") void revoke("disarm", true);
  try {
    const data = await post("subject/select", body);
    notice(`已选择主角 #${data.subject_id}。`);
  } catch (error) { notice(error.message, true); }
}
$("hud").addEventListener("click", event => {
  const bounds = event.currentTarget.getBoundingClientRect();
  const x = (event.clientX - bounds.left) / bounds.width;
  const y = (event.clientY - bounds.top) / bounds.height;
  if (![...tracks.values()].some(({draw}) => {
    const box = displayBox(draw);
    return box.x1 <= x && x < box.x2 && box.y1 <= y && y < box.y2;
  })) return;
  void selectSubject({x: rotate.checked ? 1 - x : x, y: rotate.checked ? 1 - y : y});
});
$("subject-track").addEventListener("change", event => {
  if (event.target.value) void selectSubject({track_id: Number(event.target.value)});
});
$("cancel").addEventListener("click", async () => {
  discardMotion();
  discardFollow();
  try {
    const data = await post("subject/cancel");
    syncGimbal(data.gimbal_state, data.epoch);
    notice("已取消主角跟踪。");
  } catch (error) { notice(error.message, true); }
});
$("record").addEventListener("click", async () => {
  recordPending = true;
  syncLive(view.live);
  try {
    const data = await post(`record/${view.telemetry?.record.active ? "stop" : "start"}`);
    notice(data.recording ? (data.simulated ? "模拟录制中。" : "VPU 1080p 录像已启动。") :
      (data.simulated ? "模拟录像已结束。" : `录像已结束，已编码 ${data.encoded ?? 0} 帧。`));
    if (!data.recording) void refreshRecordings();
  } catch (error) { notice(error.message, true); }
  finally { recordPending = false; syncLive(view.live); }
});

let recordingsQuery = 0;
async function refreshRecordings() {
  const query = ++recordingsQuery;
  try {
    const files = await (await request("/api/recordings", undefined, {signal: AbortSignal.timeout(900)})).json();
    if (query !== recordingsQuery) return;
    const entries = files.map(file => {
      const row = node("li");
      row.append(node("span", file.name), node("span",
        `${(file.bytes / 1024).toFixed(1)} KiB · ${new Date(file.mtime_s * 1000).toLocaleString()}`));
      return row;
    });
    $("recordings").replaceChildren(...(entries.length ? entries : [node("li", "暂无录像")]));
  } catch {
    if (query === recordingsQuery) $("recordings").replaceChildren(node("li", "暂时无法读取录像列表"));
  }
}
$("recording-panel").addEventListener("toggle", () => {
  if ($("recording-panel").open) void refreshRecordings();
});

function previewSnapshot(shot) {
  $("snapshot-image").src = shot.url;
  $("snapshot-image").classList.toggle("flipped", shot.flipped);
  $("snapshot-download").href = shot.url;
  $("snapshot-download").download = `pocket-snapshot-${shot.stamp.toISOString().replace(/[:.]/g, "-")}.${shot.ext}`;
  if (!$("snapshot-dialog").open) $("snapshot-dialog").showModal();
}

function renderSnapshots() {
  $("filmstrip").hidden = snapshots.length === 0;
  $("snapshots").replaceChildren(...snapshots.map(shot => {
    const button = node("button");
    button.type = "button";
    const image = node("img");
    image.src = shot.url;
    image.alt = "";
    image.classList.toggle("flipped", shot.flipped);
    button.append(image, node("span", `${shot.stamp.toLocaleTimeString()} · Y ${number(shot.sharpness)}`));
    button.addEventListener("click", () => previewSnapshot(shot));
    return button;
  }));
}

$("snapshot").addEventListener("click", async () => {
  snapshotPending = true;
  syncLive(view.live);
  const shot = {stamp: new Date(), flipped: rotate.checked, sharpness: view.telemetry?.sharpness.laplacian_var};
  try {
    const response = await request("/api/snapshot");
    const blob = await response.blob();
    shot.ext = blob.type === "image/jpeg" ? "jpg" : "svg";
    shot.url = URL.createObjectURL(blob);
    snapshots.unshift(shot);
    if (snapshots.length > 6) URL.revokeObjectURL(snapshots.pop().url);
    renderSnapshots();
    previewSnapshot(shot);
  } catch (error) { notice(error.message, true); }
  finally { snapshotPending = false; syncLive(view.live); }
});

function node(tag, text, className) {
  const element = document.createElement(tag);
  if (text) element.textContent = text;
  if (className) element.className = className;
  return element;
}

function svgNode(tag, attrs, text = "") {
  const element = document.createElementNS("http://www.w3.org/2000/svg", tag);
  for (const [key, value] of Object.entries(attrs)) element.setAttribute(key, value);
  if (text) element.textContent = text;
  return element;
}

function chart(title, unit, values, data, start, low, high) {
  const figure = node("figure", "", "panel chart");
  const label = node("figcaption", `${title} · ${unit}`);
  const svg = svgNode("svg", {viewBox: "0 0 340 150", role: "img", "aria-label": title});
  for (const [value, y] of [[high, 20], [(low + high) / 2, 65], [low, 110]]) {
    svg.append(svgNode("line", {x1: 50, x2: 325, y1: y, y2: y, class: "grid"}));
    svg.append(svgNode("text", {x: 44, y: y + 4, "text-anchor": "end"}, String(value)));
  }
  for (const [x, text] of [[50, "0 min"], [188, "15 min"], [325, "30 min"]]) {
    svg.append(svgNode("text", {x, y: 136, "text-anchor": "middle"}, text));
  }
  const points = values.map((value, i) => {
    const seconds = i === values.length - 1 ? data.last_s : start + i * data.step_s;
    return `${50 + seconds / 1800 * 275},${110 - (value - low) / (high - low) * 90}`;
  }).join(" ");
  svg.append(svgNode("polyline", {points, class: "trace"}));
  figure.append(label, svg);
  return figure;
}

let showcaseLoaded = false;
async function showcase() {
  if (showcaseLoaded) return;
  showcaseLoaded = true;
  try {
    const data = await (await request("/api/milestones")).json();
    $("milestones").replaceChildren(...data.cards.map(card => {
      const article = node("article", "", "panel milestone");
      const header = node("header");
      header.append(node("span", card.id), node("h2", card.title));
      const list = node("ul");
      list.append(...card.details.map(detail => node("li", detail)));
      article.append(header, node("strong", card.value), list,
        node("cite", card.sources.map(path => path.split("/").pop()).join(" · ")));
      return article;
    }));
    const soak = data.soak;
    $("charts").replaceChildren(chart("SoC 温度", "°C", soak.temp_c, soak, 0, 55, 85),
      chart("进程 RSS", "KiB", soak.rss_kib, soak, soak.steady_start_s, 29000, 34000),
      chart("文件描述符", "FD", soak.fd, soak, soak.steady_start_s, 100, 110));
    $("architecture").replaceChildren(...data.architecture.map(([name, rk, x5]) => {
      const row = node("tr");
      const label = node("th", name);
      label.scope = "row";
      row.append(label, node("td", rk), node("td", x5));
      return row;
    }));
    $("boundaries").replaceChildren(...data.boundaries.map(([state, title, note]) => {
      const item = node("article", "", "panel");
      item.append(node("strong", state), node("h2", title), node("p", note));
      return item;
    }));
    const filter = $("acceptance-filter");
    const renderMatrix = () => {
      const selected = data.matrix.filter(entry => filter.value === "all" || entry.filters.includes(filter.value));
      $("acceptance").replaceChildren(...selected.map(entry => {
        const row = node("tr");
        const id = node("th", entry.id);
        id.scope = "row";
        row.append(id, node("td", entry.title), node("td", entry.evidence), node("td", entry.result));
        return row;
      }));
    };
    filter.addEventListener("change", renderMatrix);
    renderMatrix();
    $("questions").replaceChildren(...data.questions.map(item => {
      const details = node("details");
      details.setAttribute("name", "engineering-questions");
      details.append(node("summary", item.question), node("p", item.answer),
        node("p", item.sources.map(path => path.split("/").pop()).join(" · "), "muted mono"));
      return details;
    }));
  } catch (error) {
    showcaseLoaded = false;
    $("milestones").textContent = error.message;
  }
}

function chooseTab(active, focus = false) {
  for (const section of ["live", "showcase"]) {
    $(section).hidden = section !== active;
    $(`${section}-tab`).setAttribute("aria-selected", section === active);
    $(`${section}-tab`).tabIndex = section === active ? 0 : -1;
  }
  if (active === "showcase") { leaveControls(); void showcase(); }
  if (focus) $(`${active}-tab`).focus();
}
for (const [id, other] of [["live", "showcase"], ["showcase", "live"]]) {
  $(`${id}-tab`).addEventListener("click", () => chooseTab(id));
  $(`${id}-tab`).addEventListener("keydown", event => {
    if (event.key === "ArrowLeft" || event.key === "ArrowRight") {
      event.preventDefault();
      chooseTab(other, true);
    }
  });
}

void pollTelemetry();
requestAnimationFrame(drawFrame);
