"use strict";

const $ = (id) => document.getElementById(id);
const sceneCanvas = $("scene");
const hudCanvas = $("hud");
const dialCanvas = $("gimbal-dial");
const scene = sceneCanvas.getContext("2d");
const hud = hudCanvas.getContext("2d");
const dial = dialCanvas.getContext("2d");
const stream = $("stream");
const rotate = $("rotate");
const guides = $("guides");
const gimbalPanel = $("gimbal-panel");
const framingPreset = $("framing-preset");
const autoLock = $("auto-lock");
const followProfile = $("follow-profile");
const mediaOptions = [
  [$("eis-toggle"), "stabilization/eis", data => data.eis?.enabled],
  [$("gesture-toggle"), "record/gesture", data => data.gesture?.enabled],
  [$("eco-toggle"), "power/eco", data => data.bpu.eco_mode],
];
const pendingMediaOptions = new Set();
const ispOptions = [
  [$("isp-profile"), "isp/profile", "profile", "profile", "standard"],
  [$("isp-range"), "isp/range", "range", "range_mode", "auto"],
  [$("isp-split"), "isp/split", "enable", "split_preview", false],
  [$("isp-face-ae"), "isp/face_ae", "enable", "face_priority_ae", true],
];
const hwIspEnable = $("hw-isp-enable");
const hwIspReset = $("hw-isp-reset");
let hwIspPending = false;
const profileStyle = {
  standard: ["STANDARD", ""],
  flat: ["FLAT", "contrast(0.86) brightness(1.10) saturate(0.87)"],
  cinema_warm: ["CINEMA WARM", "contrast(1.08) sepia(0.15) saturate(1.05)"],
  portrait: ["PORTRAIT", "brightness(1.04) contrast(0.96) saturate(1.04)"],
};
const axisLimit = (g, axis) => g?.[`${axis}_limit`] ?? (axis === "yaw" ? 65 : 35);
const taperDegrees = 6;
const anchorLabels = {eye_midpoint: "EYE", face_partial: "FACE", shoulder_fallback: "SHOULDER",
  head_safe_bbox: "HEAD", bbox_baseline: "BBOX"};
const view = {mode: null, telemetry: null, epoch: -1, state: "OBSERVE", ready: false, live: null, online: false};
const tracks = new Map();
const directions = [...document.querySelectorAll(".dpad button")];
const presetButtons = [...document.querySelectorAll("[data-shooting-preset]")];
const presetStop = $("preset-stop");
const width = 640;
const height = 360;
const palette = {
  mint: "#b8f280",
  cyan: "#68dce8",
  amber: "#f2b866",
  red: "#ff5a65",
  ink: "#edf1f5",
  muted: "#93a1b0",
  base: "#090c10",
  grid: "rgba(148, 163, 184, 0.16)",
};
let motion = null;
let follow = null;
let preset = null;
let sequence = 0;
let gimbalSeq = 0;
let telemetryAt = 0;
let checkingStream = false;
let retryStreamAt = 0;
const snapshots = [];
const perfHistory = [], axisHistory = [];
let armEpoch = null;
let armPending = false;
let armSeq = 0;
let dialDirty = true;
let livePending = false;
let revoking = false;
let recordPending = false;
let snapshotPending = false;

function fitCanvas(canvas, ctx, logicalW, logicalH) {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const pxW = Math.max(1, Math.round(logicalW * dpr));
  const pxH = Math.max(1, Math.round(logicalH * dpr));
  if (canvas.width !== pxW || canvas.height !== pxH) {
    canvas.width = pxW;
    canvas.height = pxH;
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return {w: logicalW, h: logicalH};
}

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
    const error = new Error(failure?.error || `HTTP ${response.status}`);
    error.status = response.status;
    throw error;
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
  if (preset && (preset.epoch !== epoch || (state !== "PRESET" && (state !== "ARMED" || preset.accepted)))) {
    discardPreset();
  }
  const enabled = view.online && view.live === "LIVE" && !livePending && !revoking;
  const manual = enabled && state === "ARMED" && !follow && !preset;
  $("gimbal-state").textContent = state;
  $("gimbal-state").dataset.active = !observing;
  gimbalPanel.dataset.gimbalState = state;
  dialDirty = true;
  $("arm").textContent = observing ? "解锁台架" : "撤销授权";
  $("arm").disabled = !enabled || (observing && !ready);
  $("recenter").disabled = !manual;
  directions.forEach(button => { button.disabled = !manual; });
  $("follow").setAttribute("aria-pressed", Boolean(follow) || state === "FOLLOW");
  $("follow").disabled = !enabled || !(follow || state === "FOLLOW" ||
    (manual && !motion && ready && view.telemetry?.camera.fresh && view.telemetry.subject_id != null &&
      ["active", "in_deadzone"].includes(view.telemetry.servo?.status)));
  presetButtons.forEach(button => { button.disabled = !manual || Boolean(motion) || !ready; });
  presetStop.hidden = !preset && state !== "PRESET";
  presetStop.disabled = !enabled || presetStop.hidden;
}

function syncGimbalAction(result, ready = view.ready) {
  ++gimbalSeq;
  syncGimbal(result.gimbal_state, result.epoch, ready);
}

function closeStream() {
  stream.hidden = true;
  stream.removeAttribute("src");
}

function syncHwIsp(iq = view.telemetry?.iq) {
  const live = view.online && view.live === "LIVE" && !livePending;
  const locked = live && iq?.hw_locked_out === true;
  const ready = live && iq?.hw_ready === true;
  const enabled = ready && !locked && iq?.hw_writes_enabled === true;
  $("hw-isp-status").textContent = locked ? "已锁定" :
    !ready ? "不可用" : enabled ? "可写" : "只读";
  if (!hwIspPending) hwIspEnable.checked = enabled;
  hwIspEnable.disabled = hwIspReset.disabled = !ready || locked || hwIspPending;
}

function syncLive(state) {
  const changed = state !== view.live;
  view.live = state;
  const live = state === "LIVE";
  $("live-toggle").textContent = live ? "停止实时画面" : "开启实时画面";
  $("live-toggle").disabled = !view.online || livePending;
  $("standby-card").hidden = state !== "STANDBY";
  $("standby-start").disabled = !view.online || livePending;
  $("standby-guide").textContent = view.mode === "mock" ? "开启模拟监视画面，体验点选锁人与视觉跟拍" : "板子与云台已上电？点击开启实时画面";
  $("view-mode").hidden = $("view-subject").hidden = !live;
  $("snapshot").disabled = !view.online || !live || livePending || snapshotPending || !view.telemetry?.camera.fresh;
  $("record").disabled = !view.online || !live || livePending || recordPending ||
    !(view.telemetry?.camera.fresh || view.telemetry?.record.active);
  $("cancel").disabled = !view.online || !live || livePending;
  for (const [input] of mediaOptions) {
    input.disabled = !view.online || !live || livePending || pendingMediaOptions.has(input);
  }
  for (const [input] of ispOptions) {
    input.disabled = !view.online || livePending || pendingMediaOptions.has(input);
  }
  syncHwIsp();
  if (!live) {
    closeStream();
    $("servo-hud").hidden = $("rec-clock").hidden = true;
  }
  if (changed) {
    if (!live) {
      perfHistory.length = axisHistory.length = 0;
      $("perf-live").textContent = "—";
      $("axis-live").textContent = "—";
      sparkline("perf-spark", perfHistory, [[0, 40], [0, 35]]);
      sparkline("axis-spark", axisHistory, axisRanges(view.telemetry?.gimbal));
    }
    void refreshRecordings();
  }
}

const telemetryFields = [
  ["capture_fps", t => number(t.camera.capture_fps, 2, " FPS")],
  ["bpu_ms", t => t.bpu.enabled ? number(t.bpu.bpu_ms, 2, " ms") : "—"],
  ["BPU 频率", t => t.bpu.enabled ? (t.bpu.power_mode === "eco_10hz" ? "ECO 10Hz" : "30Hz") : "—"],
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

function syncFramingControls(data) {
  if (!framingPreset.disabled) framingPreset.value = data.framing?.preset ?? "center";
  if (!autoLock.disabled) autoLock.checked = data.auto_lock === true;
  if (!followProfile.disabled) followProfile.value = data.gimbal.follow_profile ?? "standard";
  for (const [input, , enabled] of mediaOptions) {
    if (!pendingMediaOptions.has(input)) input.checked = enabled(data) === true;
  }
}

function writeIspControl(input, value) {
  if (input.type === "checkbox") input.checked = value === true;
  else input.value = value;
}

function showIq(data) {
  for (const [input, , , setting, fallback] of ispOptions) {
    if (!pendingMediaOptions.has(input)) writeIspControl(input, data.iq?.[setting] ?? fallback);
  }
  const iq = data.camera.fresh ? data.iq : null;
  const casts = {warm: "偏暖", neutral: "中性", cool: "偏冷"};
  $("iq-p50").textContent = number(iq?.luma_p50, 2);
  $("iq-clip").textContent = number(iq?.highlight_clip_pct, 1, "%");
  $("iq-wb").textContent = casts[iq?.wb_cast] ?? "—";
  $("iq-ev").textContent = number(iq?.ae_ev_bias, 2, " EV");
  $("iq-shutter").textContent = number(iq?.ae_shutter_ms, 1, " ms");
  $("iq-gain").textContent = number(iq?.ae_gain, 2, "×");
}

function axisRanges(g) {
  return ["yaw", "pitch"].map(axis => {
    const limit = axisLimit(g, axis);
    return [-limit, limit];
  });
}

function syncAxisMeter(g, axis) {
  const meter = $(`${axis}-limit`);
  const limit = axisLimit(g, axis);
  if (meter.max !== limit) {
    meter.min = -limit;
    meter.max = limit;
    meter.low = -(limit - taperDegrees);
    meter.high = limit - taperDegrees;
    meter.nextElementSibling.firstElementChild.textContent = `−${limit}°`;
    meter.nextElementSibling.lastElementChild.textContent = `+${limit}°`;
  }
  meter.value = g[`mtr_${axis}`] ?? 0;
}

function showTelemetry(data, startedSeq) {
  const currentGimbal = startedSeq === gimbalSeq;
  if (!currentGimbal) {
    if (data.instance_id !== view.instanceId) return;
    data = {...data, live_state: view.live, gimbal: {...view.telemetry?.gimbal,
      state: view.state, epoch: view.epoch, ready: view.ready}};
  }
  if (data.instance_id && data.instance_id !== view.instanceId) {
    if (view.instanceId !== undefined) {
      discardMotion();
      discardFollow();
      discardPreset();
      ++armSeq;
      armPending = false;
      view.epoch = -1;
    }
    view.instanceId = data.instance_id;
  }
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
  const modeEl = $("mode");
  modeEl.textContent = data.live_state === "STANDBY" ? "STANDBY" : data.mode === "x5" ? "X5 LIVE" : "OFFLINE MOCK";
  modeEl.dataset.mode = data.live_state === "STANDBY" ? "standby" : data.mode === "x5" ? "x5" : "mock";
  $("connection").textContent = data.live_state === "STANDBY" ? "实时画面待机 · 按需唤醒" :
    data.mode === "mock" ? "本地影视棚模拟 · 100 Hz 云台安全状态机" :
    data.gimbal?.no_gimbal ? "纯相机模式 (NO GIMBAL)" :
    data.camera.fresh ? "X5 媒体桥接在线 · 100 Hz UART" : "等待 X5 媒体桥接";
  $("view-mode").textContent = data.mode === "mock" ? "MOCK / CINEMA" :
    stream.hidden ? "X5 / 等待画面" : "X5 / MJPEG";
  const subject = data.subject_id;
  const searching = data.tracking_state === "searching" && subject != null;
  const autoPreview = Boolean(data.auto_lock && data.servo?.status === "idle" && subject != null);
  const anchorLabel = anchorLabels[data.framing?.source];
  $("view-subject").textContent = subject == null ? "未锁定" :
    searching ? `搜寻中 #${subject}` :
    autoPreview ? `自动构图 #${subject} · 请点选主角后跟拍` :
    `主角 #${subject}${anchorLabel ? ` · ${anchorLabel}` : ""}`;
  $("view-subject").dataset.locked = subject != null && !autoPreview && !searching;
  $("view-subject").dataset.searching = searching;
  syncFramingControls(data);
  showIq(data);
  $("sharpness").textContent = `Y 清晰度 ${number(data.sharpness.laplacian_var)}`;
  if (data.sharpness.label) $("sharpness").title = data.sharpness.label;
  const trackSelect = $("subject-track");
  const ids = data.tracks.map(track => track.track_id);
  if ([...trackSelect.options].slice(1).map(o => Number(o.value)).join() !== ids.join()) {
    trackSelect.replaceChildren(new Option("选择主角", ""), ...ids.map(id => new Option(`主角 #${id}`, id)));
  }
  trackSelect.value = data.auto_lock && data.servo?.status === "idle" ? "" : subject ?? "";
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
  if (currentGimbal) syncGimbal(g.state, g.epoch, g.ready);
  const shooting = g.preset;
  const results = {completed: "已完成", timeout: "已超时", cancelled: "已取消"};
  $("preset-status").textContent = shooting?.result === "running" ?
    (shooting.mode === "panorama" ?
      `全景 ${Math.min(shooting.step + 1, shooting.total)}/${shooting.total}${shooting.settled ? " · 停稳抓拍" : ""}` :
      `延时 ${shooting.shot_index}/${shooting.total}`) : results[shooting?.result] || "";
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
  syncAxisMeter(g, "yaw");
  syncAxisMeter(g, "pitch");
  $("cam-roll").textContent = number(g.cam_roll, 2, "°");
  $("cam-pitch").textContent = number(g.cam_pitch, 2, "°");
  $("cam-yaw").textContent = number(g.cam_yaw, 2, "°");
  const reasons = {
    "dead-man timeout": "心跳已超时，授权已撤销。", "encoder soft limit": "编码器软限位，授权已撤销。",
    "recenter timed out": "6 秒内未进入回中容差。", "emergency stop": "急停已撤权。",
    "feedback or bridge lost": "反馈或桥接丢失，授权已撤销。",
    "bridge frame stale": "相机帧超时，授权已撤销。",
    "UART feedback stale": "云台反馈超时，授权已撤销。",
    "unsafe UART feedback": "云台反馈异常，授权已撤销。",
    "missed UART tick": "UART 漏 tick，授权已撤销。",
    "follow observation unavailable": "跟拍观测失效，授权已撤销。", "subject changed": "主角已变更，授权已撤销。",
  };
  const profileCaps = {cinema: 6, standard: 10, sport: 14};
  const followCap = profileCaps[g.follow_profile] ?? 10;
  $("gimbal-note").textContent = g.state === "RECENTERING" ? "回中中 · 90 90 00" :
    g.state === "FOLLOW" && searching ? "目标短暂遮挡，搜寻中（保持零速）" :
    g.state === "FOLLOW" && g.boundary_hold ? "已达软限位边界，等待目标回框" :
    g.state === "FOLLOW" ? `视觉跟拍中 · ±${followCap} °/s` :
    g.state === "PRESET" ? "拍摄预设运行中 · Esc 或空格停止" :
    reasons[g.reason] || (g.recenter_result === "centered" && !g.reason ? "已回中 · |mtr_yaw| ≤ 1.5°" : "按住点动，松开归零。");
  telemetryFields.forEach(([, value], index) => { telemetryValues[index].textContent = value(data); });
  if (view.live === "LIVE") {
    const fps = data.camera.fresh ? data.camera.capture_fps : null;
    const bpu = data.bpu.enabled ? data.bpu.bpu_ms : null;
    const yaw = g.ready ? g.mtr_yaw : null;
    const pitch = g.ready ? g.mtr_pitch : null;
    perfHistory.push([fps, bpu]);
    axisHistory.push([yaw, pitch]);
    if (perfHistory.length > 60) perfHistory.shift();
    if (axisHistory.length > 60) axisHistory.shift();
    $("perf-live").textContent = `${number(fps, 1)} FPS · ${number(bpu, 1)} ms`;
    $("axis-live").textContent = `Y ${number(yaw, 1, "°")} · P ${number(pitch, 1, "°")}`;
    sparkline("perf-spark", perfHistory, [[0, 40], [0, 35]]);
    sparkline("axis-spark", axisHistory, axisRanges(g));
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
  const rect = canvas.getBoundingClientRect();
  const logicalW = Math.max(220, Math.round(rect.width || 540));
  const logicalH = 84;
  const {w, h} = fitCanvas(canvas, ctx, logicalW, logicalH);
  const padX = 4;
  const padY = 8;
  const plotW = w - padX * 2;
  const plotH = h - padY * 2;
  ctx.clearRect(0, 0, w, h);

  ctx.save();
  ctx.strokeStyle = palette.grid;
  ctx.lineWidth = 1;
  ctx.setLineDash([3, 4]);
  for (const frac of [0, 0.5, 1]) {
    const y = Math.round(padY + plotH * frac) + 0.5;
    ctx.beginPath();
    ctx.moveTo(padX, y);
    ctx.lineTo(w - padX, y);
    ctx.stroke();
  }
  ctx.restore();

  const colors = [
    {stroke: palette.mint, fillTop: "rgba(184, 242, 128, 0.24)", fillBot: "rgba(184, 242, 128, 0.0)"},
    {stroke: palette.cyan, fillTop: "rgba(104, 220, 232, 0.20)", fillBot: "rgba(104, 220, 232, 0.0)"},
  ];
  colors.forEach((scheme, series) => {
    const [low, high] = ranges[series];
    const segments = [];
    let current = [];
    values.forEach((value, i) => {
      if (!Number.isFinite(value[series])) {
        if (current.length) { segments.push(current); current = []; }
        return;
      }
      const x = padX + (60 - values.length + i) * plotW / 59;
      const t = Math.max(0, Math.min(1, (value[series] - low) / (high - low)));
      const y = padY + (1 - t) * plotH;
      current.push([x, y]);
    });
    if (current.length) segments.push(current);

    for (const seg of segments) {
      if (seg.length >= 2) {
        const areaGrad = ctx.createLinearGradient(0, padY, 0, h - padY);
        areaGrad.addColorStop(0, scheme.fillTop);
        areaGrad.addColorStop(1, scheme.fillBot);
        ctx.fillStyle = areaGrad;
        ctx.beginPath();
        ctx.moveTo(seg[0][0], h - padY);
        seg.forEach(([x, y]) => ctx.lineTo(x, y));
        ctx.lineTo(seg[seg.length - 1][0], h - padY);
        ctx.closePath();
        ctx.fill();
      }
      ctx.strokeStyle = scheme.stroke;
      ctx.lineWidth = 1.9;
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.beginPath();
      seg.forEach(([x, y], idx) => {
        if (idx === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }

    const lastSeg = segments[segments.length - 1];
    if (lastSeg && lastSeg.length) {
      const [lx, ly] = lastSeg[lastSeg.length - 1];
      ctx.save();
      ctx.shadowColor = scheme.stroke;
      ctx.shadowBlur = 10;
      ctx.fillStyle = scheme.stroke;
      ctx.beginPath();
      ctx.arc(lx, ly, 3.2, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
      ctx.fillStyle = palette.base;
      ctx.beginPath();
      ctx.arc(lx, ly, 1.3, 0, Math.PI * 2);
      ctx.fill();
    }
  });
}

function drawGimbalDial(g, active) {
  const rect = dialCanvas.getBoundingClientRect();
  if (rect.width === 0) return;
  const logicalW = Math.max(240, Math.round(rect.width || 320));
  const logicalH = 132;
  const {w, h} = fitCanvas(dialCanvas, dial, logicalW, logicalH);
  dial.clearRect(0, 0, w, h);

  const ready = Boolean(active && g && g.ready);
  const horizonValid = ready && Number.isFinite(g.cam_roll) && Number.isFinite(g.cam_pitch);
  const yawValid = ready && Number.isFinite(g.mtr_yaw);
  const rollDeg = horizonValid ? g.cam_roll : 0;
  const pitchDeg = horizonValid ? g.cam_pitch : 0;
  const yawDeg = yawValid ? g.mtr_yaw : 0;

  // Left: Artificial Horizon
  const hx = Math.round(w * 0.27);
  const hy = Math.round(h * 0.50);
  const hr = Math.min(48, Math.round(h * 0.37));

  dial.save();
  dial.beginPath();
  dial.arc(hx, hy, hr, 0, Math.PI * 2);
  dial.clip();

  dial.save();
  dial.translate(hx, hy);
  dial.rotate((-rollDeg * Math.PI) / 180);
  const pitchOffset = Math.max(-28, Math.min(28, pitchDeg * 1.4));
  const skyGrad = dial.createLinearGradient(0, -hr, 0, pitchOffset);
  skyGrad.addColorStop(0, "#122431");
  skyGrad.addColorStop(1, "#1e3a48");
  dial.fillStyle = skyGrad;
  dial.fillRect(-hr * 2, -hr * 2, hr * 4, hr * 2 + pitchOffset);

  const gndGrad = dial.createLinearGradient(0, pitchOffset, 0, hr);
  gndGrad.addColorStop(0, "#231e19");
  gndGrad.addColorStop(1, "#100e0d");
  dial.fillStyle = gndGrad;
  dial.fillRect(-hr * 2, pitchOffset, hr * 4, hr * 2);

  dial.strokeStyle = horizonValid ? palette.cyan : "rgba(148,163,184,0.35)";
  dial.lineWidth = 1.4;
  dial.beginPath();
  dial.moveTo(-hr * 1.4, pitchOffset);
  dial.lineTo(hr * 1.4, pitchOffset);
  dial.stroke();

  dial.strokeStyle = "rgba(237, 241, 245, 0.32)";
  dial.lineWidth = 1;
  for (const deg of [-20, -10, 10, 20]) {
    const py = pitchOffset - deg * 1.4;
    const len = deg % 20 === 0 ? 11 : 7;
    dial.beginPath();
    dial.moveTo(-len, py);
    dial.lineTo(len, py);
    dial.stroke();
  }
  dial.restore();
  dial.restore();

  // Outer bezel + roll ticks
  dial.strokeStyle = "rgba(148, 163, 184, 0.32)";
  dial.lineWidth = 1.5;
  dial.beginPath();
  dial.arc(hx, hy, hr, 0, Math.PI * 2);
  dial.stroke();
  for (const deg of [-30, -15, 0, 15, 30]) {
    const rad = (-90 + deg) * Math.PI / 180;
    dial.strokeStyle = deg === 0 ? palette.mint : "rgba(148,163,184,0.42)";
    dial.lineWidth = deg === 0 ? 1.8 : 1;
    dial.beginPath();
    dial.moveTo(hx + Math.cos(rad) * (hr - 5), hy + Math.sin(rad) * (hr - 5));
    dial.lineTo(hx + Math.cos(rad) * hr, hy + Math.sin(rad) * hr);
    dial.stroke();
  }
  // Fixed camera reticle
  dial.strokeStyle = horizonValid ? palette.mint : palette.muted;
  dial.lineWidth = 1.8;
  dial.beginPath();
  dial.moveTo(hx - 15, hy);
  dial.lineTo(hx - 5, hy);
  dial.moveTo(hx + 5, hy);
  dial.lineTo(hx + 15, hy);
  dial.stroke();
  dial.fillStyle = horizonValid ? palette.mint : palette.muted;
  dial.beginPath();
  dial.arc(hx, hy, 2.2, 0, Math.PI * 2);
  dial.fill();

  dial.fillStyle = palette.muted;
  dial.font = "500 9.5px monospace";
  dial.textAlign = "center";
  dial.fillText("HORIZON", hx, h - 5);

  // Subtle vertical divider
  dial.strokeStyle = "rgba(148, 163, 184, 0.14)";
  dial.lineWidth = 1;
  dial.beginPath();
  dial.moveTo(Math.round(w * 0.50) + 0.5, 14);
  dial.lineTo(Math.round(w * 0.50) + 0.5, h - 14);
  dial.stroke();

  // Right: yaw encoder arc.
  const yx = Math.round(w * 0.75);
  const yy = Math.round(h * 0.66);
  const yr = Math.min(54, Math.round(w * 0.18));
  const arcSpan = Math.PI * 0.78;
  const startA = -Math.PI / 2 - arcSpan / 2;
  const endA = -Math.PI / 2 + arcSpan / 2;
  const limit = axisLimit(g, "yaw");
  const caution = Math.max(0, limit - taperDegrees);
  const angleFor = (deg) => -Math.PI / 2 + (Math.max(-limit, Math.min(limit, deg)) / limit) * (arcSpan / 2);

  // Background track
  dial.strokeStyle = "rgba(148, 163, 184, 0.18)";
  dial.lineWidth = 7;
  dial.lineCap = "round";
  dial.beginPath();
  dial.arc(yx, yy, yr, startA, endA);
  dial.stroke();

  // Mint sector before the soft-limit taper.
  dial.strokeStyle = yawValid ? "rgba(184, 242, 128, 0.48)" : "rgba(148, 163, 184, 0.28)";
  dial.lineWidth = 5;
  dial.beginPath();
  dial.arc(yx, yy, yr, angleFor(-caution), angleFor(caution));
  dial.stroke();

  // Amber caution sectors
  dial.strokeStyle = "rgba(242, 184, 102, 0.72)";
  dial.lineWidth = 5;
  dial.beginPath();
  dial.arc(yx, yy, yr, angleFor(-limit), angleFor(-caution));
  dial.stroke();
  dial.beginPath();
  dial.arc(yx, yy, yr, angleFor(caution), angleFor(limit));
  dial.stroke();

  // Red soft-limit end ticks & zero tick
  for (const deg of [-limit, 0, limit]) {
    const a = angleFor(deg);
    dial.strokeStyle = deg === 0 ? palette.ink : palette.red;
    dial.lineWidth = deg === 0 ? 1.5 : 2.2;
    dial.beginPath();
    dial.moveTo(yx + Math.cos(a) * (yr - 8), yy + Math.sin(a) * (yr - 8));
    dial.lineTo(yx + Math.cos(a) * (yr + 6), yy + Math.sin(a) * (yr + 6));
    dial.stroke();
  }

  // Needle
  const na = angleFor(yawDeg);
  const needleColor = !yawValid ? palette.muted :
    Math.abs(yawDeg) >= caution ? palette.amber :
    view.state === "ARMED" ? palette.amber : palette.mint;
  dial.save();
  if (yawValid) {
    dial.shadowColor = needleColor;
    dial.shadowBlur = 10;
  }
  dial.strokeStyle = needleColor;
  dial.lineWidth = 2.4;
  dial.beginPath();
  dial.moveTo(yx, yy);
  dial.lineTo(yx + Math.cos(na) * (yr - 2), yy + Math.sin(na) * (yr - 2));
  dial.stroke();
  dial.restore();
  dial.fillStyle = needleColor;
  dial.beginPath();
  dial.arc(yx, yy, 4, 0, Math.PI * 2);
  dial.fill();
  dial.fillStyle = palette.base;
  dial.beginPath();
  dial.arc(yx, yy, 1.6, 0, Math.PI * 2);
  dial.fill();

  dial.fillStyle = yawValid ? palette.ink : palette.muted;
  dial.font = "600 13px monospace";
  dial.textAlign = "center";
  dial.fillText(yawValid ? `${yawDeg >= 0 ? "+" : ""}${yawDeg.toFixed(1)}°` : "—", yx, yy + 22);
  dial.fillStyle = palette.muted;
  dial.font = "500 9.5px monospace";
  dial.fillText("YAW ENCODER", yx, h - 5);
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
  const startedSeq = gimbalSeq;
  try {
    const response = await request("/api/telemetry", undefined, {signal: AbortSignal.timeout(900)});
    showTelemetry(await response.json(), startedSeq);
    telemetryAt = performance.now();
    if (!view.telemetry?.camera.fresh && view.mode === "x5") closeStream();
    void probeStream();
  } catch {
    if (startedSeq !== gimbalSeq) return;
    $("connection").textContent = "遥测已断开";
    const modeEl = $("mode");
    modeEl.textContent = "OFFLINE";
    modeEl.dataset.mode = "offline";
    view.online = false;
    telemetryAt = 0;
    closeStream();
    if (motion || follow || preset || view.state !== "OBSERVE") void revoke("disarm", true);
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
  const g = view.telemetry?.gimbal;
  const px = Math.max(-14, Math.min(14, -(g?.mtr_yaw || 0) * 0.6));
  const py = Math.max(-8, Math.min(8, (g?.mtr_pitch || 0) * 0.5));

  // Studio cyclorama backdrop
  const bg = scene.createRadialGradient(320 + px * 0.5, 92 + py * 0.4, 24, 320, 180, 440);
  bg.addColorStop(0, "#24323c");
  bg.addColorStop(0.55, "#11171f");
  bg.addColorStop(1, "#06080b");
  fill(scene, bg, 0, 0, width, height);

  // Volumetric overhead key-light cone
  const cone = scene.createLinearGradient(320 + px * 0.4, 0, 320 + px * 0.2, 290);
  cone.addColorStop(0, "rgba(184, 242, 128, 0.085)");
  cone.addColorStop(0.55, "rgba(104, 220, 232, 0.035)");
  cone.addColorStop(1, "rgba(104, 220, 232, 0)");
  scene.fillStyle = cone;
  scene.beginPath();
  scene.moveTo(220 + px * 0.4, 0);
  scene.lineTo(420 + px * 0.4, 0);
  scene.lineTo(540 + px * 0.2, 300);
  scene.lineTo(100 + px * 0.2, 300);
  scene.closePath();
  scene.fill();

  // Back acoustic slat wall (subtle depth texture)
  scene.fillStyle = "rgba(9, 13, 18, 0.55)";
  scene.fillRect(420 + px * 0.5, 28 + py * 0.3, 186, 200);
  scene.fillStyle = "rgba(148, 163, 184, 0.045)";
  for (let i = 0; i < 16; i++) {
    scene.fillRect(426 + i * 11 + px * 0.5, 34 + py * 0.3, 5, 188);
  }
  // Subtle warm practical rim bar
  const rimGrad = scene.createLinearGradient(420 + px * 0.5, 0, 606 + px * 0.5, 0);
  rimGrad.addColorStop(0, "rgba(242, 184, 102, 0)");
  rimGrad.addColorStop(0.5, "rgba(242, 184, 102, 0.38)");
  rimGrad.addColorStop(1, "rgba(242, 184, 102, 0)");
  scene.fillStyle = rimGrad;
  scene.fillRect(420 + px * 0.5, 28 + py * 0.3, 186, 2);

  // Calibrated left optical test chart board
  const bx = 34 + px * 0.65;
  const by = 46 + py * 0.45;
  scene.fillStyle = "#0b1015";
  scene.fillRect(bx - 3, by - 3, 174, 134);
  scene.strokeStyle = "rgba(148, 163, 184, 0.28)";
  scene.lineWidth = 1;
  scene.strokeRect(bx - 3, by - 3, 174, 134);
  scene.fillStyle = "#161e27";
  scene.fillRect(bx, by, 168, 128);
  // Grayscale ramp
  for (let i = 0; i < 8; i++) {
    const shade = 28 + i * 26;
    scene.fillStyle = `rgb(${shade},${shade + 4},${shade + 8})`;
    scene.fillRect(bx + 12 + i * 18, by + 16, 16, 22);
  }
  // Resolution bar lines
  for (let i = 0; i < 5; i++) {
    scene.fillStyle = "rgba(148, 163, 184, 0.25)";
    scene.fillRect(bx + 14, by + 56 + i * 11, 96 - i * 10, 4);
  }
  scene.fillStyle = palette.mint;
  scene.fillRect(bx + 124, by + 56, 30, 8);
  scene.fillStyle = palette.cyan;
  scene.fillRect(bx + 124, by + 70, 30, 4);
  scene.fillStyle = "rgba(237, 241, 245, 0.45)";
  scene.font = "500 8px monospace";
  scene.textAlign = "left";
  scene.fillText("IMX415 · 640×360 TEST CHART", bx + 12, by + 118);

  // Horizon floor & perspective stage grid
  const floorY = 274 + py * 0.4;
  const floorGrad = scene.createLinearGradient(0, floorY, 0, height);
  floorGrad.addColorStop(0, "#141b23");
  floorGrad.addColorStop(1, "#080b0f");
  fill(scene, floorGrad, 0, floorY, width, height - floorY);
  const horizonGlow = scene.createLinearGradient(0, 0, width, 0);
  horizonGlow.addColorStop(0, "rgba(104, 220, 232, 0)");
  horizonGlow.addColorStop(0.5, "rgba(104, 220, 232, 0.35)");
  horizonGlow.addColorStop(1, "rgba(104, 220, 232, 0)");
  scene.fillStyle = horizonGlow;
  scene.fillRect(0, floorY, width, 1.5);

  scene.strokeStyle = "rgba(148, 163, 184, 0.14)";
  scene.lineWidth = 1;
  scene.beginPath();
  for (let x = -220; x <= 860; x += 90) {
    scene.moveTo(x + px, height);
    scene.lineTo(width / 2 + (x - width / 2) * 0.44 + px * 0.3, floorY);
  }
  for (const [ry, label] of [[floorY + 22, "3m"], [floorY + 48, "2m"], [floorY + 74, "1m"]]) {
    if (ry < height) {
      scene.moveTo(0, ry);
      scene.lineTo(width, ry);
      scene.fillStyle = "rgba(148, 163, 184, 0.28)";
      scene.font = "500 8px monospace";
      scene.fillText(label, 12, ry - 4);
    }
  }
  scene.stroke();

  // Studio side plant / pedestal silhouette
  const sx = 548 + px * 0.7;
  fill(scene, "#10161d", sx, 198 + py * 0.3, 62, 86);
  fill(scene, "#222c37", sx - 6, 194 + py * 0.3, 74, 6);
  ellipse(scene, "#3b5645", sx + 31, 164 + py * 0.3, 24, 10);
  ellipse(scene, "#4c6e54", sx + 12, 178 + py * 0.3, 17, 7);
  ellipse(scene, "#2f4739", sx + 48, 178 + py * 0.3, 16, 8);

  // Shaded presenter figures
  for (const {draw: t} of tracks.values()) {
    const x = (t.x1 + t.x2) * width / 2;
    const y = t.y1 * height;
    const end = t.y2 * height;
    const h = end - y;
    const isPrimary = t.track_id === 7;

    // Grounded contact shadow & subtle reflection pool
    const sh = scene.createRadialGradient(x, end, 4, x, end, 52);
    sh.addColorStop(0, "rgba(0, 0, 0, 0.65)");
    sh.addColorStop(1, "rgba(0, 0, 0, 0)");
    ellipse(scene, sh, x, end + 1, 52, 10);

    // Legs with directional shading
    const legTop = y + h * 0.62;
    const legH = Math.max(20, end - legTop);
    const legGrad = scene.createLinearGradient(x - 20, legTop, x + 20, end);
    legGrad.addColorStop(0, "#1d2733");
    legGrad.addColorStop(1, "#0d1218");
    fill(scene, legGrad, x - 18, legTop, 15, legH);
    fill(scene, legGrad, x + 3, legTop, 15, legH);

    // Torso / shoulders anchored naturally below head
    const shoulderY = y + Math.min(62, h * 0.27);
    const torsoH = Math.max(40, legTop - shoulderY + 6);
    const torsoGrad = scene.createLinearGradient(x - 36, shoulderY, x + 36, legTop);
    if (isPrimary) {
      torsoGrad.addColorStop(0, "#758f5e");
      torsoGrad.addColorStop(0.55, "#425238");
      torsoGrad.addColorStop(1, "#1e261c");
    } else {
      torsoGrad.addColorStop(0, "#54728c");
      torsoGrad.addColorStop(0.55, "#2f4152");
      torsoGrad.addColorStop(1, "#172029");
    }
    ellipse(scene, torsoGrad, x, shoulderY + 24, 34, 28);
    fill(scene, torsoGrad, x - 28, shoulderY + 18, 56, Math.max(20, torsoH - 18));
    // Subtle shoulder rim highlight
    scene.strokeStyle = isPrimary ? "rgba(184, 242, 128, 0.48)" : "rgba(104, 220, 232, 0.42)";
    scene.lineWidth = 1.6;
    scene.beginPath();
    scene.ellipse(x, shoulderY + 24, 34, 28, 0, -Math.PI * 0.88, -Math.PI * 0.12);
    scene.stroke();

    // Neck connecting torso and head seamlessly
    const neckGrad = scene.createLinearGradient(x - 8, y + 40, x + 8, shoulderY + 12);
    neckGrad.addColorStop(0, "#b8937a");
    neckGrad.addColorStop(1, "#6f5342");
    fill(scene, neckGrad, x - 7, y + 40, 14, Math.max(10, shoulderY - (y + 34)));

    // Head with soft key light
    const headGrad = scene.createRadialGradient(x - 7, y + 23, 4, x, y + 30, 25);
    headGrad.addColorStop(0, "#d4ae94");
    headGrad.addColorStop(1, "#7c5f4c");
    ellipse(scene, headGrad, x, y + 29, 19, 23);
    ellipse(scene, "#26211e", x, y + 17, 20, 13);
    ellipse(scene, headGrad, x, y + 34, 16, 15);
    fill(scene, "rgba(25, 20, 18, 0.8)", x - 7, y + 31, 4, 2);
    fill(scene, "rgba(25, 20, 18, 0.8)", x + 3, y + 31, 4, 2);
  }

  // Optical lens vignette
  const vig = scene.createRadialGradient(320, 180, 170, 320, 180, 420);
  vig.addColorStop(0, "rgba(0,0,0,0)");
  vig.addColorStop(1, "rgba(0,0,0,0.48)");
  fill(scene, vig, 0, 0, width, height);
}

function eisCrop() {
  const eis = view.telemetry?.eis;
  const crop = eis?.enabled && eis.crop;
  return crop && crop.w > 0 && crop.h > 0 ? crop : null;
}

function gradeMock(iq) {
  const range = iq?.range_mode === "limited" ? "contrast(1.16)" : "";
  const filter = [range, profileStyle[iq?.profile]?.[1]].filter(Boolean).join(" ");
  if (!filter) return;
  scene.save();
  if (iq.split_preview) {
    scene.beginPath();
    scene.rect(rotate.checked ? 0 : width / 2, 0, width / 2, height);
    scene.clip();
  }
  scene.filter = filter;
  scene.drawImage(sceneCanvas, 0, 0, width, height);
  scene.restore();
}

function drawColorSplit(profile) {
  const center = width / 2;
  const label = profileStyle[profile]?.[0] ?? "STANDARD";
  const labels = rotate.checked ? [label, "RAW"] : ["RAW", label];
  hud.save();
  hud.strokeStyle = palette.ink;
  hud.lineWidth = 1;
  hud.beginPath();
  hud.moveTo(center, 0);
  hud.lineTo(center, height);
  hud.stroke();
  hud.font = "600 10px monospace";
  hud.textAlign = "center";
  labels.forEach((text, index) => {
    const x = center + (index === 0 ? -1 : 1) * 56;
    const labelWidth = hud.measureText(text).width + 14;
    fill(hud, "rgba(9, 12, 16, 0.88)", x - labelWidth / 2, 12, labelWidth, 19);
    hud.fillStyle = text === "RAW" ? palette.ink : palette.amber;
    hud.fillText(text, x, 25);
  });
  hud.restore();
}

function rawToDisplay(x, y) {
  const crop = eisCrop();
  const cx = crop ? (x - crop.x) / crop.w : x;
  const cy = crop ? (y - crop.y) / crop.h : y;
  return rotate.checked ? [1 - cx, 1 - cy] : [cx, cy];
}

function displayToRaw(x, y) {
  const cx = rotate.checked ? 1 - x : x;
  const cy = rotate.checked ? 1 - y : y;
  const crop = eisCrop();
  return crop ? [crop.x + cx * crop.w, crop.y + cy * crop.h] : [cx, cy];
}

function displayBox(t) {
  const [ax, ay] = rawToDisplay(t.x1, t.y1);
  const [bx, by] = rawToDisplay(t.x2, t.y2);
  return {x1: Math.min(ax, bx), y1: Math.min(ay, by), x2: Math.max(ax, bx), y2: Math.max(ay, by)};
}

function drawCornerBrackets(x, y, w, h, color, locked) {
  const len = Math.max(10, Math.min(22, Math.min(w, h) * 0.24));
  hud.save();
  hud.strokeStyle = color;
  hud.lineWidth = locked ? 2.4 : 1.5;
  hud.lineCap = "round";
  hud.lineJoin = "round";
  if (locked) {
    hud.shadowColor = color;
    hud.shadowBlur = 10;
  }
  hud.beginPath();
  // Top-left
  hud.moveTo(x, y + len); hud.lineTo(x, y); hud.lineTo(x + len, y);
  // Top-right
  hud.moveTo(x + w - len, y); hud.lineTo(x + w, y); hud.lineTo(x + w, y + len);
  // Bottom-left
  hud.moveTo(x, y + h - len); hud.lineTo(x, y + h); hud.lineTo(x + len, y + h);
  // Bottom-right
  hud.moveTo(x + w - len, y + h); hud.lineTo(x + w, y + h); hud.lineTo(x + w, y + h - len);
  hud.stroke();
  hud.restore();
}

function drawErrorVector(anchor, refX, refY) {
  const [nx, ny] = rawToDisplay(anchor[0], anchor[1]);
  const [x, y] = [nx * width, ny * height];
  const angle = Math.atan2(y - refY, x - refX);
  const dist = Math.hypot(x - refX, y - refY);
  hud.save();
  hud.strokeStyle = palette.mint;
  hud.shadowColor = palette.mint;
  hud.shadowBlur = 8;
  hud.lineWidth = 1.6;
  if (dist > 8) {
    hud.setLineDash([4, 3]);
    hud.beginPath();
    hud.moveTo(refX, refY);
    hud.lineTo(x, y);
    hud.stroke();
    hud.setLineDash([]);
    hud.beginPath();
    for (const side of [-1, 1]) {
      hud.moveTo(x, y);
      hud.lineTo(x - 8 * Math.cos(angle + side * 0.45), y - 8 * Math.sin(angle + side * 0.45));
    }
    hud.stroke();
  }
  hud.beginPath();
  hud.arc(x, y, 7, 0, Math.PI * 2);
  hud.stroke();
  hud.fillStyle = palette.mint;
  hud.beginPath();
  hud.arc(x, y, 2.5, 0, Math.PI * 2);
  hud.fill();
  hud.restore();
}

function drawFacePoints(points) {
  hud.save();
  hud.globalAlpha = 0.85;
  for (const [name, color] of [["left_eye", palette.cyan], ["right_eye", palette.cyan], ["nose", palette.amber]]) {
    const point = points[name];
    if (!point) continue;
    const [nx, ny] = rawToDisplay(point[0], point[1]);
    const x = nx * width;
    const y = ny * height;
    hud.fillStyle = color;
    hud.beginPath();
    hud.arc(x, y, 2.5, 0, Math.PI * 2);
    hud.fill();
  }
  hud.restore();
}

function drawFrame() {
  if (!$("live").hidden) {
    const data = view.telemetry;
    const live = view.live === "LIVE";
    const fresh = live && view.online && performance.now() - telemetryAt < 1200 && data?.camera.fresh;
    for (const {next, draw} of tracks.values()) {
      for (const key of ["x1", "x2", "y1", "y2"]) {
        draw[key] = view.mode === "mock" ? draw[key] + 0.28 * (next[key] - draw[key]) : next[key];
      }
      draw.score = next.score;
    }

    fitCanvas(sceneCanvas, scene, width, height);
    fitCanvas(hudCanvas, hud, width, height);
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
      gradeMock(data.iq);
    } else if (live && stream.hidden) {
      fill(scene, "#0b0f14", 0, 0, width, height);
      scene.fillStyle = palette.muted;
      scene.font = "500 13px monospace";
      scene.textAlign = "center";
      scene.fillText("WAITING FOR LIVE STREAM", width / 2, height / 2);
    }

    if (fresh) {
      const refX = data.framing.reference_x ?? 0.5;
      const refY = data.framing.reference_y ?? (view.mode === "x5" ? 0.65 : 0.35);
      const center = (rotate.checked ? 1 - refX : refX) * width;
      const line = (rotate.checked ? 1 - refY : refY) * height;

      if (guides.checked) {
        // Rule-of-thirds & 5% safe-area corner marks
        hud.save();
        hud.strokeStyle = "rgba(237, 241, 245, 0.11)";
        hud.lineWidth = 1;
        hud.beginPath();
        for (const fx of [1 / 3, 2 / 3]) {
          const gx = Math.round(width * fx) + 0.5;
          hud.moveTo(gx, 0); hud.lineTo(gx, height);
        }
        for (const fy of [1 / 3, 2 / 3]) {
          const gy = Math.round(height * fy) + 0.5;
          hud.moveTo(0, gy); hud.lineTo(width, gy);
        }
        hud.stroke();
        const sx = width * 0.05;
        const sy = height * 0.05;
        drawCornerBrackets(sx, sy, width - sx * 2, height - sy * 2, "rgba(237, 241, 245, 0.24)", false);
        hud.restore();

        // Calibrated eye-line reference
        hud.save();
        hud.strokeStyle = "rgba(237, 241, 245, 0.40)";
        hud.lineWidth = 1;
        hud.setLineDash([4, 5]);
        hud.beginPath();
        hud.moveTo(20, line);
        hud.lineTo(width - 20, line);
        hud.stroke();
        hud.setLineDash([]);
        // Center optical target reticle
        hud.strokeStyle = "rgba(184, 242, 128, 0.85)";
        hud.lineWidth = 1.4;
        hud.beginPath();
        hud.arc(center, line, 10, 0, Math.PI * 2);
        hud.moveTo(center - 16, line); hud.lineTo(center - 6, line);
        hud.moveTo(center + 6, line); hud.lineTo(center + 16, line);
        hud.moveTo(center, line - 16); hud.lineTo(center, line - 6);
        hud.moveTo(center, line + 6); hud.lineTo(center, line + 16);
        hud.stroke();
        hud.font = "500 9.5px monospace";
        hud.fillStyle = "rgba(237, 241, 245, 0.72)";
        hud.textAlign = "left";
        hud.fillText(`EYE LINE ${(line / height).toFixed(2)}`, 22, line - 7);
        hud.restore();
      }

      for (const {draw} of tracks.values()) {
        const t = displayBox(draw);
        const x = t.x1 * width;
        const y = t.y1 * height;
        const bw = (t.x2 - t.x1) * width;
        const bh = (t.y2 - t.y1) * height;
        const locked = data.subject_id === draw.track_id;
        const color = locked ? palette.mint : palette.cyan;

        hud.fillStyle = locked ? "rgba(184, 242, 128, 0.055)" : "rgba(104, 220, 232, 0.035)";
        hud.fillRect(x, y, bw, bh);
        drawCornerBrackets(x, y, bw, bh, color, locked);

        const label = locked ? `LOCKED #${draw.track_id} · ${Math.round(draw.score * 100)}%` :
          `#${draw.track_id} · ${Math.round(draw.score * 100)}%`;
        hud.font = "600 10px monospace";
        const tw = hud.measureText(label).width + 12;
        const ty = Math.max(0, y - 20);
        hud.fillStyle = locked ? "rgba(18, 29, 14, 0.86)" : "rgba(9, 12, 16, 0.78)";
        hud.fillRect(x, ty, tw, 17);
        hud.strokeStyle = locked ? "rgba(184, 242, 128, 0.52)" : "rgba(104, 220, 232, 0.38)";
        hud.lineWidth = 1;
        hud.strokeRect(x + 0.5, ty + 0.5, tw - 1, 16);
        hud.fillStyle = color;
        hud.textAlign = "left";
        hud.fillText(label, x + 6, ty + 12);
      }

      if (data.framing.anchor) drawErrorVector(data.framing.anchor, center, line);
      if (data.framing.face_points) drawFacePoints(data.framing.face_points);
      if (data.iq?.split_preview && (view.mode === "mock" || !stream.hidden)) {
        drawColorSplit(data.iq.profile);
      }
    }

    if (dialDirty) {
      drawGimbalDial(data?.gimbal, live && view.online);
      dialDirty = false;
    }
  }
  requestAnimationFrame(drawFrame);
}
window.addEventListener("resize", () => { dialDirty = true; });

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

function discardPreset() {
  if (!preset) return;
  clearInterval(preset.timer);
  preset = null;
}

async function presetHeartbeat(command) {
  if (preset !== command || command.busy) return;
  command.busy = true;
  try {
    const fields = command.accepted ? {} : command.fields;
    const result = await post("gimbal/preset", {...fields, enable: true, epoch: command.epoch, sequence: ++sequence},
      {signal: AbortSignal.timeout(300)});
    if (preset !== command) return;
    command.failures = 0;
    command.accepted = result.gimbal_state === "PRESET";
    syncGimbalAction(result);
  } catch (error) {
    if (preset === command && ((error && typeof error.status === "number") || ++command.failures >= 3)) {
      notice(error.message, true);
      void revoke("disarm", true);
    }
  } finally {
    command.busy = false;
  }
}

function startPreset(button) {
  if (button.disabled || view.state !== "ARMED") return;
  const action = button.dataset.shootingPreset;
  const fields = action === "panorama" ? {action, shots: Number(button.dataset.shots)} : {action};
  const command = {fields, epoch: view.epoch, busy: false, accepted: false, failures: 0, timer: null};
  preset = command;
  syncGimbal(view.state, view.epoch);
  command.timer = setInterval(() => void presetHeartbeat(command), 100);
  void presetHeartbeat(command);
}

async function stopPreset() {
  if (presetStop.disabled) return;
  const epoch = view.epoch;
  discardPreset();
  revoking = true;
  syncGimbal("OBSERVE", epoch, false);
  try {
    const result = await post("gimbal/preset", {enable: false, epoch, sequence: ++sequence},
      {keepalive: true, signal: AbortSignal.timeout(450)});
    syncGimbalAction(result, false);
  } catch (error) {
    revoking = false;
    void revoke("disarm", true);
    notice(error.message, true);
  } finally {
    revoking = false;
  }
}

async function followHeartbeat(command) {
  if (follow !== command || command.busy) return;
  command.busy = true;
  try {
    const result = await post("gimbal/follow", {enable: true, epoch: command.epoch, sequence: ++sequence},
      {signal: AbortSignal.timeout(300)});
    if (follow !== command) return;
    command.failures = 0;
    command.accepted = result.gimbal_state === "FOLLOW";
    syncGimbalAction(result);
  } catch (error) {
    if (follow === command && ((error && typeof error.status === "number") || ++command.failures >= 3)) {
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
      syncGimbalAction(result, false);
    } catch (error) {
      revoking = false;
      void revoke("disarm", true);
      notice(error.message, true);
    } finally {
      revoking = false;
    }
  } else if (!$("follow").disabled) {
    discardMotion();
    const command = {epoch: view.epoch, busy: false, accepted: false, failures: 0, timer: null};
    follow = command;
    syncGimbal(view.state, view.epoch);
    command.timer = setInterval(() => void followHeartbeat(command), 100);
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
    if (motion === command) syncGimbalAction(result);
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
  if (motion || follow || preset || button.disabled || view.state !== "ARMED") return;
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
  discardPreset();
  if (revoking && action === "disarm") return;
  revoking = true;
  const stamp = view.epoch;
  syncGimbal("OBSERVE", stamp, false);
  try {
    const result = await post(`gimbal/${action}`, {}, {keepalive: true, signal: AbortSignal.timeout(900)});
    syncGimbalAction(result, false);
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
    discardPreset();
    closeStream();
  }
  syncLive(view.live);
  syncGimbal(view.state, view.epoch, false);
  try {
    const result = await post(stopping ? "live/stop" : "live/start");
    syncGimbalAction(result, false);
    syncLive(result.live_state);
    const startedSeq = gimbalSeq;
    const data = await (await request("/api/telemetry")).json();
    showTelemetry(data, startedSeq);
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
presetButtons.forEach(button => button.addEventListener("click", () => startPreset(button)));
presetStop.addEventListener("click", () => void stopPreset());

for (const [input, path, key] of [[framingPreset, "framing/preset", "preset"],
  [autoLock, "subject/auto_lock", "enable"], [followProfile, "gimbal/profile", "profile"]]) {
  input.addEventListener("change", async () => {
    const value = input === autoLock ? input.checked : input.value;
    input.disabled = true;
    let failed = false;
    try {
      const payload = input === autoLock ? {[key]: value} : {[key]: value, epoch: view.epoch};
      await post(path, payload);
    } catch (error) {
      failed = true;
      notice(error.message, true);
    } finally {
      input.disabled = false;
      if (failed && view.telemetry) syncFramingControls(view.telemetry);
    }
  });
}

for (const [input, path, enabled] of mediaOptions) {
  input.addEventListener("change", async () => {
    pendingMediaOptions.add(input);
    input.disabled = true;
    try {
      await post(path, {enable: input.checked}, {signal: AbortSignal.timeout(900)});
    } catch (error) {
      if (view.telemetry) input.checked = enabled(view.telemetry) === true;
      notice(error.message, true);
    } finally {
      pendingMediaOptions.delete(input);
      syncLive(view.live);
    }
  });
}

for (const [input, path, field, setting, fallback] of ispOptions) {
  input.addEventListener("change", async () => {
    pendingMediaOptions.add(input);
    input.disabled = true;
    try {
      const value = input.type === "checkbox" ? input.checked : input.value;
      await post(path, {[field]: value}, {signal: AbortSignal.timeout(900)});
    } catch (error) {
      writeIspControl(input, view.telemetry?.iq?.[setting] ?? fallback);
      notice(error.message, true);
    } finally {
      pendingMediaOptions.delete(input);
      syncLive(view.live);
    }
  });
  if (input.type === "checkbox") {
    input.addEventListener("keydown", event => {
      if (event.code === "Enter" && !event.repeat) {
        event.preventDefault();
        input.click();
      }
    });
  }
}

async function controlHwIsp(action, body) {
  hwIspPending = true;
  syncHwIsp();
  let status;
  try {
    status = await post(`isp/hw/${action}`, body, {signal: AbortSignal.timeout(2500)});
  } catch (error) {
    notice(error.message, true);
  } finally {
    hwIspPending = false;
    syncHwIsp(status);
  }
}
hwIspEnable.addEventListener("change", () => void controlHwIsp("enable", {enable: hwIspEnable.checked}));
hwIspReset.addEventListener("click", () => void controlHwIsp("reset", {}));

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
  if ($("arm-dialog").returnValue !== "confirm") return;
  if ($("arm").disabled || epoch !== view.epoch) {
    if (!document.hidden) notice("遥测状态已变化，请重新点击解锁台架。", true);
    return;
  }
  if (document.hidden) return;
  const seq = ++armSeq;
  armPending = true;
  try {
    const result = await post("gimbal/arm", {confirm: true, epoch});
    if (seq !== armSeq || document.hidden) {
      void revoke("disarm", true);
      return;
    }
    syncGimbalAction(result);
    notice("已解锁台架点动。");
  } catch (error) {
    if (seq === armSeq) notice(error.message, true);
  } finally {
    if (seq === armSeq) armPending = false;
  }
});
$("recenter").addEventListener("click", async () => {
  discardMotion();
  try {
    const result = await post("gimbal/recenter", {epoch: view.epoch});
    syncGimbalAction(result);
  } catch (error) { notice(error.message, true); }
});
$("estop").addEventListener("click", () => void revoke("estop"));
const arrowButtons = {ArrowUp: "up", ArrowDown: "down", ArrowLeft: "left", ArrowRight: "right"};
document.addEventListener("keydown", event => {
  if (event.code === "Escape" || (event.code === "Space" && !(view.state === "OBSERVE" && !armPending && event.target === guides))) {
    event.preventDefault();
    if (event.repeat) return;
    ++armSeq;
    armPending = false;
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
  ++armSeq;
  const wasArming = armPending;
  armPending = false;
  if ($("arm-dialog").open) $("arm-dialog").close("cancel");
  if (wasArming || view.state !== "OBSERVE" || motion || follow || preset) void revoke("disarm", true);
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
  const [srcX, srcY] = displayToRaw(x, y);
  if (![...tracks.values()].some(({draw}) => {
    return draw.x1 <= srcX && srcX < draw.x2 && draw.y1 <= srcY && srcY < draw.y2;
  })) return;
  void selectSubject({x: srcX, y: srcY});
});
$("subject-track").addEventListener("change", event => {
  if (event.target.value) void selectSubject({track_id: Number(event.target.value)});
});
$("cancel").addEventListener("click", async () => {
  discardMotion();
  discardFollow();
  discardPreset();
  try {
    const data = await post("subject/cancel");
    syncGimbalAction(data);
    notice("已取消主角跟踪。");
  } catch (error) {
    void revoke("disarm", true);
    notice(error.message, true);
  }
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

function chart(title, unit, values, data, start, low, high, gradId) {
  const figure = node("figure", "", "panel chart");
  const first = values[0];
  const last = values[values.length - 1];
  const maxVal = Math.max(...values);
  const digits = unit === "°C" ? 1 : 0;
  const summary = first === last ? `${last.toFixed(digits)} ${unit}` :
    `${first.toFixed(digits)} → ${last.toFixed(digits)} ${unit}`;
  const caption = node("figcaption");
  caption.append(node("span", title), node("span", summary, "chart-summary"));

  const svg = svgNode("svg", {viewBox: "0 0 360 156", role: "img", "aria-label": `${title} (${unit})`});
  const defs = svgNode("defs", {});
  const grad = svgNode("linearGradient", {id: gradId, x1: "0", y1: "0", x2: "0", y2: "1"});
  grad.append(
    svgNode("stop", {offset: "0%", "stop-color": "#b8f280", "stop-opacity": "0.28"}),
    svgNode("stop", {offset: "100%", "stop-color": "#b8f280", "stop-opacity": "0.02"}),
  );
  defs.append(grad);
  svg.append(defs);

  const left = 52;
  const right = 342;
  const top = 18;
  const bottom = 118;
  const spanX = right - left;
  const spanY = bottom - top;

  for (const [value, y] of [[high, top], [(low + high) / 2, top + spanY / 2], [low, bottom]]) {
    svg.append(svgNode("line", {x1: left, x2: right, y1: y, y2: y, class: "grid"}));
    svg.append(svgNode("text", {x: left - 7, y: y + 4, "text-anchor": "end"}, String(value)));
  }
  for (const [x, text] of [[left, "0 min"], [left + spanX / 2, "15 min"], [right, "30 min"]]) {
    svg.append(svgNode("text", {x, y: 142, "text-anchor": "middle"}, text));
  }

  const coords = values.map((value, i) => {
    const seconds = i === values.length - 1 ? data.last_s : start + i * data.step_s;
    return [left + seconds / 1800 * spanX, bottom - (value - low) / (high - low) * spanY, value];
  });
  const linePts = coords.map(([x, y]) => `${x.toFixed(1)},${y.toFixed(1)}`).join(" ");
  const areaPts = `${coords[0][0].toFixed(1)},${bottom} ${linePts} ${coords[coords.length - 1][0].toFixed(1)},${bottom}`;

  svg.append(svgNode("polygon", {points: areaPts, fill: `url(#${gradId})`}));
  svg.append(svgNode("polyline", {points: linePts, class: "trace"}));

  const peakCoord = coords.find(([, , v]) => v === maxVal);
  for (const [x, y] of [coords[0], coords[coords.length - 1]]) {
    svg.append(svgNode("circle", {cx: x.toFixed(1), cy: y.toFixed(1), r: "3.2", class: "dot"}));
  }
  if (peakCoord && maxVal !== first && maxVal !== last) {
    svg.append(svgNode("circle", {cx: peakCoord[0].toFixed(1), cy: peakCoord[1].toFixed(1), r: "3.5", class: "dot-peak"}));
  }
  figure.append(caption, svg);
  return figure;
}

const badgeMeta = {
  hardware: ["实机", "badge badge-hw"],
  offline: ["离线/仿真", "badge badge-off"],
  pending: ["待补/边界", "badge badge-pend"],
};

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
    $("charts").replaceChildren(
      chart("SoC 温度", "°C", soak.temp_c, soak, 0, 55, 85, "soak-grad-temp"),
      chart("进程 RSS", "KiB", soak.rss_kib, soak, soak.steady_start_s, 29000, 34000, "soak-grad-rss"),
      chart("文件描述符", "FD", soak.fd, soak, soak.steady_start_s, 100, 110, "soak-grad-fd"),
    );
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
        const resultCell = node("td");
        const badges = node("span", "", "status-badges");
        for (const key of entry.filters) {
          const meta = badgeMeta[key];
          if (meta) badges.append(node("span", meta[0], meta[1]));
        }
        resultCell.append(badges, document.createTextNode(entry.result));
        row.append(id, node("td", entry.title), node("td", entry.evidence), resultCell);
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
