// Arm console page. The server checks every command; this page only proposes targets.
import { unchanged } from "./target-confirm.mjs";
import { ArmViewer } from "./viewer.js";
import { CompletionSound } from "./completion-sound.mjs";
import { controlHoldersText } from "../control-holders.js";
import { VacuumControls } from "./vacuum-controls.mjs";
import { BatteryKeys } from "./battery-keys.mjs";
import { VacuumPressure } from "./vacuum-pressure.mjs";
import { VacuumSpeedControls } from "./vacuum-speed-controls.mjs";
import { headControls } from "../head/app.js";
import {ControllerMode} from './controller-mode.mjs';
import {operationHistory} from '../operation-history.mjs';
import {waitingRequest, takeRequest, disconnectRequests, waitingText} from '../pending-request.mjs';

const $ = (id) => document.getElementById(id);
operationHistory(document.getElementById('joint-side'));
const DEG = 180 / Math.PI;
const unitFor = (joint) => joint.kind === "prismatic"
  ? { scale: 1000, unit: "mm", step: "1" }
  : { scale: DEG, unit: "°", step: "0.1" };

function targetDiffers(joint, target, current) {
  const delta = Math.abs(target - current);
  if (joint.kind !== "prismatic") return delta * DEG > 0.05;
  return delta > state.info.prismatic_hold_m + Number.EPSILON * Math.max(Math.abs(target), Math.abs(current));
}

const state = {
  info: null,
  status: null,
  gear: null,
  target: {}, // SI: rad for revolute joints, m for prismatic joints
  edited: false, // true once the operator moved a slider since the last sync
  editedLinear: new Set(), // lift axes the operator set; the others follow the measured position
  pending: null, // reviewed joint target and gear
};
let viewer = null;
let socket = null;
let reconnectTimer = null;
let infoRequest = 0;
let nextRequest = 1;
const pending = new Map(); // request id -> {resolve, reject}
let loadedModelKey = null;
const completionAudio = new Audio('/static/arm/action-complete.mp3');
completionAudio.preload = 'auto';
const completionSound = new CompletionSound(completionAudio, (message) => toast(message, true));
const vacuumSpeed = new VacuumSpeedControls($("vacuum-panel"), body => post("/api/vacuum_speed", body));
const vacuumControls = new VacuumControls($("vacuum-panel"), body => post("/api/vacuum", body), vacuumSpeed);
const vacuumPressure = new VacuumPressure($("vacuum-pressure"));
const batteryKeys = new BatteryKeys($("battery-key-panel"), (body) => post("/api/battery_key", body));
const head = headControls(
  $("head-controls"),
  () => { $("login").hidden = false; },
  (positions) => viewer?.setMeasured(positions),
);
const controllerMode = new ControllerMode($('controller-mode'), body => post('/api/set_control_mode', body));
document.addEventListener('click', () => completionSound.unlock(), { capture: true });
document.addEventListener('keydown', () => completionSound.unlock(), { capture: true });

// Commands go over the page WebSocket as {type, id, ...}; the server answers {type: "result", id}.
function post(path, body = {}) {
  return new Promise((resolve, reject) => {
    if (!socket || socket.readyState !== WebSocket.OPEN) {
      reject(new Error("网页未连接"));
      return;
    }
    const id = nextRequest++;
    waitingRequest(pending, id, resolve, reject, updateButtons);
    socket.send(JSON.stringify({ type: path.replace("/api/", ""), id, ...body }));
  });
}

function settle(result) {
  const request = takeRequest(pending, result.id);
  if (!request) return;
  updateButtons();
  if (result.ok) request.resolve(result);
  else request.reject(new Error(result.message || result.error || "操作失败"));
}

async function login(token) {
  const response = await fetch("/api/login", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ token }),
  });
  const document = await response.json().catch(() => ({}));
  if (!response.ok) throw new Error(document.message || `HTTP ${response.status}`);
}

function toast(message, bad = false) {
  const element = $("toast");
  element.textContent = message;
  element.className = bad ? "toast bad" : "toast";
  element.hidden = false;
  clearTimeout(toast.timer);
  toast.timer = setTimeout(() => { element.hidden = true; }, bad ? 6000 : 2500);
}

async function guarded(action) {
  try {
    return await action();
  } catch (error) {
    toast(error.message, true);
    return null;
  }
}

// ------------------------------------------------------------------ login
$("login-form").addEventListener("submit", async (event) => {
  event.preventDefault();
  const button = event.currentTarget.querySelector('button');
  if (button.disabled) return;
  button.disabled = true;
  infoRequest++; // Ignore an unauthorized GET sent before this login.
  $("login-error").textContent = "";
  try {
    await login($("token").value.trim());
    $("token").value = "";
    $("login").hidden = true;
    clearTimeout(reconnectTimer);
    const previous = socket;
    socket = null;
    if (previous && previous.readyState < WebSocket.CLOSING) previous.close();
    disconnected();
    head.connect({replace: true});
    await start();
  } catch (error) {
    $("login").hidden = false;
    $("login-error").textContent = error.message;
  } finally {
    button.disabled = false;
  }
});

function disconnected() {
  disconnectRequests(pending);
  state.pending = null;
  state.editedLinear.clear();
  if ($("confirm").open) $("confirm").close("cancel");
  state.status = null;
  controllerMode.update(null);
  completionSound.reset();
  vacuumControls.setAccess(null);
  batteryKeys.setAccess(null);
  vacuumPressure.disconnect();
  setChip("conn-chip", "连接中断", "bad");
  $("enable-chip").textContent = "未连接";
  document.body.dataset.state = "down";
  updateButtons();
}

function openSocket() {
  if (socket && socket.readyState < WebSocket.CLOSING) return;
  clearTimeout(reconnectTimer);
  const current = socket = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws/arm`);
  current.onmessage = (event) => {
    if (current !== socket) return;
    const data = JSON.parse(event.data);
    if (data.type === "status") {
      $("login").hidden = true;
      onStatus(data);
    } else if (data.type === "result") settle(data);
  };
  current.onclose = (event) => {
    if (current !== socket) return;
    disconnected();
    // 4401: no valid session cookie; the login form exchanges the token for one.
    if (event.code === 4401) $("login").hidden = false;
    else reconnectTimer = setTimeout(openSocket, 1000);
  };
}

async function start() {
  if (location.hash === "#head-controls") $("head-controls").open = true;
  head.connect();
  vacuumControls.start();
  batteryKeys.start();
  viewer = viewer || new ArmViewer($("viewer"));
  openSocket();
  await loadInfo();
}

async function loadInfo() {
  const request = ++infoRequest;
  let response;
  try { response = await fetch("/api/arm/info"); }
  catch {
    if (request === infoRequest) {
      $("model-msg").hidden = false;
      $("model-msg").textContent = '模型信息连接中断，正在重新连接';
      setTimeout(loadInfo, 2000);
    }
    return false;
  }
  if (request !== infoRequest) return false;
  if (response.status === 401) { $("login").hidden = false; return false; }
  const info = await response.json();
  if (request !== infoRequest) return false;
  if (response.ok) {
    $("login").hidden = true;
    head.connect();
    openSocket(); // Authentication and live status do not wait for mesh loading.
  }
  if (!response.ok || !info.urdf) {
    $("model-msg").hidden = false;
    $("model-msg").textContent = info.message || '等待控制模型与关节配置';
    setTimeout(loadInfo, 2000);
    return true;
  }
  state.info = info;
  if (!info.gears.some(gear => gear.name === state.gear)) state.gear = info.gears[0].name;
  buildGears();
  buildJoints();
  updateButtons();
  const modelKey = info.urdf + JSON.stringify(info.arm_links || []);
  if (modelKey !== loadedModelKey) {
    $("model-msg").textContent = "正在加载整车模型…";
    $("model-msg").hidden = false;
    try { await viewer.load(info.urdf, info.arm_links || [], (loaded, total) => {
      $("model-msg").textContent = `整机网格 ${loaded} / ${total}`;
    }); }
    catch (error) {
      $("model-msg").textContent = "三维模型加载失败，关节数值仍可使用";
      console.error("Robot display failed", error);
      return true;
    }
    loadedModelKey = modelKey;
    renderTargets();
  }
  $("model-msg").textContent = "模型已加载，等待关节数据";
  $("model-msg").hidden = info.joints.length > 0;
  if (!info.joints.length) setTimeout(loadInfo, 2000);
  return true;
}

// ------------------------------------------------------------------ controls
function buildGears() {
  $("gears").replaceChildren(...state.info.gears.map(gear => {
    const label = document.createElement("label");
    const radio = document.createElement("input");
    radio.type = "radio";
    radio.name = "arm-gear";
    radio.value = gear.name;
    radio.checked = state.gear === gear.name;
    radio.addEventListener("change", () => {
      state.gear = gear.name;
      renderTargets();
      updateButtons();
    });
    label.append(radio, gear.label);
    return label;
  }));
}

function buildJoints() {
  const container = $("joints");
  container.replaceChildren(...state.info.joints.map((joint) => {
    const units = unitFor(joint);
    const row = document.createElement("div");
    row.className = "joint";
    row.dataset.joint = joint.name;
    row.dataset.kind = joint.kind;
    const label = document.createElement("label");
    label.textContent = joint.name.replace(/^left_joint/, "J");
    label.title = joint.name;
    label.id = `label-${joint.name}`;
    label.textContent += ` (${units.unit})`;
    const range = document.createElement("input");
    range.type = "range";
    range.min = (joint.lower * units.scale).toFixed(1);
    range.max = (joint.upper * units.scale).toFixed(1);
    range.step = units.step;
    range.setAttribute("aria-labelledby", label.id);
    const number = document.createElement("input");
    number.type = "number";
    number.step = joint.kind === "prismatic" ? "0.1" : units.step;
    number.id = `target-${joint.name}`;
    label.htmlFor = number.id;
    number.min = range.min;
    number.max = range.max;
    const meta = document.createElement("div");
    meta.className = "meta";
    meta.innerHTML = `<span class="measured">实测 --</span><span class="linear-limit" hidden></span><span>${range.min} ${units.unit} ~ ${range.max} ${units.unit}</span>`;
    const set = (displayValue) => {
      const clamped = Math.min(Math.max(displayValue, joint.lower * units.scale), joint.upper * units.scale);
      state.target[joint.name] = clamped / units.scale;
      if (joint.kind === "prismatic") state.editedLinear.add(joint.name);
      state.edited = true;
      renderTargets();
    };
    range.addEventListener("input", () => set(Number(range.value)));
    number.addEventListener("change", () => {
      if (number.value.trim() && Number.isFinite(number.valueAsNumber)) set(number.valueAsNumber);
    });
    row.append(label, range, number, meta);
    return row;
  }));
}

function measured() {
  return state.status ? state.status.positions : {};
}

function syncTargets() {
  const positions = measured();
  for (const joint of state.info.joints) {
    const value = positions[joint.name];
    if (Number.isFinite(value)) {
      state.target[joint.name] = Math.min(Math.max(value, joint.lower), joint.upper);
    }
  }
  state.editedLinear.clear();
  state.edited = false;
  renderTargets();
}

// A lift the operator did not touch must not be sent back to an old slider value.
function followLift() {
  const positions = measured();
  for (const joint of state.info.joints) {
    const value = positions[joint.name];
    if (joint.kind !== "prismatic" || state.editedLinear.has(joint.name) || !Number.isFinite(value)) continue;
    if (targetDiffers(joint, state.target[joint.name], value)) {
      state.target[joint.name] = Math.min(Math.max(value, joint.lower), joint.upper);
    }
  }
}

function targetComplete() {
  return state.info.joints.every((joint) => Number.isFinite(state.target[joint.name]));
}

function renderTargets() {
  const positions = measured();
  const moving = state.status && state.status.moving;
  const ghostTarget = moving ? moving.target : state.target;
  let differs = false;
  for (const row of $("joints").children) {
    const name = row.dataset.joint;
    const joint = state.info.joints.find(item => item.name === name);
    const units = unitFor(joint);
    const [, range, number] = row.children;
    const value = ghostTarget[name] * units.scale;
    if (Number.isFinite(value)) {
      if (document.activeElement !== number) number.value = value.toFixed(1);
      range.value = value.toFixed(1);
    }
    const current = positions[name] * units.scale;
    row.querySelector(".measured").textContent =
      Number.isFinite(current) ? `实测 ${current.toFixed(2)} ${units.unit}` : "实测 --";
    const changed = targetDiffers(joint, ghostTarget[name], positions[name]);
    row.classList.toggle("changed", changed);
    differs ||= changed;
  }
  if (viewer) viewer.setGhost(ghostTarget, Boolean(moving) || differs);
}

$("sync-btn").addEventListener("click", syncTargets);

// ------------------------------------------------------------------ motion
function currentTarget(request) {
  return !$("send-btn").disabled && unchanged(request, state);
}

async function openConfirm() {
  if (!targetComplete() || state.pending) return;
  const request = { target: { ...state.target }, gear: state.gear };
  const preview = await guarded(() => post("/api/preview", request));
  if (!preview) return;
  if (!currentTarget(request)) return toast("目标或控制状态已变化，请重新预览", true);
  if (!preview.target_review_id) return toast("未收到目标预览凭据，请刷新页面后重新预览", true);
  const gear = state.info.gears.find((item) => item.name === request.gear);
  state.pending = { ...request, target_review_id: preview.target_review_id };
  $("confirm").returnValue = "cancel";
  const moves = state.info.joints.filter(joint => joint.kind === "prismatic" &&
    !Number.isFinite(preview.held_joints?.[joint.name])).map(joint => joint.name);
  const liftLimit = moves.length ? ` · 升降${linearLimit(gear, moves[0])}` : "";
  $("confirm-body").textContent =
    `${gear.label}${liftLimit} · 预计 ${preview.duration_s.toFixed(1)} s · 最大关节变化 ` +
    `${preview.max_delta_deg.toFixed(1)}°` +
    (state.info.joints.some((joint) => joint.kind === "prismatic")
      ? ` / ${preview.max_delta_mm.toFixed(1)} mm` : "") +
    "（S 型曲线，各轴同时到达）";
  const positions = measured();
  const rows = state.info.joints.map((joint) => {
    const units = unitFor(joint);
    const held = preview.held_joints?.[joint.name];
    if (Number.isFinite(held)) {
      return `<tr><td>${joint.name}</td><td>${(held * units.scale).toFixed(1)} ${units.unit}</td>` +
        `<td></td><td>保持当前位置</td><td>0.0 ${units.unit}</td></tr>`;
    }
    const from = positions[joint.name] * units.scale;
    const to = request.target[joint.name] * units.scale;
    return `<tr><td>${joint.name}</td><td>${from.toFixed(1)} ${units.unit}</td><td>→</td>` +
      `<td>${to.toFixed(1)} ${units.unit}</td><td>${(to - from >= 0 ? "+" : "") + (to - from).toFixed(1)} ${units.unit}</td></tr>`;
  });
  $("confirm-table").innerHTML = rows.join("");
  $("confirm").showModal();
}

$("confirm").addEventListener("close", async () => {
  const pending = state.pending;
  state.pending = null;
  if ($("confirm").returnValue !== "ok" || !pending) return;
  if (!currentTarget(pending)) return toast("目标或控制状态已变化，请重新预览", true);
  await guarded(() => post("/api/execute", pending));
});

$("send-btn").addEventListener("click", openConfirm);
$("stop-btn").addEventListener("click", () => guarded(() => post("/api/stop")));

// ------------------------------------------------------------------ lease / enable
$("lease-btn").addEventListener("click", () => {
  const mine = state.status && state.status.lease === "you";
  guarded(() => post(mine ? "/api/release" : "/api/acquire"));
});

$("enable-btn").addEventListener("click", async () => {
  const scope = state.status?.scope || '运行栈未声明';
  const joints = state.info?.joints.map(joint => joint.name).join('、') || '等待模型';
  if (!confirm(`确认使能运行栈作用域「${scope}」？\n当前页面控制轴：${joints}\n统一使能服务的影响范围由运行栈配置决定。`)) return;
  const result = await guarded(() => post("/api/enable", { enabled: true }));
  if (result) toast("使能完成");
});
$("disable-btn").addEventListener("click", async () => {
  const result = await guarded(() => post("/api/enable", { enabled: false }));
  if (result) toast("已失能");
});
$("reset-btn").addEventListener("click", async () => {
  if (!confirm("确认故障复位？\n只清除驱动故障并回到“禁止合闸”，不会使能，也不会运动。\n请先确认故障原因（急停、掉线、碰撞等）已经排除。")) return;
  const result = await guarded(() => post("/api/reset_fault"));
  if (result) toast("故障已复位，可以重新使能");
});

// ------------------------------------------------------------------ status
function setChip(id, text, kind = "") {
  const chip = $(id);
  chip.textContent = text;
  chip.className = `tag ${kind}`.trim();
}

function onStatus(status) {
  controllerMode.update(status);
  vacuumPressure.update(status.vacuum_pressure);
  vacuumControls.setAccess(status);
  batteryKeys.setAccess(status);
  completionSound.update(status);
  const wasMoving = Boolean(state.status && state.status.moving);
  if (wasMoving || (state.status?.lease === 'you' && status.lease !== 'you')) state.editedLinear.clear();
  state.status = status;
  // After a move (or stop) the sliders follow the measured pose again.
  if (state.info && (!state.edited || wasMoving) && !status.moving) syncTargets();
  if (state.info && !status.moving && !state.pending) followLift();
  setChip("conn-chip", status.feedback_fresh ? "反馈正常" : "反馈超时", status.feedback_fresh ? "ok" : "bad");
  const enable = status.enable;
  const enableText = { ENABLED: "已使能", IDLE: "未使能", DISCONNECTED: "使能管理未连接" }[enable.state]
    || (enable.state === "FAILED" ? `故障（${enable.stage}）` : `${enable.state} ${enable.stage}`);
  // The header pill carries the arm enable state; the note next to it the active controller.
  $("enable-chip").textContent = enable.busy ? "使能切换中…" : enableText;
  document.body.dataset.state = enable.busy ? "warn" : enable.state === "ENABLED" ? "ok"
    : enable.state === "IDLE" ? "idle" : enable.state === "FAILED" ? "fault" : "warn";
  const mode = status.control_mode;
  const modeName = mode?.current === "rolling" ? "Rolling" : "JTC";
  $("ctrl-chip").textContent = (mode?.switching ? `切换至 ${mode.target === "rolling" ? "Rolling" : "JTC"}…`
    : mode && mode.current !== "unknown" ? `${modeName} 激活`
    : `${status.controller.name || "控制器"} ${status.controller.active ? "激活" : "未激活"}`);
  $("mock-chip").hidden = status.mock !== true;
  const holderText = controlHoldersText(status.control_holders);
  if ($("control-holders").textContent !== holderText) $("control-holders").textContent = holderText;
  const lease = { you: "释放控制权", other: "他人控制中", none: "获取控制权" }[status.lease];
  $("lease-btn").textContent = lease;
  $("lease-btn").className = status.lease === "you" ? "held" : status.lease === "other" ? "other" : "";
  if (viewer) viewer.setMeasured(status.positions);
  if (state.info) renderTargets();
  renderProgress(status.moving);
  const readiness = [status.lease === 'you' ? '持有控制权' : status.lease === 'other' ? '其他终端持有控制权' : '未获取控制权',
    status.feedback_fresh ? '反馈有效' : '反馈过期', status.not_ready_reason].filter(Boolean);
  $("ready-msg").textContent = readiness.join(' · ');
  $("result-msg").textContent = status.last_result;
  updateButtons();
}

function renderProgress(moving) {
  const element = $("progress");
  element.hidden = !moving;
  if (!moving) return;
  const fraction = moving.duration_s > 0 ? Math.min(moving.elapsed_s / moving.duration_s, 1) : 1;
  element.querySelector("i").style.width = `${(fraction * 100).toFixed(1)}%`;
  const what = moving.kind === "stop" ? "正在停止" : "运动中";
  element.querySelector("span").textContent =
    `${what} ${moving.elapsed_s.toFixed(1)} / ${moving.duration_s.toFixed(1)} s`;
}

function linearLimit(gear, name) {
  const joint = state.info.joints.find(item => item.name === name);
  const speed = Math.min(joint.model_velocity, gear.velocity_m_s);
  return `限速 ${(speed * 1000).toFixed(1)} mm/s`;
}

function updateButtons() {
  const status = state.status;
  const mine = status && status.lease === "you";
  const moving = Boolean(status && (status.moving || status.control_mode?.switching));
  const busy = status && status.enable.busy;
  const ready = status && status.motion_ready && mine && !moving && !pending.size;
  $("send-btn").disabled = !ready || !state.info;
  if ($("confirm").open && $("send-btn").disabled) $("confirm").close("cancel");
  $("stop-btn").disabled = !moving;
  $("sync-btn").disabled = moving;
  $("enable-btn").disabled = !mine || moving || busy || (status && status.enable.state === "ENABLED");
  $("disable-btn").disabled = !mine || moving || busy || (status && status.enable.state !== "ENABLED");
  // Only offered when enable_manager reports FAILED; enable_manager still decides.
  $("reset-btn").disabled = !mine || moving || busy || !(status && status.enable.state === "FAILED");
  $("reset-btn").hidden = !(status && status.enable.state === "FAILED");
  for (const input of $("gears").querySelectorAll("input")) input.disabled = moving;
  const gear = state.info?.gears.find(item => item.name === state.gear);
  for (const row of $("joints").children) {
    const linear = row.dataset.kind === "prismatic";
    const hold = linear && !gear?.prismatic_motion;
    if (linear) {
      const label = row.querySelector(".linear-limit");
      const text = hold ? "仅保持当前位置" : linearLimit(gear, row.dataset.joint);
      if (label.textContent !== text) label.textContent = text;
      label.hidden = false;
    }
    for (const input of row.querySelectorAll("input")) input.disabled = moving || hold;
  }
}
setInterval(() => { $('request-wait').textContent = waitingText(pending); }, 500);

// An existing session (e.g. from the chassis page) connects directly; otherwise 4401 shows login.
start();
