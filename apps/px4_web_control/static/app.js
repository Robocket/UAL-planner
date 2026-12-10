"use strict";
const $ = (id) => document.getElementById(id);
let socket,
  state = null,
  owner = false,
  requestId = 0,
  lastStateAt = 0,
  toastTimer;
const keys = new Set(),
  trail = [],
  keyboardKeys = new Set(),
  pointerKeys = new Map();
let activeView = "flight", menuOpen = false;
const viewNames = { flight: "飞行控制", rc: "虚拟遥控器", waypoint: "目标位置", telemetry: "飞行状态", activity: "指令记录" };
const drawerMode = () => matchMedia("(max-width: 760px)").matches &&
  !matchMedia("(orientation: landscape) and (max-height: 560px)").matches;
let lastLog = -1,
  manualActive = false;
let autoClaim = false;
const operations = {
  idle: "等待起飞",
  takeoff: "正在起飞，请等待到达目标高度",
  hold: "保持位置 · 可按住方向键移动",
  goto: "正在前往目标位置",
  landing: "正在降落，等待自动锁定电机",
  error: "请检查指令记录及飞控状态",
  emergency_return: "机载应急：正在返回本次起飞点上方",
  emergency_hold: "应急悬停中 · 等待操作员明确接管",
  emergency_failed_hold: "未能返回原点，已在当前位置悬停",
  emergency_override: "PX4 已接管，保持飞控当前模式",
};
function toast(text) {
  $("toast").textContent = text;
  $("toast").hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => ($("toast").hidden = true), 4500);
}
function send(data) {
  if (socket?.readyState !== WebSocket.OPEN) return false;
  socket.send(
    JSON.stringify({
      ...data,
      id: ++requestId,
      epoch: state?.epoch,
      challenge: state?.challenge,
    }),
  );
  return true;
}
function command(action, fields = {}) {
  if (!send({ type: "command", action, ...fields })) toast("控制服务未连接");
}
function connect() {
  const protocol = location.protocol === "https:" ? "wss:" : "ws:";
  socket = new WebSocket(`${protocol}//${location.host}/ws`);
  socket.onopen = () => {
    autoClaim = true;
  };
  socket.onmessage = (event) => {
    const data = JSON.parse(event.data);
    if (data.type === "result" && !data.ok) toast(data.error);
    if (data.type === "state") {
      state = data.state;
      owner = data.owner;
      lastStateAt = performance.now();
      if (autoClaim && (state.connected || state.bridge?.link_connected) && state.challenge) {
        autoClaim = false;
        send({ type: "claim" });
      }
      render();
    }
  };
  socket.onclose = () => {
    release();
    owner = false;
    lastStateAt = 0;
    render();
    setTimeout(connect, 1500);
  };
  socket.onerror = () => socket.close();
}
const live = () =>
  socket?.readyState === WebSocket.OPEN &&
  performance.now() - lastStateAt < 1500 &&
  !!state?.connected;
const canMove = () =>
  live() &&
  !state?.bridge?.read_only &&
  !state?.virtual_rc?.active &&
  owner &&
  state.armed &&
  state.nav === 14 &&
  !state.emergency?.active &&
  state.operation !== "landing";
const canManual = () => canMove() && activeView === "flight" && !menuOpen && !document.hidden;
function setMenu(open, restoreFocus = true) {
  release();
  if (open) window.releaseVirtualRC?.();
  menuOpen = open && drawerMode();
  $("sidebar").classList.toggle("open", menuOpen);
  $("menuBackdrop").hidden = !menuOpen;
  $("menuToggle").setAttribute("aria-expanded", String(menuOpen));
  document.body.classList.toggle("menu-open", menuOpen);
  $("main").inert = menuOpen;
  if (menuOpen) {
    $("sidebar").setAttribute("role", "dialog");
    $("sidebar").setAttribute("aria-modal", "true");
    document.querySelector(`[data-view="${activeView}"]`).focus();
  } else {
    $("sidebar").removeAttribute("role");
    $("sidebar").removeAttribute("aria-modal");
    if (restoreFocus && drawerMode()) $("menuToggle").focus();
  }
  render();
}
function selectView(name) {
  if (!Object.hasOwn(viewNames, name)) name = "flight";
  release();
  if (activeView !== name) window.releaseVirtualRC?.();
  activeView = name;
  document.querySelectorAll(".page-view").forEach((view) => {
    view.hidden = view.id !== `view-${name}`;
  });
  document.querySelectorAll("[data-view]").forEach((button) => {
    if (button.dataset.view === name) button.setAttribute("aria-current", "page");
    else button.removeAttribute("aria-current");
  });
  $("pageTitle").textContent = viewNames[name];
  document.title = `UAL · ${viewNames[name]}`;
  history.replaceState(null, "", `#${name}`);
  const wasOpen = menuOpen;
  setMenu(false, wasOpen);
  requestAnimationFrame(drawMap);
}
document.querySelectorAll("[data-view]").forEach((button) => {
  button.onclick = () => selectView(button.dataset.view);
});
$("menuToggle").onclick = () => setMenu(!menuOpen);
$("menuClose").onclick = () => setMenu(false);
$("menuBackdrop").onclick = () => setMenu(false);
document.addEventListener("keydown", (event) => {
  if (!menuOpen) return;
  if (event.key === "Escape") {
    event.preventDefault();
    setMenu(false);
  } else if (event.key === "Tab") {
    const buttons = [...$("sidebar").querySelectorAll("button")];
    const first = buttons[0], last = buttons.at(-1);
    if (event.shiftKey && document.activeElement === first) {
      event.preventDefault(); last.focus();
    } else if (!event.shiftKey && document.activeElement === last) {
      event.preventDefault(); first.focus();
    }
  }
});
window.addEventListener("hashchange", () => selectView(location.hash.slice(1)));
window.addEventListener("resize", () => {
  release();
  if (menuOpen && !drawerMode()) setMenu(false, false);
});
function render() {
  const connected = live();
  const linked = connected || (socket?.readyState === WebSocket.OPEN &&
    performance.now() - lastStateAt < 1500 && !!state?.bridge?.link_connected);
  const readOnly = !!state?.bridge?.read_only;
  renderPower(linked);
  $("connection").textContent = linked ? "PX4 已连接" : "等待连接";
  $("connectionDot").className = linked ? "dot teal" : "dot";
  $("connectionDetail").textContent = linked && readOnly
    ? "只读遥测 · 飞行指令已禁用"
    : linked && !connected ? "等待有效定位 · 移动暂不可用" : connected
    ? owner
      ? "当前页面拥有控制权"
      : "观察模式 · 只读"
    : "飞控遥测未就绪或已中断";
  $("takeoff").disabled = !(
    connected &&
    !readOnly &&
    owner &&
    state.ready &&
    ["idle", "error"].includes(state.operation)
  );
  const virtual = !!state?.virtual_rc?.active;
  $("hold").textContent = virtual ? "摇杆回中" : "悬停";
  $("hold").disabled = virtual ? !(linked && owner && !readOnly && state.armed) : !canMove();
  $("goto").disabled = !canMove();
  $("land").disabled = !(
    owner &&
    !readOnly &&
    state?.armed &&
    socket?.readyState === WebSocket.OPEN
  );
  $("claim").hidden = owner || socket?.readyState !== WebSocket.OPEN;
  $("emergencyNotice").hidden = !state?.emergency?.active;
  $("emergencyReason").textContent = state?.emergency?.reason || "";
  $("resume").hidden = !state?.emergency?.active;
  $("resume").disabled = !(
    connected &&
    !readOnly &&
    owner &&
    ["holding", "failed_hold"].includes(state?.emergency?.stage)
  );
  document.querySelectorAll("[data-key]").forEach((button) => {
    button.disabled = !canManual();
    button.classList.toggle("pressed", keys.has(button.dataset.key));
  });
  if (!canManual() && keys.size) release();
  $("armed").textContent = linked
    ? state.armed
      ? "已解锁"
      : "未解锁"
    : "状态未知";
  $("armed").className = "pill" + (linked && state.armed ? " flying" : "");
  $("mode").textContent = linked ? state.mode : "—";
  $("operation").textContent = linked && readOnly ? "只读遥测，飞行控制已禁用" : !connected
    ? "等待飞控就绪"
    : state.guard_ready === false && !state.armed
      ? "等待机载链路监测节点就绪"
    : state.ready && state.operation === "idle"
      ? "起飞前检查通过，可以起飞"
      : state.operation === "idle"
        ? "等待 PX4 起飞前检查通过"
        : operations[state.operation];
  if (linked && virtual && !readOnly) {
    $("operation").textContent = state.virtual_rc.landing ? "正在降落" :
      state.nav !== 1 ? "等待 PX4 定高模式确认" : state.armed ?
        "定高手动控制 · 水平漂移需修正" : "定高遥控待机 · 尚未解锁";
  }
  $("height").textContent = connected
    ? Math.max(0, state.height).toFixed(2)
    : "—";
  $("speed").textContent = connected ? state.speed.toFixed(2) : "—";
  $("heightDetail").textContent = $("height").textContent;
  $("speedDetail").textContent = $("speed").textContent;
  $("heading").textContent = connected
    ? (((state.yaw * 180) / Math.PI + 360) % 360).toFixed(0)
    : "—";
  $("position").textContent = connected
    ? `${state.north.toFixed(1)} / ${state.east.toFixed(1)}`
    : "— / —";
  $("mapState").textContent = !connected
    ? "等待位置数据"
    : state.armed
      ? "x500 · 飞行中"
      : "x500 · 地面待机";
  $("stream").textContent =
    connected && state.streaming ? "20 Hz 指令流" : "指令流待机";
  if (state) {
    $("topics").textContent =
      `ROS_DOMAIN_ID = ${state.domain}\n${Object.values(state.topics).join("\n")}\n已发布设定点：${state.published}`;
    if (state.logs.length && lastLog !== state.logs.at(-1).id) {
      lastLog = state.logs.at(-1).id;
      $("logs").replaceChildren();
      state.logs
        .slice(-12)
        .reverse()
        .forEach((entry) => {
          const li = document.createElement("li"),
            time = document.createElement("time"),
            text = document.createElement("span");
          li.className = entry.level;
          time.textContent = entry.time;
          text.textContent = entry.message;
          li.append(time, text);
          $("logs").append(li);
        });
    }
    if (connected && state.armed) {
      const prev = trail.at(-1);
      if (
        !prev ||
        Math.hypot(prev[0] - state.north, prev[1] - state.east) > 0.04
      )
        trail.push([state.north, state.east]);
      if (trail.length > 2500) trail.shift();
    }
  }
  drawMap();
  if ($('runtimeBadge')) {
    const real = state?.bridge?.transport === 'mavlink';
    $('runtimeBadge').textContent = real ? '实机' : '仿真 / DDS';
    $('runtimeLabel').textContent = real ? '机载工作空间' : '仿真工作空间';
    $('runtimeFooter').textContent = real ? 'UAL · PX4 · USB MAVLink' : 'UAL · PX4 · DDS';
  }
  window.renderVirtualRC?.();
}
function renderPower(connected) {
  const power = connected ? state?.power : null;
  const battery = power?.battery?.available ? power.battery : null;
  const digits = { throttle_percent: 1, remaining_percent: 1, discharged_mah: 1,
    voltage_v: 2, current_a: 2, power_w: 1 };
  document.querySelectorAll("[data-power-field]").forEach((element) => {
    const field = element.dataset.powerField;
    const value = field === "throttle_percent" ? power?.throttle_percent : battery?.[field];
    element.textContent = Number.isFinite(value) ? value.toFixed(digits[field]) : "—";
  });
  const warnings = { 1: "电量偏低", 2: "电量严重不足", 3: "电量紧急", 4: "电池故障",
    6: "电池状态异常", 7: "充电中" };
  $("batteryReading").classList.toggle("battery-warning", !!battery && [1, 2, 3, 4, 6].includes(battery.warning));
  $("batteryState").textContent = battery
    ? `电池 ${battery.id} · ${warnings[battery.warning] || "已连接"}` : "等待有效电池遥测";
  $("powerNote").textContent = !battery
    ? "电池数据尚未收到、已断开或已过期，暂不显示读数。"
    : !Number.isFinite(battery.current_a)
      ? "当前数据源未提供有效电流，功率显示为 —；累计耗电仅在有效时显示。"
      : "功率由电压 × 电流计算，未提供或过期的数据用 — 表示。";
}
function manual() {
  if (!canManual()) return;
  const has = (key) => (keys.has(key) ? 1 : 0);
  command("manual", {
    forward: has("w") - has("s"),
    right: has("d") - has("a"),
    up: has("r") - has("f"),
    yaw: has("e") - has("q"),
    speed: Number($("speedInput").value),
  });
  manualActive = keys.size > 0;
}
function release() {
  const wasActive = keys.size || manualActive;
  keys.clear();
  keyboardKeys.clear();
  pointerKeys.clear();
  if (wasActive && socket?.readyState === WebSocket.OPEN && owner)
    command("manual", {
      forward: 0,
      right: 0,
      up: 0,
      yaw: 0,
      speed: Number($("speedInput").value),
    });
  manualActive = false;
  document
    .querySelectorAll(".pressed")
    .forEach((el) => el.classList.remove("pressed"));
}
$("takeoff").onclick = () => {
  trail.length = 0;
  command("takeoff", { height: Number($("takeoffHeight").value) });
};
$("hold").onclick = () => {
  release();
  if (state?.virtual_rc?.active) {
    window.releaseVirtualRC?.();
    command('rc_center');
  } else command("hold");
};
$("land").onclick = () => {
  release();
  command("land");
};
$("claim").onclick = () => send({ type: "claim" });
$("resume").onclick = () => command("resume");
$("gotoForm").onsubmit = (event) => {
  event.preventDefault();
  release();
  const fields = Object.fromEntries(
    [...new FormData(event.target)].map(([k, v]) => [k, Number(v)]),
  );
  command("goto", fields);
};
$("speedInput").oninput = () =>
  ($("speedValue").textContent =
    `${Number($("speedInput").value).toFixed(1)} m/s`);
document.querySelectorAll("[data-key]").forEach((button) => {
  button.onpointerdown = (event) => {
    if (!canManual() || (event.pointerType === "mouse" && event.button !== 0)) return;
    event.preventDefault();
    button.setPointerCapture(event.pointerId);
    pointerKeys.set(event.pointerId, button.dataset.key);
    syncKeys();
    manual();
  };
  const up = (event) => {
    if (!pointerKeys.delete(event.pointerId)) return;
    syncKeys();
    manual();
  };
  button.onpointerup = up;
  button.onpointercancel = up;
  button.onlostpointercapture = up;
  button.oncontextmenu = (event) => event.preventDefault();
});
function syncKeys() {
  keys.clear();
  for (const key of keyboardKeys) keys.add(key);
  for (const key of pointerKeys.values()) keys.add(key);
  document.querySelectorAll("[data-key]").forEach((button) => {
    button.classList.toggle("pressed", keys.has(button.dataset.key));
  });
}
document.addEventListener("keydown", (event) => {
  if (["INPUT", "TEXTAREA", "SELECT"].includes(event.target.tagName)) return;
  if (event.code === "Space" && canManual()) {
    event.preventDefault();
    release();
    command("hold");
    return;
  }
  const key = event.key.toLowerCase();
  if ("wasdrfqe".includes(key) && key.length === 1 && canManual()) {
    event.preventDefault();
    if (!keyboardKeys.has(key)) {
      keyboardKeys.add(key);
      syncKeys();
      manual();
      render();
    }
  }
});
document.addEventListener("keyup", (event) => {
  const key = event.key.toLowerCase();
  if (keyboardKeys.delete(key)) {
    syncKeys();
    manual();
    render();
  }
});
window.addEventListener("blur", release);
document.addEventListener("visibilitychange", () => {
  if (document.hidden) release();
});
window.addEventListener("pagehide", () => {
  release();
  socket?.close();
});
setInterval(() => {
  if (owner) send({ type: "heartbeat" });
}, 400);
setInterval(() => {
  if (keys.size) manual();
}, 100);
setInterval(() => {
  if (!live()) render();
}, 500);
function drawMap() {
  const canvas = $("map"),
    rect = canvas.getBoundingClientRect(),
    ratio = window.devicePixelRatio || 1;
  if (rect.width < 1 || rect.height < 1) return;
  canvas.width = Math.round(rect.width * ratio);
  canvas.height = Math.round(rect.height * ratio);
  const ctx = canvas.getContext("2d");
  ctx.scale(ratio, ratio);
  const extent = Math.max(
    12,
    Math.abs(state?.north || 0) + 4,
    Math.abs(state?.east || 0) + 4,
    ...(state?.target || [0, 0]).slice(0, 2).map((v) => Math.abs(v) + 4),
  );
  const w = rect.width,
    h = rect.height,
    scale = Math.min(w, h) / (2 * extent),
    cx = w / 2,
    cy = h / 2;
  document.querySelector(".map-scale").style.width = `${2 * scale}px`;
  const xy = (n, e) => [cx + e * scale, cy - n * scale];
  ctx.strokeStyle = "#e6eef3";
  ctx.lineWidth = 1;
  for (let x = cx % (2 * scale); x < w; x += 2 * scale) {
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x, h);
    ctx.stroke();
  }
  for (let y = cy % (2 * scale); y < h; y += 2 * scale) {
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(w, y);
    ctx.stroke();
  }
  ctx.setLineDash([4, 5]);
  ctx.strokeStyle = "#c6d6df";
  ctx.beginPath();
  ctx.moveTo(cx, 35);
  ctx.lineTo(cx, h - 40);
  ctx.moveTo(30, cy);
  ctx.lineTo(w - 30, cy);
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.fillStyle = "#78919f";
  ctx.font = "12px system-ui";
  ctx.textAlign = "center";
  ctx.fillText("N", cx, 25);
  ctx.fillText("E", w - 18, cy + 4);
  ctx.strokeStyle = "#c6d6df";
  ctx.beginPath();
  ctx.arc(cx, cy, 7, 0, 2 * Math.PI);
  ctx.stroke();
  ctx.fillStyle = "#97aab6";
  ctx.font = "11px system-ui";
  ctx.fillText("起飞点", cx, cy + 24);
  if (trail.length > 1) {
    ctx.strokeStyle = "#37a8a1";
    ctx.lineWidth = 2;
    ctx.beginPath();
    trail.forEach(([n, e], index) => {
      const [x, y] = xy(n, e);
      index ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
    });
    ctx.stroke();
  }
  if (state?.target) {
    const [x, y] = xy(state.target[0], state.target[1]);
    ctx.strokeStyle = "#0d9597";
    ctx.lineWidth = 1.5;
    ctx.setLineDash([3, 4]);
    ctx.beginPath();
    ctx.arc(x, y, 15, 0, 2 * Math.PI);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(x - 6, y);
    ctx.lineTo(x + 6, y);
    ctx.moveTo(x, y - 6);
    ctx.lineTo(x, y + 6);
    ctx.stroke();
  }
  if (live()) {
    const [x, y] = xy(state.north, state.east);
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(state.yaw);
    ctx.fillStyle = "#138f8a10";
    ctx.beginPath();
    ctx.arc(0, 0, 38, 0, 2 * Math.PI);
    ctx.fill();
    ctx.strokeStyle = "#087f86";
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(-12, -12);
    ctx.lineTo(12, 12);
    ctx.moveTo(-12, 12);
    ctx.lineTo(12, -12);
    ctx.stroke();
    for (const [rx, ry] of [
      [-12, -12],
      [12, 12],
      [-12, 12],
      [12, -12],
    ]) {
      ctx.fillStyle = "#f3fcfb";
      ctx.beginPath();
      ctx.arc(rx, ry, 6, 0, Math.PI * 2);
      ctx.fill();
      ctx.lineWidth = 1.5;
      ctx.stroke();
    }
    ctx.fillStyle = "#087f86";
    ctx.beginPath();
    ctx.moveTo(0, -12);
    ctx.lineTo(-5, 5);
    ctx.lineTo(5, 5);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }
}
new ResizeObserver(drawMap).observe($("map").parentElement);
selectView(location.hash.slice(1));
connect();
