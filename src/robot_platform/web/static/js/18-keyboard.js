// 18-keyboard.js —— 键盘控制（底栏最右 G 开关打开后才生效；光标在输入框里时不响应）
//   Esc 急停（保持）；方向键 底盘前后 / 转向；+ − 立柱升降；
//   左手 TCP：W/S ±X、A/D ±Y、E/Q ±Z 平移，Z/X 绕 X、C/V 绕 Y、R/F 绕 Z；
//   右手 TCP：I/K ±X、J/L ±Y、O/U ±Z 平移，M/, 绕 X、./ / 绕 Y、P/; 绕 Z；
//   T 匹配点云、Y 点云清除、H 雷达实时显示开 / 关（关时顺便清掉）、B 碰撞体 + 传感器位置一起开 / 关、
//   N 外部障碍显示开 / 关（开时顺便开始采集，关时停止刷新并清掉）；
//   按住 G 浮出键位表，松开消失。手臂键要先接管；按住移动、松键即停（每只手跟最后按下、还没松的那个键）。
const KEY_TCP = {
  w: ["left", "translate", "x", 1], s: ["left", "translate", "x", -1],
  a: ["left", "translate", "y", 1], d: ["left", "translate", "y", -1],
  e: ["left", "translate", "z", 1], q: ["left", "translate", "z", -1],
  z: ["left", "rotate", "x", 1], x: ["left", "rotate", "x", -1],
  c: ["left", "rotate", "y", 1], v: ["left", "rotate", "y", -1],
  r: ["left", "rotate", "z", 1], f: ["left", "rotate", "z", -1],
  i: ["right", "translate", "x", 1], k: ["right", "translate", "x", -1],
  j: ["right", "translate", "y", 1], l: ["right", "translate", "y", -1],
  o: ["right", "translate", "z", 1], u: ["right", "translate", "z", -1],
  m: ["right", "rotate", "x", 1], ",": ["right", "rotate", "x", -1],
  ".": ["right", "rotate", "y", 1], "/": ["right", "rotate", "y", -1],
  p: ["right", "rotate", "z", 1], ";": ["right", "rotate", "z", -1],
};
// 用物理键位（ev.code）认键：不受输入法、Shift、大小写影响
const KEY_CODE = {
  KeyW: "w", KeyS: "s", KeyA: "a", KeyD: "d", KeyE: "e", KeyQ: "q",
  KeyZ: "z", KeyX: "x", KeyC: "c", KeyV: "v", KeyR: "r", KeyF: "f",
  KeyI: "i", KeyK: "k", KeyJ: "j", KeyL: "l", KeyO: "o", KeyU: "u",
  KeyM: "m", Comma: ",", Period: ".", Slash: "/", KeyP: "p", Semicolon: ";",
  ArrowUp: "arrowup", ArrowDown: "arrowdown", ArrowLeft: "arrowleft", ArrowRight: "arrowright",
  Equal: "+", NumpadAdd: "+", Minus: "-", NumpadSubtract: "-",
  Escape: "escape", KeyG: "g",
  KeyT: "t", KeyY: "y", KeyH: "h", KeyB: "b", KeyN: "n",
};
// 单击动作（按一下触发一次，长按不重复）
const KEY_ACTION = {
  t: ["vision", "匹配点云", () => keyClick("btn-render-match", "匹配点云")],
  y: ["vision", "点云清除", () => keyClick("btn-cloud-clear", "点云清除")],
  h: ["vision", "雷达实时", () => keyLidarToggle()],
  b: ["vision", "碰撞体+传感器", () => keyBodyShowToggle()],
  n: ["vision", "外部障碍", () => keyObstaclesToggle()],
};

function keyClick(id, name) {
  const b = $(id);
  if (!b) { flash(`这个页面没有「${name}」`, false); return; }
  if (b.disabled) { flash(`「${name}」现在不可用`, false); return; }
  b.click();
}

function keyLidarToggle() {
  const live = $("btn-lidar-live");
  if (!live || live.disabled) { flash("没有可用的雷达", false); return; }
  if (lidarLive) {
    keyClick("btn-lidar-clear", "雷达清除");  // 停实时并清掉
    flash("雷达实时显示：关（已清除）", true);
  } else {
    setLidarLive(true);
    flash("雷达实时显示：开", true);
  }
}

function keySetCheckbox(cb, on) {
  if (!cb || cb.disabled || cb.checked === on) return;
  cb.checked = on;
  cb.dispatchEvent(new Event("change", { bubbles: true }));
  cb.dispatchEvent(new Event("input", { bubbles: true }));
}

// B：碰撞体和传感器位置一起开 / 关（两个不一致时以碰撞体为准：碰撞体开着就都关，否则都开）
function keyBodyShowToggle() {
  const col = $("col-show");
  const sen = $("render-sensors");
  if (!col && !sen) { flash("这个页面没有碰撞体 / 传感器显示", false); return; }
  const colOk = col && !col.disabled;
  const on = !(colOk ? col.checked : sen?.checked);
  if (colOk) keySetCheckbox(col, on);
  keySetCheckbox(sen, on);
  const note = col && !colOk ? "（碰撞体不可用，只切了传感器）" : "";
  flash(`碰撞体 + 传感器位置显示：${on ? "开" : "关"}${note}`, true);
}

// N：外部障碍显示（「外部障碍」卡片的三维显示 + 开始 / 停止）
function keyObstaclesToggle() {
  const show = $("obs-show");
  if (!show || !$("btn-obs-live")) { flash("这个页面没有外部障碍", false); return; }
  if (obsLive && show.checked) {
    keySetCheckbox(show, false);  // 三维里清掉
    setObsLive(false);
    flash("外部障碍显示：关", true);
  } else {
    keySetCheckbox(show, true);
    if (!obsLive) setObsLive(true);
    flash("外部障碍显示：开", true);
  }
}
const KEY_LIFT = { "+": 1, "-": -1 };
const keyTcpDown = { left: [], right: [] };  // 每只手按着的键（按下顺序）

function keysOn() { return !!$("chassis-keys-on")?.checked; }

function keyName(ev) {
  return KEY_CODE[ev.code] || String(ev.key || "").toLowerCase();
}

function keyTcpApply(arm) {
  const list = keyTcpDown[arm];
  const k = list[list.length - 1];
  if (!k) { if (typeof tcpHolds[arm].src === "string") tcpHoldEnd(arm, "松键"); return; }
  if (tcpHolds[arm].src === k) return;
  const [, mode, axis, sign] = KEY_TCP[k];
  if (!tcpHoldBegin(arm, mode, axis, sign, k)) keyTcpDown[arm] = [];  // 不能动：别再跟这些键
}

function keymapShow(on) {
  const el = $("keymap-overlay");
  if (!el) return;
  el.hidden = !on;
  el.setAttribute("aria-hidden", on ? "false" : "true");
}

function keysAllStop(why) {
  chassis.keys.clear();
  if (chassis.src === "key") chassisRelease(why);
  liftHoldStop(why);
  keyTcpDown.left = [];
  keyTcpDown.right = [];
  for (const arm of ["left", "right"]) if (typeof tcpHolds[arm].src === "string") tcpHoldEnd(arm, why);
  keymapShow(false);
}

document.addEventListener("keydown", (ev) => {
  if (!keysOn() || chassisTyping(ev)) return;
  if (ev.ctrlKey || ev.metaKey || ev.altKey) return;
  const k = keyName(ev);
  if (k === "escape") {
    ev.preventDefault();
    if (ev.repeat) return;
    keysAllStop("急停");
    const b = $("btn-hold");
    if (b && !b.disabled) b.click();
    else flash("急停按钮现在不可用", false);
    return;
  }
  if (k === "g") { ev.preventDefault(); keymapShow(true); return; }
  if (k in KEY_ACTION) {
    ev.preventDefault();
    if (!ev.repeat) KEY_ACTION[k][2]();
    return;
  }
  if (k in KEY_LIFT) {
    if (!window.ROBOT?.lift) return;
    ev.preventDefault();
    if (ev.repeat) return;
    if ($("btn-lift-up")?.disabled) { flash("立柱现在不能动（未开真机运动？）", false); return; }
    liftHoldStart(KEY_LIFT[k]);
    return;
  }
  if (k in CHASSIS_KEYS) {
    if (!window.ROBOT?.chassis) return;
    ev.preventDefault();
    if (ev.repeat && chassis.keys.has(k)) return;
    chassis.keys.add(k);
    chassisFromKeys();
    return;
  }
  if (k in KEY_TCP) {
    ev.preventDefault();
    if (ev.repeat) return;
    const arm = KEY_TCP[k][0];
    const list = keyTcpDown[arm];
    if (!list.includes(k)) list.push(k);
    keyTcpApply(arm);
  }
});

document.addEventListener("keyup", (ev) => {
  const k = keyName(ev);
  if (k === "g") { keymapShow(false); return; }
  if (k in KEY_LIFT) { if (liftHold.dir === KEY_LIFT[k]) liftHoldStop("松键"); return; }
  if (k in CHASSIS_KEYS) { if (chassis.keys.delete(k)) chassisFromKeys(); return; }
  if (k in KEY_TCP) {
    const arm = KEY_TCP[k][0];
    const list = keyTcpDown[arm];
    const i = list.indexOf(k);
    if (i < 0) return;
    list.splice(i, 1);
    keyTcpApply(arm);
  }
});

if ($("chassis-keys-on")) {
  $("chassis-keys-on").addEventListener("change", () => { if (!keysOn()) keysAllStop("关键盘"); });
}
window.addEventListener("blur", () => keysAllStop("失焦"));
document.addEventListener("visibilitychange", () => { if (document.hidden) keysAllStop("切走"); });

// ---------------------------------------------------------------- 按住 G 浮出的键盘图（按功能分颜色）
const KB_GROUPS = {
  stop: "急停", chassis: "底盘", lift: "立柱", lt: "左手平移", lr: "左手旋转",
  rt: "右手平移", rr: "右手旋转", vision: "感知 / 显示", help: "键位表",
};
const KB_DIR = {
  translate: { x: ["前", "后"], y: ["左", "右"], z: ["上", "下"] },
  rotate: { x: ["绕X+", "绕X−"], y: ["绕Y+", "绕Y−"], z: ["绕Z+", "绕Z−"] },
};
const KB_ROWS = [
  [["Esc", "escape", 1.5], ["", null, 0.5, true], ["F1"], ["F2"], ["F3"], ["F4"], ["", null, 0.5, true], ["F5"], ["F6"], ["F7"], ["F8"]],
  [["`"], ["1"], ["2"], ["3"], ["4"], ["5"], ["6"], ["7"], ["8"], ["9"], ["0"], ["−", "-"], ["+", "+"], ["⌫", null, 1.6]],
  [["Tab", null, 1.4], ["Q", "q"], ["W", "w"], ["E", "e"], ["R", "r"], ["T", "t"], ["Y", "y"], ["U", "u"], ["I", "i"], ["O", "o"], ["P", "p"], ["["], ["]"], ["\\", null, 1.2]],
  [["Caps", null, 1.7], ["A", "a"], ["S", "s"], ["D", "d"], ["F", "f"], ["G", "g"], ["H", "h"], ["J", "j"], ["K", "k"], ["L", "l"], [";", ";"], ["'"], ["Enter", null, 1.9]],
  [["Shift", null, 2.2], ["Z", "z"], ["X", "x"], ["C", "c"], ["V", "v"], ["B", "b"], ["N", "n"], ["M", "m"], [",", ","], [".", "."], ["/", "/"], ["Shift", null, 2.4]],
  [["Ctrl", null, 1.3], ["Win", null, 1.1], ["Alt", null, 1.1], ["Space", null, 6.5], ["Alt", null, 1.1], ["Ctrl", null, 1.3]],
];
const KB_ARROWS = [
  [["", null, 1, true], ["↑", "arrowup"], ["", null, 1, true]],
  [["←", "arrowleft"], ["↓", "arrowdown"], ["→", "arrowright"]],
];

function kbInfo(k) {
  if (!k) return null;
  if (k === "escape") return ["stop", "急停"];
  if (k === "g") return ["help", "键位表"];
  if (k in KEY_ACTION) return [KEY_ACTION[k][0], KEY_ACTION[k][1]];
  if (k in KEY_LIFT) return ["lift", KEY_LIFT[k] > 0 ? "立柱升" : "立柱降"];
  if (k in CHASSIS_KEYS) {
    const [x, yaw] = CHASSIS_KEYS[k];
    return ["chassis", x > 0 ? "前进" : x < 0 ? "后退" : yaw > 0 ? "左转" : "右转"];
  }
  if (k in KEY_TCP) {
    const [arm, mode, axis, sign] = KEY_TCP[k];
    const g = (arm === "left" ? "l" : "r") + (mode === "translate" ? "t" : "r");
    return [g, KB_DIR[mode][axis][sign > 0 ? 0 : 1]];
  }
  return null;
}

function kbKey([label, k, w, gap]) {
  const el = document.createElement("div");
  el.className = "kb-key";
  el.style.flexGrow = String(w || 1);
  if (gap) { el.classList.add("kb-gap"); return el; }
  const info = kbInfo(k);
  if (info) el.classList.add(`kb-${info[0]}`);
  const cap = document.createElement("b");
  cap.textContent = label;
  el.appendChild(cap);
  if (info) {
    const fn = document.createElement("small");
    fn.textContent = info[1];
    el.appendChild(fn);
  }
  return el;
}

function kbBuild() {
  const box = $("keymap-kbd");
  if (!box || box.childElementCount) return;
  const main = document.createElement("div");
  main.className = "kb-main";
  for (const row of KB_ROWS) {
    const r = document.createElement("div");
    r.className = "kb-row";
    row.forEach((k) => r.appendChild(kbKey(k)));
    main.appendChild(r);
  }
  const arrows = document.createElement("div");
  arrows.className = "kb-arrows";
  for (const row of KB_ARROWS) {
    const r = document.createElement("div");
    r.className = "kb-row";
    row.forEach((k) => r.appendChild(kbKey(k)));
    arrows.appendChild(r);
  }
  box.append(main, arrows);
  const legend = $("keymap-legend");
  if (legend) {
    for (const [g, name] of Object.entries(KB_GROUPS)) {
      const it = document.createElement("span");
      it.className = `kb-leg kb-${g}`;
      it.textContent = name;
      legend.appendChild(it);
    }
  }
}
kbBuild();
