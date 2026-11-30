// 07-tcp.js —— TCP：管理表、录入与求解、修正（新建 / 平移 / 覆盖 / 另存）、工作姿态、TCP 点动
// 由 web/static/js/ 下各文件按文件名顺序拼成 /static/app.js（同一个脚本作用域）。

function tcpOnWrist(tcp, arms) {
  const offset = tcp && tcp.result && tcp.result.tcp_m;
  const scene = tcp && tcp.arm === "left" ? arms && arms.left : arms && arms.right;
  const T = scene && scene.wrist_T;
  if (!offset || !T) return null;
  return [0, 1, 2].map((i) => T[i][3] + T[i][0] * offset[0] + T[i][1] * offset[1] + T[i][2] * offset[2]);
}

// 工作姿态自由度的短标签：可平转 = 绕重力 z 不约束
function wpFreeTag(free) {
  return free === "gravity_z" ? "（可平转）" : "";
}

function renderWorkPose(wp, tcp) {
  if (!wp) return;
  window.lastWorkPose = wp;
  if (wp.saved_all) window.lastWorkPoseAll = wp.saved_all;
  const badge = $("wp-lock-badge");
  if (badge) {
    badge.textContent = wp.locked ? "已锁定" : "";
    badge.classList.toggle("locked", !!wp.locked);
  }
  const now = $("wp-now");
  if (now) {
    now.textContent = wp.locked && wp.active_name
      ? `锁定：${wp.active_name}${wpFreeTag(wp.free)}${wp.note ? " · " + wp.note : ""}`
      : "锁定：无";
  }
  const hint = $("wp-tcp-hint");
  const tcpName = (tcp && tcp.active_name) || "";
  if (hint) {
    hint.textContent = tcpName
      ? `TCP：${tcpName}${tcp.arm ? `（${tcp.arm === "left" ? "左" : "右"}）` : ""}`
      : "TCP：—（先在 TCP 卡片调用一套）";
  }
  const rows = (wp.saved || []).map((s) => ({
    value: s.name,
    label: `${s.name}${wpFreeTag(s.free)}${s.note ? " · " + s.note : ""}`,
  }));
  const placeholder = tcpName
    ? (rows.length ? "选择工作姿态…" : "这个 TCP 还没有工作姿态")
    : "先调用 TCP";
  const preferred = (wp.locked && wp.active_name) || "";
  const sel = $("wp-select");
  if (sel && document.activeElement !== sel) {
    writeOptions(sel, placeholder, rows, preferred || sel.value || "");
  }
  const wfSel = $("wf-dg-wp");
  if (wfSel && document.activeElement !== wfSel) {
    writeOptions(wfSel, placeholder, rows, preferred || wfSel.value || "");
  }
}

async function workPosePost(path, body) {
  const d = await post(path, body || {});
  renderWorkPose(d, { active_name: d.tcp_name || window.lastTcpName, arm: d.arm });
  if (d.runtime) renderRuntimeConfig(d.runtime);
  return d;
}

function renderTcpTable(tcp) {
  const body = $("tcp-table-body");
  const empty = $("tcp-table-empty");
  if (!body) return;
  const saved = (tcp && tcp.saved) || [];
  window.lastTcpSaved = saved;
  const activeL = (tcp && tcp.active_left) || "";
  const activeR = (tcp && tcp.active_right) || "";
  body.innerHTML = "";
  if (empty) empty.classList.toggle("show", saved.length === 0);
  saved.forEach((s) => {
    const name = s.name || "";
    const arm = s.arm === "left" || s.arm === "right" ? s.arm : "";
    const side = arm === "left" ? "左" : arm === "right" ? "右" : "—";
    const on = (arm === "left" && name === activeL) || (arm === "right" && name === activeR);
    const tr = document.createElement("tr");
    tr.dataset.name = name;
    tr.dataset.arm = arm;
    tr.innerHTML = `
      <td class="tcp-name"></td>
      <td>${side}</td>
      <td class="tcp-note"></td>
      <td><button type="button" class="tcp-act tcp-apply${on ? " on" : ""}" data-act="apply" title="${on ? "当前应用" : "设为该手当前 TCP"}">${on ? "✓" : "○"}</button></td>
      <td><button type="button" class="tcp-act tcp-mirror" data-act="mirror" ${arm ? "" : "disabled"}>镜像</button></td>
      <td><button type="button" class="tcp-act tcp-del" data-act="delete">删除</button></td>
    `;
    tr.querySelector(".tcp-name").textContent = name;
    tr.querySelector(".tcp-note").textContent = s.note || "—";
    body.appendChild(tr);
  });
}

// ---------- TCP 修正：新建（腕末端中心）、沿腕三轴平移、覆盖 / 另存 ----------
window.tcpEdit = null;

 // { name, arm, base: [mm×3], cur: [mm×3] }
// ΔX/ΔY/ΔZ 框里还没点「平移」的量（毫米）
function tcpEditInputs() {
  return ["tcp-edit-dx", "tcp-edit-dy", "tcp-edit-dz"].map((id) => parseFloat($(id)?.value) || 0);
}

// 修改后的偏置：已平移的 + 框里正在填的（输入就能在三维里看到，不用先点「平移」）
function tcpEditPending() {
  const e = window.tcpEdit;
  if (!e) return null;
  const d = tcpEditInputs();
  return e.cur.map((v, i) => Math.round((v + d[i]) * 1000) / 1000);
}

function tcpEditText() {
  const e = window.tcpEdit;
  if (!e) return "选一个 TCP 开始修正";
  const f = (v) => v.map((x) => Number(x).toFixed(1)).join(", ");
  const typing = tcpEditInputs().some((v) => v !== 0);
  if (typing) {
    const p = tcpEditPending();
    return `「${e.name}」· ${e.arm === "left" ? "左臂" : "右臂"} · 预览 [${f(p)}] mm（橙点，保存存的就是它），原偏置 [${f(e.base)}]，未保存`;
  }
  const d = e.cur.map((v, i) => v - e.base[i]);
  const side = e.arm === "left" ? "左臂" : "右臂";
  const moved = d.some((v) => Math.abs(v) > 1e-9);
  return `「${e.name}」· ${side} · 原偏置 [${f(e.base)}] mm` +
    (moved ? ` → 新偏置 [${f(e.cur)}] mm（变化 [${d.map((v) => (v >= 0 ? "+" : "") + v.toFixed(1)).join(", ")}]，未保存）` : "，未修改");
}

function renderTcpEdit(tcp, arms) {
  const sel = $("tcp-edit-select");
  if (!sel) return;
  const saved = (tcp && tcp.saved) || [];
  if (document.activeElement !== sel) {
    const want = (window.tcpEdit && window.tcpEdit.name) || sel.value;
    writeOptions(sel, saved.length ? "选择要修正的 TCP…" : "还没有 TCP",
      saved.filter((s) => s.arm === "left" || s.arm === "right").map((s) => ({
        value: s.name,
        label: `${s.name} · ${s.arm === "left" ? "左" : "右"}${s.tcp_mm ? ` · [${s.tcp_mm.map((v) => Number(v).toFixed(0)).join(", ")}] mm` : ""}`,
      })), want);
  }
  // 选中的 TCP 被别处改了（例如另一页覆盖）、且这里没改动：跟上
  const e = window.tcpEdit;
  if (e) {
    const s = saved.find((x) => x.name === e.name);
    if (!s) { window.tcpEdit = null; }
    else if (s.tcp_mm && e.cur.every((v, i) => v === e.base[i])) {
      e.base = s.tcp_mm.slice(); e.cur = s.tcp_mm.slice();
    }
  }
  if ($("tcp-edit-now")) $("tcp-edit-now").textContent = tcpEditText();
  if (arms) window.tcpEditArms = arms;
  updateTcpPreview();
}

function updateTcpPreview() {
  const e = window.tcpEdit;
  const arms = window.tcpEditArms;
  const view = window.RobotView;
  if (!view || !view.setTcpPreview) return;
  if (view.setTcpEditMarker) {
    // 挂在腕上随手动：灰点原偏置、橙点修改后，橙点上画腕系 X/Y/Z 三轴。没变不重画（每次状态轮询都会来）
    const p = e ? tcpEditPending() : null;
    const key = e ? `${e.arm}|${e.base.join(",")}|${p.join(",")}` : "";
    if (key !== window.tcpEditMarkerKey && view.ready) {
      view.setTcpEditMarker(e ? e.arm : "right", e ? e.base.map((v) => v / 1000) : null,
        e ? p.map((v) => v / 1000) : null);
      window.tcpEditMarkerKey = key;
    }
    view.setTcpPreview(null);
    return;
  }
  if (!e || !arms) { view.setTcpPreview(null); return; }
  const pt = tcpOnWrist({ arm: e.arm, result: { tcp_m: e.cur.map((v) => v / 1000) } }, arms);
  view.setTcpPreview(pt);
}

function selectTcpEdit(name) {
  const s = (window.lastTcpSaved || []).find((x) => x.name === name);
  if (!s) { window.tcpEdit = null; }
  else {
    const mm = (s.tcp_mm || [0, 0, 0]).slice();
    window.tcpEdit = { name: s.name, arm: s.arm, base: mm.slice(), cur: mm.slice() };
  }
  if ($("tcp-edit-now")) $("tcp-edit-now").textContent = tcpEditText();
  updateTcpPreview();
}

function renderTcp(tcp, arms) {
  const note = $("tcp-now");
  if (!note || !tcp) return;
  window.lastTcpName = tcp.active_name || "";
  window.lastTcpArm = tcp.arm || "";
  // 每只手各自生效的 TCP（点动 / 碰点 / 棋盘触摸按卡片选的手取）
  window.lastTcpActive = { left: tcp.active_left || "", right: tcp.active_right || "" };
  renderTcpTable(tcp);
  // 应用的 TCP 记着末端模型（STL 选点）时，三维里挂上它（20-tool-model.js；没变不动）
  if (typeof tmSyncView === "function") tmSyncView();
  const jogNow = $("tcp-jog-now");
  if (jogNow) {
    const arm = armPick("jog");
    const name = window.lastTcpActive[arm];
    jogNow.textContent = name
      ? `${ARM_SIDE[arm]}臂 TCP「${name}」· 躯干系点动`
      : `${ARM_SIDE[arm]}臂没调用 TCP · 按法兰末端点动`;
  }
  const side = tcp.arm === "left" ? "左臂" : tcp.arm === "right" ? "右臂" : "";
  let text = tcp.active_name ? `会话已加载「${tcp.active_name}」。` : "";
  text += side ? `${side}已记 ${tcp.n} 个姿态` : "还没有姿态";
  if (tcp.note) text += `。${tcp.note}`;
  const r = tcp.result;
  if (r) {
    const mm = (arr) => arr.map((v) => Number(v).toFixed(1)).join(", ");
    const res = r.residual_mm || {};
    text += `。工作点相对腕 [${mm(r.tcp_mm || [0, 0, 0])}] mm。`;
    if (r.fixed_mm) text += `固定点 [${mm(r.fixed_mm)}] mm。`;
    if (r.residual_mm) text += `残差平均 ${Number(res.mean).toFixed(1)}、最大 ${Number(res.max).toFixed(1)} mm。`;
    if (r.manual) text += "（手动设定 / 修正，无标定残差）";
    if (r.warning) text += r.warning;
  }
  note.textContent = text;
  renderTcpEdit(tcp, arms);
  if (!arms) return;
  const live = tcpOnWrist(tcp, arms);
  const key = live ? live.map((v) => Number(v).toFixed(4)).join(",") : "";
  if (key === window.tcpPointKey) return;
  if (window.RobotView && window.RobotView.setFixedPoint && window.RobotView.setFixedPoint(live || null)) {
    window.tcpPointKey = key;
  }
}

async function tcpPost(path, body) {
  const d = await post(path, body || {});
  renderTcp(d);
  if (d.work_pose) renderWorkPose(d.work_pose, d);
  if (d.runtime) renderRuntimeConfig(d.runtime);
  return d;
}

async function tcpApplySaved(name) {
  if (!name) return;
  try {
    const d = await tcpPost("/api/tcp/load", { name });
    flash(`已应用「${name}」为${d.arm === "left" ? "左" : "右"}臂当前 TCP`, true);
  } catch (e) { flash(String(e), false); }
}

async function tcpMirrorSaved(name) {
  if (!name) return;
  const row = (window.lastTcpSaved || []).find((s) => s.name === name);
  const dst = row && row.arm === "left" ? "右" : "左";
  if (!confirm(`把「${name}」关于躯干 y=0 镜像成${dst}臂？新名为「${name}_${dst}」，不含工作姿态。`)) return;
  try {
    const d = await tcpPost("/api/tcp/mirror", { name });
    flash(d.message || `已镜像为「${d.mirrored_name}」`, true);
  } catch (e) {
    if (String(e).includes("已存在") && confirm(`对侧「${name}_${dst}」已存在，覆盖？`)) {
      try {
        const d = await tcpPost("/api/tcp/mirror", { name, force: true });
        flash(d.message || `已覆盖镜像「${d.mirrored_name}」`, true);
      } catch (e2) { flash(String(e2), false); }
    } else flash(String(e), false);
  }
}

async function tcpDeleteSaved(name) {
  if (!name) return;
  if (!confirm(`删除 TCP「${name}」？将取消该手应用，并删除其下全部工作姿态。`)) return;
  try {
    const d = await tcpPost("/api/tcp/delete", { name });
    flash(d.message || "已删除", true);
  } catch (e) { flash(String(e), false); }
}

if ($("tcp-table-body")) {
  $("tcp-table-body").addEventListener("click", (ev) => {
    const btn = ev.target.closest("button[data-act]");
    if (!btn) return;
    const tr = btn.closest("tr");
    const name = tr?.dataset?.name || "";
    if (!name) return;
    if (btn.dataset.act === "apply") tcpApplySaved(name);
    else if (btn.dataset.act === "mirror") tcpMirrorSaved(name);
    else if (btn.dataset.act === "delete") tcpDeleteSaved(name);
  });
}

if ($("btn-wp-save")) {
  $("btn-wp-save").onclick = async () => {
    const name = $("wp-name").value.trim() || $("wp-select").value;
    if (!name) { flash("先给工作姿态起个名字", false); return; }
    if (!window.lastTcpName) { flash("先调用一套 TCP", false); return; }
    const exists = [...($("wp-select")?.options || [])].some((o) => o.value === name);
    if (exists && !confirm(`覆盖工作姿态「${name}」？`)) return;
    try {
      await workPosePost("/api/work-pose/save", {
        arm: window.lastTcpArm,
        name,
        note: $("wp-note")?.value.trim() || "",
        free: $("wp-free-yaw")?.checked ? "gravity_z" : "",
      });
      if ($("wp-name")) $("wp-name").value = "";
      flash(`已记下${$("wp-free-yaw")?.checked ? "可平转" : ""}工作姿态「${name}」`, true);
    } catch (e) { flash(String(e), false); }
  };
}

if ($("btn-wp-load")) {
  $("btn-wp-load").onclick = async () => {
    const name = $("wp-select")?.value;
    if (!name) { flash("先选一个工作姿态", false); return; }
    if (!window.lastTcpName) { flash("先调用一套 TCP", false); return; }
    const busy = armBusyReason(window.lastTcpArm);
    if (busy) { flash(busy, false); return; }
    if (!confirm(`将把${ARM_SIDE[window.lastTcpArm] || ""}臂转到「${name}」并锁定腕部方向（尽量保持当前 TCP 位置）。扶住、守急停。继续？`)) return;
    const btn = $("btn-wp-load");
    if (btn) btn.disabled = true;
    flash("正在转到工作姿态…", true);
    try {
      const d = await workPosePost("/api/work-pose/load", {
        name,
        tcp_name: window.lastTcpName,
        arm: window.lastTcpArm,
      });
      flash(
        d.message
          || `已锁定「${name}」· 位置 ${Number(d.measured_miss_mm || 0).toFixed(1)} mm · 姿态 ${Number(d.measured_ori_deg || 0).toFixed(1)}°`,
        true,
      );
    } catch (e) { flash(String(e), false); }
    finally { if (btn) btn.disabled = false; }
  };
}

if ($("btn-wp-clear")) {
  $("btn-wp-clear").onclick = async () => {
    try {
      await workPosePost("/api/work-pose/clear", {});
      flash("已解锁工作姿态", true);
    } catch (e) { flash(String(e), false); }
  };
}

if ($("btn-wp-del")) {
  $("btn-wp-del").onclick = async () => {
    const name = $("wp-select")?.value;
    if (!name) { flash("先选一个工作姿态", false); return; }
    if (!window.lastTcpName) { flash("先调用一套 TCP", false); return; }
    if (!confirm(`删除工作姿态「${name}」？`)) return;
    try {
      await workPosePost("/api/work-pose/delete", { name, tcp_name: window.lastTcpName });
      flash("已删除", true);
    } catch (e) { flash(String(e), false); }
  };
}

$("btn-tcp-record").onclick = async () => {
  try {
    const d = await tcpPost("/api/tcp/record", { arm: armPick("tcp") });
    const side = d.arm === "left" ? "左" : "右";
    flash(`已记${side}臂第 ${d.n} 个姿态`, true);
  } catch (e) { flash(String(e), false); }
};

$("btn-tcp-undo").onclick = async () => {
  try { await tcpPost("/api/tcp/undo"); } catch (e) { flash(String(e), false); }
};

$("btn-tcp-clear").onclick = async () => {
  try { await tcpPost("/api/tcp/clear"); flash("已清空 TCP 记录", true); }
  catch (e) { flash(String(e), false); }
};

$("btn-tcp-solve").onclick = async () => {
  try {
    const d = await tcpPost("/api/tcp/solve");
    const res = (d.result && d.result.residual_mm) || {};
    flash(`TCP 已算出，最大残差 ${Number(res.max).toFixed(1)} mm`, true);
  } catch (e) { flash(String(e), false); }
};

$("tcp-edit-select").onchange = () => selectTcpEdit($("tcp-edit-select").value);

$("btn-tcp-new").onclick = async () => {
  const name = $("tcp-new-name").value.trim();
  if (!name) { flash("给新 TCP 起个名字", false); return; }
  const arm = $("tcp-new-arm").value;
  const exists = (window.lastTcpSaved || []).some((s) => s.name === name);
  if (exists && !confirm(`TCP「${name}」已存在，覆盖成腕末端中心（偏置 0）？`)) return;
  try {
    const d = await post("/api/tcp/new-flange", { name, arm, force: exists });
    renderTcp(d);
    $("tcp-new-name").value = "";
    selectTcpEdit(name);
    flash(d.message || `已新建「${name}」`, true);
  } catch (e) { flash(String(e), false); }
};

$("btn-tcp-edit-move").onclick = () => {
  const e = window.tcpEdit;
  if (!e) { flash("先在下拉框选一个 TCP", false); return; }
  const d = tcpEditInputs();
  if (d.every((v) => v === 0)) { flash("填平移距离（毫米）", false); return; }
  if (d.some((v) => Math.abs(v) > 200)) { flash("单次平移每轴不超过 200 mm", false); return; }
  e.cur = e.cur.map((v, i) => Math.round((v + d[i]) * 1000) / 1000);
  // 平移完框清零：框里的量是「再挪多少」的预览，留着会被算两遍
  ["tcp-edit-dx", "tcp-edit-dy", "tcp-edit-dz"].forEach((id) => { $(id).value = 0; });
  $("tcp-edit-now").textContent = tcpEditText();
  updateTcpPreview();
};

["tcp-edit-dx", "tcp-edit-dy", "tcp-edit-dz"].forEach((id) => {
  $(id).addEventListener("input", () => {
    $("tcp-edit-now").textContent = tcpEditText();
    updateTcpPreview();
  });
});

$("btn-tcp-edit-reset").onclick = () => {
  const e = window.tcpEdit;
  if (!e) return;
  e.cur = e.base.slice();
  ["tcp-edit-dx", "tcp-edit-dy", "tcp-edit-dz"].forEach((id) => { $(id).value = 0; });
  $("tcp-edit-now").textContent = tcpEditText();
  updateTcpPreview();
};

async function tcpEditSave(mode) {
  const e = window.tcpEdit;
  if (!e) { flash("先在下拉框选一个 TCP", false); return; }
  // 存的是预览里看到的（已平移的 + 框里还没点「平移」的）
  const tcpMm = tcpEditPending();
  const body = { src: e.name, tcp_mm: tcpMm, mode };
  if (mode === "saveas") {
    body.name = $("tcp-edit-newname").value.trim();
    if (!body.name) { flash("另存要填新名字", false); return; }
    if (body.name === e.name) { flash("另存要换个名字；改原名请用覆盖保存", false); return; }
    const exists = (window.lastTcpSaved || []).some((s) => s.name === body.name);
    if (exists && !confirm(`TCP「${body.name}」已存在，覆盖？`)) return;
    body.force = exists;
  } else if (!confirm(`覆盖「${e.name}」的偏置为 [${tcpMm.map((v) => v.toFixed(1)).join(", ")}] mm？`)) {
    return;
  }
  try {
    const d = await post("/api/tcp/edit-save", body);
    renderTcp(d);
    if (mode === "saveas") $("tcp-edit-newname").value = "";
    ["tcp-edit-dx", "tcp-edit-dy", "tcp-edit-dz"].forEach((id) => { $(id).value = 0; });
    selectTcpEdit(d.saved_name || e.name);
    flash(d.message || "已保存", true);
  } catch (err) { flash(String(err), false); }
}

$("btn-tcp-edit-overwrite").onclick = () => tcpEditSave("overwrite");

$("btn-tcp-edit-saveas").onclick = () => tcpEditSave("saveas");

$("btn-tcp-save").onclick = async () => {
  const name = $("tcp-name").value.trim();
  if (!name) { flash("填一个名字", false); return; }
  const exists = (window.lastTcpSaved || []).some((s) => s.name === name);
  if (exists && !confirm(`覆盖已保存的「${name}」？`)) return;
  try {
    await tcpPost("/api/tcp/save", { name, note: $("tcp-note").value.trim() });
    $("tcp-name").value = "";
    flash(`已保存「${name}」`, true);
  } catch (e) { flash(String(e), false); }
};

async function tcpJogStep(mode, axis, sign) {
  if (tcpJogBusy) return;
  const arm = armPick("jog");
  const busy = armBusyReason(arm);
  if (busy) { flash(busy, false); return; }
  const stepMm = Number($("tcp-jog-step-mm")?.value);
  const stepDeg = Number($("tcp-jog-step-deg")?.value);
  const body = { mode, axis, sign: Number(sign), arm };
  if (mode === "translate") {
    if (!Number.isFinite(stepMm) || stepMm <= 0) { flash("平移步长无效", false); return; }
    body.step_mm = stepMm;
  } else {
    if (!Number.isFinite(stepDeg) || stepDeg <= 0) { flash("旋转步长无效", false); return; }
    body.step_deg = stepDeg;
  }
  tcpJogBusy = true;
  document.querySelectorAll(".tcp-jog-btn").forEach((b) => { b.disabled = true; });
  try {
    const d = await post("/api/tcp/jog", body);
    if (d.work_pose) {
      renderWorkPose(d.work_pose, { active_name: window.lastTcpName, arm: d.arm });
    }
    if (d.runtime) renderRuntimeConfig(d.runtime);
    flash(d.message || "已发出 TCP 点动", true);
  } catch (e) {
    flash(String(e), false);
  } finally {
    tcpJogBusy = false;
    const ctrl = window.lastCtrl;
    const allow = !!(ctrl && ctrl.allow_real_motion);
    document.querySelectorAll(".tcp-jog-btn").forEach((b) => {
      b.disabled = !allow || !ctrl?.engaged || !!ctrl?.float;
    });
  }
}

// 控制方式：步进（点一下走一步）/ 按住移动（像底盘：按住期间每 TCP_HOLD_BEAT_MS 发心跳，松手停）。
// 按住移动按手分开：按钮（所选那只手）和键盘（左右手各一组键）都走这里，两只手可以同时按。
const TCP_HOLD_BEAT_MS = 100;
const TCP_HOLD_SPEED_KEY = "rdp.tcpHoldSpeed";
const tcpHolds = { left: { timer: null, body: null, src: null }, right: { timer: null, body: null, src: null } };

function tcpJogMode() {
  return document.querySelector('input[name="tcp-jog-mode"]:checked')?.value || "step";
}

function tcpJogModeUi() {
  const hold = tcpJogMode() === "hold";
  try { localStorage.setItem("tcpJogMode", hold ? "hold" : "step"); } catch (e) { /* 无痕模式 */ }
}

// 按住速度在「配置 → TCP 移动」，记在本浏览器
try {
  const sp = JSON.parse(localStorage.getItem(TCP_HOLD_SPEED_KEY) || "{}");
  if (sp.mms > 0 && $("tcp-hold-mms")) $("tcp-hold-mms").value = String(sp.mms);
  if (sp.degs > 0 && $("tcp-hold-degs")) $("tcp-hold-degs").value = String(sp.degs);
} catch (e) { /* 存储不可用就用默认 */ }
["tcp-hold-mms", "tcp-hold-degs"].forEach((id) => {
  if (!$(id)) return;
  $(id).addEventListener("change", () => {
    try {
      localStorage.setItem(TCP_HOLD_SPEED_KEY, JSON.stringify({
        mms: Number($("tcp-hold-mms")?.value) || 0, degs: Number($("tcp-hold-degs")?.value) || 0,
      }));
    } catch (e) { /* 忽略 */ }
  });
});

// 心跳：等上一次回复回来再排下一次（不叠请求，免得和页面别的轮询一起排队、把心跳拖断）
async function tcpHoldBeat(arm, start) {
  const h = tcpHolds[arm];
  const body = h.body;
  if (!body) return;
  const t0 = performance.now();
  try {
    const d = await post("/api/tcp/hold", { ...body, start: !!start });
    const hs = d && d.hold;
    // 穿过奇异时提示一下（会按关节插值走一小段，手臂动作比平时大）
    if (hs && hs.crossed > (h.crossed || 0) && h.body === body) {
      h.crossed = hs.crossed;
      if (hs.note) flash(`${ARM_SIDE[arm]}手${hs.note}`, true);
    }
  } catch (e) {
    if (h.body === body) {
      tcpHoldEnd(arm, "后端已停");
      flash(`${ARM_SIDE[arm]}手按住移动已停：${String(e.message || e)}`, false);
    }
    return;
  }
  if (h.body !== body) return;  // 期间已松手 / 换了方向
  h.timer = setTimeout(() => tcpHoldBeat(arm, false), Math.max(0, TCP_HOLD_BEAT_MS - (performance.now() - t0)));
}

// 开始按住移动；src = 按钮元素或键名（松开时只认它）。不能动就提示、返回 false
function tcpHoldBegin(arm, mode, axis, sign, src) {
  const ctrl = window.lastCtrl;
  if (!ctrl || !ctrl.allow_real_motion) { flash("没开真机运动，手臂不能动", false); return false; }
  const busy = armBusyReason(arm);
  if (busy) { flash(`${ARM_SIDE[arm]}手：${busy}`, false); return false; }
  const body = { mode, axis, sign: Number(sign), arm };
  if (mode === "translate") body.speed_mms = Number($("tcp-hold-mms")?.value) || 20;
  else body.speed_degs = Number($("tcp-hold-degs")?.value) || 5;
  tcpHoldEnd(arm, null);
  const h = tcpHolds[arm];
  h.body = body;
  h.src = src;
  h.crossed = 0;
  if (src instanceof Element) src.classList.add("holding");
  tcpHoldBeat(arm, true);
  return true;
}

function tcpHoldEnd(arm, why) {
  // why：停的原因（发 hold-stop 给后端）；null = 只清本地状态、不发（重新按下时用，免得 stop 比新的 start 晚到）
  const h = tcpHolds[arm];
  const body = h.body;
  if (h.timer) { clearTimeout(h.timer); h.timer = null; }
  if (h.src instanceof Element) h.src.classList.remove("holding");
  h.src = null;
  h.body = null;
  // 不是正常松手（失焦、指针被取消……）就提示一下，免得以为是后端停的
  if (body && why && !["松手", "松键", "后端已停", "切换方式", "急停"].includes(why)) {
    flash(`${ARM_SIDE[arm]}手按住移动已停：${why}`, false);
  }
  if (body && why !== null) {
    fetch("/api/tcp/hold-stop", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ arm: body.arm, reason: why }), keepalive: true,
    }).catch(() => {});
  }
}

function tcpHoldEndAll(why) { tcpHoldEnd("left", why); tcpHoldEnd("right", why); }

document.querySelectorAll('input[name="tcp-jog-mode"]').forEach((r) => r.addEventListener("change", () => {
  for (const arm of ["left", "right"]) if (tcpHolds[arm].src instanceof Element) tcpHoldEnd(arm, "切换方式");
  tcpJogModeUi();
}));
try {
  const saved = localStorage.getItem("tcpJogMode");
  const r = document.querySelector(`input[name="tcp-jog-mode"][value="${saved === "hold" ? "hold" : "step"}"]`);
  if (r) r.checked = true;
} catch (e) { /* 无痕模式 */ }
tcpJogModeUi();

document.querySelectorAll(".tcp-jog-btn").forEach((btn) => {
  btn.addEventListener("click", () => {
    if (tcpJogMode() === "hold") return;
    tcpJogStep(btn.dataset.jog, btn.dataset.axis, btn.dataset.sign);
  });
  btn.addEventListener("pointerdown", (ev) => {
    if (tcpJogMode() !== "hold" || btn.disabled) return;
    ev.preventDefault();
    try { btn.setPointerCapture(ev.pointerId); } catch (e) { /* 不支持就算了 */ }
    tcpHoldBegin(armPick("jog"), btn.dataset.jog, btn.dataset.axis, btn.dataset.sign, btn);
  });
  const up = (why) => () => {
    for (const arm of ["left", "right"]) if (tcpHolds[arm].src === btn) tcpHoldEnd(arm, why);
  };
  btn.addEventListener("pointerup", up("松手"));
  btn.addEventListener("pointercancel", up("指针被浏览器取消"));
  btn.addEventListener("lostpointercapture", up("按钮失去指针（被禁用或页面刷新）"));
});
// 页面切走 / 失焦：立刻停
window.addEventListener("blur", () => tcpHoldEndAll("窗口失焦"));
document.addEventListener("visibilitychange", () => { if (document.hidden) tcpHoldEndAll("页面隐藏"); });
if ($("btn-hold")) $("btn-hold").addEventListener("click", () => tcpHoldEndAll("急停"));
