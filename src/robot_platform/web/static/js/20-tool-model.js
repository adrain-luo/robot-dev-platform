// 20-tool-model.js —— TCP 卡片「STL 导入与标称 TCP」：导入末端模型（STL / URDF 包）、调安装位置、在模型上选 TCP 点
// 由 web/static/js/ 下各文件按文件名顺序拼成 /static/app.js（同一个脚本作用域）。
//
// 三维里每只手挂哪个模型：卡片里选中的模型（按输入框里的安装位置实时预览）优先；
// 没选时挂这只手当前应用的 TCP 记着的模型（按保存的安装位置）。

const TM_UNIT = { mm: 0.001, cm: 0.01, m: 1 };
const toolModel = { list: [], picks: [], result: null, picking: false, shown: { left: "", right: "" } };
const TM_BOX_OVERLAP_MM = 2; // 和 calib/tool_model.py BOX_OVERLAP_MM 一致：方块往模型里多接的那段

function tmSelected() {
  const name = $("tm-select")?.value || "";
  return toolModel.list.find((m) => m.name === name) || null;
}

// 安装姿态 R = Rz(微倾 Z)·Ry(微倾 Y)·Rx(绕朝外轴转)·A(朝外轴)：A 把模型的那根轴转到腕系 +X。
// 不用 roll / pitch / yaw 三个框：朝外轴是 ±Z 时 pitch = ±90°，roll 和 yaw 会绕同一根轴（万向节锁），
// 反而没有框能让工具绕自己伸出的方向转。存的时候仍换算成 rpy_deg（三维和文件都按它）。
const TM_D2R = Math.PI / 180;
function tmRx(a) { const c = Math.cos(a), s = Math.sin(a); return [[1, 0, 0], [0, c, -s], [0, s, c]]; }
function tmRy(a) { const c = Math.cos(a), s = Math.sin(a); return [[c, 0, s], [0, 1, 0], [-s, 0, c]]; }
function tmRz(a) { const c = Math.cos(a), s = Math.sin(a); return [[c, -s, 0], [s, c, 0], [0, 0, 1]]; }
function tmMul(A, B) { return A.map((r) => [0, 1, 2].map((j) => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j])); }
const TM_ALIGN = {
  "+X": () => tmRx(0), "-X": () => tmRz(Math.PI), "+Y": () => tmRz(-Math.PI / 2),
  "-Y": () => tmRz(Math.PI / 2), "+Z": () => tmRy(Math.PI / 2), "-Z": () => tmRy(-Math.PI / 2),
};
function tmRpyFromR(R) {
  // R = Rz(yaw)·Ry(pitch)·Rx(roll)；pitch = ±90° 时 roll 取 0
  const pitch = Math.asin(Math.max(-1, Math.min(1, -R[2][0])));
  let roll, yaw;
  if (Math.abs(Math.cos(pitch)) > 1e-6) {
    roll = Math.atan2(R[2][1], R[2][2]);
    yaw = Math.atan2(R[1][0], R[0][0]);
  } else {
    roll = 0;
    yaw = Math.atan2(-R[0][1], R[1][1]);
  }
  return [roll, pitch, yaw].map((v) => Math.round((v / TM_D2R) * 1000) / 1000);
}

function tmMountFromFields() {
  const n = (id) => { const v = Number($(id)?.value); return Number.isFinite(v) ? v : 0; };
  const axis = $("tm-axis").value || "+X";
  const spin = n("tm-spin");
  const ty = n("tm-ty");
  const tz = n("tm-tz");
  const R = tmMul(tmRz(tz * TM_D2R), tmMul(tmRy(ty * TM_D2R), tmMul(tmRx(spin * TM_D2R), TM_ALIGN[axis]())));
  return {
    xyz_mm: [n("tm-mx"), n("tm-my"), n("tm-mz")], rpy_deg: tmRpyFromR(R),
    axis, spin_deg: spin, tilt_deg: [ty, tz],
  };
}

function tmFillFields(m) {
  if (!m) return;
  const mt = m.mount || {};
  const xyz = mt.xyz_mm || [0, 0, 0];
  ["tm-mx", "tm-my", "tm-mz"].forEach((id, i) => { $(id).value = xyz[i]; });
  if (mt.axis) {
    $("tm-axis").value = mt.axis;
    $("tm-spin").value = mt.spin_deg || 0;
    $("tm-ty").value = (mt.tilt_deg || [0, 0])[0];
    $("tm-tz").value = (mt.tilt_deg || [0, 0])[1];
  } else {
    // 只有 rpy 的旧记录：朝外轴 +X 时三者正好等于 roll / pitch / yaw
    const rpy = mt.rpy_deg || [0, 0, 0];
    $("tm-axis").value = "+X";
    $("tm-spin").value = rpy[0];
    $("tm-ty").value = rpy[1];
    $("tm-tz").value = rpy[2];
  }
  $("tm-arm").value = m.arm || "right";
  $("tm-unit").value = m.unit || "mm";
}

function tmInfoText(m) {
  if (!m) return toolModel.list.length ? "选一个末端模型，或导入新的" : "还没有末端模型";
  const side = m.arm === "left" ? "左手" : "右手";
  let t = `${side} · ${m.triangles} 个三角面 · ${(m.bytes / 1e6).toFixed(2)} MB · 单位 ${m.unit}`;
  if (m.source === "urdf") t += ` · 来自 URDF「${m.urdf}」（${m.links} 个连杆）`;
  if (m.inertial) {
    t += ` · URDF 质量 ${m.inertial.mass_kg} kg、质心 [${m.inertial.com_mm.map((v) => Number(v).toFixed(0)).join(", ")}] mm（模型系），可和负载标定结果对一下`;
  }
  const users = (window.lastTcpSaved || []).filter((s) => s.tool_model === m.name).map((s) => s.name);
  if (users.length) t += ` · 用到它的 TCP：${users.join("、")}`;
  return t;
}

function tmSpec(m, mount) {
  return {
    url: `/api/tcp/tool-model.stl?name=${encodeURIComponent(m.name)}&v=${encodeURIComponent(m.saved_at || "")}`,
    key: `${m.name}@${m.bytes}@${m.saved_at}`,
    scale: TM_UNIT[m.unit] || 1,
    mount,
    boxes: tmBoxesFor(m),
  };
}

// 正在编辑的是哪块方块：「按哪个 TCP 的深度」选中的那个 TCP 补的；没有就第一块
function tmBoxIndex(m) {
  const boxes = (m && m.boxes) || [];
  if (!boxes.length) return -1;
  const tcp = $("tm-box-tcp")?.value || "";
  const i = boxes.findIndex((b) => b.tcp && b.tcp === tcp);
  return i >= 0 ? i : 0;
}

// 贴模型那面不动，按长 / 宽 / 伸出重算（和服务端 resize_box 一样）
function tmResizeBox(b, l, w, e) {
  const ax = b.axes[2];
  const s = b.size_mm;
  const face = b.center_mm.map((v, k) => v - 0.5 * s[2] * ax[k]);
  const depth = e + TM_BOX_OVERLAP_MM;
  return { ...b, center_mm: face.map((v, k) => v + 0.5 * depth * ax[k]), size_mm: [l, w, depth] };
}

function tmBoxFields() {
  const v = ["tm-box-l", "tm-box-w", "tm-box-e"].map((id) => Number($(id)?.value));
  return v.every((x) => Number.isFinite(x) && x >= 1 && x <= 500) ? v : null;
}

// 三维里画的方块：选中的模型、正在编辑那块按输入框（没保存的也画），其余按保存的
function tmBoxesFor(m) {
  const boxes = (m && m.boxes) || [];
  if (!boxes.length || !toolModel.boxEdit || toolModel.boxEdit.model !== m.name) return boxes;
  const f = tmBoxFields();
  const i = toolModel.boxEdit.index;
  return f && boxes[i] ? boxes.map((b, k) => (k === i ? tmResizeBox(b, ...f) : b)) : boxes;
}

function tmFillBoxFields() {
  const m = tmSelected();
  const i = tmBoxIndex(m);
  toolModel.boxEdit = null;
  const b = i >= 0 ? m.boxes[i] : null;
  ["tm-box-l", "tm-box-w", "tm-box-e"].forEach((id, k) => {
    const el = $(id);
    if (!el) return;
    el.disabled = !b;
    el.value = b ? (k < 2 ? b.size_mm[k] : b.size_mm[2] - TM_BOX_OVERLAP_MM).toFixed(1) : "";
  });
  ["btn-tm-box-save", "btn-tm-box-reset"].forEach((id) => { if ($(id)) $(id).disabled = !b; });
}

async function tmBoxSave() {
  const m = tmSelected();
  const i = tmBoxIndex(m);
  if (i < 0) { flash("这个模型还没有方块，先点「补方块」", false); return; }
  const f = tmBoxFields();
  if (!f) { flash("长、宽、伸出要在 1～500 mm 之间", false); return; }
  try {
    const d = await post("/api/tcp/tool-models/edit-box", {
      name: m.name, index: i, length_mm: f[0], width_mm: f[1], extend_mm: f[2],
    });
    toolModel.list = d.list || [];
    toolModel.boxEdit = null;
    tmRender();
    tmFillBoxFields();
    flash(d.message || "已保存", true);
  } catch (e) { flash(String(e.message || e), false); }
}

// 按「卡片选中优先、否则应用中的 TCP 记着的」决定两只手各挂什么；没变就不动三维
async function tmSyncView() {
  tmRenderBoxes(); // TCP 列表比模型列表晚到时也刷新「按哪个 TCP」
  const view = window.RobotView;
  if (!view || !view.ready || !view.setToolModel) return;
  const sel = tmSelected();
  const active = window.lastTcpActive || {};
  const saved = window.lastTcpSaved || [];
  for (const arm of ["left", "right"]) {
    let m = null;
    let mount = null;
    if (sel && sel.arm === arm) {
      m = sel;
      mount = tmMountFromFields();
    } else {
      const tcp = saved.find((s) => s.name === active[arm] && s.arm === arm);
      m = tcp && tcp.tool_model ? toolModel.list.find((x) => x.name === tcp.tool_model) : null;
      mount = m && m.mount;
    }
    const want = m ? `${tmSpec(m, mount).key}|${JSON.stringify(mount)}|${m.unit}|${JSON.stringify(tmBoxesFor(m))}` : "";
    if (want === toolModel.shown[arm]) continue;
    toolModel.shown[arm] = want;
    const ok = await view.setToolModel(arm, m ? tmSpec(m, mount) : null);
    if (!ok && m) { toolModel.shown[arm] = ""; flash(`末端模型「${m.name}」载入失败`, false); }
  }
}

function tmRender() {
  const sel = $("tm-select");
  if (sel && document.activeElement !== sel) {
    writeOptions(sel, toolModel.list.length ? "（不预览，按应用的 TCP 显示）" : "还没有末端模型",
      toolModel.list.map((m) => ({ value: m.name, label: `${m.name} · ${m.arm === "left" ? "左" : "右"}手` })), sel.value);
  }
  $("tm-info").textContent = tmInfoText(tmSelected());
  tmSyncView();
}

function tmRenderBoxes() {
  const m = tmSelected();
  const sel = $("tm-box-tcp");
  if (sel && document.activeElement !== sel) {
    const users = m ? (window.lastTcpSaved || []).filter((s) => s.tool_model === m.name) : [];
    const want = users.find((s) => s.name === (window.lastTcpActive || {})[m?.arm])?.name || sel.value;
    writeOptions(sel, m ? (users.length ? "选一个 TCP" : "没有 TCP 用这个模型") : "先选末端模型",
      users.map((s) => ({ value: s.name, label: s.name })), want);
  }
  const info = $("tm-box-info");
  if (!info) return;
  const boxes = (m && m.boxes) || [];
  info.textContent = !m ? "先选末端模型" : boxes.length
    ? boxes.map((b) => `「${b.name}」${b.size_mm[0].toFixed(0)} × ${b.size_mm[1].toFixed(0)} mm、伸出 ${(b.size_mm[2] - TM_BOX_OVERLAP_MM).toFixed(0)} mm`
      + (b.manual ? "（手改过）" : "")
      + (b.tcp ? `（按 TCP「${b.tcp}」）` : "")).join("；")
    : "还没有补的方块";
}

async function tmBoxAdd() {
  const m = tmSelected();
  if (!m) { flash("先选一个末端模型", false); return; }
  const tcp = $("tm-box-tcp")?.value || "";
  if (!tcp) { flash("先选一个用这个模型的 TCP", false); return; }
  try {
    const d = await post("/api/tcp/tool-models/add-box", {
      name: m.name, tcp_name: tcp, box_name: ($("tm-box-name")?.value || "").trim() || "吸盘",
    });
    if (!d.ok) throw new Error(d.error);
    toolModel.list = d.list || [];
    tmRender();
    tmFillBoxFields();
    flash(d.message || "已补方块", true);
  } catch (e) { flash(String(e.message || e), false); }
}

async function tmBoxClear() {
  const m = tmSelected();
  if (!m) { flash("先选一个末端模型", false); return; }
  if (!(m.boxes || []).length) { flash("这个模型没有补的方块", false); return; }
  if (!confirm(`清掉「${m.name}」补的 ${m.boxes.length} 块方块？`)) return;
  try {
    const d = await post("/api/tcp/tool-models/clear-boxes", { name: m.name });
    if (!d.ok) throw new Error(d.error);
    toolModel.list = d.list || [];
    tmRender();
    tmFillBoxFields();
    flash(d.message || "已清掉", true);
  } catch (e) { flash(String(e.message || e), false); }
}

async function tmRefresh() {
  try {
    const d = await post("/api/tcp/tool-models/list", {});
    toolModel.list = d.list || [];
    tmRender();
    if (!toolModel.boxEdit) tmFillBoxFields();
  } catch (e) { flash(`末端模型：${e.message || e}`, false); }
}

function tmBase64(buf) {
  const bytes = new Uint8Array(buf);
  let s = "";
  for (let i = 0; i < bytes.length; i += 0x8000) s += String.fromCharCode.apply(null, bytes.subarray(i, i + 0x8000));
  return btoa(s);
}

async function tmUpload() {
  const f = $("tm-file")?.files?.[0];
  if (!f) { flash("先选一个 .stl 或 .zip 文件", false); return; }
  const name = ($("tm-name").value || "").trim() || f.name.replace(/\.(stl|zip)$/i, "");
  const body = {
    name, arm: $("tm-arm").value, unit: $("tm-unit").value, filename: f.name,
    data_b64: tmBase64(await f.arrayBuffer()), mount: tmMountFromFields(),
  };
  const send = async (force) => (await fetch("/api/tcp/tool-models/upload", {
    method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ ...body, force }),
  })).json();
  try {
    let d = await send(false);
    if (!d.ok && d.exists) {
      if (!confirm(`末端模型「${name}」已存在，覆盖？`)) return;
      d = await send(true);
    }
    if (!d.ok) throw new Error(d.error);
    toolModel.list = d.list || [];
    $("tm-select").value = name;
    tmFillFields(tmSelected());
    toolModel.shown = { left: "", right: "" };
    tmRender();
    flash(d.message || "已导入", true);
  } catch (e) { flash(String(e.message || e), false); }
}

async function tmMountSave() {
  const m = tmSelected();
  if (!m) { flash("先选一个末端模型", false); return; }
  try {
    const d = await post("/api/tcp/tool-models/update", {
      name: m.name, mount: tmMountFromFields(), unit: $("tm-unit").value, arm: $("tm-arm").value,
    });
    toolModel.list = d.list || [];
    tmRender();
    flash(d.message || "已保存", true);
  } catch (e) { flash(String(e.message || e), false); }
}

async function tmDelete() {
  const m = tmSelected();
  if (!m) { flash("先选一个末端模型", false); return; }
  if (!confirm(`删除末端模型「${m.name}」？（文件会删掉；用到它的 TCP 点不受影响，只是三维里不再显示模型）`)) return;
  try {
    const d = await post("/api/tcp/tool-models/delete", { name: m.name });
    toolModel.list = d.list || [];
    $("tm-select").value = "";
    tmPickStop();
    tmClearPicks();
    tmRender();
    flash(d.message || "已删除", true);
  } catch (e) { flash(String(e.message || e), false); }
}

// ---------- 选点 ----------
const TM_NEED = { single: 1, mid: 2, circle: 3 };

function tmCircumcenter(a, b, c) {
  const sub = (p, q) => [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
  const cross = (p, q) => [p[1] * q[2] - p[2] * q[1], p[2] * q[0] - p[0] * q[2], p[0] * q[1] - p[1] * q[0]];
  const dot = (p, q) => p[0] * q[0] + p[1] * q[1] + p[2] * q[2];
  const ab = sub(b, a);
  const ac = sub(c, a);
  const n = cross(ab, ac);
  const nn = dot(n, n);
  if (nn < 1e-14) return null; // 三点共线
  const t1 = cross(n, ab).map((v) => v * dot(ac, ac));
  const t2 = cross(ac, n).map((v) => v * dot(ab, ab));
  return [0, 1, 2].map((i) => a[i] + (t1[i] + t2[i]) / (2 * nn));
}

function tmPickText() {
  const mode = $("tm-pick-mode").value;
  const need = TM_NEED[mode];
  const f = (p) => `[${p.map((v) => (v * 1000).toFixed(1)).join(", ")}]`;
  if (!toolModel.picks.length) return toolModel.picking ? `选点中：在模型上左键点 ${need} 下` : "还没选点";
  let t = `已点 ${toolModel.picks.length}/${need}：${toolModel.picks.map(f).join("、")} mm`;
  if (toolModel.result) t += ` → TCP 点（腕系）${f(toolModel.result)} mm`;
  else if (toolModel.picks.length >= need && mode === "circle") t += " → 三点几乎共线，算不出圆心，清掉重点";
  return t;
}

function tmUpdatePicks() {
  const mode = $("tm-pick-mode").value;
  const need = TM_NEED[mode];
  const p = toolModel.picks;
  toolModel.result = null;
  if (p.length >= need) {
    if (mode === "single") toolModel.result = p[0];
    else if (mode === "mid") toolModel.result = [0, 1, 2].map((i) => (p[0][i] + p[1][i]) / 2);
    else toolModel.result = tmCircumcenter(p[0], p[1], p[2]);
  }
  $("tm-pick-now").textContent = tmPickText();
  const m = tmSelected();
  window.RobotView?.setPickMarkers?.(m ? m.arm : "right", p, toolModel.result);
}

function tmClearPicks() {
  toolModel.picks = [];
  tmUpdatePicks();
}

function tmPickStop() {
  if (!toolModel.picking) return;
  toolModel.picking = false;
  window.RobotView?.setPickMode?.(null);
  $("btn-tm-pick").textContent = "开始选点";
  $("btn-tm-pick").classList.remove("on");
  $("tm-pick-now").textContent = tmPickText();
}

function tmPickStart() {
  const m = tmSelected();
  if (!m) { flash("先选一个末端模型（三维里要挂着它才能点）", false); return; }
  const view = window.RobotView;
  if (!view?.hasToolModel?.(m.arm)) { flash("模型还没挂到三维里，稍等一下再点", false); return; }
  toolModel.picking = true;
  $("btn-tm-pick").textContent = "结束选点";
  $("btn-tm-pick").classList.add("on");
  view.setPickMode((hit) => {
    if (!hit) { flash("没点到末端模型", false); return; }
    if (hit.arm !== m.arm) { flash("点到的是另一只手的模型", false); return; }
    const need = TM_NEED[$("tm-pick-mode").value];
    // 点满了再点：从头开始新的一组
    if (toolModel.picks.length >= need) toolModel.picks = [];
    toolModel.picks.push(hit.wrist_m);
    tmUpdatePicks();
  });
  $("tm-pick-now").textContent = tmPickText();
}

async function tmTcpSave() {
  const m = tmSelected();
  if (!m) { flash("先选一个末端模型", false); return; }
  if (!toolModel.result) { flash("先在模型上选出 TCP 点", false); return; }
  const name = ($("tm-tcp-name").value || "").trim();
  if (!name) { flash("给 TCP 起个名字", false); return; }
  const body = {
    name, arm: m.arm, tool_model: m.name,
    tcp_mm: toolModel.result.map((v) => Math.round(v * 10000) / 10),
    pick: { mode: $("tm-pick-mode").value, points_mm: toolModel.picks.map((p) => p.map((v) => Math.round(v * 10000) / 10)),
            mount: tmMountFromFields(), unit: m.unit },
  };
  try {
    let d = await post("/api/tcp/new-point", body).catch((e) => ({ ok: false, error: String(e.message || e) }));
    if (!d.ok && /已存在/.test(d.error || "")) {
      if (!confirm(`TCP「${name}」已存在，覆盖？`)) return;
      d = await tcpPost("/api/tcp/new-point", { ...body, force: true });
    } else if (d.ok) {
      renderTcp(d);
      if (d.runtime) renderRuntimeConfig(d.runtime);
    } else {
      throw new Error(d.error);
    }
    tmPickStop();
    flash(d.message || "已保存", true);
    tmRender();
  } catch (e) { flash(String(e.message || e), false); }
}

if ($("tm-select")) {
  $("tm-select").addEventListener("change", () => {
    tmPickStop();
    tmClearPicks();
    tmFillFields(tmSelected());
    toolModel.shown = { left: "", right: "" };
    tmRender();
    tmFillBoxFields();
  });
  ["tm-mx", "tm-my", "tm-mz", "tm-axis", "tm-spin", "tm-ty", "tm-tz", "tm-unit"].forEach((id) => {
    $(id).addEventListener("input", () => {
      const m = tmSelected();
      if (m && id === "tm-unit") m.unit = $("tm-unit").value; // 预览先按新单位，保存时才写回
      tmSyncView();
      if (toolModel.picks.length) tmClearPicks(); // 模型挪了，旧点不再在模型上
    });
  });
  $("tm-pick-mode").addEventListener("change", () => tmClearPicks());
  $("btn-tm-upload").onclick = () => tmUpload();
  $("btn-tm-delete").onclick = () => tmDelete();
  $("btn-tm-mount-save").onclick = () => tmMountSave();
  $("btn-tm-spin-90").onclick = () => {
    const v = (Number($("tm-spin").value) || 0) + 90;
    $("tm-spin").value = ((v + 180) % 360 + 360) % 360 - 180; // 落在 −180..180
    tmSyncView();
    if (toolModel.picks.length) tmClearPicks();
  };
  $("btn-tm-preset-0").onclick = () => {
    ["tm-mx", "tm-my", "tm-mz", "tm-spin", "tm-ty", "tm-tz"].forEach((id) => { $(id).value = 0; });
    tmSyncView();
    if (toolModel.picks.length) tmClearPicks();
  };
  $("btn-tm-pick").onclick = () => (toolModel.picking ? tmPickStop() : tmPickStart());
  $("btn-tm-pick-clear").onclick = () => tmClearPicks();
  $("btn-tm-tcp-save").onclick = () => tmTcpSave();
  $("btn-tm-box-add").onclick = () => tmBoxAdd();
  $("btn-tm-box-save").onclick = () => tmBoxSave();
  $("btn-tm-box-reset").onclick = () => { tmFillBoxFields(); tmSyncView(); };
  ["tm-box-l", "tm-box-w", "tm-box-e"].forEach((id) => {
    $(id).addEventListener("input", () => {
      const m = tmSelected();
      const i = tmBoxIndex(m);
      if (i < 0) return;
      toolModel.boxEdit = { model: m.name, index: i };
      tmSyncView();
    });
  });
  $("tm-box-tcp").addEventListener("change", () => { tmFillBoxFields(); tmSyncView(); });
  $("btn-tm-box-clear").onclick = () => tmBoxClear();
  $("tm-file").addEventListener("change", () => {
    const f = $("tm-file").files?.[0];
    if (f && /\.zip$/i.test(f.name)) $("tm-unit").value = "m";
    if (f && !$("tm-name").value) $("tm-name").value = f.name.replace(/\.(stl|zip)$/i, "");
  });
  tmRefresh();
  window.addEventListener("robot-view-ready", () => { toolModel.shown = { left: "", right: "" }; tmSyncView(); });
  // 三维模型异步载入：载好之前同步不了，隔一会儿再试
  const retry = setInterval(() => {
    if (window.RobotView?.ready) { clearInterval(retry); toolModel.shown = { left: "", right: "" }; tmSyncView(); }
  }, 500);
}
