// 12-workflow-report.js —— 工作流「识别-末端到位」单次报告的记录器
// 勾了「记录本次报告」：跑的时候只往内存里记（各步、各小段的起止时刻、后端回的分段耗时和误差），
// 不画图、不落盘；一轮跑完（或停止 / 复位）才交给后端 /api/workflow/report/save 存 JSON + 出带图表的 HTML。

const WF_REC_STORE = "rdp.wfDg.report";
let wfRec = null;      // 当前这一轮：{ t0, started_at, steps, saved }

function wfRecOn() {
  return !!$("wf-dg-report")?.checked;
}

// 带本机时区偏移的 ISO 时间（报告按浏览器这边的本地时间显示）
function wfRecLocalIso(d = new Date()) {
  const pad = (n) => String(Math.floor(Math.abs(n))).padStart(2, "0");
  const off = -d.getTimezoneOffset();
  return `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())}T${pad(d.getHours())}:${pad(d.getMinutes())}:`
    + `${pad(d.getSeconds())}${off >= 0 ? "+" : "-"}${pad(off / 60)}:${pad(off % 60)}`;
}

function wfRecNow() {
  return wfRec ? (performance.now() - wfRec.t0) / 1000 : 0;
}

// 当前关节限速（底栏速度滑条，rad/s）：工作流各段运动都按它走
function wfRecSpeed() {
  const v = Number(window.lastCtrl?.max_speed_rad_s);
  return Number.isFinite(v) ? v : null;
}

function wfRecParams() {
  const { ox, oy, oz, hz } = wfDgReadOffset();
  const speeds = (wfRec?.steps || []).map((s) => s.speed_rad_s).filter((v) => v != null);
  return {
    max_speed_rad_s: speeds.length ? speeds[0] : wfRecSpeed(),
    speed_changed: speeds.some((v) => Math.abs(v - speeds[0]) > 1e-6),
    arm: wfDgArm(),
    tcp: window.lastTcpName || "",
    start_pose: wfDgStartName() || "（不走）",
    work_pose: ($("wf-dg-wp")?.value || "").trim(),
    detect_query: ($("wf-dg-params")?.value || "").trim() || "（无）",
    offset_mm: [ox, oy, oz],
    lift_dz_mm: hz,
    refine: !($("wf-dg-refine") && !$("wf-dg-refine").checked),
    retreat: !!$("wf-dg-retreat")?.checked,
    suck: !!$("wf-dg-suck")?.checked,
    suck_s: wfDgSuckSeconds(),
  };
}

// 一步开始：新一轮从 ⓪ 开始（或中途才勾上时从当前步开始）。返回这一步的记录（没勾记录时为 null）
function wfRecBeginStep(index, name) {
  if (!wfRecOn()) return null;
  if (index === 0 && wfRec && !wfRec.saved && wfRec.steps.length) wfRecFinish("未完成");
  if (!wfRec || wfRec.saved) {
    wfRec = { t0: performance.now(), started_at: wfRecLocalIso(), steps: [], saved: false };
  }
  // 各步各记各的（② 和 ① 可以同时跑）：步函数拿 wfRecScope(这一步) 记
  const step = { index, name, start_s: wfRecNow(), subs: [], data: {}, ok: true, speed_rad_s: wfRecSpeed() };
  wfRec.steps.push(step);
  return step;
}

function wfRecEndStep(s, result, err) {
  if (!s) return;
  s.dur_s = wfRecNow() - s.start_s;
  if (err) {
    s.ok = false;
    s.error = String(err.message || err);
  } else if (result === null) {
    s.skipped = true;
    s.note = s.index === 0 ? "没选起手点位" : "没勾「碰点后回提升点」";
  }
}

function wfRecDataTo(step, obj) {
  if (step) Object.assign(step.data, obj);
}

function wfRecPushTo(step, name, kind, start_s, dur_s, detail) {
  if (!step || !(dur_s > 0)) return;
  step.subs.push({ name, kind, start_s, dur_s, detail: detail || "" });
}

// 计时一个前端动作（一次请求 / 一次等待）
async function wfRecSubTo(step, name, kind, fn, detailFn) {
  if (!step) return fn();
  const a = wfRecNow();
  try {
    const r = await fn();
    wfRecPushTo(step, name, kind, a, wfRecNow() - a, detailFn ? detailFn(r) : "");
    return r;
  } catch (e) {
    wfRecPushTo(step, `${name}（失败）`, kind, a, wfRecNow() - a, String(e.message || e));
    throw e;
  }
}

// 一次请求，后端回了分段耗时：从请求开始按顺序排开，剩下的算「通信 / 其它」
function wfRecSplitTo(step, a, total, segs, restName) {
  let t = a;
  for (const [name, kind, dur, detail] of segs) {
    const d = Number(dur);
    if (!(d > 0)) continue;
    wfRecPushTo(step, name, kind, t, d, detail);
    t += d;
  }
  const rest = a + total - t;
  if (rest > 0.0005) wfRecPushTo(step, restName || "通信 / 测量 / 其它", "io", t, rest, "请求总时长减去后端各段");
}

const mm2 = (v) => (Number.isFinite(Number(v)) ? `${Number(v).toFixed(2)} mm` : "—");
const deg2 = (v) => (Number.isFinite(Number(v)) ? `${Number(v).toFixed(2)}°` : "—");

// 运动类请求：⓪ 单姿态 / ① 工作姿态（timing 平铺）、③ ④ 去点（timing.passes 每一趟）
async function wfRecMotionTo(step, label, fn) {
  if (!step) return fn();
  const a = wfRecNow();
  let d;
  try {
    d = await fn();
  } catch (e) {
    wfRecPushTo(step, `${label}（失败）`, "io", a, wfRecNow() - a, String(e.message || e));
    throw e;
  }
  const total = wfRecNow() - a;
  const tm = d?.timing || {};
  const segs = [];
  if (Array.isArray(tm.passes)) {
    if (tm.ik_via_s != null) segs.push(["逆解：提升点（含可平转搜索）", "compute", tm.ik_via_s, `规划误差 ${mm2(d.via_plan_miss_mm)}`]);
    segs.push([tm.ik_reused ? "逆解：目标点（复用 ③ 的解，只复核）" : "逆解：目标点", "compute", tm.ik_target_s,
      `规划误差 ${mm2(d.plan_miss_mm)}`]);
    tm.passes.forEach((p, k) => {
      const tag = k === 0 ? "" : `补偿 ${k}：`;
      if (k > 0) segs.push([`${tag}逆解`, "compute", p.ik_s, ""]);
      segs.push([`${tag}碰撞检查 / 绕行规划`, "plan", p.plan_s, p.detour ? "直线会碰，走了绕行" : ""]);
      const vp = p.via_pass;
      if (k === 0 && vp && vp.at_s > 0 && vp.at_s < p.move_s) {
        segs.push(["运动：去提升点", "move", vp.at_s, `擦过提升点最近 ${mm2(vp.closest_mm)}`]);
        segs.push(["运动：提升点 → 目标点", "move", p.move_s - vp.at_s, ""]);
      } else {
        segs.push([`${tag}运动`, "move", p.move_s, ""]);
      }
      segs.push([`${tag}等停稳`, "settle", p.still_s,
        `到位误差 ${mm2(p.measured_miss_mm)}，姿态 ${deg2(p.ori_deg)}${p.settle_timed_out ? "（等停稳超时）" : ""}`]);
    });
  } else {
    segs.push(["准备（读状态 / 正解）", "io", tm.prep_s, ""]);
    segs.push(["逆解", "compute", tm.ik_s, `规划误差 ${mm2(d?.plan_miss_mm)}`]);
    segs.push(["碰撞检查 / 绕行规划", "plan", tm.plan_s, d?.detour ? "直线会碰，走了绕行" : ""]);
    segs.push(["运动", "move", tm.move_s, ""]);
    segs.push(["等停稳", "settle", tm.still_s, `到位误差 ${mm2(d?.measured_miss_mm)}，姿态 ${deg2(d?.measured_ori_deg)}`]);
    segs.push(["复核到位 + 锁定", "io", tm.verify_s, ""]);
  }
  wfRecSplitTo(step, a, total, segs, tm.total_s != null ? "通信 / 页面（请求往返）" : null);
  const keep = ["plan_miss_mm", "plan_ori_deg", "measured_miss_mm", "measured_ori_deg", "measured_before_mm",
    "refine_passes", "err_vec_mm", "settle_timed_out", "timing", "via_plan_miss_mm", "via_plan_ori_deg",
    "target_mm", "measured_tcp_mm", "via_target_mm", "start_tcp_mm", "travel_mm", "offset_mm", "ik_note", "joint_diff_deg"];
  const data = {};
  keep.forEach((k) => { if (d && d[k] !== undefined) data[k] = d[k]; });
  data.detour = !!d?.detour;
  wfRecDataTo(step, data);
  return d;
}

// ② 点位获取：后端回了 YOLO / 取图 / 双目 / 网格各段
async function wfRecDetectPointsTo(step, fn) {
  if (!step) return fn();
  const a = wfRecNow();
  const p = await fn();
  const total = wfRecNow() - a;
  const tm = p?.timing || {};
  wfRecSplitTo(step, a, total, [
    ["YOLO 识别（调试口 /pose）", "sense", tm.yolo_pose_s, ""],
    ["取左右图", "sense", tm.images_s, ""],
    ["SGBM 双目深度", "compute", tm.stereo_s, ""],
    ["网格采样 + 变到躯干系", "compute", tm.grid_s,
      `缺深度点 左 ${p?.meta?.missing_left ?? "?"} / 右 ${p?.meta?.missing_right ?? "?"}`],
  ]);
  return p;
}

// 一步的记录器：各步函数都通过它记，两步同时跑也各记各的（step 为 null = 没勾记录，全部直通）
function wfRecScope(step) {
  return {
    step,
    sub: (name, kind, fn, detailFn) => wfRecSubTo(step, name, kind, fn, detailFn),
    busy: (arm) => wfRecSubTo(step, "确认手空闲", "io", () => armBusyReasonFresh(arm)),
    motion: (label, fn) => wfRecMotionTo(step, label, fn),
    detectPoints: (fn) => wfRecDetectPointsTo(step, fn),
    data: (obj) => wfRecDataTo(step, obj),
  };
}

async function wfRecFinish(status) {
  const rec = wfRec;
  if (!rec || rec.saved || !rec.steps.length) return;
  rec.saved = true;
  const report = {
    status,
    started_at: rec.started_at,
    finished_at: wfRecLocalIso(),
    total_s: (performance.now() - rec.t0) / 1000,
    params: wfRecParams(),
    steps: rec.steps,
  };
  try {
    const d = await post("/api/workflow/report/save", { report });
    flash(`${d.message}（${status}）`, true);
    wfRecRenderList();
  } catch (e) {
    rec.saved = false;
    flash(`报告没存上：${e.message || e}`, false);
  }
}

async function wfRecRenderList() {
  const box = $("wf-dg-report-list");
  if (!box) return;
  let list = [];
  try {
    list = (await post("/api/workflow/report/list", { limit: 5 })).reports || [];
  } catch (e) {
    return;
  }
  box.textContent = "";
  if (!list.length) return;
  box.append("最近报告：");
  list.forEach((r, i) => {
    const a = document.createElement("a");
    a.href = r.url;
    a.target = "_blank";
    a.rel = "noopener";
    const t = Number(r.total_s);
    const m = Number(r.touch_mm);
    a.textContent = `${r.id}（${r.status || ""}${Number.isFinite(t) ? ` · ${t.toFixed(1)} s` : ""}`
      + `${Number.isFinite(m) ? ` · 碰点 ${m.toFixed(2)} mm` : ""}）`;
    if (i) box.append(" · ");
    box.append(a);
  });
}

if ($("wf-dg-report")) {
  try { $("wf-dg-report").checked = localStorage.getItem(WF_REC_STORE) === "1"; } catch (e) { /* 存储不可用就默认不勾 */ }
  $("wf-dg-report").addEventListener("change", () => {
    try { localStorage.setItem(WF_REC_STORE, $("wf-dg-report").checked ? "1" : "0"); } catch (e) { /* 忽略 */ }
  });
  wfRecRenderList();
}
