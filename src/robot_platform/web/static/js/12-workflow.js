// 12-workflow.js —— 工作流：识别中心后到工作姿态 / 中心点（逐步或自动）
// 由 web/static/js/ 下各文件按文件名顺序拼成 /static/app.js（同一个脚本作用域）。

/* —— 工作流：识别-末端到位 ——
 * next: 下一步要跑的索引 0..4（0 = 起手点位，没选就直接跳过；4 = 吸 + 回提升点，没勾就跳过）；跑完后 finished=true，按钮变「完成」。
 * 「完成」只复位；「停止」仅在 busy 时可用，急停本卡进行中动作后复位。
 * 「自动继续」从当前 next 接着跑到结束。
 */
window.wfDetectGoto = {
  next: 0,
  finished: false,
  center_m: null,
  center_lift_mm: null,  // ② 识别时的立柱读数：中心存在躯干系，之后立柱一动它就过时
  via_q: null,           // ③ 解出来的提升点关节角：④ 回同一个提升点直接用它，不再解一遍逆解
  busy: false,
  abort: false,
};

const WF_DG_STEP_COUNT = 5;
// ② 之后立柱动了超过这么多（mm），③ / ④ 就不走、要求重新识别
const WF_DG_LIFT_TOL_MM = 3;

// 现在的立柱读数（mm），直接问后端拿最新的；没有立柱 / 没读数 / 读数超过 1 s 没更新返回 null
// （走只读立柱的轻接口：整个 /api/scene 一次要 1 s 以上，一轮读 4 次能占掉总时长的四分之一）
async function wfDgLiftNowMm() {
  try {
    const res = await fetch("/api/lift/height", { cache: "no-store" });
    const d = await res.json();
    const v = Number(d?.height_mm);
    const age = Number(d?.age_s);
    return !d?.available || !Number.isFinite(v) || !(age < 1.0) ? null : v;
  } catch (e) {
    return null;
  }
}

// ③ / ④ 前查：识别中心是在躯干系记的，② 之后升降过立柱，物体在躯干系里就挪了同样的量
async function wfDgCheckLiftSinceDetect(tag) {
  const then = window.wfDetectGoto.center_lift_mm;
  if (then == null) return;
  const now = await wfDgLiftNowMm();
  if (now == null) throw new Error(`${tag}：读不到立柱高度，没法确认 ② 之后立柱没动过；稍后再试`);
  const moved = now - then;
  if (Math.abs(moved) > WF_DG_LIFT_TOL_MM) {
    throw new Error(`${tag}：② 识别之后立柱${moved > 0 ? "升" : "降"}了 ${Math.abs(moved).toFixed(1)} mm`
      + `（识别时 ${then.toFixed(1)} mm，现在 ${now.toFixed(1)} mm），识别中心已经过时，手没动。`
      + "请重新跑 ② 识别，之后别再升降立柱");
  }
}

const WF_DG_PHASES = ["待开始", "⓪ 已起手", "① 姿态已锁", "② 已识别", "③ 已碰点", "已完成"];

const WF_DG_STEP_NAMES = ["⓪ 起手点位", "① 工作姿态", "② 识别中心", "③ 经提升点碰点", "④ 吸 + 回提升点"];

// 起手点位：单姿态名，存在浏览器里（本机偏好）；没存过默认「原始吸盘位」
const WF_DG_START_STORE = "rdp.wfDg.start";
const WF_DG_START_DEFAULT = "原始吸盘位";

function wfDgStartName() {
  return ($("wf-dg-start")?.value || "").trim();
}

function wfDgStartSaved() {
  try {
    const v = localStorage.getItem(WF_DG_START_STORE);
    return v == null ? WF_DG_START_DEFAULT : v;
  } catch (e) {
    return WF_DG_START_DEFAULT;
  }
}

async function wfDgRefreshStart() {
  const sel = $("wf-dg-start");
  if (!sel || document.activeElement === sel) return;
  try {
    const d = await post("/api/single-pose/list", {});
    const rows = (d.list || []).map((p) => ({
      value: p.name,
      label: `${ARM_SIDE[p.arm] || ""}手 · ${p.name}`,
    }));
    writeOptions(sel, "（不起手，直接调工作姿态）", rows, sel.options.length ? sel.value : wfDgStartSaved());
  } catch (e) {
    /* 列表拿不到就保持原样；跑到 ⓪ 时会报错 */
  }
}

function wfDgReadOffset() {
  const n = (id, fallback = 0) => {
    const v = Number($(id)?.value);
    return Number.isFinite(v) ? v : fallback;
  };
  return {
    ox: n("wf-dg-ox"),
    oy: n("wf-dg-oy"),
    oz: n("wf-dg-oz"),
    hz: n("wf-dg-hz", 20),
  };
}

function wfDgSyncAimNote() {
  const el = $("wf-dg-aim-note");
  if (!el) return;
  const { ox, oy, oz, hz } = wfDgReadOffset();
  el.textContent =
    `③ 先经提升点 Δ[${ox}, ${oy}, ${oz + hz}]，不停直接去碰点 Δ[${ox}, ${oy}, ${oz}]` +
    ($("wf-dg-retreat")?.checked ? ` · ④ ${$("wf-dg-suck")?.checked ? `吸 ${wfDgSuckSeconds()} s 后` : ""}回提升点` : "");
  const c = window.wfDetectGoto.center_m;
  if (c && window.RobotView?.setSpatialAim) {
    window.RobotView.setSpatialAim([
      c[0] + ox / 1000,
      c[1] + oy / 1000,
      c[2] + oz / 1000,
    ]);
  }
}

function wfDgSetNote(text) {
  const el = $("wf-dg-note");
  if (el) el.textContent = text;
}

function wfDgSyncUi() {
  const st = window.wfDetectGoto;
  const btn = $("btn-wf-dg-step");
  const btnAll = $("btn-wf-dg-all");
  const btnStop = $("btn-wf-dg-stop");
  const badge = $("wf-dg-phase");
  if (btn) {
    if (st.finished) btn.textContent = "完成";
    else if (st.next === 0) btn.textContent = "开始";
    else btn.textContent = "下一步";
    btn.disabled = !!st.busy;
  }
  // 已完成时「自动继续」= 复位后从 ⓪ 开始新一轮，不必先点「完成」
  if (btnAll) btnAll.disabled = !!st.busy;
  // 进行中可急停；已跑过至少一步（含已完成）也可点停止复位，不必硬点「下一步」
  if (btnStop) btnStop.disabled = !(st.busy || st.next > 0 || st.finished);
  if (badge) {
    if (st.finished) badge.textContent = WF_DG_PHASES[WF_DG_STEP_COUNT];
    else badge.textContent = WF_DG_PHASES[Math.min(st.next, WF_DG_STEP_COUNT - 1)];
  }
}

function wfDgResetToStart(noteText) {
  const st = window.wfDetectGoto;
  st.next = 0;
  st.finished = false;
  st.abort = false;
  if (typeof wfRecFinish === "function") wfRecFinish(st.abort || /停止/.test(String(noteText || "")) ? "已停止" : "未完成");
  st.center_m = null;
  st.center_lift_mm = null;
  st.via_q = null;
  if (window.RobotView?.setWorkflowPoint) window.RobotView.setWorkflowPoint(null);
  if (window.RobotView?.setSpatialAim) window.RobotView.setSpatialAim(null);
  wfDgSyncAimNote();
  wfDgSyncUi();
  if (noteText) wfDgSetNote(noteText);
}

function wfDgCheckAbort() {
  if (window.wfDetectGoto.abort) {
    const err = new Error("__wf_abort__");
    err.wfAbort = true;
    throw err;
  }
}

function wfDgCenterFromDetect(d) {
  if (Array.isArray(d?.center_m) && d.center_m.length >= 3) {
    return d.center_m.map(Number);
  }
  const xyz = d?.center_xyz;
  if (Array.isArray(xyz) && xyz.length >= 3) {
    return [Number(xyz[0]), Number(xyz[1]), Number(xyz[2])];
  }
  return null;
}

function wfDgFormatGoto(d, tag) {
  const plan = Number(d.plan_miss_mm ?? d.miss_mm);
  const meas = Number(d.measured_miss_mm);
  const nRef = Number(d.refine_passes) || 0;
  const before = Number(d.measured_before_mm);
  let text = `${tag}`;
  if (Array.isArray(d.offset_mm)) {
    text += ` Δ[${d.offset_mm.map((v) => Number(v).toFixed(1)).join(", ")}]`;
  }
  text += ` · 规划 ${Number.isFinite(plan) ? plan.toFixed(2) : "?"} mm`;
  if (Number.isFinite(meas)) {
    if (Number.isFinite(before) && nRef > 0) {
      text += ` · 修正前 ${before.toFixed(2)} → ${nRef} 步后 ${meas.toFixed(2)} mm`;
    } else {
      text += ` · 实测 ${meas.toFixed(2)} mm`;
    }
  }
  return text;
}

async function wfDgStepStart(R = wfRecScope(null)) {
  const name = wfDgStartName();
  if (!name) {
    wfDgSetNote("⓪ 没选起手点位，跳过");
    return null;
  }
  const pose = (await R.sub("读单姿态列表", "io", () => post("/api/single-pose/list", {}))).list?.find((p) => p.name === name);
  if (!pose) throw new Error(`没有单姿态「${name}」`);
  if (window.lastTcpArm && pose.arm !== window.lastTcpArm) {
    throw new Error(`起手点位「${name}」是${ARM_SIDE[pose.arm] || ""}手的，`
      + `和当前 TCP 的${ARM_SIDE[window.lastTcpArm] || ""}手不一致`);
  }
  const busy = await R.busy(pose.arm);
  if (busy) throw new Error(busy);
  wfDgCheckAbort();
  wfDgSetNote(`⓪ 走到起手点位「${name}」…`);
  const d = await R.motion("走到起手点位", () => post("/api/single-pose/goto", { name }));
  wfDgCheckAbort();
  const text = `⓪ ${d.message || `已到「${name}」`}`;
  wfDgSetNote(text);
  flash(text, true);
  return d;
}

async function wfDgStepPose(R = wfRecScope(null)) {
  const name = ($("wf-dg-wp")?.value || "").trim();
  if (!name) throw new Error("先选择工作姿态");
  if (!window.lastTcpName) throw new Error("先调用一套 TCP");
  // 工作流跟着 TCP 卡片当前那套 TCP 的手走（工作姿态也记着是哪只手的）
  const busy = await R.busy(window.lastTcpArm);
  if (busy) throw new Error(busy);
  wfDgCheckAbort();
  wfDgSetNote("① 调用并锁定工作姿态…");
  const d = await R.motion("调用并锁定工作姿态", () => workPosePost("/api/work-pose/load", {
    name,
    tcp_name: window.lastTcpName,
    arm: window.lastTcpArm,
  }));
  wfDgCheckAbort();
  if (!d.ok) throw new Error(d.error || "工作姿态失败");
  if (window.wfDetectGoto) window.wfDetectGoto.arm = d.arm || window.lastTcpArm;
  const text =
    d.message
    || `① 已锁定「${name}」· 位置 ${Number(d.measured_miss_mm || 0).toFixed(1)} mm · 姿态 ${Number(d.measured_ori_deg || 0).toFixed(1)}°`;
  wfDgSetNote(text);
  flash(text, true);
  return d;
}

async function wfDgStepDetect(R = wfRecScope(null)) {
  const params = ($("wf-dg-params")?.value || "").trim();
  const body = {};
  if (params) body.query = params;
  wfDgCheckAbort();
  // 识别前后各读一次立柱：识别途中立柱在动，中心就说不清是哪个高度下的
  const liftBefore = await R.sub("读立柱高度（识别前）", "io", () => wfDgLiftNowMm());
  wfDgSetNote("② 点位获取…");
  const p = await R.detectPoints(() => detectLocalize("/api/detect/points", body, "工作流：点位获取中…"));
  wfDgCheckAbort();
  if (!p || !p.ok) throw new Error(p?.error || "点位获取失败");
  wfDgSetNote("② 校准…");
  const c = await R.sub("校准（RANSAC 平面 + 剔除离群点）", "compute",
    () => detectLocalize("/api/detect/calibrate", {}, "工作流：校准中…"),
    (r) => (r?.meta ? `平面 RMS ${mm2(r.meta.plane_rms_mm)}，最大 ${mm2(r.meta.plane_max_mm)}，`
      + `保留 ${r.meta.plane_kept ?? "?"} / 丢 ${r.meta.plane_dropped ?? "?"} 点` : ""));
  wfDgCheckAbort();
  if (!c || !c.ok) throw new Error(c?.error || "校准失败");
  wfDgSetNote("② 中心点提取…");
  const ctr = await R.sub("中心点提取", "compute", () => detectLocalize("/api/detect/center", {}, "工作流：提取中心…"));
  wfDgCheckAbort();
  if (!ctr || !ctr.ok) throw new Error(ctr?.error || "中心点提取失败");
  const center = wfDgCenterFromDetect(ctr);
  if (!center || center.some((v) => !Number.isFinite(v))) {
    throw new Error("没有得到有效中心点");
  }
  const liftAfter = await R.sub("读立柱高度（识别后）", "io", () => wfDgLiftNowMm());
  if (liftBefore != null && liftAfter != null && Math.abs(liftAfter - liftBefore) > WF_DG_LIFT_TOL_MM) {
    throw new Error(`② 识别途中立柱动了 ${Math.abs(liftAfter - liftBefore).toFixed(1)} mm，中心不可信：等立柱停稳再重新识别`);
  }
  window.wfDetectGoto.center_m = center;
  window.wfDetectGoto.center_lift_mm = liftAfter;
  window.wfDetectGoto.via_q = null;
  R.data({
    meta: ctr.meta || c.meta || p.meta || {},
    center_mm: center.map((v) => Number((v * 1000).toFixed(1))),
    lift_mm: liftAfter == null ? null : Number(liftAfter.toFixed(1)),
    points_timing: p.timing || null,
  });
  if (window.RobotView?.setWorkflowPoint) window.RobotView.setWorkflowPoint(center);
  wfDgSyncAimNote();
  const mm = center.map((v) => (v * 1000).toFixed(1));
  const text = `② 完成 · 浅蓝临时点 [${mm.join(", ")}] mm`;
  wfDgSetNote(text);
  flash(text, true);
  return center;
}

function wfDgSuckSeconds() {
  const v = Number($("wf-dg-suck-s")?.value);
  return Number.isFinite(v) ? Math.max(0, Math.min(30, v)) : 1;
}

function wfDgArm() {
  return (window.wfDetectGoto && window.wfDetectGoto.arm) || window.lastTcpArm;
}

// ③ 经提升点碰点：先到「中心 + 偏置 + 提升」，不停直接接着去「中心 + 偏置」（中间不等停稳、不做误差补偿）；
// 去提升点那段查外部障碍，提升点 → 碰点那段要碰到物体，只查自碰撞。误差补偿（勾了的话）只在碰点做。
async function wfDgStepTouch(R = wfRecScope(null)) {
  const center = window.wfDetectGoto.center_m;
  if (!center) throw new Error("还没有识别中心，先跑识别步骤");
  const arm = wfDgArm();
  const busy = await R.busy(arm);
  if (busy) throw new Error(busy);
  await R.sub("确认 ② 之后立柱没动", "io", () => wfDgCheckLiftSinceDetect("③ 经提升点碰点"));
  const { ox, oy, oz, hz } = wfDgReadOffset();
  const refine = !($("wf-dg-refine") && !$("wf-dg-refine").checked);
  const tag = "③ 经提升点碰点";
  wfDgCheckAbort();
  wfDgSetNote(`${tag} 走点中…`);
  const d = await R.motion("经提升点碰点", () => post("/api/points/goto-xyz", {
    arm,
    point_m: center,
    via_offset_mm: [ox, oy, oz + hz],
    via_external: true,
    offset_mm: [ox, oy, oz],
    external: false,
    refine,
  }));
  wfDgCheckAbort();
  if (!d.ok) throw new Error(d.error || `${tag} 失败`);
  window.wfDetectGoto.via_q = Array.isArray(d.via_q_rad) ? { arm, q: d.via_q_rad, offset: [ox, oy, oz + hz] } : null;
  const text = wfDgFormatGoto(d, tag);
  wfDgSetNote(text);
  flash(text, true);
  return d;
}

// ④ 吸 + 回提升点（可不勾）：吸盘吸（可不勾）→ 等几秒 → 回「中心 + 偏置 + 提升」（这一段从物体上离开，也不看外部障碍）
async function wfDgStepRetreat(R = wfRecScope(null)) {
  if (!$("wf-dg-retreat")?.checked) {
    wfDgSetNote("④ 没勾「碰点后回提升点」，跳过");
    return null;
  }
  const center = window.wfDetectGoto.center_m;
  if (!center) throw new Error("还没有识别中心，先跑识别步骤");
  const arm = wfDgArm();
  if ($("wf-dg-suck")?.checked) {
    wfDgCheckAbort();
    wfDgSetNote("④ 吸盘吸…");
    const s = await R.sub("吸盘吸（发指令）", "io",
      () => post("/api/suction/suck", {}).catch((e) => ({ ok: false, error: String(e.message || e) })));
    if (!s.ok) throw new Error(`吸盘吸失败：${s.error || "没反应"}（手停在碰点，没往回走）`);
    if (typeof renderSuction === "function" && s.suction) renderSuction(s.suction);
    const t = wfDgSuckSeconds();
    await R.sub(`吸附等待（设定 ${t} s）`, "wait", async () => {
      const t0 = Date.now();
      while (Date.now() - t0 < t * 1000) {
        wfDgCheckAbort();
        wfDgSetNote(`④ 已吸，等 ${Math.max(0, t - (Date.now() - t0) / 1000).toFixed(1)} s 后回提升点…`);
        await new Promise((r) => setTimeout(r, 100));
      }
    });
  }
  const busy = await R.busy(arm);
  if (busy) throw new Error(busy);
  await R.sub("确认 ② 之后立柱没动", "io", () => wfDgCheckLiftSinceDetect("④ 回提升点"));
  const { ox, oy, oz, hz } = wfDgReadOffset();
  const back = [ox, oy, oz + hz];
  // ③ 解过同一个提升点：直接用那组关节角（后端按正解复核，偏了才重解）
  const via = window.wfDetectGoto.via_q;
  const hint = via && via.arm === arm && via.offset.every((v, k) => Math.abs(v - back[k]) < 1e-6) ? via.q : null;
  wfDgCheckAbort();
  wfDgSetNote("④ 回提升点…");
  const d = await R.motion("回提升点", () => post("/api/points/goto-xyz", {
    arm,
    point_m: center,
    offset_mm: back,
    external: false,
    refine: false,
    ...(hint ? { q_hint_rad: hint } : {}),
  }));
  wfDgCheckAbort();
  if (!d.ok) throw new Error(d.error || "④ 回提升点失败");
  let text = wfDgFormatGoto(d, $("wf-dg-suck")?.checked ? "④ 吸后回提升点" : "④ 回提升点");
  if ($("wf-dg-weigh")?.checked && typeof weighMeasure === "function") {
    wfDgSetNote(`${text} · 称重…`);
    const comp = !!$("wf-dg-weigh-comp")?.checked;
    const w = await R.sub(comp ? "称重 + 补偿下沉" : "称重", "settle",
      () => weighMeasure(arm, { compensate: comp, target_m: d.target_m, still: false }).catch((e) => ({ ok: false, error: String(e.message || e) })),
      (r) => (r?.ok ? weighSummary(r) : `称重失败：${r?.error || ""}`));
    wfDgCheckAbort();
    if (w.ok) {
      R.data({ weigh: {
        mass_kg: w.mass_kg, sigma_kg: w.sigma_kg, verdict: w.verdict, text: w.text, mode: w.mode_text,
        compensated: !!w.compensated, tcp_shift_mm: w.tcp_shift_mm || null, before_miss_mm: w.before_miss_mm ?? null,
        after_miss_mm: w.after_miss_mm ?? null, after_err_vec_mm: w.after_err_vec_mm || null, timing: w.timing || null,
        expected_kg: w.expected_kg ?? null,
      } });
      text += ` · 称重 ${weighSummary(w)}`;
      if (w.verdict === "empty") {
        wfDgSetNote(text);
        flash(`④ ${w.text}`, false);
        return d;
      }
    } else {
      text += ` · 称重失败：${w.error}`;
    }
  }
  wfDgSetNote(text);
  flash(text, true);
  return d;
}

async function wfDgRunOne(index) {
  const step = wfRecBeginStep(index, WF_DG_STEP_NAMES[index] || `第 ${index} 步`);
  let r;
  try {
    r = await wfDgRunOneInner(index, wfRecScope(step));
  } catch (e) {
    wfRecEndStep(step, undefined, e);
    throw e;
  }
  wfRecEndStep(step, r, null);
  return r;
}

async function wfDgRunOneInner(index, R) {
  if (index === 0) return wfDgStepStart(R);
  if (index === 1) return wfDgStepPose(R);
  if (index === 2) return wfDgStepDetect(R);
  if (index === 3) return wfDgStepTouch(R);
  if (index === 4) return wfDgStepRetreat(R);
  throw new Error("没有这一步");
}

// ① 和 ② 同时跑：① 调工作姿态保 TCP 位置、只转腕，② 用头部相机，两者互不依赖。
// 两个都跑完才往下走；有一个失败就报那个错（另一个照样让它跑完，不留半截请求）
async function wfDgRunPoseAndDetect() {
  const [a, b] = await Promise.allSettled([wfDgRunOne(1), wfDgRunOne(2)]);
  const bad = [a, b].find((x) => x.status === "rejected");
  if (bad) {
    if (a.status === "fulfilled") wfDgMarkAdvance();  // ① 成功、② 失败：停在 ②，下一步重跑识别
    throw bad.reason;
  }
  wfDgMarkAdvance();
  wfDgMarkAdvance();
}

function wfDgOverlapOn() {
  return !!$("wf-dg-overlap")?.checked;
}

function wfDgMarkAdvance() {
  const st = window.wfDetectGoto;
  st.next += 1;
  if (st.next >= WF_DG_STEP_COUNT) {
    st.next = WF_DG_STEP_COUNT;
    st.finished = true;
    wfRecFinish("完成");
  }
  wfDgSyncUi();
}

function wfDgIsAbortError(e) {
  if (window.wfDetectGoto.abort) return true;
  if (!e) return false;
  if (e.wfAbort || e.message === "__wf_abort__") return true;
  const msg = String(e.message || e);
  return msg.includes("已停止") || msg.includes("到位前已释放");
}

async function wfDgWithBusy(runner) {
  if (window.wfDetectGoto.busy) return;
  window.wfDetectGoto.busy = true;
  window.wfDetectGoto.abort = false;
  wfDgSyncUi();
  try {
    await runner();
  } catch (e) {
    if (wfDgIsAbortError(e)) {
      wfDgResetToStart("已停止并复位");
      flash("工作流已停止", true);
      return;
    }
    flash(String(e.message || e), false);
    wfDgSetNote(String(e.message || e));
  } finally {
    window.wfDetectGoto.busy = false;
    wfDgSyncUi();
  }
}

async function wfDgRunStep() {
  const st = window.wfDetectGoto;
  if (st.busy) return;
  if (st.finished) {
    wfDgResetToStart("已复位，可重新开始");
    flash("已复位", true);
    return;
  }
  const index = st.next;
  if (index === 0) {
    const name = ($("wf-dg-wp")?.value || "").trim();
    if (!name) { flash("先选择工作姿态", false); return; }
    const start = wfDgStartName();
    if (start && !confirm(`起手：走到单姿态「${start}」。扶住、守急停。继续？`)) return;
  } else if (index === 1) {
    const name = ($("wf-dg-wp")?.value || "").trim();
    if (!name) { flash("先选择工作姿态", false); return; }
    if (!confirm(`第一步：调用并锁定「${name}」。扶住、守急停。继续？`)) return;
  } else if (index === 3) {
    const { ox, oy, oz, hz } = wfDgReadOffset();
    if (!confirm(`第三步：TCP 先经提升点 Δ[${ox}, ${oy}, ${oz + hz}]，不停直接去碰点 Δ[${ox}, ${oy}, ${oz}] mm` +
      "（碰点那段不看外部障碍）。继续？")) return;
  } else if (index === 4 && $("wf-dg-retreat")?.checked) {
    const suck = $("wf-dg-suck")?.checked;
    if (!confirm(`第四步：${suck ? `吸盘吸 ${wfDgSuckSeconds()} s，然后` : ""}回提升点（不看外部障碍）。继续？`)) return;
  }
  await wfDgWithBusy(async () => {
    await wfDgRunOne(index);
    wfDgCheckAbort();
    wfDgMarkAdvance();
    if (window.wfDetectGoto.finished) {
      flash("工作流完成，点「完成」可复位", true);
    }
  });
}

async function wfDgRunAuto() {
  const st = window.wfDetectGoto;
  if (st.busy) return;
  // 上一轮已跑完：从 ⓪ 开始新一轮
  const newRound = !!st.finished || st.next >= WF_DG_STEP_COUNT;
  const from = newRound ? 0 : st.next;
  if (from === 0) {
    const name = ($("wf-dg-wp")?.value || "").trim();
    if (!name) { flash("先选择工作姿态", false); return; }
  }
  const names = WF_DG_STEP_NAMES.slice();
  if (from === 0) names[0] = wfDgStartName() ? `⓪ 起手「${wfDgStartName()}」` : "";
  const remain = names.slice(from).filter(Boolean).join(" → ");
  const head = newRound ? "上一轮已完成，开始新一轮" : "自动继续（从当前进度）";
  if (!confirm(`${head}：${remain}。扶住、守急停。继续？`)) return;
  if (newRound) wfDgResetToStart("新一轮开始");
  await wfDgWithBusy(async () => {
    while (window.wfDetectGoto.next < WF_DG_STEP_COUNT && !window.wfDetectGoto.finished) {
      wfDgCheckAbort();
      const i = window.wfDetectGoto.next;
      if (i === 1 && wfDgOverlapOn()) {
        wfDgSetNote("① 调工作姿态，同时 ② 识别…");
        await wfDgRunPoseAndDetect();
        wfDgCheckAbort();
        continue;
      }
      await wfDgRunOne(i);
      wfDgCheckAbort();
      wfDgMarkAdvance();
    }
    if (window.wfDetectGoto.finished) {
      wfDgSetNote(($("wf-dg-note")?.textContent || "") + " · 自动继续结束");
      flash("自动继续完成，点「完成」可复位", true);
    }
  });
}

async function wfDgStop() {
  const st = window.wfDetectGoto;
  if (!(st.busy || st.next > 0 || st.finished)) return;
  if (st.busy) {
    st.abort = true;
    wfDgSetNote("正在停止…");
    try {
      await post("/api/hold", {});
    } catch (e) {
      /* 急停请求失败也继续走前端复位；busy 结束时会按 abort 复位 */
    }
    return;
  }
  // 已停在某步之间 / 已完成：直接复位，等同「完成」
  wfDgResetToStart("已停止并复位");
  flash("工作流已停止", true);
}

if ($("btn-wf-dg-step")) {
  wfDgSyncUi();
  wfDgSyncAimNote();
  ["wf-dg-ox", "wf-dg-oy", "wf-dg-oz", "wf-dg-hz", "wf-dg-suck-s"].forEach((id) => {
    if ($(id)) $(id).addEventListener("input", wfDgSyncAimNote);
  });
  // 这几个勾选记在浏览器里（本机偏好）
  ["wf-dg-overlap", "wf-dg-weigh", "wf-dg-weigh-comp"].forEach((id) => {
    const el = $(id);
    if (!el) return;
    try {
      const v = localStorage.getItem(`rdp.wfDg.${id}`);
      if (v != null) el.checked = v === "1";
    } catch (e) { /* 读不到用默认 */ }
    el.addEventListener("change", () => {
      try { localStorage.setItem(`rdp.wfDg.${id}`, el.checked ? "1" : "0"); } catch (e) { /* 忽略 */ }
      if ($("wf-dg-weigh-comp")) $("wf-dg-weigh-comp").disabled = !$("wf-dg-weigh")?.checked;
    });
  });
  if ($("wf-dg-weigh-comp")) $("wf-dg-weigh-comp").disabled = !$("wf-dg-weigh")?.checked;
  ["wf-dg-retreat", "wf-dg-suck"].forEach((id) => {
    if ($(id)) $(id).addEventListener("change", () => {
      if ($("wf-dg-suck")) $("wf-dg-suck").disabled = !$("wf-dg-retreat")?.checked;
      if ($("wf-dg-suck-s")) $("wf-dg-suck-s").disabled = !$("wf-dg-retreat")?.checked || !$("wf-dg-suck")?.checked;
      wfDgSyncAimNote();
    });
  });
  $("btn-wf-dg-step").onclick = () => wfDgRunStep();
  const startSel = $("wf-dg-start");
  if (startSel) {
    wfDgRefreshStart();
    // 单姿态卡片里新记 / 改名后，点开下拉前刷一下
    startSel.addEventListener("mouseenter", () => wfDgRefreshStart());
    startSel.addEventListener("change", () => {
      try { localStorage.setItem(WF_DG_START_STORE, startSel.value); } catch (e) { /* 存不了就算了 */ }
    });
  }
  if ($("btn-wf-dg-all")) $("btn-wf-dg-all").onclick = () => wfDgRunAuto();
  if ($("btn-wf-dg-stop")) $("btn-wf-dg-stop").onclick = () => wfDgStop();
}
