// 21-weigh.js —— 「吸后称重」卡片：手停稳时用关节力矩估吸住物体的质量；去皮 / 称重 / 称重并补偿 / 撤销
// 工作流 ④ 也调 weighMeasure()（参数用这张卡片上的期望质量、空吸阈值）。

const WEIGH_STORE = "rdp.weigh.params";
const WEIGH_VERDICT_CLASS = { empty: "bad", heavy: "warn", light: "warn", ok: "on", loaded: "on" };
const weighUi = { busy: false, detail: null };

function weighParams() {
  const num = (id) => {
    const raw = ($(id)?.value || "").trim();
    const v = Number(raw);
    return raw === "" || !Number.isFinite(v) ? null : v;
  };
  return { expected_kg: num("weigh-expected"), empty_kg: num("weigh-empty") };
}

function weighSaveParams() {
  try { localStorage.setItem(WEIGH_STORE, JSON.stringify(weighParams())); } catch (e) { /* 存不了就算了 */ }
}

function weighLoadParams() {
  try {
    const p = JSON.parse(localStorage.getItem(WEIGH_STORE) || "{}");
    if (p.expected_kg != null && $("weigh-expected")) $("weigh-expected").value = p.expected_kg;
    if (p.empty_kg != null && $("weigh-empty")) $("weigh-empty").value = p.empty_kg;
  } catch (e) { /* 读不到用默认 */ }
}

function weighArm() {
  return armPick("weigh");
}

function weighFmtKg(v, digits = 3) {
  return Number.isFinite(Number(v)) ? `${Number(v).toFixed(digits)} kg` : "—";
}

// 一次称重结果的一句话（卡片、工作流备注、报告共用）
function weighSummary(d) {
  if (!d || d.mass_kg == null) return "";
  let s = `${weighFmtKg(d.mass_kg)} ± ${Number(d.sigma_kg || 0).toFixed(3)} · ${d.text || ""}`;
  if (d.compensated) {
    const dz = Array.isArray(d.tcp_shift_mm) ? d.tcp_shift_mm[2] : null;
    s += ` · 已补偿${Number.isFinite(dz) ? `，TCP 抬了 ${dz.toFixed(1)} mm` : ""}`;
    if (Number.isFinite(d.before_miss_mm) && Number.isFinite(d.after_miss_mm)) {
      s += `（到位 ${d.before_miss_mm.toFixed(1)} → ${d.after_miss_mm.toFixed(1)} mm）`;
    }
  } else if (d.compensate_note) {
    s += ` · ${d.compensate_note}`;
  }
  return s;
}

function weighRender(d) {
  if (!d) return;
  const w = d.weigh || {};
  const arm = weighArm();
  const comp = (w.compensated || {})[arm];
  const tare = (w.tare || {})[arm];
  const badge = $("weigh-badge");
  if (badge) badge.textContent = comp ? `补偿 ${Number(comp.mass_kg).toFixed(2)} kg` : "";
  if (d.mass_kg != null && (d.arm || arm) === arm) {
    if ($("weigh-mass")) $("weigh-mass").textContent = weighFmtKg(d.mass_kg);
    const now = $("weigh-now");
    if (now) {
      now.textContent = weighSummary(d);
      now.className = `note ${WEIGH_VERDICT_CLASS[d.verdict] || ""}`;
    }
    const tm = d.timing || {};
    weighUi.detail = { arm, text: `${d.mode_text || ""} · 剩余力矩 ${Number(d.residual_rms_before_nm || 0).toFixed(3)} → `
      + `${Number(d.residual_rms_after_nm || 0).toFixed(3)} N·m · 用时 ${Number(tm.total_s || 0).toFixed(2)} s`
      + `${d.still_timed_out ? "（等停稳超时，读数可能偏）" : ""}${d.note ? ` · ${d.note}` : ""}` };
  }
  // 细节行 = 最近一次称重的细节（同一只手）+ 去皮 / 补偿现状（轮询只刷后半句）
  const det = $("weigh-detail");
  if (det && d.weigh) {
    const last = weighUi.detail && weighUi.detail.arm === arm ? `${weighUi.detail.text} · ` : "";
    const pname = (d.weigh.payload_name || {})[arm] || "";
    det.textContent = `${last}去皮：${tare ? `${tare.at} 记的` : "无"}${comp ? ` · 当前负载「${pname}」` : ""}`;
  }
  const allow = !!(window.lastCtrl || {}).allow_real_motion;
  ["btn-weigh-tare", "btn-weigh-measure", "btn-weigh-comp", "btn-weigh-uncomp", "btn-weigh-clear-tare"].forEach((id) => {
    const b = $(id);
    if (b) b.disabled = weighUi.busy || !allow;
  });
  if ($("btn-weigh-uncomp") && !comp) $("btn-weigh-uncomp").disabled = true;
}

// 给工作流和卡片用：称一次，可选补偿；target_m 给了就回补偿前后的到位误差
async function weighMeasure(arm, opts = {}) {
  const d = await post("/api/weigh/measure", { arm, ...weighParams(), ...opts });
  weighRender(d);
  if (d.ctrl && typeof applyCtrl === "function") applyCtrl(d.ctrl);
  return d;
}

async function weighCmd(kind) {
  if (weighUi.busy) return;
  const arm = weighArm();
  if (kind === "comp" && !confirm("称重并补偿：把物体重量叠进这只手的重力前馈，手会往上抬回几毫米。扶住、守急停。继续？")) return;
  weighUi.busy = true;
  weighRender({});
  try {
    let d;
    if (kind === "measure" || kind === "comp") {
      d = await weighMeasure(arm, { compensate: kind === "comp" });
      flash(`称重：${weighSummary(d)}`, d.verdict !== "empty");
    } else {
      const path = { tare: "/api/weigh/tare", uncomp: "/api/weigh/uncompensate", clear: "/api/weigh/clear-tare" }[kind];
      d = await post(path, { arm });
      flash(d.message || "完成", true);
      if (d.ctrl && typeof applyCtrl === "function") applyCtrl(d.ctrl);
    }
    weighUi.busy = false;
    weighRender(d);
  } catch (e) {
    weighUi.busy = false;
    flash(String(e.message || e), false);
    weighRefresh();
  }
}

async function weighRefresh() {
  try {
    weighRender(await post("/api/weigh/status", {}));
  } catch (e) { /* 轮询失败不打扰 */ }
}

if ($("panel-weigh")) {
  weighLoadParams();
  ["weigh-expected", "weigh-empty"].forEach((id) => {
    if ($(id)) $(id).addEventListener("change", () => {
      weighSaveParams();
      post("/api/weigh/params", weighParams()).then(weighRender).catch(() => {});
    });
  });
  const bind = (id, kind) => { if ($(id)) $(id).addEventListener("click", () => weighCmd(kind)); };
  bind("btn-weigh-tare", "tare");
  bind("btn-weigh-measure", "measure");
  bind("btn-weigh-comp", "comp");
  bind("btn-weigh-uncomp", "uncomp");
  bind("btn-weigh-clear-tare", "clear");
  document.querySelector('.arm-pick[data-pick="weigh"]')?.addEventListener("click", () => setTimeout(weighRefresh, 0));
  // 卡片打开时每 3 s 刷一次（吸盘释放 / 接管释放会自动撤销补偿，角标要跟上）
  setInterval(() => {
    const panel = $("panel-weigh");
    if (document.hidden || weighUi.busy || !panel || !panel.classList.contains("open")) return;
    weighRefresh();
  }, 3000);
  weighRefresh();
}
