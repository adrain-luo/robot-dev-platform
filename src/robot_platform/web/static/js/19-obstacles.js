// 19-obstacles.js —— 外部障碍卡片：选来源（雷达 / 相机）、参数、工作空间；开始后轮询 /api/obstacles，体素画在中央三维里
// 由 web/static/js/ 下各文件按文件名顺序拼成 /static/app.js（同一个脚本作用域）。

let obsLive = false;
let obsBusy = false;
let obsTimer = null;
const OBS_POLL_MS = 500;
const OBS_BOUNDS = [["obs-x0", "x", 0], ["obs-x1", "x", 1], ["obs-y0", "y", 0], ["obs-y1", "y", 1], ["obs-z0", "z", 0], ["obs-z1", "z", 1]];
// 锁定时禁用的参数输入（「三维显示」只管画不画，不算参数）
const OBS_PARAM_IDS = ["obs-src-lidar", "obs-src-camera", "obs-voxel", "obs-self", "obs-self-cam", "obs-ground", "obs-minpts", "obs-cluster",
  "obs-window", "obs-period", "obs-lidar-min", ...OBS_BOUNDS.map((b) => b[0])];
let obsLocked = false;

function obsApplyLock(locked) {
  obsLocked = !!locked;
  for (const id of OBS_PARAM_IDS) if ($(id)) $(id).disabled = obsLocked;
  const btn = $("btn-obs-lock");
  if (btn) btn.textContent = obsLocked ? "解锁参数" : "锁定参数";
  const badge = $("obs-lock-badge");
  if (badge) {
    badge.textContent = obsLocked ? "已锁定" : "";
    badge.classList.toggle("locked", obsLocked);
  }
}

function obsFillConfig(cfg) {
  if (!cfg) return;
  const set = (id, v) => { const el = $(id); if (el && document.activeElement !== el && v != null) el.value = v; };
  if ($("obs-src-lidar")) $("obs-src-lidar").checked = !!cfg.sources.lidar;
  if ($("obs-src-camera")) $("obs-src-camera").checked = !!cfg.sources.camera;
  set("obs-voxel", String(Math.round(cfg.voxel_mm)));
  set("obs-self", cfg.self_margin_mm);
  set("obs-self-cam", cfg.camera_self_margin_mm);
  set("obs-ground", cfg.ground_clear_mm);
  set("obs-minpts", cfg.min_points);
  set("obs-cluster", cfg.small_cluster_voxels);
  set("obs-window", cfg.lidar_window_s);
  set("obs-period", cfg.camera_period_s);
  set("obs-lidar-min", cfg.lidar_min_range_mm);
  for (const [id, ax, k] of OBS_BOUNDS) set(id, cfg.bounds_m[ax][k]);
}

function obsSourceText(name, s) {
  if (!s.enabled) return `${name}：未选`;
  if (s.error) return `${name}：${s.error}`;
  if (s.age_s == null) return `${name}：等数据…`;
  const fr = name === "雷达" ? `叠 ${s.frames} 帧、` : "";
  const hz = s.hz > 0 ? ` · ${s.hz} Hz` : "";
  return `${name}：${fr}${s.points} 点（原始 ${s.raw}）· ${s.age_s.toFixed(1)} s 前 · 处理 ${s.ms.toFixed(0)} ms${hz}`;
}

function renderObstacles(d) {
  if (!d) return;
  obsFillConfig(d.config);
  if (d.locked !== undefined) obsApplyLock(d.locked);
  const src = d.sources || {};
  const lines = [];
  if (src.lidar) lines.push(obsSourceText("雷达", src.lidar));
  if (src.camera) lines.push(obsSourceText("相机", src.camera));
  if (!d.ground) lines.push("没有地面（雷达没数据）：地面会算成障碍。");
  if (d.self_filter) lines.push(d.self_filter);
  if (d.worker_error) lines.push(d.worker_error);
  const gate = d.gate || {};
  if (gate.mode && gate.mode !== "none") {
    const name = { lidar: "雷达", camera: "相机", both: "雷达 + 相机" }[gate.mode] || gate.mode;
    lines.push(gate.ok ? `外部避障在用（${name}）：${gate.voxels} 格在查` : `⚠ 外部避障在用（${name}）但没数据：${gate.error}`);
  }
  if ($("obs-sources")) $("obs-sources").textContent = d.running ? lines.join("\n") : (d.worker_error || "未开始");
  if (d.centers === undefined) return;
  const note = $("obs-note");
  if (note) {
    const bs = d.by_source || {};
    const arm = (k, label) => {
      const v = (d.nearest || {})[k];
      if (v === undefined) return "";
      if (v === null) return `${label}：50 cm 内没有障碍`;
      return `${label}：最近 ${v.distance_mm.toFixed(0)} mm（${v.label}）`;
    };
    const arms = [arm("left", "左臂"), arm("right", "右臂")].filter(Boolean).join(" · ");
    const shown = d.n_shown < d.n_voxels ? `，只画最近的 ${d.n_shown}` : "";
    const small = d.n_small_removed ? `，去掉小团 ${d.n_small_removed} 格` : "";
    note.textContent = `${d.n_voxels} 格（${(d.voxel_m * 1000).toFixed(0)} mm；雷达 ${bs.lidar || 0}、相机 ${bs.camera || 0}、两者 ${bs.both || 0}${shown}${small}）`
      + ` · 合成 ${d.compose_ms.toFixed(0)} ms` + (arms ? `\n${arms}` : "");
  }
  const view = window.RobotView;
  if (!view || !view.setObstacles) return;
  if ($("obs-show") && !$("obs-show").checked) {
    view.clearObstacles();
    return;
  }
  view.setObstacles(d.centers, d.bits, d.voxel_m, d.bounds_m);
}

async function obsPoll() {
  if (obsBusy) return;
  obsBusy = true;
  try {
    const d = await fetch("/api/obstacles", { cache: "no-store" }).then((r) => r.json());
    if (d.ok) renderObstacles(d);
    if (obsLive && d.ok && !d.running) setObsLive(false); // 服务端停了（例如页面长时间没来取）
  } catch (e) {
    if ($("obs-note")) $("obs-note").textContent = String(e);
  } finally {
    obsBusy = false;
  }
}

async function setObsLive(on) {
  obsLive = !!on;
  if ($("btn-obs-live")) $("btn-obs-live").textContent = obsLive ? "停止" : "开始";
  if (obsTimer) { clearInterval(obsTimer); obsTimer = null; }
  try {
    renderObstacles(await post(obsLive ? "/api/obstacles/start" : "/api/obstacles/stop", {}));
  } catch (e) { flash(String(e.message || e), false); }
  if (obsLive) {
    obsPoll();
    // 和雷达一样：卡片收起也照常刷新，只在浏览器标签页切到后台时暂停
    obsTimer = setInterval(() => { if (!document.hidden) obsPoll(); }, OBS_POLL_MS);
  }
}

async function obsSaveConfig() {
  const num = (id) => parseFloat($(id).value);
  const body = {
    sources: { lidar: $("obs-src-lidar").checked, camera: $("obs-src-camera").checked },
    voxel_mm: num("obs-voxel"),
    self_margin_mm: num("obs-self"),
    camera_self_margin_mm: num("obs-self-cam"),
    ground_clear_mm: num("obs-ground"),
    min_points: num("obs-minpts"),
    small_cluster_voxels: num("obs-cluster"),
    lidar_window_s: num("obs-window"),
    camera_period_s: num("obs-period"),
    lidar_min_range_mm: num("obs-lidar-min"),
    bounds_m: {},
  };
  for (const [id, ax, k] of OBS_BOUNDS) {
    body.bounds_m[ax] = body.bounds_m[ax] || [null, null];
    body.bounds_m[ax][k] = num(id);
  }
  try {
    renderObstacles(await post("/api/obstacles/config", body));
    if (obsLive) obsPoll();
  } catch (e) {
    flash(String(e.message || e), false);
    obsReload(); // 没改成：输入框退回服务端的值
  }
}

function obsReload() {
  return fetch("/api/obstacles?grid=0", { cache: "no-store" }).then((r) => r.json()).then(renderObstacles).catch(() => {});
}

if ($("panel-obstacles")) {
  OBS_PARAM_IDS.forEach((id) => { if ($(id)) $(id).addEventListener("change", obsSaveConfig); });
  $("btn-obs-lock").onclick = async () => {
    try {
      renderObstacles(await post("/api/obstacles/lock", { locked: !obsLocked }));
      flash(obsLocked ? "外部障碍参数已锁定" : "外部障碍参数已解锁", true);
    } catch (e) { flash(String(e.message || e), false); }
  };
  $("btn-obs-live").onclick = () => setObsLive(!obsLive);
  $("btn-obs-clear").onclick = async () => {
    try { await post("/api/obstacles/clear", {}); } catch (e) { flash(String(e.message || e), false); }
    if (window.RobotView && window.RobotView.clearObstacles) window.RobotView.clearObstacles();
    if ($("obs-note")) $("obs-note").textContent = "已清除";
  };
  $("obs-show").addEventListener("change", () => {
    if (!$("obs-show").checked && window.RobotView && window.RobotView.clearObstacles) window.RobotView.clearObstacles();
    else if (obsLive) obsPoll();
  });
  // 打开页面时读一次配置（不开始采集）
  obsReload();
}
