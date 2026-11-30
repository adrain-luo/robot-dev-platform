"""工作流单次报告：前端跑的时候只记（各步 / 各小段的起止时刻、误差），跑完交给这里存 JSON + 出一页带图表的 HTML。

存在实例的 data/workflow_reports/<id>/{report.json, report.html}（不进 git）。
HTML 自带内联 SVG 图表，不连外网，直接 /workflow-reports/<id>.html 打开。
"""

from __future__ import annotations

import datetime as _dt
import html as _html
import json
import math
import re
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

from robot_platform.core import instance as instances

# 小段的种类 → (中文名, 颜色)。图表按它上色
KINDS: Dict[str, Tuple[str, str]] = {
    "sense": ("识别 / 相机", "#2a9d8f"),
    "compute": ("计算（IK / 拟合）", "#7b61ff"),
    "plan": ("碰撞检查 / 绕行规划", "#e9a23b"),
    "move": ("运动", "#2f7fd8"),
    "settle": ("等停稳", "#8fb8ee"),
    "io": ("通信 / 其它", "#9aa3ad"),
    "wait": ("等待（吸附等）", "#d1495b"),
}
ID_RE = re.compile(r"^[0-9A-Za-z_\-]{6,64}$")


def reports_dir() -> Path:
    return instances.path("workflow_reports")


def _num(v: Any) -> Optional[float]:
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


def _handeye_info() -> Dict[str, Any]:
    """当前生效的手眼结果名和残差（误差链的第一环）。读不到就空着。"""
    try:
        from robot_platform.calib.handeye.config import load_config

        cfg = load_config()
        name = str(cfg.get("active_result") or "")
        if not name:
            return {}
        doc = json.loads((instances.path("handeye_results") / f"{name}.json").read_text(encoding="utf-8"))
        res = doc.get("result") or {}
        eyes = {}
        for e in ("left", "right"):
            r = res.get(e) or {}
            rt = r.get("residual_translation_mm") or {}
            rr = r.get("residual_rotation_deg") or {}
            eyes[e] = {"trans_mean_mm": _num(rt.get("mean")), "trans_max_mm": _num(rt.get("max")),
                       "rot_mean_deg": _num(rr.get("mean")), "inliers": r.get("num_inliers"),
                       "samples": r.get("num_samples")}
        fit = doc.get("intrinsics_fit") or {}
        return {"name": name, "arm": doc.get("arm"), "saved_at": doc.get("saved_at"), "eyes": eyes,
                "stereo_rms_px": _num(fit.get("stereo_rms_px")), "baseline_mm": _num(fit.get("baseline_mm"))}
    except Exception:  # noqa: BLE001 —— 报告附带信息，缺了不影响保存
        return {}


# ---------------------------------------------------------------- 误差汇总

def _busy_s(rep: Dict[str, Any]) -> float:
    """各步实际占用的时长：时间段取并集（① 和 ② 同时跑时重叠那段只算一次）。"""
    spans = sorted((_num(s.get("start_s")) or 0.0, (_num(s.get("start_s")) or 0.0) + (_num(s.get("dur_s")) or 0.0))
                   for s in rep.get("steps") or [] if not s.get("skipped"))
    total, end = 0.0, None
    for a, b in spans:
        if end is None or a > end:
            total += b - a
            end = b
        elif b > end:
            total += b - end
            end = b
    return total


def _step(rep: Dict[str, Any], index: int) -> Optional[Dict[str, Any]]:
    for s in rep.get("steps") or []:
        if s.get("index") == index and not s.get("skipped"):
            return s
    return None


def touch_contact(rep: Dict[str, Any]) -> Optional[float]:
    """③ 碰点的目标在识别面上 / 以下（偏置 ΔZ ≤ 0）：返回 ΔZ（mm），否则 None。

    这时末端会被物体顶住、停在表面上，「实测误差」量的是接触（物体挡住 + 被推偏），不是控制误差。"""
    d = (_step(rep, 3) or {}).get("data") or {}
    off = d.get("offset_mm") or (rep.get("params") or {}).get("offset_mm")
    try:
        oz = float(off[2])
    except (TypeError, ValueError, IndexError):
        return None
    return oz if oz <= 0 else None


def _loaded_retreat(rep: Dict[str, Any]) -> bool:
    """④ 回提升点前吸盘吸了：手上可能带着物体（负载没补偿，会往下坠）。"""
    return bool((rep.get("params") or {}).get("suck"))


def checkpoints(rep: Dict[str, Any]) -> List[Dict[str, Any]]:
    """每个「到位」检查点：规划误差、实测误差、姿态误差、误差分量。

    contact = 到位时碰着物体（③ 目标在面上 / 以下）；loaded = 可能带着吸住的物体（④）。这两类不算控制误差。"""
    out: List[Dict[str, Any]] = []
    oz = touch_contact(rep)
    for s in rep.get("steps") or []:
        if s.get("skipped"):
            continue
        d = s.get("data") or {}
        idx = s.get("index")
        if idx in (0, 1, 4) and _num(d.get("measured_miss_mm")) is not None:
            loaded = idx == 4 and _loaded_retreat(rep)
            out.append({"name": s.get("name") + ("（吸着物体）" if loaded else ""), "plan_mm": _num(d.get("plan_miss_mm")),
                        "meas_mm": _num(d.get("measured_miss_mm")), "ori_deg": _num(d.get("measured_ori_deg")),
                        "vec": d.get("err_vec_mm"), "loaded": loaded,
                        "note": "吸盘吸过，手上可能带着物体，负载没补偿会往下坠；不算控制误差" if loaded else ""})
            w = d.get("weigh") or {}
            if idx == 4 and _num(w.get("after_miss_mm")) is not None:
                # 称重后把吸附物补进了前馈：手抬回来再量一次，这时已经不该坠了，算正常到位点
                out.append({"name": "④ 称重补偿后", "plan_mm": None, "meas_mm": _num(w.get("after_miss_mm")),
                            "ori_deg": None, "vec": w.get("after_err_vec_mm"),
                            "note": f"吸附物 {_f(w.get('mass_kg'), 3)} kg 补进重力前馈后；补偿前 {_f(w.get('before_miss_mm'), 1)} mm"})
        if idx == 3:
            via = _num(d.get("via_plan_miss_mm"))
            passes = (d.get("timing") or {}).get("passes") or []
            vp = (passes[0].get("via_pass") if passes else None) or {}
            if via is not None or vp:
                out.append({"name": "③ 经过提升点", "plan_mm": via, "meas_mm": _num(vp.get("closest_mm")),
                            "ori_deg": None, "vec": None, "note": "不停，实测为擦身而过的最近距离"})
            for k, p in enumerate(passes):
                vec = p.get("err_vec_mm")
                note = ""
                if oz is not None:
                    dz = _num(vec[2]) if isinstance(vec, list) and len(vec) == 3 else None
                    note = (f"接触：目标在识别面{'上' if oz == 0 else f'以下 {-oz:g} mm'}，末端被物体顶住"
                            + ("" if dz is None else f"，停在目标上方 {dz:+.1f} mm") + "；量的是接触，不算控制误差")
                out.append({"name": "③ 碰点" + ("（首次）" if k == 0 else f"（补偿第 {k} 次）") + ("（接触）" if oz is not None else ""),
                            "plan_mm": _num(d.get("plan_miss_mm")) if k == 0 else None,
                            "meas_mm": _num(p.get("measured_miss_mm")), "ori_deg": _num(p.get("ori_deg")),
                            "vec": vec, "contact": oz is not None, "note": note})
    return out


def error_chain(rep: Dict[str, Any]) -> List[Dict[str, Any]]:
    """末端相对「物体上的目标点」的误差链：手眼 → 识别平面 → 控制到位。逐环累计（平方和开方 / 直接相加）。

    前两环是标定 / 拟合的统计残差（估计量），最后一环是电机角算出的到位误差（实测）；
    都不含「吸盘 TCP 本身准不准」，那一环只能靠贴面这类实物测量。"""
    he = rep.get("handeye") or {}
    eyes = he.get("eyes") or {}
    links: List[Tuple[str, Optional[float], str]] = []
    he_vals = [e.get("trans_mean_mm") for e in eyes.values() if e.get("trans_mean_mm") is not None]
    if he_vals:
        links.append(("手眼标定残差（两眼平均）", sum(he_vals) / len(he_vals), f"「{he.get('name', '')}」"))
    det = (_step(rep, 2) or {}).get("data") or {}
    meta = det.get("meta") or {}
    rms = _num(meta.get("plane_rms_mm"))
    if rms is not None:
        links.append(("识别平面拟合 RMS", rms, f"保留 {meta.get('plane_kept', '?')} 点，丢 {meta.get('plane_dropped', '?')} 点"))
    touch = (_step(rep, 3) or {}).get("data") or {}
    m = _num(touch.get("measured_miss_mm"))
    if m is not None and touch_contact(rep) is None:
        links.append(("③ 碰点控制误差（最终）", m, f"补偿 {touch.get('refine_passes', 0)} 次"))
    else:
        # ③ 碰着物体：控制误差改用不接触、不带物体、停稳了的到位点里最大的那个
        free = [c for c in checkpoints(rep) if c.get("meas_mm") is not None and not c.get("contact")
                and not c.get("loaded") and not c["name"].startswith("③ 经过")]
        if free:
            worst = max(free, key=lambda c: c["meas_mm"])
            links.append(("控制到位误差（不接触点中最大）", worst["meas_mm"],
                          f"取自「{worst['name']}」；③ 碰着物体，不计入"))
    out, sq, lin = [], 0.0, 0.0
    for name, v, note in links:
        sq += (v or 0.0) ** 2
        lin += v or 0.0
        out.append({"name": name, "value_mm": v, "note": note, "rss_mm": math.sqrt(sq), "sum_mm": lin})
    return out


# ---------------------------------------------------------------- 保存 / 读取

def _parse_time(v: Any) -> Optional[_dt.datetime]:
    """前端发的是带时区偏移的本地时间（浏览器所在时区）；按它原样显示，不换成服务器时区。"""
    try:
        return _dt.datetime.fromisoformat(str(v).replace("Z", "+00:00"))
    except (ValueError, TypeError):
        return None


def _show_time(v: Any) -> str:
    t = _parse_time(v)
    return str(v or "") if t is None else t.strftime("%Y-%m-%d %H:%M:%S")


def _new_id(started_at: str) -> str:
    t = _parse_time(started_at) or _dt.datetime.now()
    base = t.strftime("%Y%m%d_%H%M%S")
    rid, k = base, 1
    while (reports_dir() / rid).exists():
        k += 1
        rid = f"{base}_{k}"
    return rid


def save(report: Dict[str, Any]) -> Dict[str, Any]:
    if not isinstance(report, dict) or not isinstance(report.get("steps"), list):
        raise ValueError("报告格式不对：缺 steps")
    rep = dict(report)
    rep["id"] = _new_id(str(rep.get("started_at") or ""))
    rep["instance"] = instances.active().name
    rep["handeye"] = _handeye_info()
    rep["saved_at"] = _dt.datetime.now().astimezone().isoformat(timespec="seconds")
    rep["checkpoints"] = checkpoints(rep)
    rep["error_chain"] = error_chain(rep)
    d = reports_dir() / rep["id"]
    d.mkdir(parents=True, exist_ok=True)
    (d / "report.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding="utf-8")
    (d / "report.html").write_text(render_html(rep), encoding="utf-8")
    return {"ok": True, "id": rep["id"], "url": f"/workflow-reports/{rep['id']}.html",
            "summary": summary(rep), "message": f"报告已保存：{rep['id']}"}


def summary(rep: Dict[str, Any]) -> Dict[str, Any]:
    touch = (_step(rep, 3) or {}).get("data") or {}
    chain = rep.get("error_chain") or []
    return {"id": rep.get("id"), "status": rep.get("status"), "started_at": rep.get("started_at"),
            "total_s": _num(rep.get("total_s")), "touch_mm": _num(touch.get("measured_miss_mm")),
            "chain_rss_mm": chain[-1]["rss_mm"] if chain else None}


def list_reports(limit: int = 20) -> List[Dict[str, Any]]:
    d = reports_dir()
    if not d.is_dir():
        return []
    out = []
    for p in sorted((x for x in d.iterdir() if x.is_dir()), key=lambda x: x.name, reverse=True)[:max(1, limit)]:
        try:
            rep = json.loads((p / "report.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        s = summary(rep)
        s["url"] = f"/workflow-reports/{p.name}.html"
        out.append(s)
    return out


def html_path(rid: str) -> Optional[Path]:
    if not ID_RE.match(rid or ""):
        return None
    p = reports_dir() / rid / "report.html"
    return p if p.is_file() else None


# ---------------------------------------------------------------- HTML / SVG

def _e(v: Any) -> str:
    return _html.escape(str(v), quote=True)


def _f(v: Any, nd: int = 1, unit: str = "") -> str:
    x = _num(v)
    return "—" if x is None else f"{x:.{nd}f}{unit}"


def _nice_max(v: float) -> float:
    if v <= 0:
        return 1.0
    p = 10 ** math.floor(math.log10(v))
    for m in (1, 1.2, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10):
        if v <= m * p:
            return m * p
    return 10 * p


def _ticks(vmax: float, n: int = 5) -> List[float]:
    step = vmax / n
    return [step * i for i in range(n + 1)]


def svg_timeline(rep: Dict[str, Any]) -> str:
    """甘特图：每步一行，行里按小段上色；步与步之间的空档是人工停顿（逐步执行时点按钮的间隔）。"""
    steps = [s for s in rep.get("steps") or [] if not s.get("skipped")]
    if not steps:
        return "<p class='muted'>没有步骤数据</p>"
    end = max((_num(s.get("start_s")) or 0) + (_num(s.get("dur_s")) or 0) for s in steps)
    vmax = _nice_max(end)
    W, left, right, rowh, top = 960, 150, 20, 34, 28
    H = top + rowh * len(steps) + 34
    sx = lambda t: left + (W - left - right) * (t / vmax)  # noqa: E731
    parts = [f"<svg viewBox='0 0 {W} {H}' class='chart' role='img' aria-label='各步时间线'>"]
    for t in _ticks(vmax, 8):
        x = sx(t)
        parts.append(f"<line x1='{x:.1f}' y1='{top - 6}' x2='{x:.1f}' y2='{H - 30}' class='grid'/>"
                     f"<text x='{x:.1f}' y='{H - 12}' class='tick' text-anchor='middle'>{t:g}s</text>")
    for i, s in enumerate(steps):
        y = top + i * rowh
        st, du = _num(s.get("start_s")) or 0.0, _num(s.get("dur_s")) or 0.0
        parts.append(f"<text x='{left - 8}' y='{y + rowh / 2 + 4:.1f}' class='lbl' text-anchor='end'>{_e(s.get('name'))}</text>")
        parts.append(f"<rect x='{sx(st):.1f}' y='{y + 5}' width='{max(1.0, sx(st + du) - sx(st)):.1f}' height='{rowh - 10}' "
                     f"class='stepbg{'' if s.get('ok', True) else ' bad'}'><title>{_e(s.get('name'))} {du:.2f} s</title></rect>")
        for sub in s.get("subs") or []:
            a, b = _num(sub.get("start_s")), _num(sub.get("dur_s"))
            if a is None or b is None or b <= 0:
                continue
            col = KINDS.get(sub.get("kind") or "io", KINDS["io"])[1]
            parts.append(f"<rect x='{sx(a):.1f}' y='{y + 8}' width='{max(0.8, sx(a + b) - sx(a)):.1f}' height='{rowh - 16}' "
                         f"fill='{col}' rx='2'><title>{_e(sub.get('name'))}：{b:.3f} s</title></rect>")
    parts.append("</svg>")
    return "".join(parts)


def svg_step_bars(rep: Dict[str, Any]) -> str:
    """每步耗时按种类堆叠的横条。"""
    steps = [s for s in rep.get("steps") or [] if not s.get("skipped")]
    if not steps:
        return ""
    vmax = _nice_max(max(_num(s.get("dur_s")) or 0 for s in steps))
    W, left, right, rowh, top = 960, 150, 70, 30, 10
    H = top + rowh * len(steps) + 30
    sx = lambda t: left + (W - left - right) * (t / vmax)  # noqa: E731
    parts = [f"<svg viewBox='0 0 {W} {H}' class='chart' role='img' aria-label='各步耗时构成'>"]
    for t in _ticks(vmax, 5):
        x = sx(t)
        parts.append(f"<line x1='{x:.1f}' y1='{top}' x2='{x:.1f}' y2='{H - 24}' class='grid'/>"
                     f"<text x='{x:.1f}' y='{H - 8}' class='tick' text-anchor='middle'>{t:g}s</text>")
    for i, s in enumerate(steps):
        y = top + i * rowh
        parts.append(f"<text x='{left - 8}' y='{y + rowh / 2 + 4:.1f}' class='lbl' text-anchor='end'>{_e(s.get('name'))}</text>")
        acc = 0.0
        by: Dict[str, float] = {}
        for sub in s.get("subs") or []:
            b = _num(sub.get("dur_s")) or 0.0
            by[sub.get("kind") or "io"] = by.get(sub.get("kind") or "io", 0.0) + b
        for k, (name, col) in KINDS.items():
            b = by.get(k, 0.0)
            if b <= 0:
                continue
            parts.append(f"<rect x='{sx(acc):.1f}' y='{y + 6}' width='{max(0.8, sx(acc + b) - sx(acc)):.1f}' height='{rowh - 12}' "
                         f"fill='{col}'><title>{name}：{b:.2f} s</title></rect>")
            acc += b
        parts.append(f"<text x='{sx(acc) + 6:.1f}' y='{y + rowh / 2 + 4:.1f}' class='val'>{_f(s.get('dur_s'), 2)} s</text>")
    parts.append("</svg>")
    return "".join(parts)


def svg_errors(cps: Sequence[Dict[str, Any]]) -> str:
    """各检查点：规划误差（浅）与实测误差（深）并排。"""
    rows = [c for c in cps if c.get("meas_mm") is not None or c.get("plan_mm") is not None]
    if not rows:
        return "<p class='muted'>没有到位误差数据</p>"
    vmax = _nice_max(max(max(c.get("meas_mm") or 0, c.get("plan_mm") or 0) for c in rows))
    W, left, right, rowh, top = 960, 190, 80, 36, 10
    H = top + rowh * len(rows) + 30
    sx = lambda t: left + (W - left - right) * (t / vmax)  # noqa: E731
    parts = [f"<svg viewBox='0 0 {W} {H}' class='chart' role='img' aria-label='各检查点位置误差'>"]
    for t in _ticks(vmax, 5):
        x = sx(t)
        parts.append(f"<line x1='{x:.1f}' y1='{top}' x2='{x:.1f}' y2='{H - 24}' class='grid'/>"
                     f"<text x='{x:.1f}' y='{H - 8}' class='tick' text-anchor='middle'>{t:g} mm</text>")
    for i, c in enumerate(rows):
        y = top + i * rowh
        parts.append(f"<text x='{left - 8}' y='{y + rowh / 2 + 4:.1f}' class='lbl' text-anchor='end'>{_e(c['name'])}</text>")
        p, m = c.get("plan_mm"), c.get("meas_mm")
        if p is not None:
            parts.append(f"<rect x='{left}' y='{y + 6}' width='{max(0.8, sx(p) - left):.1f}' height='10' class='plan'>"
                         f"<title>规划 {p:.2f} mm</title></rect>")
        if m is not None:
            cls = "meas alt" if c.get("contact") or c.get("loaded") else "meas"
            parts.append(f"<rect x='{left}' y='{y + 18}' width='{max(0.8, sx(m) - left):.1f}' height='12' class='{cls}'>"
                         f"<title>实测 {m:.2f} mm</title></rect>"
                         f"<text x='{sx(m) + 6:.1f}' y='{y + 29}' class='val'>{m:.2f}</text>")
    parts.append("</svg>")
    return "".join(parts)


def svg_chain(chain: Sequence[Dict[str, Any]]) -> str:
    """误差链：每环自身（柱）+ 累计（平方和开方实线、直接相加虚线）。"""
    if not chain:
        return "<p class='muted'>没有误差链数据</p>"
    vmax = _nice_max(max(c["sum_mm"] for c in chain))
    W, H, left, bottom, top = 960, 300, 60, 64, 16
    n = len(chain)
    cw = (W - left - 20) / n
    sy = lambda v: H - bottom - (H - bottom - top) * (v / vmax)  # noqa: E731
    parts = [f"<svg viewBox='0 0 {W} {H}' class='chart' role='img' aria-label='累计误差'>"]
    for t in _ticks(vmax, 5):
        y = sy(t)
        parts.append(f"<line x1='{left}' y1='{y:.1f}' x2='{W - 20}' y2='{y:.1f}' class='grid'/>"
                     f"<text x='{left - 6}' y='{y + 4:.1f}' class='tick' text-anchor='end'>{t:g}</text>")
    rss_pts, sum_pts = [], []
    for i, c in enumerate(chain):
        x0 = left + i * cw
        cx = x0 + cw / 2
        v = c.get("value_mm") or 0.0
        parts.append(f"<rect x='{x0 + cw * 0.3:.1f}' y='{sy(v):.1f}' width='{cw * 0.4:.1f}' height='{sy(0) - sy(v):.1f}' class='meas'>"
                     f"<title>{_e(c['name'])}：{v:.2f} mm</title></rect>"
                     f"<text x='{cx:.1f}' y='{sy(v) - 6:.1f}' class='val' text-anchor='middle'>{v:.2f}</text>"
                     f"<text x='{cx:.1f}' y='{H - bottom + 18}' class='lbl' text-anchor='middle'>{_e(c['name'])}</text>"
                     f"<text x='{cx:.1f}' y='{H - bottom + 36}' class='tick' text-anchor='middle'>"
                     f"累计 √Σ² {c['rss_mm']:.2f} · Σ {c['sum_mm']:.2f}</text>")
        rss_pts.append(f"{cx:.1f},{sy(c['rss_mm']):.1f}")
        sum_pts.append(f"{cx:.1f},{sy(c['sum_mm']):.1f}")
    parts.append(f"<polyline points='{' '.join(sum_pts)}' class='sumline'/>"
                 f"<polyline points='{' '.join(rss_pts)}' class='rssline'/>")
    for pt in rss_pts:
        x, y = pt.split(",")
        parts.append(f"<circle cx='{x}' cy='{y}' r='4' class='rssdot'/>")
    parts.append("</svg>")
    return "".join(parts)


def svg_refine(rep: Dict[str, Any]) -> str:
    passes = (((_step(rep, 3) or {}).get("data") or {}).get("timing") or {}).get("passes") or []
    vals = [_num(p.get("measured_miss_mm")) for p in passes]
    vals = [v for v in vals if v is not None]
    if len(vals) < 2:
        return ""
    vmax = _nice_max(max(vals))
    W, H, left, bottom, top = 480, 220, 50, 40, 16
    step = (W - left - 30) / (len(vals) - 1)
    sy = lambda v: H - bottom - (H - bottom - top) * (v / vmax)  # noqa: E731
    parts = [f"<svg viewBox='0 0 {W} {H}' class='chart small' role='img' aria-label='误差补偿收敛'>"]
    for t in _ticks(vmax, 4):
        parts.append(f"<line x1='{left}' y1='{sy(t):.1f}' x2='{W - 20}' y2='{sy(t):.1f}' class='grid'/>"
                     f"<text x='{left - 6}' y='{sy(t) + 4:.1f}' class='tick' text-anchor='end'>{t:g}</text>")
    pts = []
    for i, v in enumerate(vals):
        x = left + i * step
        pts.append(f"{x:.1f},{sy(v):.1f}")
        parts.append(f"<circle cx='{x:.1f}' cy='{sy(v):.1f}' r='4' class='rssdot'/>"
                     f"<text x='{x:.1f}' y='{sy(v) - 8:.1f}' class='val' text-anchor='middle'>{v:.2f}</text>"
                     f"<text x='{x:.1f}' y='{H - 16}' class='tick' text-anchor='middle'>{'首次' if i == 0 else f'补偿{i}'}</text>")
    parts.append(f"<polyline points='{' '.join(pts)}' class='rssline'/></svg>")
    return "".join(parts)


def _legend() -> str:
    return "<div class='legend'>" + "".join(
        f"<span><i style='background:{c}'></i>{_e(n)}</span>" for n, c in KINDS.values()) + "</div>"


def _detail_rows(rep: Dict[str, Any]) -> str:
    rows = []
    for s in rep.get("steps") or []:
        if s.get("skipped"):
            rows.append(f"<tr class='skip'><td>{_e(s.get('name'))}</td><td colspan='4'>跳过：{_e(s.get('note') or '')}</td></tr>")
            continue
        status = "✓" if s.get("ok", True) else f"✗ {_e(s.get('error') or '')}"
        spd = _num(s.get("speed_rad_s"))
        rows.append(f"<tr class='step'><td>{_e(s.get('name'))}</td><td>{_f(s.get('start_s'), 2)}</td>"
                    f"<td><b>{_f(s.get('dur_s'), 3)}</b></td><td>{'—' if spd is None else f'限速 {spd:.2f} rad/s'}</td>"
                    f"<td>{status}</td></tr>")
        for sub in s.get("subs") or []:
            k = KINDS.get(sub.get("kind") or "io", KINDS["io"])
            rows.append(f"<tr><td class='sub'><i style='background:{k[1]}'></i>{_e(sub.get('name'))}</td>"
                        f"<td>{_f(sub.get('start_s'), 2)}</td><td>{_f(sub.get('dur_s'), 3)}</td>"
                        f"<td>{_e(k[0])}</td><td class='muted'>{_e(sub.get('detail') or '')}</td></tr>")
    return "".join(rows)


def _cp_rows(cps: Sequence[Dict[str, Any]]) -> str:
    rows = []
    for c in cps:
        vec = c.get("vec")
        vs = "—" if not vec else "[" + ", ".join(f"{float(v):+.2f}" for v in vec) + "]"
        rows.append(f"<tr><td>{_e(c['name'])}</td><td>{_f(c.get('plan_mm'), 2)}</td><td><b>{_f(c.get('meas_mm'), 2)}</b></td>"
                    f"<td>{_f(c.get('ori_deg'), 2)}</td><td>{vs}</td><td class='muted'>{_e(c.get('note') or '')}</td></tr>")
    return "".join(rows)


def _kv(d: Dict[str, Any]) -> str:
    return "".join(f"<tr><th>{_e(k)}</th><td>{_e(v)}</td></tr>" for k, v in d.items() if v not in (None, ""))


def render_html(rep: Dict[str, Any]) -> str:
    params = rep.get("params") or {}
    he = rep.get("handeye") or {}
    det = ((_step(rep, 2) or {}).get("data") or {})
    meta = det.get("meta") or {}
    touch = ((_step(rep, 3) or {}).get("data") or {})
    cps = rep.get("checkpoints") or []
    chain = rep.get("error_chain") or []
    total = _num(rep.get("total_s"))
    busy = _busy_s(rep)
    tiles = [
        ("状态", _e(rep.get("status") or "")),
        ("关节限速", "—" if _num(params.get("max_speed_rad_s")) is None else f"{_num(params.get('max_speed_rad_s')):.2f} rad/s"),
        ("总耗时", f"{_f(total, 1)} s"),
        ("其中执行", f"{busy:.1f} s"),
        ("③ 碰点最终误差" + ("（接触）" if touch_contact(rep) is not None else ""), f"{_f(touch.get('measured_miss_mm'), 2)} mm"),
        ("③ 姿态误差", f"{_f(touch.get('measured_ori_deg'), 2)}°"),
        ("误差链累计 √Σ²", f"{_f(chain[-1]['rss_mm'], 2) if chain else '—'} mm"),
    ]
    wg = ((_step(rep, 4) or {}).get("data") or {}).get("weigh") or {}
    if _num(wg.get("mass_kg")) is not None:
        tiles.append(("④ 吸后称重", f"{_f(wg.get('mass_kg'), 3)} kg · {_e(wg.get('text') or '')}"))
    spd = _num(params.get("max_speed_rad_s"))
    info = {
        "关节限速": None if spd is None else (f"{spd:.2f} rad/s（{math.degrees(spd):.1f}°/s）"
                                            + ("；中途改过，见每步明细" if params.get("speed_changed") else "")),
        "报告编号": rep.get("id"), "实例": rep.get("instance"), "开始": _show_time(rep.get("started_at")),
        "结束": _show_time(rep.get("finished_at")),
        "手": params.get("arm"), "TCP": params.get("tcp"), "起手点位": params.get("start_pose"),
        "工作姿态": params.get("work_pose"), "识别参数": params.get("detect_query"),
        "偏置 Δ（mm）": params.get("offset_mm"), "提升 ΔZ（mm）": params.get("lift_dz_mm"),
        "误差补偿": params.get("refine"), "④ 回提升点": params.get("retreat"), "吸盘吸": params.get("suck"),
        "吸几秒后回": params.get("suck_s"), "手眼结果": he.get("name"), "识别时立柱（mm）": det.get("lift_mm"),
    }
    det_info = {
        "识别物": f"{meta.get('display_name') or ''} {meta.get('label') or ''}".strip(),
        "置信度": _f(meta.get("confidence"), 3), "网格": f"{meta.get('n_cells', '?')}×{meta.get('n_cells', '?')}",
        "缺深度点（左 / 右）": f"{meta.get('missing_left', '?')} / {meta.get('missing_right', '?')}",
        "平面 RMS / 最大（mm）": f"{_f(meta.get('plane_rms_mm'), 2)} / {_f(meta.get('plane_max_mm'), 2)}",
        "保留 / 丢弃点": f"{meta.get('plane_kept', '?')} / {meta.get('plane_dropped', '?')}"
                     f"（离面 {meta.get('plane_off_plane', '?')}，离格 {meta.get('plane_off_grid', '?')}）",
        "中心（躯干系 mm）": det.get("center_mm"),
    }
    he_eyes = he.get("eyes") or {}
    he_info = {f"{'左' if e == 'left' else '右'}眼残差": f"平移 {_f(v.get('trans_mean_mm'), 2)} mm（最大 {_f(v.get('trans_max_mm'), 2)}），"
               f"旋转 {_f(v.get('rot_mean_deg'), 3)}°，内点 {v.get('inliers')}/{v.get('samples')}" for e, v in he_eyes.items()}
    he_info.update({"双目重投影 RMS（px）": _f(he.get("stereo_rms_px"), 3), "基线（mm）": _f(he.get("baseline_mm"), 2)})
    refine_svg = svg_refine(rep)
    return f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>工作流报告 {_e(rep.get('id'))}</title>
<style>
:root {{ --bg:#f6f7f9; --card:#fff; --ink:#1d232b; --muted:#6b7480; --line:#e3e6ea; --grid:#e8ebef; --plan:#b9c7d8; --meas:#2f7fd8; --rss:#d1495b; --sum:#9aa3ad; }}
@media (prefers-color-scheme: dark) {{ :root {{ --bg:#0f1318; --card:#171c23; --ink:#e6e9ee; --muted:#97a0ab; --line:#2a313b; --grid:#252c35; --plan:#4a5a6e; --meas:#5aa2f0; --rss:#ef6f7f; --sum:#6b7480; }} }}
* {{ box-sizing:border-box; }}
body {{ margin:0; background:var(--bg); color:var(--ink); font:14px/1.5 -apple-system,"Segoe UI","PingFang SC","Microsoft YaHei",sans-serif; }}
main {{ max-width:1040px; margin:0 auto; padding:20px 16px 48px; }}
h1 {{ font-size:20px; margin:0 0 4px; }} h2 {{ font-size:16px; margin:0 0 10px; }}
.muted {{ color:var(--muted); }}
.card {{ background:var(--card); border:1px solid var(--line); border-radius:12px; padding:16px; margin:14px 0; overflow-x:auto; }}
.tiles {{ display:grid; grid-template-columns:repeat(auto-fit,minmax(150px,1fr)); gap:10px; }}
.tile {{ background:var(--card); border:1px solid var(--line); border-radius:10px; padding:10px 12px; }}
.tile b {{ display:block; font-size:20px; }} .tile span {{ color:var(--muted); font-size:12px; }}
table {{ border-collapse:collapse; width:100%; font-size:13px; }}
th, td {{ text-align:left; padding:5px 8px; border-bottom:1px solid var(--line); vertical-align:top; }}
th {{ color:var(--muted); font-weight:500; white-space:nowrap; }}
tr.step td {{ background:color-mix(in srgb, var(--meas) 8%, transparent); }}
tr.skip td {{ color:var(--muted); }}
td.sub {{ padding-left:22px; }} td.sub i, .legend i {{ display:inline-block; width:10px; height:10px; border-radius:2px; margin-right:6px; }}
.legend {{ display:flex; flex-wrap:wrap; gap:12px; font-size:12px; color:var(--muted); margin:4px 0 8px; }}
.chart {{ width:100%; min-width:640px; height:auto; display:block; }} .chart.small {{ max-width:480px; min-width:0; }}
.chart .grid {{ stroke:var(--grid); }} .chart .tick {{ fill:var(--muted); font-size:11px; }}
.chart .lbl {{ fill:var(--ink); font-size:12px; }} .chart .val {{ fill:var(--ink); font-size:11px; }}
.chart .stepbg {{ fill:var(--grid); }} .chart .stepbg.bad {{ fill:color-mix(in srgb, var(--rss) 30%, transparent); }}
.chart .plan {{ fill:var(--plan); }} .chart .meas {{ fill:var(--meas); }} .chart .meas.alt {{ fill:var(--sum); }}
.chart .rssline {{ fill:none; stroke:var(--rss); stroke-width:2; }} .chart .rssdot {{ fill:var(--rss); }}
.chart .sumline {{ fill:none; stroke:var(--sum); stroke-width:1.5; stroke-dasharray:5 4; }}
.two {{ display:grid; grid-template-columns:1fr 1fr; gap:14px; }} @media (max-width:760px) {{ .two {{ grid-template-columns:1fr; }} }}
.note {{ font-size:12px; color:var(--muted); margin-top:8px; }}
</style></head><body><main>
<h1>识别-末端到位 · 单次报告</h1>
<div class="muted">{_e(_show_time(rep.get('started_at')))} · 编号 {_e(rep.get('id'))}</div>
<div class="card tiles">{''.join(f"<div class='tile'><span>{k}</span><b>{v}</b></div>" for k, v in tiles)}</div>

<div class="card"><h2>时间线</h2>{_legend()}{svg_timeline(rep)}
<div class="note">每行一步，底色是这一步从按下到结束；彩色块是其中的小段。行与行之间的空白是步与步之间的停顿（逐步执行时等人点按钮）。</div></div>

<div class="card"><h2>各步耗时构成</h2>{_legend()}{svg_step_bars(rep)}</div>

<div class="card"><h2>到位误差（各检查点）</h2>{svg_errors(cps)}
<div class="note">浅色 = 逆解规划误差，深色 = 停稳后用电机角算出的实测误差，灰色 = 碰着物体 / 吸着物体时的实测（不算控制误差）。误差都是 TCP 相对目标点的距离；都按运动学算，不含 TCP 本身和 URDF 的实物误差。</div>
<table><tr><th>检查点</th><th>规划 mm</th><th>实测 mm</th><th>姿态 °</th><th>误差分量 [x, y, z] mm（躯干系）</th><th></th></tr>{_cp_rows(cps)}</table></div>

<div class="card"><h2>累计误差（误差链）</h2>{svg_chain(chain)}
<div class="note">从手眼到最终到位逐环累计：红实线 = 平方和开方（各环独立时的典型合成），灰虚线 = 直接相加（最坏情况）。前两环是标定 / 拟合的统计残差，最后一环是实测到位误差；不含吸盘 TCP 本身的误差。③ 的目标在识别面上 / 以下（ΔZ ≤ 0）时末端会被物体顶住，那时的误差量的是接触，最后一环改用不接触、不带物体的到位点。</div></div>

<div class="card"><h2>误差补偿收敛</h2>{refine_svg or "<p class='muted'>这次没有做补偿（或只到位了一次）</p>"}</div>

<div class="card"><h2>每步明细</h2><table><tr><th>步骤 / 小段</th><th>开始 s</th><th>耗时 s</th><th>种类</th><th>结果 / 说明</th></tr>{_detail_rows(rep)}</table></div>

<div class="two">
<div class="card"><h2>本次参数</h2><table>{_kv(info)}</table></div>
<div class="card"><h2>识别与手眼</h2><table>{_kv(det_info)}{_kv(he_info)}</table></div>
</div>
</main></body></html>
"""
