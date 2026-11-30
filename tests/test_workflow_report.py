"""工作流单次报告：去点接口回分段耗时 / 每趟误差；报告存 JSON + 出带图表的 HTML，能列出、能打开。"""

import time
import urllib.request

import numpy as np

from robot_platform.tasks import workflow_report as wr


def _fake_report():
    return {
        "status": "完成", "started_at": "2026-11-29T14:00:00+08:00", "finished_at": "2026-11-29T14:00:30+08:00",
        "total_s": 30.0,
        "params": {"arm": "right", "tcp": "吸盘中心落点", "offset_mm": [0, 0, 10], "lift_dz_mm": 100, "refine": False,
                   "max_speed_rad_s": 0.5, "suck": False},
        "steps": [
            {"index": 0, "name": "⓪ 起手点位", "start_s": 0.0, "dur_s": 4.0, "ok": True,
             "subs": [{"name": "逆解", "kind": "compute", "start_s": 0.1, "dur_s": 0.2},
                      {"name": "运动", "kind": "move", "start_s": 0.3, "dur_s": 3.0}],
             "data": {"plan_miss_mm": 0.1, "measured_miss_mm": 1.2, "measured_ori_deg": 0.4, "err_vec_mm": [1, 0.5, -0.2]}},
            {"index": 1, "name": "① 工作姿态", "start_s": 4.5, "dur_s": 2.0, "ok": True, "subs": [],
             "data": {"plan_miss_mm": 0.0, "measured_miss_mm": 0.8}},
            {"index": 2, "name": "② 识别中心", "start_s": 7.0, "dur_s": 3.0, "ok": True,
             "subs": [{"name": "YOLO", "kind": "sense", "start_s": 7.1, "dur_s": 1.2}],
             "data": {"meta": {"plane_rms_mm": 5.1, "plane_max_mm": 15.2, "plane_kept": 228, "plane_dropped": 14},
                      "center_mm": [392.6, -108.6, -177.6], "lift_mm": 279.2}},
            {"index": 3, "name": "③ 经提升点碰点", "start_s": 11.0, "dur_s": 8.0, "ok": True,
             "subs": [{"name": "运动：去提升点", "kind": "move", "start_s": 11.5, "dur_s": 3.0}],
             "data": {"plan_miss_mm": 0.2, "measured_miss_mm": 1.5, "measured_ori_deg": 0.6, "refine_passes": 1,
                      "via_plan_miss_mm": 0.3,
                      "timing": {"passes": [
                          {"name": "first", "measured_miss_mm": 2.4, "ori_deg": 0.7, "err_vec_mm": [2, 1, 0.5],
                           "via_pass": {"closest_mm": 6.2, "at_s": 3.0}},
                          {"name": "refine1", "measured_miss_mm": 1.5, "ori_deg": 0.6, "err_vec_mm": [1, 1, 0.3]}]}}},
            {"index": 4, "name": "④ 吸 + 回提升点", "start_s": 20.0, "dur_s": 4.0, "ok": True,
             "subs": [{"name": "吸附等待", "kind": "wait", "start_s": 20.1, "dur_s": 1.0}],
             "data": {"measured_miss_mm": 1.1}},
        ],
    }


def test_report_checkpoints_chain_and_html():
    rep = _fake_report()
    cps = wr.checkpoints(rep)
    names = [c["name"] for c in cps]
    assert "③ 经过提升点" in names and "③ 碰点（首次）" in names and "③ 碰点（补偿第 1 次）" in names
    assert next(c for c in cps if c["name"] == "③ 经过提升点")["meas_mm"] == 6.2
    chain = wr.error_chain(rep)
    # 没手眼信息时只有识别和控制两环；累计按平方和开方 / 相加
    assert [round(c["value_mm"], 2) for c in chain] == [5.1, 1.5]
    assert abs(chain[-1]["rss_mm"] - np.hypot(5.1, 1.5)) < 1e-9 and abs(chain[-1]["sum_mm"] - 6.6) < 1e-9
    out = wr.save(rep)
    assert out["ok"] and out["url"].endswith(".html")
    page = wr.html_path(out["id"]).read_text(encoding="utf-8")
    for s in ("时间线", "各步耗时构成", "到位误差", "累计误差", "误差补偿收敛", "每步明细", "<svg"):
        assert s in page, s
    assert any(r["id"] == out["id"] for r in wr.list_reports())
    assert wr.html_path("../etc") is None
    assert "0.50 rad/s" in page  # 记了速度
    # ① 和 ② 同时跑：执行时长按时间段并集算，不会比总时长还长
    par = _fake_report()
    par["steps"][2].update(start_s=4.5, dur_s=3.0)  # 和 ①（4.5 起 2 s）重叠
    assert abs(wr._busy_s(par) - (4.0 + 3.0 + 8.0 + 4.0)) < 1e-9


def test_report_contact_and_loaded_not_control_error():
    rep = _fake_report()
    rep["params"].update({"offset_mm": [0, 0, -5], "suck": True})
    cps = {c["name"]: c for c in wr.checkpoints(rep)}
    touch = cps["③ 碰点（首次）（接触）"]
    assert touch["contact"] and "以下 5 mm" in touch["note"] and "+0.5 mm" in touch["note"]
    assert cps["④ 吸 + 回提升点（吸着物体）"]["loaded"]
    chain = wr.error_chain(rep)
    # ③ 碰着、④ 吸着都不算：控制误差取 ⓪ ① 里最大的 1.2 mm
    assert chain[-1]["name"].startswith("控制到位误差") and chain[-1]["value_mm"] == 1.2
    assert "（接触）" in wr.render_html({**rep, "checkpoints": wr.checkpoints(rep), "error_chain": chain})

    # ④ 称重并补偿过：多一个「称重补偿后」到位点（不算带物体），页面上有称重那一格
    rep["steps"][4]["data"]["weigh"] = {"mass_kg": 0.31, "text": "已吸上", "after_miss_mm": 0.6, "before_miss_mm": 8.2,
                                        "after_err_vec_mm": [0.1, 0.2, -0.5]}
    cps = {c["name"]: c for c in wr.checkpoints(rep)}
    assert not cps["④ 称重补偿后"].get("loaded") and cps["④ 称重补偿后"]["meas_mm"] == 0.6
    page = wr.render_html({**rep, "checkpoints": wr.checkpoints(rep), "error_chain": wr.error_chain(rep)})
    assert "④ 吸后称重" in page and "0.310 kg" in page


def test_goto_returns_timing_and_report_served(mock_server):
    c = mock_server
    assert c.post("/api/engage")[0] == 200
    c.post("/api/speed", {"max_speed_rad_s": 1.0})
    for path, body in [("/api/tcp/new-flange", {"name": "报告法兰", "arm": "right", "force": True}),
                       ("/api/tcp/load", {"name": "报告法兰"}),
                       ("/api/work-pose/clear", {"tcp_name": "报告法兰"})]:
        assert c.post(path, body)[0] == 200
    time.sleep(0.5)
    p0 = np.asarray(c.get("/api/scene")["arms"]["right"]["scene"]["wrist_T"])[:3, 3]
    code, d = c.post("/api/points/goto-xyz", {
        "point_m": p0.tolist(), "arm": "right", "refine": True,
        "via_offset_mm": [0, 0, 40], "via_external": True, "offset_mm": [0, 0, 20], "external": False})
    assert code == 200 and d["ok"], d
    tm = d["timing"]
    assert tm["ik_via_s"] >= 0 and tm["ik_target_s"] >= 0 and tm["total_s"] > 0
    first = tm["passes"][0]
    assert first["move_s"] > 0 and first["still_s"] >= 0
    assert first["via_pass"] and first["via_pass"]["closest_mm"] < 20 and 0 < first["via_pass"]["at_s"] < first["move_s"]
    assert len(d["err_vec_mm"]) == 3 and abs(np.linalg.norm(d["err_vec_mm"]) - d["measured_miss_mm"]) < 1e-6

    # ④ 回同一个提升点：带上 ③ 解出的关节角就不再逆解；关节角对不上目标（偏置改了）就照常解
    assert len(d["via_q_rad"]) == 7, d
    back = {"point_m": p0.tolist(), "arm": "right", "offset_mm": [0, 0, 40], "external": False, "refine": False}
    code, r = c.post("/api/points/goto-xyz", {**back, "q_hint_rad": d["via_q_rad"]})
    assert code == 200 and r["ok"] and r["timing"]["ik_reused"] and "复用" in r["ik_note"], r
    assert abs(r["plan_miss_mm"] - d["via_plan_miss_mm"]) < 1e-6 and r["measured_miss_mm"] < 3.0
    code, r2 = c.post("/api/points/goto-xyz", {**back, "offset_mm": [0, 0, 60], "q_hint_rad": d["via_q_rad"]})
    assert r2["ok"] and not r2["timing"]["ik_reused"], r2

    # ① 工作姿态的分段计时：准备 / 逆解 / … / 复核 + 锁定，加起来不超过总时长
    assert c.post("/api/work-pose/save", {"name": "报告姿态", "tcp_name": "报告法兰", "arm": "right"})[0] == 200
    code, w = c.post("/api/work-pose/load", {"name": "报告姿态", "tcp_name": "报告法兰", "arm": "right"})
    assert code == 200 and w["ok"], w
    tw = w["timing"]
    parts = sum(tw[k] for k in ("prep_s", "ik_s", "plan_s", "move_s", "still_s", "verify_s"))
    assert tw["verify_s"] >= 0 and tw["prep_s"] >= 0 and parts <= tw["total_s"] + 1e-6, tw
    c.post("/api/work-pose/clear", {"tcp_name": "报告法兰"})
    c.post("/api/release")

    lh = c.get("/api/lift/height")  # 工作流查「立柱动没动」用的轻接口
    assert lh["ok"] and lh["available"] and isinstance(lh["height_mm"], float) and lh["age_s"] < 1.0, lh
    code, s = c.post("/api/workflow/report/save", {"report": _fake_report()})
    assert code == 200 and s["ok"], s
    code, lst = c.post("/api/workflow/report/list", {"limit": 3})
    assert lst["ok"] and lst["reports"][0]["id"] == s["id"]
    with urllib.request.urlopen(c.base + s["url"], timeout=10) as r:
        assert r.status == 200 and "识别-末端到位" in r.read().decode("utf-8")
    assert not c.post("/api/workflow/report/save", {"report": {"x": 1}})[1]["ok"]
