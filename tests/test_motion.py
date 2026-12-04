"""末端限速、TCP 按住移动。"""

from __future__ import annotations

import math
import time
from types import SimpleNamespace

import numpy as np
import pytest

from robot_platform.control.arm_loop import ArmLoop
from robot_platform.control.fk_scene import RobotKinematics
from robot_platform.core.robot_profile import load_profile
from robot_platform.web.api.motion import dls_step, tcp_pose


def _kin():
    prof = load_profile("g1d")
    return prof, RobotKinematics(prof.urdf, "torso_link")


@pytest.mark.skip(reason="末端限速在 safety/integration 上没启用（负责人 2026-12-04：先只用关节限速）；启用时去掉这行")
def test_seg_speed_cap_keeps_tcp_under_limit():
    """按换算出的关节速度沿关节直线走，末端（TCP）速度处处不超过限速。"""
    prof, kin = _kin()
    tcp = np.array([0.25, 0.05, -0.06])
    fake = SimpleNamespace(tcp_speed={"right": 0.05}, kin=kin, _tcp_point=lambda arm: tcp)
    model = kin.arms["right"].model
    lim = model.joint_limits()
    rng = np.random.default_rng(0)
    for _ in range(10):
        q0 = rng.uniform(lim[:, 0] * 0.6, lim[:, 1] * 0.6)
        q1 = rng.uniform(lim[:, 0] * 0.6, lim[:, 1] * 0.6)
        cap = ArmLoop.seg_speed_cap(fake, "right", q0, q1)
        assert math.isfinite(cap) and cap > 0
        D = q1 - q0
        T = float(np.max(np.abs(D))) / cap  # 按 cap（各关节最大值口径）走完要的时间
        n = 400
        pts = [tcp_pose(model, q0 + D * (i / n), tcp)[0] for i in range(n + 1)]
        v = np.linalg.norm(np.diff(pts, axis=0), axis=1) / (T / n)
        assert v.max() <= 0.05 * 1.02, v.max()
    # 不限速 / 原地：inf
    assert ArmLoop.seg_speed_cap(SimpleNamespace(tcp_speed={}, kin=kin, _tcp_point=lambda a: tcp),
                                 "right", q0, q1) == math.inf
    assert ArmLoop.seg_speed_cap(fake, "right", q0, q0) == math.inf


def test_dls_step_follows_small_moves():
    prof, kin = _kin()
    model = kin.arms["right"].model
    lim = model.joint_limits()
    tcp = np.array([0.2, 0.0, -0.05])
    q = np.asarray(prof.arms["right"].home_q, dtype=float)
    c, R = tcp_pose(model, q, tcp)
    for _ in range(20):  # 20 拍、每拍上 1 mm
        c = c + np.array([0.0, 0.0, 0.001])
        q, miss, ori = dls_step(model, q, tcp, c, R, lim)
        assert miss < 0.5 and ori < 0.2


def test_tcp_speed_config_and_hold_to_move(mock_server):
    c = mock_server
    # 末端限速：存、读、清
    # safety/integration：末端限速没启用（负责人 2026-12-04），设具体值要明说没启用；设“不限”照常
    code, d = c.post("/api/runtime-config/tcp-speed", {"arm": "right", "mms": 15})
    assert not d["ok"] and "没有启用" in str(d.get("error", "")), d
    code, d = c.post("/api/runtime-config/tcp-speed", {"arm": "right", "mms": 0})
    assert d["ok"], d
    code, d = c.post("/api/runtime-config/tcp-speed", {"arm": "right", "mms": 9999})
    assert not d["ok"]
    # 给右手一个法兰 TCP（TCP = 法兰原点）并应用
    c.post("/api/tcp/new-flange", {"name": "t_flange", "arm": "right", "force": True})
    code, d = c.post("/api/runtime-config/tcp", {"name": "t_flange", "arm": "right"})
    assert d["ok"], d
    st = c.get("/api/scene")
    if st["ctrl"].get("engaged"):
        c.post("/api/release")
        c.wait(lambda s: not s["ctrl"]["engaged"] and not s["ctrl"].get("transition"))
    assert c.post("/api/engage")[0] == 200
    prof, kin = _kin()
    model = kin.arms["right"].model

    def tcp_now():
        q = np.asarray(c.get("/api/scene")["ctrl"]["arms"]["right"]["cmd_rad"], dtype=float)
        return tcp_pose(model, q, np.zeros(3))[0]

    p0 = tcp_now()
    body = {"arm": "right", "mode": "translate", "axis": "x", "sign": 1, "speed_mms": 40}
    code, d = c.post("/api/tcp/hold", {**body, "start": True})
    assert d["ok"], d
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.5:
        time.sleep(0.1)
        code, d = c.post("/api/tcp/hold", body)
        assert d["ok"], d
    p1 = tcp_now()
    moved = float(np.linalg.norm(p1 - p0)) * 1000.0
    # 按住 40 mm/s（这条分支没有末端限速）：1.5 s 走不超过约 40×1.5 + 余量；按住移动经运控核心发手动目标
    # 下限放宽：第一次 set_target 要起碰撞检查子进程，机器忙时头几百 ms 可能还没动
    assert 1.0 < moved < 40 * 1.6 + 3.0, moved
    assert p1[0] > p0[0]  # 往 +X 走
    code, d = c.post("/api/tcp/hold-stop", {"arm": "right", "reason": "松手"})
    assert "runtime" not in d  # 心跳 / 停止的回复不带运行配置快照
    time.sleep(0.5)
    st = c.post("/api/tcp/hold-stop", {"arm": "right"})[1]["hold"]
    assert not st["running"] and st["stop_reason"] == "松手" and not st["error"], st
    p2 = tcp_now()
    time.sleep(0.5)
    assert np.linalg.norm(tcp_now() - p2) < 1e-4  # 松手后停住
    # 不发心跳：0.6 s 后自己停，原因写明
    c.post("/api/runtime-config/tcp-speed", {"arm": "right", "mms": 0})
    code, d = c.post("/api/tcp/hold", {**body, "start": True})
    time.sleep(1.0)
    code, d = c.post("/api/tcp/hold", body)
    assert not d["ok"]  # 已停，叫页面别再发心跳
    assert "心跳" in d["error"] and d["hold"]["stop_reason"] == "心跳超时", d
    c.post("/api/release")


def test_wait_cmd_caught_waits_for_final_waypoint():
    """绕行时 desired 只是当前段终点：cmd 追上它但还有中间点，不算到位。"""
    import threading

    from robot_platform.calib.payload import identify as iden

    states = [
        {"cmd_rad": [0.1], "desired_rad": [0.1], "final_rad": [0.5], "detour_left": 2},
        {"cmd_rad": [0.3], "desired_rad": [0.5], "final_rad": [0.5], "detour_left": 1},
        {"cmd_rad": [0.5], "desired_rad": [0.5], "final_rad": [0.5], "detour_left": 0},
    ]
    calls = []

    class Fake:
        def status(self):
            calls.append(1)
            return states[min(len(calls) - 1, 2)]

    iden.wait_cmd_caught(Fake(), threading.Event(), timeout_s=5.0)
    assert len(calls) == 3


def test_hold_translate_keeps_rotated_orientation_under_free_lock(mock_server):
    """可平转的工作姿态锁定后绕 z 转了一下，再按住平移：姿态保持转过之后的，不被拉回锁定时的朝向。"""
    c = mock_server
    c.post("/api/runtime-config/tcp-speed", {"arm": "right", "mms": 0})
    c.post("/api/tcp/new-flange", {"name": "t_flange", "arm": "right", "force": True})
    assert c.post("/api/runtime-config/tcp", {"name": "t_flange", "arm": "right"})[1]["ok"]
    st = c.get("/api/scene")
    if st["ctrl"].get("engaged"):
        c.post("/api/release")
        c.wait(lambda s: not s["ctrl"]["engaged"] and not s["ctrl"].get("transition"))
    assert c.post("/api/engage")[0] == 200
    code, d = c.post("/api/work-pose/save", {"name": "wp_free", "tcp_name": "t_flange", "arm": "right",
                                             "free": "gravity_z"})
    assert d.get("ok", True), d
    code, d = c.post("/api/work-pose/load", {"name": "wp_free", "tcp_name": "t_flange", "arm": "right"})
    assert d.get("ok", True) and d.get("locked"), d
    prof, kin = _kin()
    model = kin.arms["right"].model

    def pose():
        a = c.get("/api/scene")["ctrl"]["arms"]["right"]
        return tcp_pose(model, np.asarray(a["cmd_rad"], dtype=float), np.zeros(3))

    def settle():
        c.wait(lambda s: not s["ctrl"]["arms"]["right"]["moving"], timeout_s=20.0)

    code, d = c.post("/api/tcp/jog", {"arm": "right", "mode": "rotate", "axis": "z", "sign": 1, "step_deg": 20})
    assert d["ok"] and d["work_pose_locked"], d  # 绕重力转：锁还在
    settle()
    c1, R1 = pose()
    body = {"arm": "right", "mode": "translate", "axis": "y", "sign": 1, "speed_mms": 20}
    c.post("/api/tcp/hold", {**body, "start": True})
    time.sleep(0.15)
    c.post("/api/tcp/hold", body)
    c.post("/api/tcp/hold-stop", {"arm": "right", "reason": "松手"})
    settle()
    c2, R2 = pose()
    from robot_platform.web.api.motion import _rotvec

    turned = float(np.degrees(np.linalg.norm(_rotvec(R2 @ R1.T))))
    assert turned < 1.0, f"姿态被拉回了 {turned:.1f}°"
    moved = float(np.linalg.norm(c2 - c1)) * 1000.0
    assert moved < 15.0 and (c2 - c1)[1] > 0, moved  # 点一下只往左走一点
    c.post("/api/work-pose/clear", {})
    c.post("/api/release")


def test_jog_and_hold_use_flange_without_tcp(mock_server):
    """这只手配置成不用 TCP：点动、按住移动都按法兰末端走，不报「先调用 TCP」。"""
    c = mock_server
    c.post("/api/runtime-config/tcp-speed", {"arm": "left", "mms": 0})
    code, d = c.post("/api/runtime-config/tcp", {"name": "__none__", "arm": "left"})
    assert d.get("ok", True), d
    st = c.get("/api/scene")
    if st["ctrl"].get("engaged"):
        c.post("/api/release")
        c.wait(lambda s: not s["ctrl"]["engaged"] and not s["ctrl"].get("transition"))
    assert c.post("/api/engage")[0] == 200
    prof, kin = _kin()
    model = kin.arms["left"].model

    def flange():
        q = np.asarray(c.get("/api/scene")["ctrl"]["arms"]["left"]["cmd_rad"], dtype=float)
        return tcp_pose(model, q, np.zeros(3))[0]

    p0 = flange()
    code, d = c.post("/api/tcp/jog", {"arm": "left", "mode": "translate", "axis": "z", "sign": 1, "step_mm": 5})
    assert d.get("ok"), d
    c.wait(lambda s: not s["ctrl"]["arms"]["left"]["moving"], timeout_s=20.0)
    p1 = flange()
    assert abs((p1 - p0)[2] * 1000.0 - 5.0) < 1.0, (p1 - p0) * 1000.0
    body = {"arm": "left", "mode": "translate", "axis": "x", "sign": 1, "speed_mms": 20}
    code, d = c.post("/api/tcp/hold", {**body, "start": True})
    assert d["ok"], d
    for _ in range(5):
        time.sleep(0.1)
        assert c.post("/api/tcp/hold", body)[1]["ok"]
    c.post("/api/tcp/hold-stop", {"arm": "left", "reason": "松手"})
    c.wait(lambda s: not s["ctrl"]["arms"]["left"]["moving"], timeout_s=20.0)
    assert flange()[0] > p1[0] + 0.002
    c.post("/api/release")


def test_hold_crosses_singularity(mock_server):
    """真机上卡住的左手姿态：保持朝向往上，一阶 DLS 走不动；按住移动应自己穿过去接着走。"""
    c = mock_server
    c.post("/api/runtime-config/tcp-speed", {"arm": "left", "mms": 0})
    c.post("/api/runtime-config/tcp", {"name": "__none__", "arm": "left"})
    st = c.get("/api/scene")
    if st["ctrl"].get("engaged"):
        c.post("/api/release")
        c.wait(lambda s: not s["ctrl"]["engaged"] and not s["ctrl"].get("transition"))
    assert c.post("/api/engage")[0] == 200
    q_stuck = np.radians([-0.6, 21.0, -45.7, 82.7, 32.2, -43.6, 6.4])
    code, d = c.post("/api/target", {"q": q_stuck.tolist(), "arm": "left"})
    assert code == 200, d
    c.wait(lambda s: not s["ctrl"]["arms"]["left"]["moving"], timeout_s=30.0)
    prof, kin = _kin()
    model = kin.arms["left"].model

    def pose():
        q = np.asarray(c.get("/api/scene")["ctrl"]["arms"]["left"]["cmd_rad"], dtype=float)
        return tcp_pose(model, q, np.zeros(3))

    p0, R0 = pose()
    body = {"arm": "left", "mode": "translate", "axis": "z", "sign": 1, "speed_mms": 20}
    assert c.post("/api/tcp/hold", {**body, "start": True})[1]["ok"]
    t0 = time.monotonic()
    while time.monotonic() - t0 < 4.0:
        time.sleep(0.1)
        code, d = c.post("/api/tcp/hold", body)
        assert d["ok"], d
    st = c.post("/api/tcp/hold-stop", {"arm": "left", "reason": "松手"})[1]["hold"]
    assert st["crossed"] >= 1 and not st["error"], st
    c.wait(lambda s: not s["ctrl"]["arms"]["left"]["moving"], timeout_s=20.0)
    p1, R1 = pose()
    from robot_platform.web.api.motion import _rotvec

    dz = (p1 - p0)[2] * 1000.0
    side = float(np.linalg.norm((p1 - p0)[:2])) * 1000.0
    turned = float(np.degrees(np.linalg.norm(_rotvec(R1 @ R0.T))))
    assert dz > 10.0 and side < 3.0 and turned < 1.0, (dz, side, turned)
    c.post("/api/release")
