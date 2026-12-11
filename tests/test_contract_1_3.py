"""契约 1.3（2026-12-04，合入同事 11-30 的 main 时加）：GoalRequest 带多点、check、external / externals。

- 多点 = 依次经过、中间不停（ArmLoop.set_waypoints），和单点目标走同一道闸：
  急停锁存、lowstate 过期、占用被撤销都拒绝。
- check=False 不做碰撞检查（负责人 12-04：持租约的都可以用）；external 原样交给碰撞闸门。
- 同事的末端限速这条分支上没启用（负责人 12-04）：设具体值就拒绝，限速只按关节限速。
"""
import json

import numpy as np
import pytest

from g1_contracts import wire
from g1_contracts.motion import CONTRACT_VERSION, GoalRequest, MotionRejected, Reason, Resource, Verdict
from robot_platform.control.arm_loop import PermissionErrorMotion

from test_motion_core import R, _away, _cmd, _desired, core, rig  # noqa: F401  （fixtures）


class RecordingGuard:
    """记下每次碰撞检查的参数；从不拦。"""

    enabled = True
    detour = False

    def __init__(self):
        self.calls = []

    def check_move(self, arm, q0, q1, others, external=True):
        self.calls.append((arm, np.asarray(q1, float).copy(), external))


# ---------------------------------------------------------------- 契约本身

def test_version_and_new_fields_validate():
    assert CONTRACT_VERSION in ("1.3", "1.4")  # 1.4 only adds disable
    base = dict(lease_id="l", epoch=1, seq=1, resource=Resource.RIGHT_ARM, path=[[0.0] * 7, [0.1] * 7])
    req = GoalRequest(**base, check=False, externals=[True, "touch"])
    assert req.check is False and req.externals == (True, "touch")
    assert req.segment_external(0) is True and req.segment_external(1) == "touch"
    assert GoalRequest(**base).segment_external(1) is True
    for bad in ({"external": "sometimes"}, {"externals": [True]}, {"externals": [True, 1]}, {"check": 1}):
        with pytest.raises(ValueError):
            GoalRequest(**base, **bad)


def test_new_fields_round_trip_over_the_wire():
    req = GoalRequest(lease_id="l", epoch=3, seq=7, resource=Resource.RIGHT_ARM, path=[[0.0] * 7, [0.2] * 7],
                      allow_detour=True, check=False, external=False, externals=[False, "touch"])
    msg = wire.message("goal", 7, request=wire.to_wire(req))
    back = wire.decode(wire.encode(msg), wire.CLIENT_TYPES)
    assert wire.from_wire(GoalRequest, back["request"]) == req
    # 1.2 的对端（版本不同）一律拒收，不会把多点目标当单点执行
    raw = dict(msg, v="1.2")
    with pytest.raises(wire.WireError) as e:
        wire.decode(json.dumps(raw).encode(), wire.CLIENT_TYPES)
    assert e.value.kind == "version"
    # 坏的 external 在线上就被拒
    bad = dict(wire.to_wire(req), external="sometimes")
    with pytest.raises(wire.WireError):
        wire.from_wire(GoalRequest, bad)


# ---------------------------------------------------------------- 核心：多点、check、external

def test_move_through_passes_the_via_point_and_ends_at_the_target(rig, core):
    _, _, _, loop = rig
    with core.lease_arm("right", "t") as lr:
        via, end = _away(loop, d=-0.05), _away(loop, d=-0.1)
        ack = lr.move_through([via, end])
        assert ack.verdict is Verdict.ACCEPTED
        st = loop.status()["arms"]["right"]
        assert np.asarray(st["final_rad"]) == pytest.approx(end)
        assert st["detour_left"] >= 1  # 经过点还在路上


def test_check_and_external_reach_the_collision_gate(rig, core):
    _, _, _, loop = rig
    guard = RecordingGuard()
    loop.collision_guard = guard
    with core.lease_arm("right", "t", external="touch") as lr:
        lr.move_to(_away(loop, d=-0.05))
        assert guard.calls[-1][2] == "touch"  # 租约的默认值
        lr.move_to(_away(loop, d=-0.06), external=False)
        assert guard.calls[-1][2] is False
        n = len(guard.calls)
        lr.move_to(_away(loop, d=-0.07), check=False)
        assert len(guard.calls) == n  # check=False：不查
        lr.move_through([_away(loop, d=-0.08), _away(loop, d=-0.09)], externals=[True, False])
        assert [c[2] for c in guard.calls[n:]] == [True, False]
    with core.lease_arm("right", "t2", check=False) as lr:
        n = len(guard.calls)
        lr.move_to(_away(loop, d=-0.1))
        assert len(guard.calls) == n


# ---------------------------------------------------------------- ArmLoop.set_waypoints 的闸门

def test_waypoints_refused_while_estop_latched(rig, core):
    _, _, _, loop = rig
    loop.estop_hold(latch="急停已锁定：确认安全后复位")
    with pytest.raises(PermissionErrorMotion, match="急停已锁定"):
        loop.set_waypoints([_away(loop, d=-0.05), _away(loop, d=-0.1)], arm="right")


def test_waypoints_refused_while_lowstate_is_stale(rig, core):
    _, _, _, loop = rig
    with loop._lock:
        loop._stale = "lowstate 已 0.3 s 没更新（上限 0.1 s）"
    try:
        with pytest.raises(PermissionErrorMotion, match="lowstate"):
            loop.set_waypoints([_away(loop, d=-0.05)], arm="right")
    finally:
        with loop._lock:
            loop._stale = None


def test_waypoints_of_a_revoked_owner_are_refused(rig, core):
    _, _, _, loop = rig
    loop.acquire_owner("right", "旧任务")
    loop.release_owner("right", "旧任务")
    before = _desired(loop)
    with pytest.raises(PermissionErrorMotion, match="占用已撤销"):
        loop.set_waypoints([_away(loop, d=-0.05), _away(loop, d=-0.1)], arm="right", owner="旧任务")
    assert _desired(loop) == pytest.approx(before)


def test_core_refuses_waypoints_after_estop(rig, core):
    _, _, _, loop = rig
    lr = core.lease_arm("right", "t")
    core.estop("页面急停")
    with pytest.raises(MotionRejected) as e:
        lr.move_through([_away(loop, d=-0.05), _away(loop, d=-0.1)])
    assert e.value.reason in (Reason.STALE_EPOCH, Reason.ESTOP_LATCHED)
    core.reset_estop()


# ---------------------------------------------------------------- 末端限速：这条分支上没启用

def test_tcp_speed_cap_is_off_on_this_branch(rig):
    _, _, _, loop = rig
    loop.set_tcp_speed("right", None)  # 设成“不限”可以
    with pytest.raises(PermissionErrorMotion, match="没有启用"):
        loop.set_tcp_speed("right", 0.05)
    q = _cmd(loop)
    assert loop.seg_speed_cap("right", q, q + 0.3) == float("inf")


def test_web_tcp_speed_reports_off_and_refuses_a_value():
    from robot_platform.web.api.motion import MotionMixin

    class Page(MotionMixin):
        pass

    page = Page()
    assert page.tcp_speed_status() == {"left": None, "right": None}
    assert page.set_tcp_speed("right", 0) == {"left": None, "right": None}
    with pytest.raises(PermissionErrorMotion, match="没有启用"):
        page.set_tcp_speed("right", 50)
