"""立柱行程范围：读数零点开机漂移后，上限跟着记下的最低点走；到头的点动明说不 ok。"""

from types import SimpleNamespace

from robot_platform.hw import lift_control
from robot_platform.hw.lift_control import LiftController


class _Hs:
    def __init__(self, h):
        self.h = h

    def latest(self):
        return SimpleNamespace(height_m=self.h)

    def age_s(self):
        return 0.0


class _Agv:
    def height_adjust(self, vz):
        return 0

    def stop_height(self):
        return 0


def _ctrl(monkeypatch, height, zero):
    monkeypatch.setattr(lift_control.lift_calib, "load_zero", lambda: zero)
    return LiftController(hispeed=_Hs(height), agv=_Agv(), stroke_max_m=0.4282, default_zero_m=-0.2384)


def test_limits_follow_recorded_zero_after_drift(monkeypatch):
    # G1D 现场：零点漂到 -80.8 mm，读数 231.6 mm（行程 312 mm），旧算法上限 189.8 mm → + 一按就停
    c = _ctrl(monkeypatch, 0.2316, -0.0808)
    lo, hi = c.move_limits()
    assert abs(lo - -0.2384) < 1e-9
    assert abs(hi - (-0.0808 + 0.4282)) < 1e-9
    d = c.jog(30)
    assert d["ok"], d
    c.stop()


def test_limits_zero_recorded_too_high_keeps_factory_range(monkeypatch):
    c = _ctrl(monkeypatch, -0.20, -0.10)
    lo, hi = c.move_limits()
    assert abs(lo - -0.2384) < 1e-9 and hi >= -0.2384 + 0.4282 - 1e-9


def test_jog_at_end_says_so(monkeypatch):
    zero = -0.0808
    c = _ctrl(monkeypatch, zero + 0.4282, zero)
    d = c.jog(30)
    assert not d["ok"] and d.get("at_end") and "到顶" in d["error"], d
    c2 = _ctrl(monkeypatch, -0.2384, zero)
    d = c2.jog(-30)
    assert not d["ok"] and "到底" in d["error"], d
    d = c2.jog(30)  # 到底了往上照常
    assert d["ok"], d
    c2.stop()


class _AgvNoUp(_Agv):
    """往上的指令超时（3104），往下 / 停正常：像立柱顶在物理顶端。"""

    def height_adjust(self, vz):
        return 3104 if vz > 0 else 0


def test_jog_failure_reported_on_next_press(monkeypatch):
    import time as _t

    monkeypatch.setattr(lift_control.lift_calib, "load_zero", lambda: -0.0808)
    c = LiftController(hispeed=_Hs(0.2764), agv=_AgvNoUp(), stroke_max_m=0.4282, default_zero_m=-0.2384)
    assert c.jog(30)["ok"]  # 这一下先回 ok，后台线程发指令才失败
    for _ in range(50):
        if not c.status()["busy"] and c.status()["error"]:
            break
        _t.sleep(0.02)
    c.stop()  # 松键发的 stop 不能把原因吃掉
    d = c.jog(30)
    assert not d["ok"] and "超时" in d["error"] and "物理顶端" in d["error"], d
    d = c.jog(-30)  # 反方向照常
    assert d["ok"], d
    c.stop()
