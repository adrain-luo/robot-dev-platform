"""吸后称重：静止时用关节力矩反推吸住物体的质量；判空吸 / 双吸；补进前馈、撤销；释放手臂时自动撤销。"""

import time

import numpy as np

from robot_platform.calib.payload import weigh


class _FakeGrav:
    """线性的假重力模型：Y 固定，τ_臂 = 0。"""

    def __init__(self, Y):
        self.Y = np.asarray(Y, float)

    def payload_regressor(self, q, g=None):
        return self.Y

    def tau_arm(self, q, g=None):
        return np.zeros(self.Y.shape[0])

    def tau_payload(self, q, theta, g=None):
        return self.Y @ np.asarray(theta, float)


def test_fit_mass_and_judge():
    rng = np.random.default_rng(0)
    Y = rng.normal(size=(7, 4)) * 2.0
    com = [0.0, 0.0, 0.12]
    r = Y @ np.array([0.3, 0.0, 0.0, 0.3 * 0.12]) + rng.normal(scale=0.01, size=7)
    fit = weigh.fit_mass(_FakeGrav(Y), np.zeros(7), None, r, com)
    assert abs(fit["mass_kg"] - 0.3) < 0.01 and fit["sigma_kg"] < 0.01
    assert weigh.judge(0.01, 0.005, None, 0.05)["verdict"] == "empty"
    assert weigh.judge(0.3, 0.005, None, 0.05)["verdict"] == "loaded"
    assert weigh.judge(0.62, 0.005, 0.3, 0.05)["verdict"] == "heavy"
    assert weigh.judge(0.1, 0.005, 0.3, 0.05)["verdict"] == "light"
    assert weigh.judge(0.31, 0.005, 0.3, 0.05)["verdict"] == "ok"


class _FakeView:
    arm = "right"

    def __init__(self):
        self.theta, self.name = [0.5, 0.0, 0.0, 0.05], "工具"

    def payload_theta(self):
        return self.theta

    def status(self):
        return {"payload_name": self.name}

    def set_payload_theta(self, theta, name=None):
        self.theta, self.name = theta, name


def test_compensate_keeps_base_theta():
    """补偿后称重的基准仍是补偿前那套；撤销恢复原样。"""
    s, v = weigh.WeighSession(), _FakeView()
    s.compensate(v, 0.3, [0, 0, 0.1])
    assert np.allclose(v.theta, [0.8, 0.0, 0.0, 0.08]) and "吸附物" in v.name
    assert np.allclose(s.base_theta(v), [0.5, 0.0, 0.0, 0.05])
    s.compensate(v, 0.35, [0, 0, 0.1])  # 再补一次按新质量覆盖，不叠加
    assert np.allclose(v.theta, [0.85, 0.0, 0.0, 0.085])

    class _Loop:
        def set_payload_theta(self, theta, name=None, *, arm):
            v.theta, v.name = theta, name

    assert s.uncompensate(_Loop(), "right") and v.theta == [0.5, 0.0, 0.0, 0.05] and v.name == "工具"
    assert not s.uncompensate(_Loop(), "right")


def _measure(c, **kw):
    code, d = c.post("/api/weigh/measure", {"arm": "right", **kw})
    assert code == 200 and d["ok"], d
    return d


def test_weigh_end_to_end(mock_server):
    c = mock_server
    assert c.post("/api/engage")[0] == 200
    for path, body in [("/api/tcp/new-flange", {"name": "称重法兰", "arm": "right", "force": True}),
                       ("/api/tcp/load", {"name": "称重法兰"})]:
        assert c.post(path, body)[0] == 200
    time.sleep(0.5)
    base_name = c.get("/api/scene")["ctrl"]["arms"]["right"].get("payload_name")

    empty = _measure(c)
    assert empty["verdict"] == "empty" and abs(empty["mass_kg"]) < 0.02, empty

    # 空手去皮，再挂 0.4 kg：同一姿态走去皮差分
    code, t = c.post("/api/weigh/tare", {"arm": "right"})
    assert code == 200 and t["ok"], t
    assert c.post("/api/mock/load", {"arm": "right", "mass_kg": 0.4})[1]["ok"]
    time.sleep(0.4)
    got = _measure(c, expected_kg=0.2)
    assert got["mode"] == "tare" and abs(got["mass_kg"] - 0.4) < 0.03, got
    assert got["verdict"] == "heavy" and "两个" in got["text"]
    assert got["timing"]["total_s"] < 2.0

    # 补偿：负载名带上吸附物；撤销恢复原来那套
    comp = _measure(c, expected_kg=0.4, compensate=True, target_m=[0.3, -0.2, 0.0])
    assert comp["compensated"] and "吸附物" in comp["payload_name"] and comp["verdict"] == "ok", comp
    assert comp["after_miss_mm"] >= 0 and len(comp["tcp_shift_mm"]) == 3
    assert "吸附物" in c.get("/api/scene")["ctrl"]["arms"]["right"]["payload_name"]
    st = c.post("/api/weigh/status")[1]["weigh"]
    assert abs(st["compensated"]["right"]["mass_kg"] - comp["mass_kg"]) < 1e-9
    # 补偿着再称按补偿前那套算（mock 的重力就是「发出去的前馈」，补偿后手不会真抬回，这里不比读数，见上面的单测）
    code, u = c.post("/api/weigh/uncompensate", {"arm": "right"})
    assert u["ok"] and not u["weigh"]["compensated"]
    assert c.get("/api/scene")["ctrl"]["arms"]["right"].get("payload_name") == base_name

    # 补偿着释放手臂：自动撤销
    _measure(c, compensate=True)
    c.post("/api/release")
    assert not c.post("/api/weigh/status")[1]["weigh"]["compensated"]
    assert c.get("/api/scene")["ctrl"]["arms"]["right"].get("payload_name") == base_name

    # 没接管不让称
    assert not c.post("/api/weigh/measure", {"arm": "right"})[1]["ok"]
    c.post("/api/mock/load", {"arm": "right", "mass_kg": 0})
