"""识别定位「校准」：跑飞的点直接丢掉，不能把平面拧斜、也不能连累好点。"""

import numpy as np

from robot_platform.perception import detect_localize as dl


class _HE:
    def _left_cam_to_torso(self, cfg):
        return np.eye(4)


class _App:
    handeye = _HE()


def _grid(n=10, tilt_deg=0.0, noise_mm=1.5, seed=0):
    rng = np.random.default_rng(seed)
    side = n + 1
    u, v = np.meshgrid(np.arange(side), np.arange(side))
    P = np.stack([u.ravel() * 0.01, v.ravel() * 0.01, np.full(side * side, 0.8)], 1)
    t = np.radians(tilt_deg)
    P[:, 2] += P[:, 1] * np.tan(t)
    L = P + rng.normal(0, noise_mm / 1000, P.shape)
    R = P + rng.normal(0, noise_mm / 1000, P.shape)
    return P, L, R


def _run(L, R, monkeypatch, n=10):
    import robot_platform.calib.handeye.config as hc
    monkeypatch.setattr(hc, "load_config", lambda: {})
    d = dl.DetectLocalize(_App())
    d.grid_n = n
    d.left_cam, d.right_cam = L, R
    out = d.calibrate()
    assert out["ok"], out
    return d, out


def _normal_tilt_deg(pts):
    c = pts - pts.mean(0)
    nrm = np.linalg.svd(c)[2][-1]
    return float(np.degrees(np.arccos(abs(nrm[2]))))


def test_depth_outliers_dropped_plane_stays_flat(monkeypatch):
    P, L, R = _grid()
    rng = np.random.default_rng(1)
    bad = rng.choice(P.shape[0], 12, replace=False)
    R[bad, 2] += rng.uniform(0.3, 0.5, bad.size)  # 右目 12 个点深度跑飞到背景
    R[bad, 0] += rng.uniform(0.1, 0.3, bad.size)
    d, out = _run(L, R, monkeypatch)
    m = out["meta"]
    # 只丢坏点：左目一个都不丢，右目只丢那 12 个
    assert m["plane_kept_left"] == P.shape[0]
    assert m["plane_dropped_right"] == bad.size and set(bad.tolist()).isdisjoint(d.cal_idx_right.tolist())
    # 平面没被拧斜（旧算法这里会斜 60° 以上）
    assert _normal_tilt_deg(np.vstack([d.left_cal, d.right_cal])) < 1.0
    c = d.extract_center()
    assert c["ok"], c
    assert np.linalg.norm(np.asarray(c["center_m"]) - P[60]) * 1000 < 2.0  # 11×11 的中心格 (5,5)


def test_in_plane_outliers_dropped(monkeypatch):
    P, L, R = _grid()
    R[[3, 50, 100], 0] += 0.25  # 深度对、但横向偏了 25 cm（采到旁边同高度的东西）
    d, out = _run(L, R, monkeypatch)
    assert out["meta"]["plane_off_grid"] == 3
    assert {3, 50, 100}.isdisjoint(d.cal_idx_right.tolist())
    assert d.cal_idx_left.size == P.shape[0]
    c = d.extract_center()
    assert np.linalg.norm(np.asarray(c["center_m"]) - P[60]) * 1000 < 2.0


def test_tilted_real_plane_kept(monkeypatch):
    # 物体本身是斜的：校准要保留真实的斜度，不能「拉平」
    P, L, R = _grid(tilt_deg=25.0)
    d, out = _run(L, R, monkeypatch)
    assert out["meta"]["plane_dropped"] == 0
    assert abs(_normal_tilt_deg(np.vstack([d.left_cal, d.right_cal])) - 25.0) < 0.5


def test_missing_depth_per_eye(monkeypatch):
    P, L, R = _grid()
    L[[0, 1]] = np.nan
    R[[5]] = np.nan
    d, out = _run(L, R, monkeypatch)
    assert d.cal_idx_left.size == P.shape[0] - 2 and d.cal_idx_right.size == P.shape[0] - 1
