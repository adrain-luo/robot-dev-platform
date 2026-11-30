"""外部障碍：几何（裁盒、去地面、去本体、体素化、到手臂距离）和接口的采集 → 合成流程。"""

import time

import numpy as np
import pytest

from robot_platform.collision.model import try_load
from robot_platform.core.robot_profile import load_profile
from robot_platform.perception import obstacles as ob
from robot_platform.perception.obstacle_engine import ObstacleEngine, _merge_config

LO, HI = [-0.5, -0.9, -1.1], [1.2, 0.9, 0.6]


@pytest.fixture(scope="module")
def model():
    m = try_load(load_profile("g1d").urdf, "torso_link")
    assert m is not None
    return m


def test_crop_and_ground():
    P = np.array([[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.5, 0.0, -0.85], [0.5, 0.0, -0.80]])
    assert ob.crop_box(P, LO, HI).tolist() == [True, False, True, True]
    g = {"n": [0.0, 0.0, 1.0], "d": 0.86}  # 地面 z = -0.86
    assert ob.above_ground(P, g, 0.03).tolist() == [True, True, False, True]
    assert ob.above_ground(P, None, 0.03).all()


def test_voxelize_bits_and_noise():
    a = np.array([[0.101, 0.101, 0.101]] * 3)  # 同一格 3 点（雷达）
    b = np.array([[0.105, 0.105, 0.105], [0.5, 0.5, 0.5]])  # 同一格 1 点（相机）+ 孤点
    v = ob.voxelize([(a, ob.SRC_LIDAR), (b, ob.SRC_CAMERA)], LO, HI, 0.02, min_points=2)
    assert len(v["centers"]) == 1  # 孤点当噪点丢掉
    assert v["bits"][0] == ob.SRC_LIDAR | ob.SRC_CAMERA and v["counts"][0] == 4
    c = v["centers"][0]
    assert np.all(np.abs(c - 0.1) <= 0.01 + 1e-9)  # 格心离点不到半格
    assert len(ob.voxelize([], LO, HI, 0.02)["centers"]) == 0


def test_robot_mask_hit_only_matches_exact(model):
    q = {}
    A, B, _ = model.world_prims(q)
    rng = np.random.default_rng(1)
    on = 0.5 * (A + B)[~model.is_poly]
    P = np.vstack([on[rng.integers(0, len(on), 3000)] + rng.normal(0, 0.03, (3000, 3)),
                   rng.uniform(LO, HI, (3000, 3))])
    exact = ob.robot_distance(model, q, P, 0.03)
    fast = ob.robot_distance(model, q, P, 0.03, hit_only=True)
    assert np.array_equal(np.isfinite(exact), np.isfinite(fast))
    m = ob.robot_mask(model, q, P, 0.03)
    # 去重后按格心判断、门槛放宽半格对角：真在 3 cm 内的一个不漏，多删的只在 3 cm + 9 mm 以内
    assert m[np.isfinite(exact)].all()
    loose = np.isfinite(ob.robot_distance(model, q, P, 0.03 + 0.0087 * 2))
    assert not (m & ~loose).any()
    # 图元中心都在本体里；工作空间里均匀撒的点绝大多数不是本体
    assert ob.robot_mask(model, q, on, 0.0).all()
    assert m[3000:].mean() < 0.1


def test_nearest_to_arms(model):
    q = {}
    A, B, _ = model.world_prims(q)
    li = model.prim_links.index("right_wrist_yaw_link")
    ids = np.nonzero(model.owner == li)[0]
    tip = (0.5 * (A + B))[ids].mean(axis=0)
    box = tip + np.array([0.0, 0.0, -0.15])  # 右腕正下方 15 cm 一格
    near = ob.nearest_to_arms(model, q, box[None], 0.02)
    r = near["right"]
    assert r is not None and r["link"].startswith("right_")
    exact = float(ob.robot_distance(model, q, box[None], 1.0, links=[model.prim_links.index(l) for l in model.arm_links["right"]])[0])
    assert abs(r["distance_mm"] - (exact - 0.01) * 1000) < 0.5
    assert ob.nearest_to_arms(model, q, np.zeros((0, 3)), 0.02)["right"] is None
    far = ob.nearest_to_arms(model, q, np.array([[1.15, 0.0, 0.55]]), 0.02, cutoff_m=0.05)
    assert far["left"] is None and far["right"] is None


def test_merge_config_clamps():
    cfg = _merge_config({"voxel_mm": 1, "min_points": 2.6, "sources": {"camera": False},
                         "bounds_m": {"x": [0.5, 0.52], "z": [-9, 9]}, "lidar_window_s": "坏"})
    assert cfg["voxel_mm"] == 10.0 and cfg["min_points"] == 3
    assert cfg["sources"] == {"lidar": True, "camera": False}
    assert cfg["bounds_m"]["x"] == [-0.5, 0.8]  # 太窄，退回默认
    assert cfg["bounds_m"]["z"] == [-3.0, 3.0]
    assert cfg["lidar_window_s"] == 1.0


def _fake_lidar_fn():
    """一块桌面（躯干前 0.5 m、下 0.2 m）+ 地面；每次调用新的时间戳。"""
    rng = np.random.default_rng(0)
    table = np.c_[rng.uniform(0.4, 0.7, 4000), rng.uniform(-0.3, 0.3, 4000), np.full(4000, -0.2)]
    ground = np.c_[rng.uniform(-1, 2, 4000), rng.uniform(-1, 1, 4000), np.full(4000, -0.86)]
    pts = np.vstack([table, ground])
    n = [0]

    def fn(min_range):
        n[0] += 1
        return {"pts": pts, "stamp": n[0], "hz": 10.0, "ground": {"n": [0, 0, 1], "d": 0.86}}

    return fn


def _fake_camera_fn():
    rng = np.random.default_rng(2)
    return np.c_[rng.uniform(0.3, 0.35, 3000), rng.uniform(0.0, 0.05, 3000), rng.uniform(0.0, 0.05, 3000)], ""


def test_engine_pipeline():
    g1d = load_profile("g1d")
    # 盒子放大到包住地面、打开去地面（默认盒子下沿在地面上方，去地面默认关）
    api = ObstacleEngine(_fake_lidar_fn(), _fake_camera_fn, g1d.urdf, "torso_link",
                         {"camera_period_s": 0.3, "ground_clear_mm": 30,
                          "bounds_m": {"x": [-0.5, 1.2], "y": [-0.9, 0.9], "z": [-1.1, 0.6]}})
    api.set_state({j: 0.0 for lay in g1d.arms.values() for j in lay.joint_names}, ())
    api.start()
    try:
        deadline = time.monotonic() + 20
        d = api.snapshot()
        while time.monotonic() < deadline and not (d["sources"]["lidar"]["frames"] and d["sources"]["camera"]["frames"]):
            time.sleep(0.1)
            d = api.snapshot()
        assert d["running"] and d["ground"]
        assert d["sources"]["lidar"]["error"] == "" and d["sources"]["camera"]["error"] == ""
        C = np.asarray(d["centers"]).reshape(-1, 3)
        assert len(C) == d["n_voxels"] > 0
        assert C[:, 2].min() > -0.86 + 0.03  # 地面去掉了
        bits = np.asarray(d["bits"])
        table = np.abs(C[:, 2] + 0.2) < 0.02
        assert table.any() and np.all(bits[table] == ob.SRC_LIDAR)
        cam = (C[:, 0] < 0.36) & (C[:, 0] > 0.29)
        assert cam.any() and np.all(bits[cam] == ob.SRC_CAMERA)
        assert set(d["nearest"]) == {"left", "right"}
        # 只开雷达：相机的体素没了
        api.configure(dict(api.config, sources={"lidar": True, "camera": False}))
        d = api.snapshot()
        assert d.get("pending") and d["n_voxels"] == 0  # 换了配置：后台按新配置算出来之前不给旧结果
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and d.get("pending"):
            time.sleep(0.05)
            d = api.snapshot()
        assert not d.get("pending") and d["composed_age_s"] < 1.0
        assert not (np.asarray(d["bits"], dtype=int) & ob.SRC_CAMERA).any()
        api.clear()
        assert api.snapshot()["n_voxels"] >= 0
    finally:
        api.stop()
    assert api.snapshot(with_grid=False)["running"] is False


def test_cluster_sizes():
    ijk = np.array([[0, 0, 0], [1, 1, 1], [2, 2, 2],  # 共角连成一串：3
                    [10, 10, 10], [10, 11, 10],  # 共面：2
                    [20, 0, 0], [22, 0, 0]])  # 隔一格不算连着：各 1
    assert ob.cluster_sizes(ijk).tolist() == [3, 3, 3, 2, 2, 1, 1]
    # 一面墙（大团）不受影响，墙外撒的孤点都是 1
    wall = np.stack(np.meshgrid(np.arange(30), np.arange(20), [0], indexing="ij"), -1).reshape(-1, 3)
    lone = np.array([[5, 5, 10], [15, 3, 20]])
    c = ob.cluster_sizes(np.vstack([wall, lone]))
    assert np.all(c[:len(wall)] == len(wall)) and c[len(wall):].tolist() == [1, 1]
    assert len(ob.cluster_sizes(np.zeros((0, 3)))) == 0
