"""感知子进程（真起子进程，--mock）：外部障碍、相机预览 / 取图 / 匹配都走它，主进程这边只转发。"""

import json
import time

import numpy as np
import pytest

from robot_platform.core.robot_profile import load_profile
from robot_platform.perception.perception_worker import PerceptionWorker, worker_args
from robot_platform.web.http_util import RawJson


class _MockApp:
    """仿真后端：仿真雷达；仿真双目相机（实例里没有手眼结果，所以匹配 / 障碍的相机会报缺外参）。"""

    def __init__(self):
        self.profile = load_profile("g1d")
        self.settings = type("S", (), {"base_link": "torso_link", "dds_domain": 0, "network_interface": "",
                                       "unitree_sdk_path": None})()
        self.backend = type("B", (), {"name": "mock"})()
        self.perception = PerceptionWorker(lambda: worker_args(self))

    def _collision_body_q(self):
        return {}

    def _collision_arms_q(self):
        return {n: [0.0] * len(lay.joint_names) for n, lay in self.profile.arms.items()}

    def _collision_tools(self):
        return ()

    def gravity_up(self):
        return np.array([0.0, 0.0, 1.0])


@pytest.fixture()
def app():
    a = _MockApp()
    yield a
    a.perception.close()


def test_obstacles_in_worker(app):
    from robot_platform.perception.obstacle_api import ObstacleAPI

    api = ObstacleAPI(app)
    assert api.handle_get("/api/obstacles", "")["running"] is False  # 没开始：不起子进程
    assert not app.perception.alive
    # 仿真箱子在 x 1.0–1.4、坐在地上：盒子放大、打开去地面
    api.configure({"ground_clear_mm": 30, "bounds_m": {"x": [-0.5, 1.5], "y": [-0.9, 0.9], "z": [-1.1, 0.6]}})
    st = api.handle_post("/api/obstacles/start", {})
    assert st["running"] is True, st
    assert app.perception.alive
    deadline = time.monotonic() + 30
    d = api.handle_get("/api/obstacles", "")
    while time.monotonic() < deadline and not (d.get("n_voxels") and d["sources"]["camera"]["error"]):
        time.sleep(0.3)
        d = api.handle_get("/api/obstacles", "")
    assert d["running"] and d["ground"], d
    assert d["sources"]["lidar"]["error"] == "" and d["n_voxels"] > 0
    assert d["sources"]["camera"]["error"]  # 仿真实例没有手眼结果
    C = np.asarray(d["centers"]).reshape(-1, 3)
    # 仿真地面去掉了（地面有 1 cm 噪声，零星几格漏网），剩下的基本是仿真箱子（x 1.0–1.4、|y| ≤ 0.3，坐在地上）
    in_box = (C[:, 0] > 0.98) & (np.abs(C[:, 1]) < 0.32)
    assert in_box.mean() > 0.95, in_box.mean()
    api.handle_post("/api/obstacles/config", {"voxel_mm": 50})
    d = api.handle_get("/api/obstacles", "")
    assert abs(d["voxel_m"] - 0.05) < 1e-9 and d["config"]["voxel_mm"] == 50
    assert api.handle_post("/api/obstacles/stop", {})["running"] is False
    assert api.handle_get("/api/obstacles", "grid=0")["running"] is False
    assert app.perception.alive  # 停采集不结束子进程（相机可能还在用），空闲 60 s 它自己退


def test_obstacle_config_lock(app):
    """锁定后参数改不了（开始 / 停止照常），锁定状态存进实例、新建 ObstacleAPI 读回来还是锁着。"""
    from robot_platform.perception.obstacle_api import ObstacleAPI

    api = ObstacleAPI(app)
    api.handle_post("/api/obstacles/config", {"voxel_mm": 30})
    rep = api.handle_post("/api/obstacles/lock", {"locked": True})
    assert rep["locked"] is True
    bad = api.handle_post("/api/obstacles/config", {"voxel_mm": 50})
    assert bad["ok"] is False and "锁定" in bad["error"] and bad["config"]["voxel_mm"] == 30
    again = ObstacleAPI(app)
    assert again.locked and again.handle_get("/api/obstacles", "grid=0")["config"]["voxel_mm"] == 30
    assert again.handle_post("/api/obstacles/lock", {"locked": False})["locked"] is False
    assert again.handle_post("/api/obstacles/config", {"voxel_mm": 50})["config"]["voxel_mm"] == 50


def test_camera_in_worker(app):
    from robot_platform.calib.handeye.service import HandEyeAPI

    he = HandEyeAPI(app)
    jpeg, err = he.preview_jpeg()
    assert err == "" and jpeg[:2] == b"\xff\xd8", err  # JPEG
    assert app.perception.starts == 1
    cam = he._camera({})
    f = cam.grab(2.0)
    assert f is not None and f.right is not None and f.color.shape == f.right.shape and f.color.dtype == np.uint8
    pair = cam.grab_pair(2.0)
    assert pair is not None and pair[0].shape == f.color.shape
    m = he._match({})
    if isinstance(m, RawJson):  # 子进程编好的 JSON 原样转发
        m = json.loads(bytes(m))
    assert m["ok"] is False and ("外参" in m["error"] or "标定" in m["error"]), m  # 仿真实例没有手眼结果
    assert he._save_cloud()["ok"] is False  # 还没匹配成功过
    # 子进程被杀以后：下一次请求自己重开
    app.perception.close()
    deadline = time.monotonic() + 10
    while app.perception.alive and time.monotonic() < deadline:
        time.sleep(0.1)
    jpeg, err = he.preview_jpeg()
    assert err == "" and jpeg and app.perception.starts == 2


def test_handeye_without_app_stays_in_process():
    """HandEyeAPI(None)（测试、离线脚本）不起子进程，照旧在本进程算。"""
    from robot_platform.calib.handeye.service import HandEyeAPI

    he = HandEyeAPI(None)
    assert he._perception() is None


def test_gate_feed_from_worker(app):
    """碰撞闸门选了外部避障：后台保持采集、把全部体素拿回主进程；要的来源没数据就报错。"""
    from robot_platform.perception.obstacle_api import ObstacleAPI

    api = ObstacleAPI(app)
    api.configure({"sources": {"lidar": False, "camera": False}})  # 卡片两个都没勾：闸门要的照样采
    C, r, err = api.gate_obstacles("lidar")
    assert err and len(C) == 0  # 刚打开还没数据：拦
    try:
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            C, r, err = api.gate_obstacles("lidar")
            if not err:
                break
            time.sleep(0.2)
        assert err == "", err
        assert abs(r - 0.5 * np.sqrt(3) * api._cfg["voxel_mm"] / 1000.0) < 1e-9
        st = api.gate_status()
        assert st["ok"] and st["voxels"] == len(C)
        # 卡片点停止：闸门在用，采集不停
        rep = api.handle_post("/api/obstacles/stop", {})
        assert rep["running"] is True and "外部避障在用" in rep["worker_error"]
        # 换成相机：仿真实例没有手眼结果 → 相机没数据，拦
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            _C, _r, err = api.gate_obstacles("camera")
            if err and "相机" in err:
                break
            time.sleep(0.2)
        assert "相机" in err, err
    finally:
        api.set_gate("none")
    assert api.gate_obstacles("none")[2] == ""
