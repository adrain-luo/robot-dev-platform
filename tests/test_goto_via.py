"""去点「经过点」：先经提升点、不停直接去碰点（工作流 ③）；双目去本体余量单独配置。"""

import threading
import time

import numpy as np


def test_goto_via_lift_point_without_stopping(mock_server):
    c = mock_server
    assert c.post("/api/engage")[0] == 200
    c.post("/api/speed", {"max_speed_rad_s": 1.0})
    for path, body in [("/api/tcp/new-flange", {"name": "via法兰", "arm": "right", "force": True}),
                       ("/api/tcp/load", {"name": "via法兰"}),
                       ("/api/work-pose/clear", {"tcp_name": "via法兰"})]:
        code, d = c.post(path, body)
        assert code == 200, (path, d)
    time.sleep(0.5)  # 仿真起始就是肘弯的姿态
    p0 = np.asarray(c.get("/api/scene")["arms"]["right"]["scene"]["wrist_T"])[:3, 3]
    target = p0 + [0.0, 0.0, 0.0]  # 碰点 = 起点，提升点在上面 4 cm：必须先上去再下来
    zs, moving, stop = [], [], threading.Event()

    def watch():
        while not stop.is_set():
            sc = c.get("/api/scene")
            zs.append(float(np.asarray(sc["arms"]["right"]["scene"]["wrist_T"])[2, 3]))
            moving.append(bool(c.get("/api/status")["ctrl"]["arms"]["right"].get("moving")))
            time.sleep(0.03)

    th = threading.Thread(target=watch, daemon=True)
    th.start()
    try:
        code, d = c.post("/api/points/goto-xyz", {
            "point_m": target.tolist(), "arm": "right", "refine": False,
            "via_offset_mm": [0, 0, 40], "via_external": True, "offset_mm": [0, 0, 0], "external": False,
        })
    finally:
        stop.set()
        th.join()
    assert code == 200 and d["ok"], d
    assert d["measured_miss_mm"] < 3.0
    # 经过了提升点：途中比起点、终点都高出 2 cm 以上
    assert max(zs) > p0[2] + 0.03, (max(zs), p0[2])
    # 中间不停：从开始动到走完，「在走」一直是真（提升点处没有停下来等稳）
    i0 = moving.index(True)
    i1 = len(moving) - 1 - moving[::-1].index(True)
    assert all(moving[i0:i1 + 1]), moving[i0:i1 + 1]
    c.post("/api/release")


def test_camera_self_margin_default_and_range():
    from robot_platform.perception.obstacle_engine import _merge_config

    cfg = _merge_config({})
    assert cfg["self_margin_mm"] == 30.0 and cfg["camera_self_margin_mm"] == 100.0
    # 旧配置文件里没有这个键：补默认 100；超范围夹住
    assert _merge_config({"self_margin_mm": 20})["camera_self_margin_mm"] == 100.0
    assert _merge_config({"camera_self_margin_mm": 500})["camera_self_margin_mm"] == 200.0
