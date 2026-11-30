"""末端模型补方块（吸盘）：从模型朝 TCP 的那面补到 TCP 深度，存在模型里、跟着 STL 走，进碰撞体。"""

import numpy as np

from robot_platform.calib import tool_model as tm
from robot_platform.collision import model as cmodel
from robot_platform.collision import tool_geom


def _block(lo, hi):
    """长方体顶点（够用来测：fit_box 只看顶点）。"""
    xs, ys, zs = zip(lo, hi)
    return np.array([[x, y, z] for x in xs for y in ys for z in zs], dtype=float)


def test_fit_box_reaches_tcp_depth():
    # 末端：x 0.04~0.10、y -0.02~0.03、z -0.12~0.0（米）；吸盘在底面下面，TCP 在 z = -0.155
    V = _block([0.04, -0.02, -0.12], [0.10, 0.03, 0.0])
    b = tm.fit_box(V, [0.07, 0.005, -0.155], toward_m=[0.07, 0.005, -0.12])
    C = tm.box_corners(b["center_m"], b["axes"], b["size_m"])
    assert np.isclose(C[:, 2].min(), -0.155, atol=1e-6)          # 底到 TCP 深度
    assert np.isclose(C[:, 2].max(), -0.12 + tm.BOX_OVERLAP_MM / 1000, atol=1e-6)  # 和模型底面接上
    assert np.allclose(sorted(b["size_m"][:2]), [0.05, 0.06], atol=1e-6)  # 底面轮廓 = 模型底面


def test_fit_box_rejects_tcp_inside():
    V = _block([0, 0, 0], [0.1, 0.1, 0.1])
    try:
        tm.fit_box(V, [0.05, 0.05, 0.05], toward_m=[0.05, 0.05, 0.1])
    except ValueError:
        return
    raise AssertionError("TCP 在模型里面应该报错")


def test_box_goes_into_collision_segments(tmp_path):
    # 一个小立方体 STL（毫米），装在腕系原点；补一个方块后碰撞体多一段带 box 的凸包
    V = _block([0, 0, 0], [20, 20, 20])
    faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
             (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    stl = tmp_path / "cube.stl"
    stl.write_bytes(tm._write_stl(np.array([[V[i] for i in f] for f in faces])))
    box = ((10.0, 10.0, -10.0), ((1.0, 0, 0), (0, 1.0, 0), (0, 0, -1.0)), (20.0, 20.0, 20.0))
    ref = tool_geom.make_ref(stl, 0.001, [0, 0, 0], [0, 0, 0], "s", boxes=(box,))
    segs = tool_geom.tool_segments(ref)
    boxes = [s for s in segs if s.get("box")]
    assert len(boxes) == 1
    H = np.asarray(boxes[0]["hull"])
    assert np.isclose(H[:, 2].min(), -0.020) and np.isclose(H[:, 2].max(), 0.0)
    # 没方块的 ref 不多出来
    assert not [s for s in tool_geom.tool_segments(tool_geom.make_ref(stl, 0.001, [0, 0, 0], [0, 0, 0], "s"))
                if s.get("box")]
    # JSON 往返（列表）后 normalize_tools 还认得，且可哈希
    import json
    t = json.loads(json.dumps([["right_wrist_yaw_link", [0, 0, -0.02], ref]]))
    nt = cmodel.normalize_tools(t)
    hash(nt)
    assert nt[0][2] == ref


def test_resize_box_keeps_model_face():
    # 方块沿 -Z 伸出：贴模型那面在 z = 0，原来伸出 30（总长 32 = 30 + 接缝 2）
    b = {"name": "吸盘", "center_mm": [5.0, 0.0, -14.0], "axes": [[1, 0, 0], [0, 1, 0], [0, 0, -1]],
         "size_mm": [20.0, 20.0, 32.0]}
    face_z = -14.0 + 16.0  # 贴模型那面（往模型里接的那头）
    r = tm.resize_box(b, 40, 10, 50)
    assert r["size_mm"] == [40.0, 10.0, 50.0 + tm.BOX_OVERLAP_MM]
    assert np.isclose(r["center_mm"][2] + 0.5 * r["size_mm"][2], face_z)  # 那面没动
    assert r["center_mm"][:2] == [5.0, 0.0] and r["manual"]
    for bad in ([0, 10, 10], [10, 10, 600], [float("nan"), 1, 1]):
        try:
            tm.resize_box(b, *bad)
        except ValueError:
            continue
        raise AssertionError(bad)


def test_box_distance_is_exact_not_capsule(tmp_path):
    """方块按长方体（柱）算距离：底面下方 5 mm 的点就是 5 mm，不会被胶囊鼓出去算成撞上。"""
    from robot_platform.core.robot_profile import active
    from robot_platform.perception.obstacles import robot_distance

    V = _block([0, 0, 0], [20, 20, 20])
    faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
             (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    stl = tmp_path / "cube.stl"
    stl.write_bytes(tm._write_stl(np.array([[V[i] for i in f] for f in faces])))
    # 75 × 75 的扁方块，伸出 35（和真机吸盘差不多）：胶囊会鼓出半径 50 多 mm
    box = ((10.0, 10.0, -17.5), ((1.0, 0, 0), (0, 1.0, 0), (0, 0, -1.0)), (75.0, 75.0, 35.0))
    # 装在腕前 150 mm：离腕本体远，只量到末端和方块
    ref = tool_geom.make_ref(stl, 0.001, [150, 0, 0], [0, 0, 0], "s2", boxes=(box,))
    prof = active()
    link = "right_wrist_yaw_link"
    m = cmodel.try_load(prof.urdf, prof.base_link, cmodel.normalize_tools([(link, [0.16, 0.01, -0.035], ref)]),
                        "builtin")
    T = m.tree.transforms({}, [link])[link]
    li = [m.prim_links.index(link)]
    p_local = np.array([[0.160, 0.010, -0.040], [0.190, 0.040, -0.040]])  # 底面中心下 5 mm、底面角外下方 5 mm
    P = p_local @ T[:3, :3].T + T[:3, 3]
    d = robot_distance(m, {}, P, 0.2, links=li)
    assert np.isclose(d[0], 0.005, atol=1e-4)
    assert d[1] > 0.004
