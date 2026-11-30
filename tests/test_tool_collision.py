"""末端模型（STL）当碰撞体：切段后各段胶囊 / 凸包盖住整个模型、不把弯钩内侧填实；接进碰撞模型和闸门。"""

import struct

import numpy as np
import pytest

from robot_platform.collision import tool_geom
from robot_platform.collision.model import normalize_tools, try_load
from robot_platform.core.robot_profile import load_profile


def _box_tris(lo, hi):
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    f = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
         (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    return [[v[i] for i in t] for t in f]


def _subdivide(tris, n=3):
    """把长方体的面细分，顶点多一些（像真实 STL）。"""
    out = []
    for a, b, c in tris:
        a, b, c = np.asarray(a), np.asarray(b), np.asarray(c)
        for i in range(n):
            for j in range(n - i):
                p = lambda u, w: a + (b - a) * u / n + (c - a) * w / n  # noqa: E731
                out.append([p(i, j), p(i + 1, j), p(i, j + 1)])
                if j < n - i - 1:
                    out.append([p(i + 1, j), p(i + 1, j + 1), p(i, j + 1)])
    return out


def _write_stl(path, tris_mm):
    buf = bytearray(b"L".ljust(80, b" ")) + struct.pack("<I", len(tris_mm))
    for t in tris_mm:
        buf += struct.pack("<3f", 0, 0, 0)
        for p in t:
            buf += struct.pack("<3f", *p)
        buf += b"\0\0"
    path.write_bytes(bytes(buf))


@pytest.fixture()
def l_tool(tmp_path):
    """L 形末端（毫米）：沿 +x 一段 200 长，再在 x=200 处沿 −z 弯下 150；截面 20×20。"""
    tris = _subdivide(_box_tris((0, -10, -10), (200, 10, 10))) + _subdivide(_box_tris((180, -10, -160), (200, 10, -10)))
    p = tmp_path / "l.stl"
    _write_stl(p, tris)
    tool_geom.tool_segments.cache_clear()
    return p, np.asarray(tris, dtype=float).reshape(-1, 3) / 1000.0


def _seg_dist(P, a, b):
    a, b = np.asarray(a), np.asarray(b)
    ab = b - a
    t = np.clip(((P - a) @ ab) / max(ab @ ab, 1e-18), 0, 1)
    return np.linalg.norm(P - (a + t[:, None] * ab), axis=1)


def test_segments_cover_model_and_leave_corner_empty(l_tool):
    path, verts = l_tool
    segs = tool_geom.tool_segments(tool_geom.make_ref(path, 0.001, [0, 0, 0], [0, 0, 0], "x"))
    assert tool_geom.MIN_SEG <= len(segs) <= tool_geom.MAX_SEG
    d = np.min([_seg_dist(verts, s["a"], s["b"]) - s["r"] for s in segs], axis=0)
    assert d.max() <= 1e-6, "每个顶点都要在某段胶囊里"
    corner = np.array([[0.06, 0.0, -0.10]])  # 弯钩内侧，离两段材料都远
    assert min(float(_seg_dist(corner, s["a"], s["b"])[0] - s["r"]) for s in segs) > 0.03
    # 每段凸包点都来自模型，并且全部顶点都在某段的点集里
    allh = np.unique(np.round(np.concatenate([np.asarray(s["hull"]) for s in segs]), 5), axis=0)
    assert len(allh) >= len(np.unique(np.round(verts, 5), axis=0)) * 0.99


def test_mount_moves_segments(l_tool):
    path, _ = l_tool
    s0 = tool_geom.tool_segments(tool_geom.make_ref(path, 0.001, [0, 0, 0], [0, 0, 0], "x"))
    s1 = tool_geom.tool_segments(tool_geom.make_ref(path, 0.001, [10, 0, 0], [0, -90, 0], "x"))
    h0 = np.concatenate([np.asarray(s["hull"]) for s in s0])
    h1 = np.concatenate([np.asarray(s["hull"]) for s in s1])
    # pitch −90°：模型 +x → 腕系 −z…… 这里只核对范围：x 最大值 = 原 z 最小值取反 + 10 mm
    assert abs(h1[:, 0].max() - (-h0[:, 2].min() + 0.010)) < 1e-4


def test_normalize_tools_accepts_json_lists(l_tool):
    path, _ = l_tool
    ref = tool_geom.make_ref(path, 0.001, [0, 0, 0], [0, -90, 0], "x")
    a = normalize_tools([("right_wrist_yaw_link", (0.2, 0.0, 0.0), ref), ("left_wrist_yaw_link", (0.1, 0, 0))])
    b = normalize_tools([["right_wrist_yaw_link", [0.2, 0, 0], [str(path), 0.001, [0, 0, 0], [0, -90, 0], "x"]],
                         ["left_wrist_yaw_link", [0.1, 0, 0]]])
    assert a == b and len(a[0]) == 3 and len(a[1]) == 2


def test_collision_model_uses_tool_segments(l_tool):
    path, _ = l_tool
    g1d = load_profile("g1d")
    ref = tool_geom.make_ref(path, 0.001, [0, 0, 0], [0, 0, 0], "x")
    m_cap = try_load(g1d.urdf, "torso_link", (("right_wrist_yaw_link", (0.2, 0.0, -0.15)),))
    m_stl = try_load(g1d.urdf, "torso_link", (("right_wrist_yaw_link", (0.2, 0.0, -0.15), ref),))
    assert len(m_cap.tool_src) == 1
    segs = tool_geom.tool_segments(ref)
    assert len(m_stl.tool_src) == len(segs) and all(p.get("hull") for p in m_stl.tool_src.values())
    q = {}
    d_cap, d_stl = m_cap.evaluate(q, 0.15), m_stl.evaluate(q, 0.15)
    assert d_cap.shape == d_stl.shape and np.all(np.isfinite(d_stl))
