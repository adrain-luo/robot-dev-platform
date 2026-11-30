"""末端模型（STL）→ 碰撞体：按安装位置换到腕末端连杆系，沿形状切成几段，每段一个凸包 + 一根包住它的胶囊。

整个末端包成一个凸包会把弯钩内侧也填实（太保守），所以先切段：三角面按形心做 k-means 分组，
每组用组内三角面的全部顶点 —— 各组凸包的并集一定盖住整个模型（每个三角面整块归到某一组）。
- coal 后端：每段直接用凸包；
- 内置后端：每段一根胶囊（主轴取顶点的主成分方向，两端到投影的最远处，半径 = 离轴最远的距离），同样盖住整段。

结果按 ref（STL 路径、单位、安装位置、文件修改时间）缓存；ref 只含基本类型，子进程里（IK 子进程、感知子进程）
不用激活实例也能按它重新算。
"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import numpy as np

# 每段大约多长（米）；段数夹在 [MIN_SEG, MAX_SEG]
SEG_LEN_M = 0.04
MIN_SEG = 3
MAX_SEG = 8
# 某段的胶囊半径超过这个就再分（直到这么多段为止）
MAX_CAPSULE_R_M = 0.025
MAX_PARTS = 24
# 每段凸包的点超过这么多才精简（qhull 处理几千个点只要几毫秒，一般不精简）
MAX_HULL_PTS = 5000


def make_ref(stl_path, unit_scale: float, xyz_mm: Sequence[float], rpy_deg: Sequence[float], stamp: str = "",
             boxes: tuple = ()) -> tuple:
    """boxes：模型系补的方块 ((center_mm, axes, size_mm), ...)，见 tool_model.boxes_ref。"""
    return (str(stl_path), float(unit_scale), tuple(float(v) for v in xyz_mm), tuple(float(v) for v in rpy_deg),
            str(stamp), norm_boxes(boxes))


def norm_boxes(boxes) -> tuple:
    out = []
    for b in boxes or ():
        c, a, s = b
        out.append((tuple(float(v) for v in c), tuple(tuple(float(v) for v in r) for r in a),
                    tuple(float(v) for v in s)))
    return tuple(out)


def _rpy_R(rpy_rad) -> np.ndarray:
    r, p, y = rpy_rad
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def _kmeans(X: np.ndarray, k: int, iters: int = 25) -> np.ndarray:
    """确定性的 k-means（最远点初始化），返回各点的组号。"""
    k = max(1, min(k, len(X)))
    cen = [X[0]]
    d = np.linalg.norm(X - X[0], axis=1)
    for _ in range(1, k):
        i = int(np.argmax(d))
        cen.append(X[i])
        d = np.minimum(d, np.linalg.norm(X - X[i], axis=1))
    C = np.asarray(cen)
    lab = np.zeros(len(X), dtype=int)
    for _ in range(iters):
        lab = np.argmin(((X[:, None, :] - C[None, :, :]) ** 2).sum(-1), axis=1)
        newC = np.array([X[lab == i].mean(axis=0) if np.any(lab == i) else C[i] for i in range(k)])
        if np.allclose(newC, C):
            break
        C = newC
    return lab


def _capsule(P: np.ndarray) -> Tuple[np.ndarray, np.ndarray, float]:
    c = P.mean(axis=0)
    if len(P) < 3:
        return c, c, float(np.linalg.norm(P - c, axis=1).max(initial=0.0))
    _, _, vt = np.linalg.svd(P - c, full_matrices=False)
    u = vt[0]
    t = (P - c) @ u
    perp = np.linalg.norm((P - c) - np.outer(t, u), axis=1)
    return c + t.min() * u, c + t.max() * u, float(perp.max())


def _box_prism(F: np.ndarray, P: np.ndarray) -> dict:
    """点集 P 在框 F（三列是轴，右手系）下的外接长方体 → 内置模型的「柱」图元（横截面矩形沿第三根轴拉伸）。

    柱的点到表面距离是精确的（model._poly_sdf），不像胶囊那样把扁 / 方的一段鼓成一大圈。"""
    F = np.asarray(F, dtype=float)
    if np.linalg.det(F) < 0:
        F = F.copy()
        F[:, 2] *= -1
    L = np.asarray(P, dtype=float) @ F
    lo, hi = L.min(axis=0), L.max(axis=0)
    return {"type": "prism", "F": np.round(F, 8).tolist(),
            "n2": [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]],
            "d2": [float(hi[0]), float(hi[1]), float(-lo[0]), float(-lo[1])],
            "z": [float(lo[2]), float(hi[2])]}


def _obb_prism(P: np.ndarray) -> dict:
    """一段的有向外接长方体（主成分方向）。"""
    P = np.asarray(P, dtype=float)
    if len(P) < 3:
        return _box_prism(np.eye(3), P)
    _, _, vt = np.linalg.svd(P - P.mean(axis=0), full_matrices=False)
    return _box_prism(vt.T, P)


def _hull_pts(P: np.ndarray) -> np.ndarray:
    """凸包用的点：去重；太多时留各方向上的极点 + 离组心最远的那些（凸包顶点必在其中，精度足够）。"""
    P = np.unique(np.round(P, 5), axis=0)
    if len(P) <= MAX_HULL_PTS:
        return P
    try:  # 有 scipy 就取精确的凸包顶点
        from scipy.spatial import ConvexHull

        return P[ConvexHull(P).vertices]
    except Exception:  # noqa: BLE001
        pass
    c = P.mean(axis=0)
    i = np.arange(256) + 0.5
    phi = np.arccos(1 - 2 * i / 256)
    th = np.pi * (1 + 5 ** 0.5) * i
    dirs = np.c_[np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)]
    keep = set(np.argmax((P - c) @ dirs.T, axis=0).tolist())
    far = np.argsort(-np.linalg.norm(P - c, axis=1))
    for j in far:
        if len(keep) >= MAX_HULL_PTS:
            break
        keep.add(int(j))
    return P[sorted(keep)]


@lru_cache(maxsize=8)
def tool_segments(ref: tuple) -> Tuple[dict, ...]:
    """ref = make_ref(...) → 各段 {"a", "b", "r", "tool": True, "hull": [[x,y,z],...]}（腕末端连杆系，米）。

    读不到 / 坏文件返回空元组（调用方退回法兰→TCP 的胶囊）。"""
    from robot_platform.calib.tool_model import _parse_stl

    path, scale, xyz_mm, rpy_deg, _stamp = ref[:5]
    boxes = ref[5] if len(ref) > 5 else ()
    try:
        tris = _parse_stl(Path(path).read_bytes()) * float(scale)
    except (OSError, ValueError):
        return ()
    if not len(tris):
        return ()
    R = _rpy_R(np.radians(rpy_deg))
    t = np.asarray(xyz_mm, dtype=float) / 1000.0
    box_parts = []
    for c, a, s in boxes:
        from robot_platform.calib.tool_model import box_corners

        P = box_corners(np.asarray(c) / 1000.0, a, np.asarray(s) / 1000.0) @ R.T + t
        ca, cb, cr = _capsule(P)
        # 方块本身就是长方体：按方块自己的三根轴做柱（精确）；胶囊只留给不认柱的地方兜底
        box_parts.append({"a": [round(float(v), 6) for v in ca], "b": [round(float(v), 6) for v in cb],
                          "r": round(cr + 1e-4, 6), "tool": True, "box": True,
                          "hull": np.round(P, 5).tolist(), **_box_prism(R @ np.asarray(a, dtype=float).T, P)})
    tris = (tris.reshape(-1, 3) @ R.T + t).reshape(-1, 3, 3)
    cent = tris.mean(axis=1)
    ext = float(np.linalg.norm(cent.max(axis=0) - cent.min(axis=0)))
    k = int(np.clip(round(ext / SEG_LEN_M), MIN_SEG, MAX_SEG))
    lab = _kmeans(cent, k)
    groups = [np.nonzero(lab == i)[0] for i in range(int(lab.max()) + 1)]
    groups = [g for g in groups if g.size]
    # 胶囊太粗（块状的部分）就再一分为二：内置后端和外部障碍去本体都按胶囊算，太粗会多删掉末端旁边的真障碍
    # 每次拆当前最粗的那段，拆到都不超过 MAX_CAPSULE_R_M 或段数到上限
    radius = [_capsule(tris[g].reshape(-1, 3))[2] for g in groups]
    stuck: set = set()
    while len(groups) < MAX_PARTS:
        cand = [i for i, r in enumerate(radius) if r > MAX_CAPSULE_R_M and i not in stuck and groups[i].size >= 8]
        if not cand:
            break
        i = max(cand, key=lambda j: radius[j])
        g = groups[i]
        sub = _kmeans(cent[g], 2)
        if not 0 < int(sub.sum()) < g.size:
            stuck.add(i)
            continue
        parts = [g[sub == 0], g[sub == 1]]
        groups[i] = parts[0]
        radius[i] = _capsule(tris[parts[0]].reshape(-1, 3))[2]
        groups.append(parts[1])
        radius.append(_capsule(tris[parts[1]].reshape(-1, 3))[2])
        stuck.discard(i)
    done = groups
    out: List[dict] = []
    for g in sorted(done, key=lambda g: int(g.min())):
        P = tris[g].reshape(-1, 3)
        a, b, r = _capsule(P)
        out.append({"a": [round(float(v), 6) for v in a], "b": [round(float(v), 6) for v in b],
                    "r": round(r + 1e-4, 6), "tool": True, "hull": np.round(_hull_pts(P), 5).tolist(),
                    **_obb_prism(P)})
    return tuple(out + box_parts)


def model_ref_for(doc_tool_model: str) -> Optional[tuple]:
    """TCP 记着的末端模型名 → ref（要在激活了实例的进程里调）；没有 / 读不到返回 None。"""
    if not doc_tool_model:
        return None
    from robot_platform.calib import tool_model

    try:
        m = tool_model.load(doc_tool_model)
        p = tool_model.stl_path(doc_tool_model)
    except (FileNotFoundError, ValueError, OSError):
        return None
    mt = m.get("mount") or {}
    return make_ref(p.resolve(), tool_model.UNITS.get(m.get("unit") or "mm", 0.001), mt.get("xyz_mm") or [0, 0, 0],
                    mt.get("rpy_deg") or [0, 0, 0], f"{p.stat().st_mtime_ns}|{m.get('saved_at') or ''}",
                    tool_model.boxes_ref(m))
