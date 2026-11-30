"""外部障碍的几何计算（纯函数，不碰设备）：裁工作空间、去地面、去本体、体素化、到手臂的最近距离。

全部在躯干系（与碰撞模型、雷达点云、相机点云同一个系），单位 m。
障碍表示为体素占据栅格：凹形（货架隔层、桌下）也能如实表达，查询代价与障碍形状无关。
"""

from __future__ import annotations

from typing import Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np

# 体素来源位
SRC_LIDAR = 1
SRC_CAMERA = 2

_CHUNK = 2048


def crop_box(pts: np.ndarray, lo: Sequence[float], hi: Sequence[float]) -> np.ndarray:
    """落在 [lo, hi) 盒子里的点（掩码）。"""
    P = np.asarray(pts, dtype=float).reshape(-1, 3)
    lo = np.asarray(lo, dtype=float)
    hi = np.asarray(hi, dtype=float)
    return np.all((P >= lo) & (P < hi), axis=1)


def above_ground(pts: np.ndarray, ground: Optional[Mapping], clear_m: float) -> np.ndarray:
    """离地高于 clear_m 的点（掩码）。ground = fit_ground 的 {n, d}（n·p + d = 0，n 朝上）；没有地面全保留。"""
    P = np.asarray(pts, dtype=float).reshape(-1, 3)
    if not ground or ground.get("n") is None:
        return np.ones(len(P), dtype=bool)
    n = np.asarray(ground["n"], dtype=float).reshape(3)
    return P @ n + float(ground["d"]) > float(clear_m)


def _seg_dist(P: np.ndarray, A: np.ndarray, B: np.ndarray) -> np.ndarray:
    """点 P (n,3) 到各线段 A-B (m,3) 的距离 (n,m)。A=B 时退化为到点的距离。"""
    d = B - A
    L = np.maximum(np.einsum("mj,mj->m", d, d), 1e-18)
    t = np.clip(np.einsum("nmj,mj->nm", P[:, None, :] - A[None], d) / L, 0.0, 1.0)
    C = A[None] + t[..., None] * d[None]
    return np.linalg.norm(P[:, None, :] - C, axis=2)


def prim_distance(model, P: np.ndarray, prims: np.ndarray, A: np.ndarray, B: np.ndarray,
                  limit: Optional[np.ndarray] = None) -> np.ndarray:
    """点 P (n,3) 到给定图元（下标 prims）表面的最小距离（负 = 在里面）。调用前要先 model.world_prims(q)。

    球 / 胶囊按线段距离减半径；凸柱用模型自己的精确有符号距离（只对包围球比 limit 和当前值都近的点算，
    其余点在凸柱上的结果可能偏大，调用方不关心比 limit 远的值）。
    """
    P = np.asarray(P, dtype=float).reshape(-1, 3)
    out = np.full(len(P), np.inf)
    prims = np.asarray(prims, dtype=int)
    if not len(P) or not len(prims):
        return out
    caps = prims[~model.is_poly[prims]]
    polys = prims[model.is_poly[prims]]
    for s in range(0, len(P), _CHUNK):
        Q = P[s:s + _CHUNK]
        if len(caps):
            d = _seg_dist(Q, A[caps], B[caps]) - model.R[caps][None]
            out[s:s + _CHUNK] = np.minimum(out[s:s + _CHUNK], d.min(axis=1))
    for i in polys:
        # 先按包围球粗筛，只对可能更近的点算精确距离
        rough = np.linalg.norm(P - A[i], axis=1) - model.R[i]
        lim = out if limit is None else np.minimum(out, limit)
        k = np.nonzero(rough < lim)[0]
        if len(k):
            d = model._poly_sdf(P[k], np.full(len(k), i))
            out[k] = np.minimum(out[k], d)
    return out


def robot_distance(model, q: Mapping[str, float], pts: np.ndarray, cutoff_m: float,
                   links: Optional[Sequence[int]] = None, best_only: bool = False,
                   hit_only: bool = False) -> np.ndarray:
    """各点到机器人本体（或只到 links 这些连杆）表面的距离；比 cutoff_m 远的给 inf。

    碰撞模型有几千个图元，逐个算太慢：先按连杆包围球、再按模型自带的分组包围球筛，最后才算图元。
    best_only：只要全体点里的最小值（量最近障碍用），筛选门槛随当前最小值收紧。
    hit_only：只要知道哪些点比 cutoff_m 近（去本体用）；已经判定近的点不再细算，返回值只保证近 / 远。
    """
    P = np.asarray(pts, dtype=float).reshape(-1, 3)
    out = np.full(len(P), np.inf)
    if model is None or not len(P) or not len(model.R):
        return out
    A, B, bc = model.world_prims(q)
    Rl, tl = model._last_T
    cut = float(cutoff_m)
    for li in (range(len(model.prim_links)) if links is None else links):
        cand = np.nonzero(np.linalg.norm(P - bc[li], axis=1) - model._br[li] < cut)[0]
        if not len(cand):
            continue
        gcw = model._gc[li] @ Rl[li].T + tl[li]
        for g, sel in enumerate(model._groups[li]):
            if hit_only:
                cand = cand[out[cand] >= cut]
                if not len(cand):
                    break
            lim = np.minimum(cut, out[cand])
            sub = cand[np.linalg.norm(P[cand] - gcw[g], axis=1) - model._gr[li][g] < lim]
            if not len(sub):
                continue
            out[sub] = np.minimum(out[sub], prim_distance(model, P[sub], sel, A, B, np.minimum(cut, out[sub])))
            if best_only:
                cut = min(cut, float(out.min()))
    out[out >= float(cutoff_m)] = np.inf
    return out


def robot_mask(model, q: Mapping[str, float], pts: np.ndarray, margin_m: float) -> np.ndarray:
    """离机器人本体（碰撞模型，含末端工具）不到 margin_m 的点（掩码，True = 本体上的点，要删）。

    先按 1 cm 格去重（相机点云里一大片都落在手臂上，去重后少一个量级），按格心判断再映射回各点；
    格心与点最多差半格对角（约 9 mm），所以判断门槛相应放宽到 margin + 9 mm 之内都算本体。"""
    P = np.asarray(pts, dtype=float).reshape(-1, 3)
    if not len(P):
        return np.zeros(0, dtype=bool)
    q_m = 0.01
    cell = np.floor(P / q_m).astype(np.int64)
    uc, inv = np.unique(cell, axis=0, return_inverse=True)
    centers = (uc + 0.5) * q_m
    hit = np.isfinite(robot_distance(model, q, centers, max(float(margin_m), 0.0) + 0.5 * np.sqrt(3) * q_m,
                                     hit_only=True))
    return hit[np.asarray(inv).reshape(-1)]


def voxelize(parts: Sequence[Tuple[np.ndarray, int]], lo: Sequence[float], hi: Sequence[float],
             voxel_m: float, min_points: int = 1) -> Dict[str, np.ndarray]:
    """多来源点 → 占据体素。parts = [(点, 来源位), ...]，点已在盒子里。

    返回 ijk (k,3) 体素下标、centers (k,3) 体素中心、bits (k,) 来源位或、counts (k,) 点数。
    一格点数不到 min_points 的当噪点丢掉（立体匹配的飞点、雷达的孤点）。
    """
    lo = np.asarray(lo, dtype=float)
    hi = np.asarray(hi, dtype=float)
    vs = float(voxel_m)
    shape = np.maximum(np.ceil((hi - lo) / vs).astype(np.int64), 1)
    keys: List[np.ndarray] = []
    bits: List[np.ndarray] = []
    for pts, bit in parts:
        P = np.asarray(pts, dtype=float).reshape(-1, 3)
        if not len(P):
            continue
        ijk = np.floor((P - lo) / vs).astype(np.int64)
        ijk = np.clip(ijk, 0, shape - 1)
        keys.append((ijk[:, 0] * shape[1] + ijk[:, 1]) * shape[2] + ijk[:, 2])
        bits.append(np.full(len(P), int(bit), dtype=np.int64))
    if not keys:
        z = np.zeros((0, 3))
        return {"ijk": z.astype(np.int64), "centers": z, "bits": np.zeros(0, np.int64),
                "counts": np.zeros(0, np.int64), "shape": shape}
    key = np.concatenate(keys)
    bit = np.concatenate(bits)
    uk, inv, counts = np.unique(key, return_inverse=True, return_counts=True)
    ub = np.zeros(len(uk), dtype=np.int64)
    np.bitwise_or.at(ub, inv, bit)
    keep = counts >= max(1, int(min_points))
    uk, ub, counts = uk[keep], ub[keep], counts[keep]
    ijk = np.stack([uk // (shape[1] * shape[2]), (uk // shape[2]) % shape[1], uk % shape[2]], axis=1)
    centers = lo + (ijk + 0.5) * vs
    return {"ijk": ijk, "centers": centers, "bits": ub, "counts": counts, "shape": shape}


def cluster_sizes(ijk: np.ndarray) -> np.ndarray:
    """各体素所在连通团（26 邻接：共面、共棱、共角都算连着）的格数。

    稀疏实现（不建整块栅格）：13 个正向邻居方向逐个查键，标签取最小值传播 + 指针跳跃直到不变。
    """
    ijk = np.asarray(ijk, dtype=np.int64).reshape(-1, 3)
    n = len(ijk)
    if n == 0:
        return np.zeros(0, dtype=np.int64)
    base = ijk.max(axis=0) + 3  # 每轴留出 ±1 的余量，键不会撞
    key = ((ijk[:, 0] + 1) * base[1] + (ijk[:, 1] + 1)) * base[2] + (ijk[:, 2] + 1)
    order = np.argsort(key)
    sk = key[order]
    offs = [(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1) if (a, b, c) > (0, 0, 0)]
    src, dst = [], []
    for a, b, c in offs:
        k2 = key + (a * base[1] + b) * base[2] + c
        pos = np.searchsorted(sk, k2)
        pos = np.minimum(pos, n - 1)
        hit = sk[pos] == k2
        src.append(np.nonzero(hit)[0])
        dst.append(order[pos[hit]])
    src = np.concatenate(src)
    dst = np.concatenate(dst)
    lab = np.arange(n)
    while True:
        old = lab.copy()
        m = np.minimum(lab[src], lab[dst])
        np.minimum.at(lab, src, m)
        np.minimum.at(lab, dst, m)
        lab = lab[lab]  # 指针跳跃：大团几轮就收敛
        if np.array_equal(lab, old):
            break
    _u, inv, cnt = np.unique(lab, return_inverse=True, return_counts=True)
    return cnt[np.asarray(inv).reshape(-1)]


def link_obstacle_distance(model, q: Mapping[str, float], C: np.ndarray, link_ids: Sequence[int],
                           radius: float, near: float) -> np.ndarray:
    """各连杆（prim_links 下标）到障碍球（球心 C、半径 radius）的表面距离，碰撞闸门用。

    比 near 近的按图元精确算；远的给下界（连杆包围球到最近球心 − 包围半径 − radius），和
    CollisionModel.evaluate 的约定一样：调用方只在 near 以内要精确值。没有障碍给 inf。"""
    out = np.full(len(link_ids), np.inf)
    C = np.asarray(C, dtype=float).reshape(-1, 3)
    if not len(C) or not len(link_ids):
        return out
    # 只换算这几节连杆自己的图元（world_prims 会把全身几千个图元都换一遍，慢一个量级）
    T = model.tree.transforms(q, [model.prim_links[li] for li in link_ids])
    world = None  # 碰到凸柱才要（凸柱的精确距离用模型的整体状态）
    r = float(radius)
    for n, li in enumerate(link_ids):
        Tl = T.get(model.prim_links[li])
        if Tl is None:
            continue
        R, t = Tl[:3, :3], Tl[:3, 3]
        dc = np.linalg.norm(C - (R @ model._bc[li] + t), axis=1) - model._br[li] - r
        lb = float(dc.min())
        if lb >= near:
            out[n] = lb
            continue
        cand = C[dc < near]
        best = np.inf
        gcw = model._gc[li] @ R.T + t
        for g, sel in enumerate(model._groups[li]):
            lim = min(best, near) + r
            sub = cand[np.linalg.norm(cand - gcw[g], axis=1) - model._gr[li][g] < lim]
            if not len(sub):
                continue
            if model.is_poly[sel].any():
                if world is None:
                    world = model.world_prims(q)
                d = prim_distance(model, sub, sel, world[0], world[1])
            else:
                d = _seg_dist(sub, model.A[sel] @ R.T + t, model.B[sel] @ R.T + t) - model.R[sel][None]
            best = min(best, float(d.min()) - r)
        out[n] = best if best < near else max(lb, near)
    return out


def arm_prims(model) -> Dict[str, np.ndarray]:  # noqa: D401
    """各手臂（collision.json 的 arms）的图元下标，含挂在腕上的末端工具。"""
    out: Dict[str, np.ndarray] = {}
    for arm, links in (getattr(model, "arm_links", None) or {}).items():
        li = [model.prim_links.index(l) for l in links if l in model.prim_links]
        out[arm] = np.nonzero(np.isin(model.owner, li))[0]
    return out


def nearest_to_arms(model, q: Mapping[str, float], centers: np.ndarray, voxel_m: float,
                    cutoff_m: float = 0.5) -> Dict[str, dict]:
    """各手臂（含末端工具）到最近障碍体素的距离：体素按半边长的球算（略保守）。
    超过 cutoff_m 或没有障碍时这只手给 None。"""
    C = np.asarray(centers, dtype=float).reshape(-1, 3)
    out: Dict[str, dict] = {}
    if model is None:
        return out
    half = 0.5 * float(voxel_m)
    for arm, links in (getattr(model, "arm_links", None) or {}).items():
        li = [model.prim_links.index(l) for l in links if l in model.prim_links]
        if not li:
            continue
        d = robot_distance(model, q, C, cutoff_m + half, li, best_only=True) if len(C) else np.zeros(0)
        if not len(d) or not np.isfinite(d.min()):
            out[arm] = None
            continue
        k = int(np.argmin(d))
        # 哪根连杆最近：只对这一个体素按连杆再算一遍
        per = [float(robot_distance(model, q, C[k:k + 1], cutoff_m + half, [i])[0]) for i in li]
        link = model.prim_links[li[int(np.argmin(per))]]
        out[arm] = {"distance_mm": round((float(d[k]) - half) * 1000.0, 1), "link": link,
                    "point": [round(float(v), 4) for v in C[k]]}
    return out
