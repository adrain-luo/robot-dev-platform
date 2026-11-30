"""识别定位：YOLO 四边形 → 网格点位 → 平面校准 → 左右合成中心。

深度取法对齐棋盘「看一眼」：对调试口最新左右图做 SGBM，在校正左目上采样。
"""

from __future__ import annotations

import threading
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from robot_platform.tasks.board_touch import PLANE_MAX_MM, _fit_plane, _sample_point

GRID_N = 10  # 10 行 10 列划分 → (N+1)×(N+1) 交叉点
# 每只眼的网格允许缺深度的点占比：缺的点记 NaN，校准 / 中心提取按残缺网格拟合（只用有深度的点）
MISS_MAX_FRAC = 0.2
# 校准贴平面：先用 RANSAC 找「最多点都贴着」的平面，跑飞的点不参与定平面；
# 离平面超过 PLANE_MAX_MM 的点按眼各自丢（一只眼的点坏了，不连累另一只眼同一格的好点）
RANSAC_ITERS = 300
RANSAC_INLIER_MM = 8.0
# 贴平面以后，面内跑偏（深度对、但位置偏离网格）的点：逐个剔掉网格拟合残差最大的，直到都 ≤ 这个值
GRID_REJECT_MM = 10.0


def _quad_grid_px(quad: Sequence[Sequence[float]], n: int = GRID_N) -> np.ndarray:
    """四边形上均匀行列划分，取交叉点。n 格 → (n+1)×(n+1) 点。顺序行优先。"""
    q = np.asarray(quad, dtype=float).reshape(4, 2)
    # 约定 YOLO 四点：0-1 顶边，2-3 底边（与调试图标注一致）
    top_l, top_r, bot_r, bot_l = q[0], q[1], q[2], q[3]
    pts = []
    for i in range(n + 1):
        v = i / float(n)
        left = top_l * (1 - v) + bot_l * v
        right = top_r * (1 - v) + bot_r * v
        for j in range(n + 1):
            u = j / float(n)
            pts.append(left * (1 - u) + right * u)
    return np.asarray(pts, dtype=float)


def _raw_to_rect_px(
    xy: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
    R: np.ndarray,
    P: np.ndarray,
) -> np.ndarray:
    """原图像素 → 校正图像素。"""
    src = np.asarray(xy, dtype=np.float32).reshape(-1, 1, 2)
    dst = cv2.undistortPoints(src, K, dist, R=R, P=P)
    return dst.reshape(-1, 2)


def _decode_jpeg(data: bytes) -> np.ndarray:
    arr = np.frombuffer(data, dtype=np.uint8)
    im = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if im is None:
        raise RuntimeError("JPEG 解码失败")
    return im


def _homography_right_to_left(left_quad: np.ndarray, right_quad: np.ndarray) -> np.ndarray:
    H, mask = cv2.findHomography(
        np.asarray(right_quad, dtype=np.float32),
        np.asarray(left_quad, dtype=np.float32),
        method=0,
    )
    if H is None:
        raise RuntimeError("左右四边形算不出单应，无法把右目网格映到左目")
    return H


def _apply_H(H: np.ndarray, xy: np.ndarray) -> np.ndarray:
    src = np.asarray(xy, dtype=np.float32).reshape(-1, 1, 2)
    dst = cv2.perspectiveTransform(src, H)
    return dst.reshape(-1, 2)


def _robust_plane(pts: np.ndarray, inlier_mm: float = RANSAC_INLIER_MM,
                  iters: int = RANSAC_ITERS, seed: int = 0) -> Dict[str, Any]:
    """RANSAC 定平面，再用内点 SVD 精修（迭代几轮）。

    最小二乘（SVD）对离群点很敏感：几个深度跑飞 0.3 m 的点就能把平面拧斜几十度，
    拧斜以后反而是好点「离平面远」被丢掉。所以先数内点、后精修。"""
    pts = np.asarray(pts, dtype=float).reshape(-1, 3)
    n = pts.shape[0]
    if n < 3:
        raise RuntimeError("有效点太少，拟合不了平面")
    rng = np.random.default_rng(seed)
    best, best_n = None, -1
    for _ in range(int(iters)):
        a, b, c = pts[rng.choice(n, 3, replace=False)]
        nrm = np.cross(b - a, c - a)
        ln = float(np.linalg.norm(nrm))
        if ln < 1e-9:
            continue
        nrm /= ln
        inl = np.abs((pts - a) @ nrm) * 1000.0 <= inlier_mm
        k = int(inl.sum())
        if k > best_n:
            best, best_n = inl, k
    if best is None or best_n < 3:
        raise RuntimeError("找不到平面（点几乎共线）")
    inl = best
    plane = _fit_plane(pts[inl])
    for _ in range(5):
        d = np.abs((pts - plane["center"]) @ plane["normal"]) * 1000.0
        nxt = d <= inlier_mm
        if int(nxt.sum()) < 3 or np.array_equal(nxt, inl):
            break
        inl = nxt
        plane = _fit_plane(pts[inl])
    plane["ransac_inliers"] = int(inl.sum())
    return plane


def _grid_reject(points: np.ndarray, indices: np.ndarray, grid_n: int,
                 reject_mm: float = GRID_REJECT_MM) -> np.ndarray:
    """面内跑偏的点：反复拟合网格，每次只剔残差最大的那一个，直到都 ≤ reject_mm。返回保留掩码。"""
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    idx = np.asarray(indices, dtype=int).reshape(-1)
    keep = np.isfinite(pts).all(axis=1)
    side = grid_n + 1
    while int(keep.sum()) > 6:
        kpos = np.flatnonzero(keep)
        try:
            _c, meta = _center_from_grid_inliers(pts[kpos], idx[kpos], grid_n)
        except RuntimeError:
            break
        if meta["fit_max_mm"] <= reject_mm:
            break
        o, u, v = meta["_origin"], meta["_u"], meta["_v"]
        rows, cols = _grid_ij(idx[kpos], side)
        err = np.linalg.norm(pts[kpos] - (o + cols[:, None] * u + rows[:, None] * v), axis=1)
        keep[kpos[int(np.argmax(err))]] = False
    return keep


def _grid_ij(indices: np.ndarray, side: int) -> Tuple[np.ndarray, np.ndarray]:
    """原网格线性下标 → (row, col)，行优先。"""
    idx = np.asarray(indices, dtype=int).reshape(-1)
    return idx // side, idx % side


def _center_from_grid_inliers(
    points: np.ndarray,
    indices: np.ndarray,
    grid_n: int,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    """用残缺网格内点恢复矩形面心。

    每个内点带已知格子坐标 (row, col)∈[0,n]²，拟合
        p ≈ origin + col·u + row·v
    再在参数中心 (n/2, n/2) 求值（10×10 格 → (5,5)）。
    ``points`` / ``indices`` 可左右目拼在一起（同一 (row,col) 可有两条观测）。
    """
    side = grid_n + 1
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    idx = np.asarray(indices, dtype=int).reshape(-1)
    if pts.shape[0] != idx.shape[0]:
        raise RuntimeError("内点与下标数量不一致")
    ok = np.isfinite(pts).all(axis=1) & (idx >= 0) & (idx < side * side)
    pts, idx = pts[ok], idx[ok]
    if pts.shape[0] < 3:
        raise RuntimeError("内点少于 3，无法拟合网格面心")
    rows, cols = _grid_ij(idx, side)
    # 行列都要有跨度，否则外推 (n/2,n/2) 不稳定
    if int(np.unique(rows).size) < 2 or int(np.unique(cols).size) < 2:
        raise RuntimeError("内点行列跨度不足，无法外推面心")

    n_obs = pts.shape[0]
    A = np.zeros((3 * n_obs, 9), dtype=float)
    b = np.zeros(3 * n_obs, dtype=float)
    for k in range(n_obs):
        A[3 * k:3 * k + 3, 0:3] = np.eye(3)
        A[3 * k:3 * k + 3, 3:6] = float(cols[k]) * np.eye(3)
        A[3 * k:3 * k + 3, 6:9] = float(rows[k]) * np.eye(3)
        b[3 * k:3 * k + 3] = pts[k]
    sol, residuals, rank, _ = np.linalg.lstsq(A, b, rcond=None)
    if rank < 9:
        raise RuntimeError(f"网格拟合秩不足（rank={rank}）")
    origin, u, v = sol[0:3], sol[3:6], sol[6:9]
    half = 0.5 * float(grid_n)
    center = origin + half * u + half * v
    # 残差（观测点）
    pred = origin + cols[:, None] * u + rows[:, None] * v
    err_mm = np.linalg.norm(pts - pred, axis=1) * 1000.0
    meta = {
        "n_obs": int(n_obs),
        "grid_center_ij": [half, half],
        "fit_rms_mm": float(np.sqrt(np.mean(err_mm ** 2))),
        "fit_max_mm": float(np.max(err_mm)),
        "span_rows": int(np.unique(rows).size),
        "span_cols": int(np.unique(cols).size),
        "_origin": origin, "_u": u, "_v": v,
    }
    return center, meta


def _public_fit(meta: Dict[str, Any]) -> Dict[str, Any]:
    return {k: v for k, v in meta.items() if not k.startswith("_")}


class DetectLocalize:
    def __init__(self, app) -> None:
        self.app = app
        self._lock = threading.Lock()
        self.phase = ""
        self.error: Optional[str] = None
        self.grid_n = GRID_N
        self.left_quad: Optional[np.ndarray] = None
        self.right_quad: Optional[np.ndarray] = None
        self.left_cam: Optional[np.ndarray] = None   # Nx3 左相机系
        self.right_cam: Optional[np.ndarray] = None
        self.left_torso: Optional[np.ndarray] = None
        self.right_torso: Optional[np.ndarray] = None
        self.left_cal: Optional[np.ndarray] = None
        self.right_cal: Optional[np.ndarray] = None
        # 校准保留点在原网格中的下标（左右目各自一份：一只眼丢的点不连累另一只眼）
        self.cal_idx_left: Optional[np.ndarray] = None
        self.cal_idx_right: Optional[np.ndarray] = None
        self.face_center_torso: Optional[np.ndarray] = None  # 原网格四角贴平面后的面心
        self.center_torso: Optional[np.ndarray] = None
        self.meta: Dict[str, Any] = {}

    def status(self) -> Dict[str, Any]:
        with self._lock:
            def pack(pts: Optional[np.ndarray]) -> Optional[list]:
                if pts is None:
                    return None
                # 没深度的点（NaN）不发给页面：JSON 里没有 NaN，三维里也不画
                pts = pts[np.isfinite(pts).all(axis=1)]
                return np.round(pts, 4).reshape(-1).tolist()

            # 校准后优先显示贴平面内点；中心提取后仍保留红蓝
            left_vis = self.left_cal if self.left_cal is not None else self.left_torso
            right_vis = self.right_cal if self.right_cal is not None else self.right_torso
            return {
                "ok": self.error is None,
                "error": self.error,
                "phase": self.phase,
                "grid_n": self.grid_n,
                "meta": dict(self.meta),
                "left_xyz": pack(left_vis),
                "right_xyz": pack(right_vis),
                "center_xyz": pack(
                    None if self.center_torso is None else self.center_torso.reshape(1, 3)
                ),
                "n_left": 0 if left_vis is None else int(left_vis.shape[0]),
                "n_right": 0 if right_vis is None else int(right_vis.shape[0]),
            }

    def clear(self) -> Dict[str, Any]:
        with self._lock:
            self.phase = ""
            self.error = None
            self.left_quad = self.right_quad = None
            self.left_cam = self.right_cam = None
            self.left_torso = self.right_torso = None
            self.left_cal = self.right_cal = None
            self.cal_idx_left = self.cal_idx_right = None
            self.face_center_torso = None
            self.center_torso = None
            self.meta = {}
        return self.status()

    def acquire_points(self, body: Dict[str, Any]) -> Dict[str, Any]:
        """点位获取：YOLO 四边形 → 网格 → SGBM 深度 → 躯干坐标。"""
        from robot_platform.calib.handeye.config import load_config
        from robot_platform.perception.debug_port import _http_body, _http_json

        import time as _time

        self.error = None
        self.center_torso = None
        self.face_center_torso = None
        self.left_cal = self.right_cal = None
        self.cal_idx_left = self.cal_idx_right = None
        tm: Dict[str, float] = {}  # 分段耗时（工作流报告用）
        tk = _time.monotonic()
        try:
            he = self.app.handeye
            cfg = load_config()
            T = he._left_cam_to_torso(cfg)
            if T is None:
                raise ValueError("先调用一组手眼结果，点才能变到躯干上")
            base = he._debug_base(str(body.get("url") or ""))
            pose_url, pose_query = he._pose_url_with_params(base, body)
            tk = _time.monotonic()
            pose = _http_json(pose_url, 25) or {}
            tm["yolo_pose_s"] = _time.monotonic() - tk
            if not isinstance(pose, dict):
                raise RuntimeError("调试口 /pose 无有效 JSON")
            pa = pose.get("point_adjustments") or {}
            left_yolo = pa.get("left_yolo") or {}
            right_yolo = pa.get("right_yolo") or {}
            left_quad = left_yolo.get("points_px") or (pose.get("g1d_visualization") or {}).get("yolo", {}).get("points_px")
            right_quad = right_yolo.get("points_px") or (pose.get("right") or {}).get("points_px")
            if left_quad is None or len(left_quad) != 4:
                raise RuntimeError("YOLO 没有左目四点掩膜")
            if right_quad is None or len(right_quad) != 4:
                raise RuntimeError("YOLO 没有右目四点掩膜")
            grid_n = int(body.get("grid_n") or GRID_N)
            grid_n = max(2, min(32, grid_n))
            stamp = pose_query  # cache bust via unique query already used
            tk = _time.monotonic()
            t = _time.time_ns()
            left_jpg = _http_body(f"{base}/latest/left_input.jpg?t={t}", 12)
            right_jpg = _http_body(f"{base}/latest/right_input.jpg?t={t}", 12)
            left_bgr = _decode_jpeg(left_jpg)
            right_bgr = _decode_jpeg(right_jpg)
            tm["images_s"] = _time.monotonic() - tk
            tk = _time.monotonic()
            matcher = he._matcher_for(he._calib_yaml(cfg))
            rect_l, disp, points_m = matcher.match(left_bgr, right_bgr)
            tm["stereo_s"] = _time.monotonic() - tk
            tk = _time.monotonic()

            left_q = np.asarray(left_quad, dtype=float).reshape(4, 2)
            right_q = np.asarray(right_quad, dtype=float).reshape(4, 2)
            left_grid_raw = _quad_grid_px(left_q, grid_n)
            right_grid_raw = _quad_grid_px(right_q, grid_n)
            # 右目网格经四点单应映到左目，再在左目深度图采样（与看一眼同一套 points_m）
            H = _homography_right_to_left(left_q, right_q)
            right_on_left_raw = _apply_H(H, right_grid_raw)

            left_rect = _raw_to_rect_px(left_grid_raw, matcher.K1, matcher.d1, matcher.R1, matcher.P1)
            right_rect = _raw_to_rect_px(right_on_left_raw, matcher.K1, matcher.d1, matcher.R1, matcher.P1)

            left_cam, left_miss = self._sample_grid(points_m, left_rect)
            right_cam, right_miss = self._sample_grid(points_m, right_rect)
            n_pts = left_rect.shape[0]
            miss_max = int(MISS_MAX_FRAC * n_pts)
            for side, miss in (("左", left_miss), ("右", right_miss)):
                if miss > miss_max:
                    raise RuntimeError(f"{side}目网格 {n_pts} 个点里有 {miss} 个没有深度（最多容许 {miss_max} 个）")

            homo_l = np.concatenate([left_cam, np.ones((left_cam.shape[0], 1))], axis=1)
            homo_r = np.concatenate([right_cam, np.ones((right_cam.shape[0], 1))], axis=1)
            TT = np.asarray(T, dtype=float)
            left_t = (TT @ homo_l.T).T[:, :3]
            right_t = (TT @ homo_r.T).T[:, :3]

            yolo = (pose.get("g1d_visualization") or {}).get("yolo") or {}
            with self._lock:
                self.grid_n = grid_n
                self.phase = "points"
                self.left_quad, self.right_quad = left_q, right_q
                self.left_cam, self.right_cam = left_cam, right_cam
                self.left_torso, self.right_torso = left_t, right_t
                self.meta = {
                    "pose_query": pose_query,
                    "requested_label": pose.get("requested_yolo_label"),
                    "label": pose.get("selected_yolo_label") or yolo.get("label"),
                    "display_name": yolo.get("display_name"),
                    "confidence": pose.get("selected_yolo_confidence") or yolo.get("confidence"),
                    "n_cells": grid_n,
                    "n_points": (grid_n + 1) ** 2,
                    "missing_left": int(left_miss),
                    "missing_right": int(right_miss),
                }
            tm["grid_s"] = _time.monotonic() - tk
            out = self.status()
            out["timing"] = tm
            out["message"] = (
                f"点位获取：{grid_n}×{grid_n} 格 → {(grid_n + 1) ** 2} 交叉点；"
                f"左红 {left_t.shape[0] - left_miss} · 右蓝 {right_t.shape[0] - right_miss}"
                + (f"（左缺 {left_miss}、右缺 {right_miss} 个没深度的点，后面按残缺网格拟合）"
                   if left_miss or right_miss else "")
            )
            return out
        except Exception as exc:
            self.error = str(exc)
            out = self.status()
            out["ok"] = False
            out["error"] = str(exc)
            return out

    def _sample_grid(self, points_m: np.ndarray, rect_xy: np.ndarray) -> Tuple[np.ndarray, int]:
        raw = []
        missed = 0
        for xy in rect_xy:
            p = _sample_point(points_m, float(xy[0]), float(xy[1]))
            if p is None:
                missed += 1
                raw.append(np.full(3, np.nan))
            else:
                raw.append(p)
        return np.asarray(raw, dtype=float), missed

    def calibrate(self) -> Dict[str, Any]:
        """校准：只贴平面；偏离过大的点丢掉，用内点重拟合后再投影。"""
        self.error = None
        self.center_torso = None
        try:
            with self._lock:
                left = None if self.left_cam is None else self.left_cam.copy()
                right = None if self.right_cam is None else self.right_cam.copy()
            if left is None or right is None:
                raise RuntimeError("先做点位获取")
            if left.shape != right.shape:
                raise RuntimeError("左右网格点数不一致")
            fin_l = np.isfinite(left).all(axis=1)
            fin_r = np.isfinite(right).all(axis=1)
            if int(fin_l.sum() + fin_r.sum()) < 4:
                raise RuntimeError("有效点太少，拟合不了平面")

            # 左右目一起定平面（同为左相机系）：RANSAC 选「最多点贴着」的平面，跑飞的点不参与
            plane = _robust_plane(np.vstack([left[fin_l], right[fin_r]]))

            def _abs_dist_mm(pts: np.ndarray) -> np.ndarray:
                d = np.full(pts.shape[0], np.inf)
                ok = np.isfinite(pts).all(axis=1)
                d[ok] = np.abs((pts[ok] - plane["center"]) @ plane["normal"]) * 1000.0
                return d

            # 离平面太远的点按眼各自丢掉（不投影、不带走）
            keep_l = fin_l & (_abs_dist_mm(left) <= PLANE_MAX_MM)
            keep_r = fin_r & (_abs_dist_mm(right) <= PLANE_MAX_MM)
            if int(keep_l.sum() + keep_r.sum()) < 4:
                raise RuntimeError(f"贴平面后内点不足（阈值 |d|≤{PLANE_MAX_MM:.0f} mm）")
            # 用留下的点精修一次平面，再投上去
            plane = {**_fit_plane(np.vstack([left[keep_l], right[keep_r]])),
                     "ransac_inliers": plane.get("ransac_inliers")}

            def project(pts: np.ndarray) -> np.ndarray:
                d = (pts - plane["center"]) @ plane["normal"]
                return pts - d[:, None] * plane["normal"]

            off_plane_l = int(fin_l.sum() - keep_l.sum())
            off_plane_r = int(fin_r.sum() - keep_r.sum())

            from robot_platform.calib.handeye.config import load_config
            he = self.app.handeye
            cfg = load_config()
            T = he._left_cam_to_torso(cfg)
            if T is None:
                raise ValueError("没有手眼外参")
            TT = np.asarray(T, dtype=float)

            def to_torso(pts: np.ndarray) -> np.ndarray:
                homo = np.concatenate([pts, np.ones((pts.shape[0], 1))], axis=1)
                return (TT @ homo.T).T[:, :3]

            idx_l = np.flatnonzero(keep_l).astype(int)
            idx_r = np.flatnonzero(keep_r).astype(int)
            left_t = to_torso(project(left[keep_l]))
            right_t = to_torso(project(right[keep_r]))

            # 面内跑偏的点（深度对、位置离网格远）：逐个剔掉网格残差最大的
            both_pts = np.vstack([left_t, right_t])
            both_idx = np.concatenate([idx_l, idx_r])
            gk = _grid_reject(both_pts, both_idx, int(self.grid_n))
            nl = left_t.shape[0]
            gk_l, gk_r = gk[:nl], gk[nl:]
            off_grid_l, off_grid_r = int((~gk_l).sum()), int((~gk_r).sum())
            left_t, idx_l = left_t[gk_l], idx_l[gk_l]
            right_t, idx_r = right_t[gk_r], idx_r[gk_r]

            # 面心：左右内点都带原网格 (row,col)，拟合格子再求 (n/2,n/2)
            face_t, fit_meta = _center_from_grid_inliers(
                np.vstack([left_t, right_t]), np.concatenate([idx_l, idx_r]), int(self.grid_n))
            fit_meta = _public_fit(fit_meta)
            dropped = off_plane_l + off_plane_r + off_grid_l + off_grid_r

            with self._lock:
                self.phase = "calibrate"
                self.left_cal, self.right_cal = left_t, right_t
                self.cal_idx_left, self.cal_idx_right = idx_l, idx_r
                self.face_center_torso = face_t
                self.meta = {
                    **self.meta,
                    "plane_rms_mm": plane["rms_mm"],
                    "plane_max_mm": plane["max_mm"],
                    "plane_kept": int(idx_l.size + idx_r.size),
                    "plane_kept_left": int(idx_l.size),
                    "plane_kept_right": int(idx_r.size),
                    "plane_dropped": dropped,
                    "plane_dropped_left": off_plane_l + off_grid_l,
                    "plane_dropped_right": off_plane_r + off_grid_r,
                    "plane_off_plane": off_plane_l + off_plane_r,
                    "plane_off_grid": off_grid_l + off_grid_r,
                    "plane_reject_mm": PLANE_MAX_MM,
                    "grid_reject_mm": GRID_REJECT_MM,
                    "center_fit": fit_meta,
                }
            out = self.status()
            drop_txt = ""
            if dropped:
                drop_txt = (f"；丢掉离群点 左 {off_plane_l + off_grid_l} · 右 {off_plane_r + off_grid_r}"
                            f"（离平面 > {PLANE_MAX_MM:.0f} mm 的 {off_plane_l + off_plane_r}、"
                            f"面内偏离网格 > {GRID_REJECT_MM:.0f} mm 的 {off_grid_l + off_grid_r}）")
            out["message"] = (
                f"校准完成：贴平面 rms {plane['rms_mm']:.1f} mm / max {plane['max_mm']:.1f} mm"
                f"（保留 左 {idx_l.size} · 右 {idx_r.size}{drop_txt}）"
            )
            return out
        except Exception as exc:
            self.error = str(exc)
            out = self.status()
            out["ok"] = False
            out["error"] = str(exc)
            return out

    def extract_center(self) -> Dict[str, Any]:
        """中心点：用带网格坐标的左右内点拟合格子，求 (n/2,n/2)；不清红蓝。"""
        self.error = None
        try:
            with self._lock:
                left = self.left_cal if self.left_cal is not None else self.left_torso
                right = self.right_cal if self.right_cal is not None else self.right_torso
                left = None if left is None else left.copy()
                right = None if right is None else right.copy()
                cal_l = None if self.cal_idx_left is None else self.cal_idx_left.copy()
                cal_r = None if self.cal_idx_right is None else self.cal_idx_right.copy()
                grid_n = int(self.grid_n)
                face = None if self.face_center_torso is None else self.face_center_torso.copy()

            if left is None or right is None:
                raise RuntimeError("先做点位获取（建议再校准）")
            if (cal_l is not None and cal_r is not None
                    and cal_l.size == left.shape[0] and cal_r.size == right.shape[0]):
                both_pts = np.vstack([left, right])
                both_idx = np.concatenate([cal_l, cal_r])
                center, fit_meta = _center_from_grid_inliers(both_pts, both_idx, grid_n)
                fit_meta = _public_fit(fit_meta)
                how = "网格内点外推"
            elif face is not None:
                center, fit_meta = face, {}
                how = "校准缓存面心"
            else:
                # 未剔点：全网格下标 0..side²-1
                if left.shape[0] != right.shape[0]:
                    raise RuntimeError("左右点数不一致")
                side = grid_n + 1
                if side * side != left.shape[0]:
                    raise RuntimeError("无校准内点下标，且网格不是完整方阵")
                full_idx = np.arange(side * side, dtype=int)
                both_pts = np.vstack([left, right])
                both_idx = np.concatenate([full_idx, full_idx])
                center, fit_meta = _center_from_grid_inliers(both_pts, both_idx, grid_n)
                fit_meta = _public_fit(fit_meta)
                how = "全网格拟合"

            with self._lock:
                self.phase = "center"
                self.center_torso = center
                self.face_center_torso = center
                if fit_meta:
                    self.meta = {**self.meta, "center_fit": fit_meta}
                # 故意保留 left_cal/right_cal / left_torso，红蓝继续显示
            out = self.status()
            ij = fit_meta.get("grid_center_ij", [0.5 * grid_n, 0.5 * grid_n])
            out["message"] = (
                f"中心点（{how} → 格子 ({ij[0]:.1f},{ij[1]:.1f})）："
                f"({center[0]:.4f}, {center[1]:.4f}, {center[2]:.4f}) m"
            )
            out["center_m"] = [float(center[0]), float(center[1]), float(center[2])]
            return out
        except Exception as exc:
            self.error = str(exc)
            out = self.status()
            out["ok"] = False
            out["error"] = str(exc)
            return out
