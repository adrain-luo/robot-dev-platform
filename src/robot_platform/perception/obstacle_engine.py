"""外部障碍的采集与合成引擎（在感知子进程 perception_worker 里跑，不碰主服务）。

把雷达（Mid360，看得广、近处被本体挡）和相机（双目 / RGB-D，近处密、只看前方）的点云
合成躯干系里的一张体素占据栅格，给后面的手臂避障用。

流程（每个来源各一个采集线程，取快照时合成）：
1. 采集：雷达每帧、相机每 camera_period_s 一帧，换到躯干系，裁到工作空间盒子；
2. 去地面（ground_clear_mm > 0 时）：用雷达拟合的地面（雷达只开来源之外也照样取它找地面），离地
   ground_clear_mm 以下的去掉；默认关，工作空间下沿离地面还远；
3. 去本体：按采集那一刻（取数之前）的关节角，离碰撞模型（含末端工具）不到 self_margin_mm 的点去掉，
   合成时再按当前关节角去一次（手臂动过以后，旧帧里不会留下手臂的影子）；
4. 体素化：雷达取最近 lidar_window_s 秒的帧叠在一起（Mid360 单帧稀疏），相机取最新一帧
   （超过 camera_hold_s 不用）；一格点数不到 min_points 的当噪点；
5. 去小团：连通（26 邻接）不超过 small_cluster_voxels 格的一团当噪点（双目飞点常常是悬空的一小块）。
15 s 没人来取快照就自动停掉采集。

关节角、末端工具由主服务随每次请求一起送来（set_state），引擎自己不读机器人状态；碰撞闸门用外部避障时
主服务每 0.1 s 送一次（obs.state），手臂在动时采集那一刻的关节角也跟得上。

合成结果缓存 COMPOSE_REUSE_S：卡片轮询和闸门取栅格（grid_arrays）同时来时只算一次。
"""

from __future__ import annotations

import json
import threading
import time
from collections import deque
from typing import Any, Callable, Deque, Dict, Optional, Tuple

import numpy as np

from robot_platform.perception import obstacles as ob

IDLE_STOP_S = 15.0
LIDAR_TICK_S = 0.1
MAX_CAMERA_POINTS = 80000
MAX_SHOW_VOXELS = 30000
COMPOSE_REUSE_S = 0.15
# 采集期间后台每隔这么久合成一次；请求只拿最新一份，不在请求里现算
# （现算时刚启动要先建碰撞模型、机器忙时一次几秒，主进程等不到回复就会把子进程当卡死杀掉重开）
COMPOSE_PERIOD_S = 0.25

DEFAULTS: Dict[str, Any] = {
    "sources": {"lidar": True, "camera": True},
    "voxel_mm": 10.0,
    # 去本体余量：雷达点准，3 cm；双目（RGBD）深度误差大，手臂周围一圈飞点，放到 10 cm
    "self_margin_mm": 30.0,
    "camera_self_margin_mm": 100.0,
    # 0 = 不去地面：默认工作空间下沿（躯干下 0.5 m）离地面还有 ~0.6 m，地面本来就裁掉了
    "ground_clear_mm": 0.0,
    "min_points": 2,
    # 去小团：连在一起（26 邻接）不超过这么多格的一团当噪点（双目的飞点、误匹配），0 = 不去
    "small_cluster_voxels": 5,
    "lidar_window_s": 1.0,
    # 离雷达这么近的点不要：G1D 头顶雷达 0.15–0.2 m 一圈是自己的头壳（碰撞模型里没有），
    # 0.2–0.25 m 只有零星几个点，所以 250 mm 够了
    "lidar_min_range_mm": 250.0,
    "camera_period_s": 1.0,
    "camera_hold_s": 3.0,
    # 躯干系工作空间（m）：前 0.8 m、后 0.5 m、左右各 0.6 m、躯干下 0.5 m 到上 0.5 m
    "bounds_m": {"x": [-0.5, 0.8], "y": [-0.6, 0.6], "z": [-0.5, 0.5]},
}

_RANGES = {
    "voxel_mm": (10.0, 100.0),
    "self_margin_mm": (0.0, 200.0),
    "camera_self_margin_mm": (0.0, 200.0),
    "ground_clear_mm": (0.0, 150.0),
    "min_points": (1, 50),
    "small_cluster_voxels": (0, 50),
    "lidar_window_s": (0.1, 5.0),
    "lidar_min_range_mm": (150.0, 1000.0),
    "camera_period_s": (0.3, 10.0),
    "camera_hold_s": (0.5, 30.0),
}


def _merge_config(raw: Any) -> Dict[str, Any]:
    """读到的配置补默认值、夹到合法范围；坏值退回默认。"""
    cfg = json.loads(json.dumps(DEFAULTS))
    if not isinstance(raw, dict):
        return cfg
    src = raw.get("sources")
    if isinstance(src, dict):
        for k in cfg["sources"]:
            if k in src:
                cfg["sources"][k] = bool(src[k])
    for k, (lo, hi) in _RANGES.items():
        if k in raw:
            try:
                v = float(raw[k])
            except (TypeError, ValueError):
                continue
            if np.isfinite(v):
                v = min(hi, max(lo, v))
                cfg[k] = int(round(v)) if isinstance(lo, int) else v
    b = raw.get("bounds_m")
    if isinstance(b, dict):
        for ax in ("x", "y", "z"):
            try:
                lo, hi = (float(v) for v in b.get(ax))
            except (TypeError, ValueError):
                continue
            lo, hi = max(-3.0, lo), min(3.0, hi)
            if np.isfinite(lo) and np.isfinite(hi) and hi - lo >= 0.1:
                cfg["bounds_m"][ax] = [lo, hi]
    return cfg


class _Source:
    def __init__(self) -> None:
        self.error = ""
        self.t = 0.0  # 最近一次拿到数据（monotonic）
        self.ms = 0.0  # 最近一帧的处理耗时
        self.hz = 0.0
        self.raw = 0  # 最近一帧裁剪前的点数

    def status(self, enabled: bool, frames: int, points: int) -> Dict[str, Any]:
        age = (time.monotonic() - self.t) if self.t else None
        return {"enabled": enabled, "error": self.error, "frames": frames, "points": points,
                "age_s": None if age is None else round(age, 2), "ms": round(self.ms, 1),
                "hz": round(self.hz, 1), "raw": self.raw}


class ObstacleEngine:
    """lidar_fn(min_range_m) → {"pts", "stamp", "hz", "ground"}（躯干系，没数据抛异常）；
    camera_fn() → (躯干系点或 None, 错误)。"""

    def __init__(self, lidar_fn: Optional[Callable], camera_fn: Optional[Callable], urdf, base_link: str,
                 cfg: Optional[Dict[str, Any]] = None) -> None:
        self._lidar_fn = lidar_fn
        self._camera_fn = camera_fn
        self._urdf = urdf
        self._base_link = base_link
        self._cfg = _merge_config(cfg)
        self._q: Dict[str, float] = {}
        self._tools: tuple = ()
        self._lock = threading.Lock()  # 帧缓存
        self._model_lock = threading.Lock()  # 碰撞模型（world_prims 会改模型内部状态）
        self._compose_lock = threading.Lock()
        self._model = None
        self._model_tools: Optional[tuple] = None
        self._model_error = ""
        self._lidar_frames: Deque[Tuple[float, np.ndarray]] = deque()
        self._camera: Optional[Tuple[float, np.ndarray]] = None
        self._ground: Optional[dict] = None
        self._lidar = _Source()
        self._cam = _Source()
        self._running = False
        self._last_poll = 0.0
        self._threads: list = []
        self._last_stamp = None
        self._gen = 0  # 每次开始加一：停了又开时，旧采集线程看到代数变了就退出

    # ------------------------------------------------------------ 配置 / 状态
    def configure(self, cfg: Dict[str, Any]) -> None:
        new = _merge_config(cfg)
        if new != self._cfg:  # 每个请求都带配置：没变就不换（合成缓存按配置对象认）
            self._cfg = new

    @property
    def config(self) -> Dict[str, Any]:
        return self._cfg

    @property
    def running(self) -> bool:
        return self._running

    def set_state(self, q: Optional[Dict[str, float]] = None, tools=None) -> None:
        """当前关节角（URDF 关节名 → rad）和末端工具 ((连杆, (x, y, z)), ...)。"""
        if q is not None:
            self._q = {str(k): float(v) for k, v in q.items()}
        if tools is not None:
            from robot_platform.collision.model import normalize_tools

            self._tools = normalize_tools(tools)

    def _box(self) -> Tuple[np.ndarray, np.ndarray]:
        b = self._cfg["bounds_m"]
        return (np.array([b["x"][0], b["y"][0], b["z"][0]], dtype=float),
                np.array([b["x"][1], b["y"][1], b["z"][1]], dtype=float))

    # ------------------------------------------------------------ 本体
    def _robot_q(self) -> Dict[str, float]:
        return self._q

    def _robot_model(self):
        """自己的一份碰撞模型（内置后端），只用来去本体点和量距离。末端工具变了就重建。"""
        tools = self._tools
        if self._model is not None and tools == self._model_tools:
            return self._model
        try:
            from robot_platform.collision.model import try_load

            self._model = try_load(self._urdf, self._base_link, tools)
            self._model_tools = tools
            self._model_error = "" if self._model is not None else "本机型没有碰撞模型，没法去掉本体上的点"
        except Exception as exc:  # noqa: BLE001
            self._model = None
            self._model_error = f"碰撞模型加载失败：{exc}"
        return self._model

    def _margin_m(self, camera: bool = False) -> float:
        return float(self._cfg["camera_self_margin_mm" if camera else "self_margin_mm"]) / 1000.0

    def _strip_robot(self, pts: np.ndarray, q: Optional[Dict[str, float]] = None, camera: bool = False) -> np.ndarray:
        if not len(pts):
            return pts
        q = self._robot_q() if q is None else q
        with self._model_lock:
            model = self._robot_model()
            if model is None:
                return pts
            return pts[~ob.robot_mask(model, q, pts, self._margin_m(camera))]

    def _robot_hits(self, pts: np.ndarray, camera: bool = False) -> np.ndarray:
        if not len(pts):
            return np.zeros(0, dtype=bool)
        q = self._robot_q()
        with self._model_lock:
            model = self._robot_model()
            if model is None:
                return np.zeros(len(pts), dtype=bool)
            return ob.robot_mask(model, q, pts, self._margin_m(camera))

    def _prepare(self, pts: np.ndarray, q: Optional[Dict[str, float]] = None, camera: bool = False) -> np.ndarray:
        """裁盒子 → 去地面 → 去本体（camera：按双目的余量）。"""
        lo, hi = self._box()
        pts = pts[ob.crop_box(pts, lo, hi)]
        clear = float(self._cfg["ground_clear_mm"])
        if clear > 0:
            pts = pts[ob.above_ground(pts, self._ground, clear / 1000.0)]
        return self._strip_robot(pts, q, camera)

    # ------------------------------------------------------------ 采集
    def start(self) -> None:
        self._last_poll = time.monotonic()
        if self._running:
            return
        self._running = True
        self._gen += 1
        self._threads = [threading.Thread(target=self._lidar_loop, args=(self._gen,), name="obstacles-lidar", daemon=True),
                         threading.Thread(target=self._camera_loop, args=(self._gen,), name="obstacles-camera",
                                          daemon=True),
                         threading.Thread(target=self._compose_loop, args=(self._gen,), name="obstacles-compose",
                                          daemon=True)]
        for t in self._threads:
            t.start()

    def stop(self) -> None:
        self._running = False

    def clear(self) -> None:
        with self._lock:
            self._lidar_frames.clear()
            self._camera = None

    def _alive(self, gen: int) -> bool:
        if self._running and time.monotonic() - self._last_poll > IDLE_STOP_S:
            self._running = False
        return self._running and gen == self._gen

    def _lidar_loop(self, gen: int) -> None:
        lidar = self._lidar_fn
        while self._alive(gen):
            t0 = time.monotonic()
            q_cap = self._q  # 取数前的关节角（set_state 整个换掉字典，这里拿到的是一份不会再变的）
            try:
                if lidar is None:
                    raise LookupError("没有雷达")
                f = lidar(self._cfg["lidar_min_range_mm"] / 1000.0)
                self._ground = f.get("ground")
                stamp = f.get("stamp")
                if stamp is None or stamp != self._last_stamp:
                    self._last_stamp = stamp
                    self._lidar.raw = int(len(f["pts"]))
                    self._lidar.hz = float(f.get("hz") or 0.0)
                    if self._cfg["sources"]["lidar"]:
                        pts = self._prepare(f["pts"], q_cap)
                        now = time.monotonic()
                        with self._lock:
                            self._lidar_frames.append((now, pts))
                    self._lidar.t = time.monotonic()
                    self._lidar.ms = (time.monotonic() - t0) * 1000.0
                self._lidar.error = ""
            except Exception as exc:  # noqa: BLE001  雷达没有 / 断了：记下来，接着试
                self._lidar.error = str(exc) or type(exc).__name__
            self._prune()
            time.sleep(max(0.0, LIDAR_TICK_S - (time.monotonic() - t0)))

    def _camera_loop(self, gen: int) -> None:
        camera = self._camera_fn
        rng = np.random.default_rng(0)
        while self._alive(gen):
            t0 = time.monotonic()
            if self._cfg["sources"]["camera"]:
                try:
                    if camera is None:
                        raise LookupError("没有相机")
                    q_cap = self._q  # 取图前的关节角：立体匹配要一秒左右，用匹配完的角去本体会留下手臂的影子
                    pts, err = camera()
                    if pts is None:
                        raise LookupError(err or "没有相机点云")
                    self._cam.raw = int(len(pts))
                    lo, hi = self._box()
                    pts = pts[ob.crop_box(pts, lo, hi)]
                    if len(pts) > MAX_CAMERA_POINTS:
                        pts = pts[rng.choice(len(pts), MAX_CAMERA_POINTS, replace=False)]
                    pts = self._prepare(pts, q_cap, camera=True)
                    now = time.monotonic()
                    with self._lock:
                        self._camera = (now, pts)
                    self._cam.hz = 1.0 / max(now - self._cam.t, 1e-3) if self._cam.t else 0.0
                    self._cam.t = now
                    self._cam.ms = (now - t0) * 1000.0
                    self._cam.error = ""
                except Exception as exc:  # noqa: BLE001
                    self._cam.error = str(exc) or type(exc).__name__
            period = float(self._cfg["camera_period_s"])
            while self._alive(gen) and time.monotonic() - t0 < period:
                time.sleep(0.05)

    def _compose_loop(self, gen: int) -> None:
        while self._alive(gen):
            t0 = time.monotonic()
            try:
                self._compose_now()
            except Exception as exc:  # noqa: BLE001  合成出错：记下来给请求看，接着算
                self._compose_error = f"{type(exc).__name__}: {exc}"
            time.sleep(max(0.02, COMPOSE_PERIOD_S - (time.monotonic() - t0)))

    def _prune(self) -> None:
        keep = float(self._cfg["lidar_window_s"])
        now = time.monotonic()
        with self._lock:
            while self._lidar_frames and now - self._lidar_frames[0][0] > keep:
                self._lidar_frames.popleft()

    # ------------------------------------------------------------ 合成
    def _status(self, touch: bool = True) -> Dict[str, Any]:
        if touch:  # 后台合成不算「有人在看」，不然永远不会闲置停掉
            self._last_poll = time.monotonic()
        cfg = self._cfg
        self._prune()
        with self._lock:
            frames = list(self._lidar_frames)
            cam = self._camera
        now = time.monotonic()
        lidar_pts = np.concatenate([p for _t, p in frames]) if frames else np.zeros((0, 3))
        cam_ok = cam is not None and now - cam[0] <= float(cfg["camera_hold_s"])
        cam_pts = cam[1] if cam_ok else np.zeros((0, 3))
        out: Dict[str, Any] = {
            "ok": True,
            "running": self._running,
            "config": cfg,
            "sources": {
                "lidar": self._lidar.status(cfg["sources"]["lidar"], len(frames), int(len(lidar_pts))),
                "camera": self._cam.status(cfg["sources"]["camera"], 1 if cam_ok else 0, int(len(cam_pts))),
            },
            "ground": self._ground is not None,
            "self_filter": self._model_error or "",
        }
        return out, lidar_pts, cam_pts

    def _compose(self) -> Dict[str, Any]:
        """请求用：采集中直接给后台最新合成的一份（带 composed_age_s；还没算出第一份时 pending=True、没有体素）；
        没在采集时现算一份。"""
        last = getattr(self, "_composed", None)
        if self._running:
            self._last_poll = time.monotonic()
            if last is not None and last[1] is self._cfg:
                out = dict(last[2])
                out["composed_age_s"] = round(time.monotonic() - last[0], 3)
                return out
            out = self._status()[0]
            out.update({"pending": True, "error": getattr(self, "_compose_error", "") or "",
                        "voxel_m": float(self._cfg["voxel_mm"]) / 1000.0, "n_voxels": 0, "nearest": {},
                        "_centers": np.zeros((0, 3)), "_bits": np.zeros(0, dtype=np.uint8)})
            return out
        self._last_poll = time.monotonic()
        out = self._compose_now(reuse=True)
        return {**out, "composed_age_s": 0.0}

    def _compose_now(self, reuse: bool = False) -> Dict[str, Any]:
        """体素化 + 去本体 + 去小团 + 量手臂距离；reuse 时 COMPOSE_REUSE_S 内重复来要直接给上次的结果。"""
        with self._compose_lock:
            last = getattr(self, "_composed", None)
            if reuse and last is not None and time.monotonic() - last[0] < COMPOSE_REUSE_S and last[1] is self._cfg:
                return last[2]
            out, lidar_pts, cam_pts = self._status(touch=False)
            cfg = self._cfg
            t0 = time.monotonic()
            parts = []
            if cfg["sources"]["lidar"] and len(lidar_pts):
                parts.append((lidar_pts, ob.SRC_LIDAR))
            if cfg["sources"]["camera"] and len(cam_pts):
                parts.append((cam_pts, ob.SRC_CAMERA))
            lo, hi = self._box()
            vs = float(cfg["voxel_mm"]) / 1000.0
            vox = ob.voxelize(parts, lo, hi, vs, int(cfg["min_points"]))
            # 采集时已按当时的关节角去过本体；这里按当前关节角再去一次，只对体素格心做（几千格，比逐点快一个量级）
            hits = self._robot_hits(vox["centers"])
            # 只有双目看到的格（雷达没确认）按双目的余量再去一次
            cam_only = vox["bits"] == ob.SRC_CAMERA
            if np.any(cam_only):
                hits[cam_only] |= self._robot_hits(vox["centers"][cam_only], camera=True)
            keep = ~hits
            for k in ("centers", "bits", "counts", "ijk"):
                vox[k] = vox[k][keep]
            small = int(cfg["small_cluster_voxels"])
            n_small = 0
            if small > 0 and len(vox["ijk"]):
                keep = ob.cluster_sizes(vox["ijk"]) > small
                n_small = int(np.count_nonzero(~keep))
                for k in ("centers", "bits", "counts", "ijk"):
                    vox[k] = vox[k][keep]
            centers, bits = vox["centers"], vox["bits"]
            q = self._robot_q()
            with self._model_lock:
                model = self._robot_model()
                nearest = ob.nearest_to_arms(model, q, centers, vs) if model is not None else {}
            from robot_platform.collision.guard import link_label

            for v in nearest.values():
                if v is not None:
                    v["label"] = link_label(v["link"])
            out.update({
                "voxel_m": vs,
                "bounds_m": cfg["bounds_m"],
                "n_voxels": int(len(centers)),
                "n_small_removed": n_small,
                "by_source": {"lidar": int(np.count_nonzero(bits & ob.SRC_LIDAR)),
                              "camera": int(np.count_nonzero(bits & ob.SRC_CAMERA)),
                              "both": int(np.count_nonzero(bits == (ob.SRC_LIDAR | ob.SRC_CAMERA)))},
                "nearest": nearest,
                "compose_ms": round((time.monotonic() - t0) * 1000.0, 1),
                "_centers": centers,
                "_bits": bits,
            })
            self._composed = (time.monotonic(), cfg, out)
            self._compose_error = ""
            return out

    def snapshot(self, with_grid: bool = True) -> Dict[str, Any]:
        """给卡片：状态（+ 体素，JSON 列表，最多 MAX_SHOW_VOXELS 格）。"""
        if not with_grid:
            return self._status()[0]
        res = self._compose()
        out = {k: v for k, v in res.items() if not k.startswith("_")}
        centers, bits = res["_centers"], res["_bits"]
        if len(centers) > MAX_SHOW_VOXELS:
            # 太多就只画离躯干原点最近的那些（手臂附近的才要紧）
            keep = np.argsort(np.linalg.norm(centers, axis=1))[:MAX_SHOW_VOXELS]
            centers, bits = centers[keep], bits[keep]
        out["n_shown"] = int(len(centers))
        out["centers"] = np.round(centers, 3).reshape(-1).tolist()
        out["bits"] = bits.astype(int).tolist()
        return out

    def grid_arrays(self) -> Tuple[Dict[str, Any], list]:
        """给碰撞闸门：状态 + 全部体素（不截断），中心 float32、来源位 uint8 两段原始字节。"""
        res = self._compose()
        head = {k: v for k, v in res.items() if not k.startswith("_") and k != "nearest"}
        centers = np.ascontiguousarray(res["_centers"], dtype=np.float32)
        bits = np.ascontiguousarray(res["_bits"], dtype=np.uint8)
        head["n_voxels"] = int(len(centers))
        return head, [centers.tobytes(), bits.tobytes()]
