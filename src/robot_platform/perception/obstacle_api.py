"""外部障碍接口：/api/obstacles（状态 + 体素）、/api/obstacles/config|lock|start|stop|clear。

采集与合成都在感知子进程里（perception/perception_worker.py，和相机共用；引擎见 obstacle_engine.py），
这里只做：
- 读写实例配置 state/obstacles.json（改了就存，重启照用）；锁定后参数不能改（锁定状态也存在里面），
  开始 / 停止 / 清除照常；
- 开始时（按需起子进程并）开始采集、停止时停采集（子进程空闲 60 s 自己退出）；
- 每次取快照把当前关节角、末端工具、重力方向一起送过去（去本体、量手臂距离要用）；
- 碰撞闸门选了外部避障（set_gate）：后台线程保持采集（闸门要的来源不管卡片勾没勾都采），每 0.1 s 送一次
  关节角、每 GATE_GRID_S 取一次全部体素存在本进程，闸门下目标时直接用（gate_obstacles），不等子进程。
  数据旧了、要的来源报错 / 没帧，闸门那边一律当「没数据」拦下。
"""

from __future__ import annotations

import json
import threading
import time
from typing import Any, Dict, Optional, Tuple

import numpy as np

from robot_platform.core import instance as instances
from robot_platform.core.runtime_config import ConfigLockedError
from robot_platform.perception.obstacle_engine import _RANGES, _merge_config

LOCKED_MSG = "外部障碍参数已锁定，先在卡片里解锁再改"
GATE_STATE_S = 0.1  # 闸门在用时送关节角的间隔
GATE_GRID_S = 0.3  # 取体素的间隔
GATE_STALE_S = 1.5  # 体素多久没更新算没数据
LIDAR_STALE_S = 1.0  # 雷达多久没新帧算没数据（10 Hz）
_SRC_BITS = {"lidar": 1, "camera": 2}
_SRC_NAME = {"lidar": "雷达", "camera": "相机"}
_GATE_SOURCES = {"none": (), "lidar": ("lidar",), "camera": ("camera",), "both": ("lidar", "camera")}


class ObstacleAPI:
    def __init__(self, app) -> None:
        self.app = app
        self._cfg, self._locked = self._load()
        self._gate_mode = "none"
        self._gate: Dict[str, Any] = {"t": 0.0, "C": None, "bits": None, "voxel_m": 0.0, "sources": {}, "error": ""}
        self._gate_thread: Optional[threading.Thread] = None
        self._gate_lock = threading.Lock()

    # ------------------------------------------------------------ 配置
    @staticmethod
    def _load() -> Tuple[Dict[str, Any], bool]:
        p = instances.path("obstacles_config")
        try:
            raw = json.loads(p.read_text(encoding="utf-8")) if p.is_file() else None
        except (OSError, json.JSONDecodeError):
            raw = None
        locked = bool(raw.get("locked")) if isinstance(raw, dict) else False
        return _merge_config(raw), locked

    def _save(self) -> None:
        p = instances.path("obstacles_config")
        p.parent.mkdir(parents=True, exist_ok=True)
        doc = dict(self._cfg, locked=self._locked)
        p.write_text(json.dumps(doc, indent=2, ensure_ascii=False), encoding="utf-8")

    @property
    def locked(self) -> bool:
        return self._locked

    def set_locked(self, on: bool) -> None:
        self._locked = bool(on)
        self._save()

    def configure(self, body: Dict[str, Any]) -> None:
        if self._locked:
            raise ConfigLockedError(LOCKED_MSG)
        cur = json.loads(json.dumps(self._cfg))
        for k, v in body.items():
            if k == "sources" and isinstance(v, dict):
                cur["sources"].update({kk: bool(vv) for kk, vv in v.items() if kk in cur["sources"]})
            elif k == "bounds_m" and isinstance(v, dict):
                cur["bounds_m"].update({ax: v[ax] for ax in ("x", "y", "z") if ax in v})
            elif k in _RANGES:
                cur[k] = v
        self._cfg = _merge_config(cur)
        self._save()

    # ------------------------------------------------------------ 机器人状态（送给子进程）
    def _state(self, with_tools: bool = True) -> Dict[str, Any]:
        app = self.app
        q: Dict[str, float] = {}
        try:
            q.update(app._collision_body_q())
        except Exception:  # noqa: BLE001
            pass
        try:
            arms = app._collision_arms_q() or {}
        except Exception:  # noqa: BLE001
            arms = {}
        for name, vals in arms.items():
            lay = app.profile.arms.get(name)
            if lay is not None:
                q.update({j: float(v) for j, v in zip(lay.joint_names, vals)})
        if not with_tools:  # 只送关节角（闸门每 0.1 s 一次；末端工具要读文件，随取体素才送）
            return {"q": q, "tools": None, "up": None}
        try:
            tools = [[t[0], list(t[1]), *([list(t[2])] if len(t) > 2 and t[2] else [])] for t in app._collision_tools()]
        except Exception:  # noqa: BLE001
            tools = []
        up = None
        gu = getattr(app, "gravity_up", None)
        if gu is not None:
            try:
                up = [float(v) for v in gu()]
            except Exception:  # noqa: BLE001
                up = None
        return {"q": q, "tools": tools, "up": up}

    # ------------------------------------------------------------ 子进程
    @property
    def _worker(self):
        return getattr(self.app, "perception", None)

    def _idle(self, err: str = "") -> Dict[str, Any]:
        """子进程没在采集时的状态。"""
        empty = {"enabled": False, "error": "", "frames": 0, "points": 0, "age_s": None, "ms": 0.0, "hz": 0.0, "raw": 0}
        return {"ok": True, "running": False, "config": self._cfg, "locked": self._locked, "ground": False, "self_filter": "",
                "worker_error": err,
                "sources": {k: dict(empty, enabled=bool(self._cfg["sources"][k])) for k in ("lidar", "camera")}}

    def _send(self, op: str, spawn: bool = False, grid: bool = False) -> Dict[str, Any]:
        w = self._worker
        if w is None:
            return self._idle("没有感知子进程")
        rep, _blobs = w.request("obs." + op, spawn=spawn, config=self._effective_cfg(), state=self._state(),
                                grid=grid)
        if rep is None:
            return self._idle()
        if not rep.get("ok"):
            return self._idle(rep.get("error") or "感知子进程出错")
        rep.pop("id", None)
        rep["config"] = self._cfg
        rep["locked"] = self._locked
        rep["gate"] = self.gate_status()
        return rep

    def start(self) -> Dict[str, Any]:
        return self._send("start", spawn=True)

    def stop(self) -> Dict[str, Any]:
        if self._gate_mode != "none":  # 碰撞闸门在用外部避障：采集不能停
            rep = self._send("snapshot")
            rep["worker_error"] = "外部避障在用（配置 → 避障），采集不停；卡片只是不再刷新"
            return rep
        self._send("stop")
        return self._idle()

    # ------------------------------------------------------------ 碰撞闸门
    def _effective_cfg(self) -> Dict[str, Any]:
        """发给子进程的配置：闸门要的来源不管卡片勾没勾都采。"""
        need = _GATE_SOURCES.get(self._gate_mode, ())
        if not need or all(self._cfg["sources"].get(k) for k in need):
            return self._cfg
        cfg = json.loads(json.dumps(self._cfg))
        for k in need:
            cfg["sources"][k] = True
        return cfg

    def set_gate(self, mode: str) -> None:
        """碰撞闸门的外部避障来源变了（none / lidar / camera / both）。"""
        mode = mode if mode in _GATE_SOURCES else "none"
        with self._gate_lock:
            if mode != self._gate_mode:
                self._gate.update(t=0.0, C=None, bits=None, error="")
            self._gate_mode = mode
            if mode != "none" and (self._gate_thread is None or not self._gate_thread.is_alive()):
                self._gate_thread = threading.Thread(target=self._gate_loop, name="obstacles-gate", daemon=True)
                self._gate_thread.start()

    def _gate_loop(self) -> None:
        last_grid = 0.0
        while self._gate_mode != "none":
            t0 = time.monotonic()
            w = self._worker
            try:
                if w is None:
                    raise LookupError("没有感知子进程")
                if t0 - last_grid >= GATE_GRID_S:
                    last_grid = t0
                    head, blobs = w.request("obs.grid", spawn=True, timeout=5.0, start=True,
                                            config=self._effective_cfg(), state=self._state())
                    self._take_grid(head, blobs)
                else:
                    w.request("obs.state", spawn=False, timeout=2.0, state=self._state(with_tools=False))
            except Exception as exc:  # noqa: BLE001
                self._gate["error"] = str(exc) or type(exc).__name__
            time.sleep(max(0.0, GATE_STATE_S - (time.monotonic() - t0)))

    def _take_grid(self, head: Optional[Dict[str, Any]], blobs) -> None:
        if not head or not head.get("ok") or len(blobs) < 2:
            self._gate["error"] = (head or {}).get("error") or "感知子进程没回体素"
            return
        if head.get("pending"):
            # 刚开始采集、第一份还没合成出来：不能当「没有障碍」
            self._gate["error"] = head.get("error") or "外部障碍正在算第一帧"
            return
        C = np.frombuffer(blobs[0], dtype=np.float32).reshape(-1, 3)
        bits = np.frombuffer(blobs[1], dtype=np.uint8)
        if len(bits) != len(C):
            self._gate["error"] = "体素数据不完整"
            return
        # 数据的时刻按子进程合成那一刻算（后台合成，取的时候可能已经过了一会儿）
        age = max(0.0, float(head.get("composed_age_s") or 0.0))
        self._gate.update(t=time.monotonic() - age, C=C, bits=bits, voxel_m=float(head.get("voxel_m") or 0.0),
                          sources=head.get("sources") or {}, error="")

    def _gate_error(self, mode: str) -> str:
        g = self._gate
        if g["C"] is None:
            return g["error"] or "还没收到外部障碍（刚打开要等几秒）"
        age = time.monotonic() - g["t"]
        if age > GATE_STALE_S:
            return f"外部障碍 {age:.1f} s 没更新" + (f"（{g['error']}）" if g["error"] else "")
        for src in _GATE_SOURCES.get(mode, ()):
            st = g["sources"].get(src) or {}
            name = _SRC_NAME[src]
            if st.get("error"):
                return f"{name}：{st['error']}"
            if not st.get("frames"):
                return f"{name}没数据"
            if src == "lidar" and st.get("age_s") is not None and st["age_s"] > LIDAR_STALE_S:
                return f"雷达 {st['age_s']:.1f} s 没新帧"
        return ""

    def gate_obstacles(self, mode: str) -> Tuple[np.ndarray, float, str]:
        """给碰撞闸门：(这些来源的体素中心, 每格当球的半径 m, 错误)。"""
        if mode == "none":
            return np.zeros((0, 3), dtype=np.float32), 0.0, ""
        if mode != self._gate_mode:
            self.set_gate(mode)
        err = self._gate_error(mode)
        g = self._gate
        if err:
            return np.zeros((0, 3), dtype=np.float32), 0.0, err
        want = 0
        for src in _GATE_SOURCES[mode]:
            want |= _SRC_BITS[src]
        C = g["C"][(g["bits"] & want) != 0]
        return C, 0.5 * np.sqrt(3.0) * g["voxel_m"], ""

    def gate_status(self) -> Dict[str, Any]:
        mode = self._gate_mode
        if mode == "none":
            return {"mode": mode}
        g = self._gate
        err = self._gate_error(mode)
        n = 0
        if not err:
            want = 0
            for src in _GATE_SOURCES[mode]:
                want |= _SRC_BITS[src]
            n = int(np.count_nonzero((g["bits"] & want) != 0))
        return {"mode": mode, "ok": not err, "error": err, "voxels": n,
                "age_s": None if not g["t"] else round(time.monotonic() - g["t"], 2)}

    # ------------------------------------------------------------ 路由
    def handle_get(self, path: str, query: str) -> Optional[Dict[str, Any]]:
        if path == "/api/obstacles":
            return self._send("snapshot", grid="grid=0" not in (query or ""))
        return None

    def handle_post(self, path: str, body: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        if not path.startswith("/api/obstacles"):
            return None
        if path == "/api/obstacles/config":
            try:
                self.configure(body or {})
            except ConfigLockedError as exc:
                return dict(self._idle(), ok=False, error=str(exc))
            return self._send("config")
        if path == "/api/obstacles/lock":
            self.set_locked(bool((body or {}).get("locked")))
            return self._send("snapshot")
        if path == "/api/obstacles/start":
            return self.start()
        if path == "/api/obstacles/stop":
            return self.stop()
        if path == "/api/obstacles/clear":
            return self._send("clear")
        return {"ok": False, "error": "没有这个外部障碍接口"}
