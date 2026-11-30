"""感知子进程：头部相机（取图、预览、立体匹配 / RGB-D 点云、存点云）和外部障碍都在这里，主服务只转发请求。

为什么单独一个进程：这些全是 Python / numpy / OpenCV 的重活，和手臂控制循环放在同一个进程里会抢 GIL
（G1D 实测：外部障碍同进程时合成一次 0.6–2 s，挪出来后约 0.1 s）。相机只在这里开一个客户端，
双目卡片、渲染卡片的匹配、手眼采集、棋盘触摸、外部障碍共用同一份图。

子进程自己连相机、自己订阅雷达（只在外部障碍开始后才订），读同一个实例目录里的配置（相机选择、
手眼结果、彩色内参、雷达选择），所以页面改了配置下一次请求就生效；关节角、末端工具、重力方向
由主服务随外部障碍的请求送来。

协议（stdin / stdout）：
  主 → 子：每行一个 JSON {"id", "op", ...}。
  子 → 主：每条回一行 JSON 头 {"id", ..., "_bin": [字节数, ...]}，后面紧跟这些字节（没有就不跟）。
  请求各开一个线程处理，回复可能乱序，按 id 对上。
  op：obs.config / obs.start / obs.stop / obs.clear / obs.snapshot（外部障碍）；
      cam.preview（JPEG）、cam.match（回复体整个是 JSON 字节，主服务原样转发）、cam.save、
      cam.grab（原图：color / right / depth 数组）、cam.status；quit。
子进程用 ``python -m robot_platform.perception.perception_worker`` 启动（全新解释器，不 fork）。
外部障碍没在采集且 60 s 没有请求就自己退出；下次请求再起。
"""

from __future__ import annotations

import argparse
import io
import itertools
import json
import os
import queue
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

IDLE_EXIT_S = 60.0
GROUND_REFIT_S = 1.0
# 各请求等回复的上限；超了认为子进程卡死，杀掉重开
TIMEOUTS = {"cam.match": 30.0, "cam.save": 30.0, "cam.preview": 8.0, "cam.grab": 8.0}
DEFAULT_TIMEOUT_S = 8.0
# 子进程还活着、只是这次没及时回（机器忙）：连着超时这么多次才杀掉重开。
# 一超时就杀会越杀越慢：重开要导入、建模型、重新订阅，比正常一次请求慢得多，负载高时就一直起不来
KILL_AFTER_TIMEOUTS = 3
# 子进程里 OpenCV / BLAS 的计算线程上限
WORKER_THREADS = 4
_SRC_DIR = Path(__file__).resolve().parents[2]


# ====================================================================== 子进程
class _Lidar:
    """按实例的雷达选择（state/lidar.json）和机型声明订阅；输出躯干系点和地面。"""

    def __init__(self, profile, base_link: str, mock: bool, domain: int, iface: str, sdk: str) -> None:
        from robot_platform.perception.lidar import DdsLidar, MockLidar, _rpy_matrix, link_transform
        from robot_platform.perception.lidar_api import LidarAPI

        lidars = profile.lidars
        if not lidars:
            raise LookupError(f"机型 {profile.name} 没有在 robot.json 里声明雷达")
        spec = lidars.get(LidarAPI._config().get("lidar")) or next(iter(lidars.values()))
        T = link_transform(profile.urdf, base_link, spec.link)
        rpy = spec.params.get("mount_rpy")
        if rpy is not None:
            T[:3, :3] = _rpy_matrix(*[float(v) for v in rpy])  # 同 LidarAPI._open：姿态按机型文件覆盖
        self.T = T
        if mock or spec.type == "mock":
            self.dev = MockLidar(T)
        else:
            self.dev = DdsLidar(str(spec.params.get("topic") or ""), domain, iface, Path(sdk) if sdk else None)
        self.up = (0.0, 0.0, 1.0)
        self._ground = (0.0, None)

    def __call__(self, min_range: float) -> Dict[str, Any]:
        from robot_platform.perception.lidar import fit_ground

        frame = self.dev.latest()
        if frame is None:
            raise LookupError(getattr(self.dev, "last_error", "") or "没有雷达数据")
        xyz = np.asarray(frame["xyz"], dtype=float)
        r = np.linalg.norm(xyz, axis=1)
        ok = np.isfinite(r) & (r > 0.15) & (r < 8.0)
        xyz, r = xyz[ok], r[ok]
        T = self.T
        pts = xyz @ T[:3, :3].T + T[:3, 3]
        now = time.monotonic()
        if now - self._ground[0] >= GROUND_REFIT_S:
            try:
                g = fit_ground(pts, self.up, sample=3000, iters=120)
            except (ValueError, np.linalg.LinAlgError):
                g = None
            self._ground = (now, g)
        return {"pts": pts[r > min_range], "stamp": frame.get("stamp"), "hz": float(frame.get("hz") or 0.0),
                "ground": self._ground[1]}


def _camera(mock: bool):
    """子进程里唯一的一份相机：沿用 CameraCloudMixin（取图、外参、匹配、RGB-D、存点云）和调试口匹配。"""
    from robot_platform.perception.cloud_api import CameraCloudMixin
    from robot_platform.perception.debug_port import DebugPortMixin

    class _Backend:
        name = "mock" if mock else "real"

    class _App:
        backend = _Backend()

    class _Cam(CameraCloudMixin, DebugPortMixin):
        def __init__(self) -> None:
            self.app = _App()
            self._lock = threading.Lock()
            self._cam = None
            self._cam_key = ""
            self._matcher = None
            self._matcher_key = ""
            self._debug_matcher = None
            self._debug_key = ""
            self._match_lock = threading.Lock()  # 页面匹配一次一个（共用 self._matcher）

    return _Cam()


def _exit_now() -> None:
    """退出子进程：先收掉自己起的 multiprocessing 子进程，再 os._exit（不走 SDK 析构，偶发卡死）。

    teleimager 的 ImageClient 用 logging_mp，会 fork 一个日志进程，只在 atexit 里停；os._exit 不跑
    atexit，不收的话它会变成孤儿留在机器上（还占着 DDS 端口）。"""
    try:
        import multiprocessing

        kids = multiprocessing.active_children()
        for k in kids:
            k.terminate()
        for k in kids:
            k.join(1.0)
            if k.is_alive():
                k.kill()
    except Exception:  # noqa: BLE001
        pass
    os._exit(0)


def _frame_reply(frame) -> Tuple[Dict[str, Any], List[bytes]]:
    """cam.grab：Frame → 头 + 各数组的原始字节（附带 dtype / shape）。"""
    arrays, blobs = [], []
    for name in ("color", "right", "depth"):
        a = getattr(frame, name)
        if a is None:
            continue
        a = np.ascontiguousarray(a)
        arrays.append({"name": name, "dtype": a.dtype.str, "shape": list(a.shape)})
        blobs.append(a.tobytes())
    return {"ok": True, "arrays": arrays, "info": frame.info or {}}, blobs


def worker_main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--instance-root", required=True)
    ap.add_argument("--instance-name", default="")
    ap.add_argument("--instance-settings", default="{}")
    ap.add_argument("--robot", required=True)
    ap.add_argument("--base-link", default="torso_link")
    ap.add_argument("--mock", action="store_true")
    ap.add_argument("--domain", type=int, default=0)
    ap.add_argument("--iface", default="")
    ap.add_argument("--sdk", default="")
    a = ap.parse_args(argv)
    # 通道单独占一个复制出来的 fd；fd 1 本身改指 stderr。只换 sys.stdout 不够：
    # C 扩展 / DDS 直接写 fd 1 的输出会混进通道，主进程解析失败就当子进程没了（外部障碍断一下）
    sys.stdout.flush()
    out = os.fdopen(os.dup(1), "wb", buffering=0)
    os.dup2(2, 1)
    sys.stdout = sys.stderr
    # 主进程等不到回复时先发 SIGUSR1：把各线程调用栈写进 stderr 日志，再决定要不要杀（查卡在哪）
    if hasattr(signal, "SIGUSR1"):
        import faulthandler

        faulthandler.register(signal.SIGUSR1, file=sys.stderr, all_threads=True)
    try:  # OpenCV 默认按核数开线程（G1D 20 个），立体匹配时会把整机占满；限一下，给控制循环留余量
        import cv2

        cv2.setNumThreads(WORKER_THREADS)
    except Exception:  # noqa: BLE001
        pass

    from robot_platform.core import instance as instances
    from robot_platform.core import robot_profile
    from robot_platform.perception.obstacle_engine import ObstacleEngine

    instances.activate(instances.Instance(name=a.instance_name or Path(a.instance_root).name,
                                          root=Path(a.instance_root), settings=json.loads(a.instance_settings)))
    profile = robot_profile.activate(robot_profile.load_profile(a.robot))
    cam = _camera(a.mock)
    lidar_box: Dict[str, Any] = {"dev": None, "error": "", "up": None}
    lidar_lock = threading.Lock()

    def lidar_fn(min_range):
        # 只在外部障碍真的要雷达时才订阅（只用相机时不另开 DDS 参与者）
        with lidar_lock:
            if lidar_box["dev"] is None and not lidar_box["error"]:
                try:
                    lidar_box["dev"] = _Lidar(profile, a.base_link, a.mock, a.domain, a.iface, a.sdk)
                except Exception as exc:  # noqa: BLE001
                    lidar_box["error"] = str(exc) or type(exc).__name__
            dev = lidar_box["dev"]
        if dev is None:
            raise LookupError(lidar_box["error"] or "没有雷达")
        if lidar_box["up"] is not None:
            dev.up = lidar_box["up"]
        return dev(min_range)

    engine = ObstacleEngine(lidar_fn, cam.torso_cloud, profile.urdf, a.base_link)
    last_cmd = [time.monotonic()]
    out_lock = threading.Lock()

    def reply(rid, head: Dict[str, Any], blobs=()) -> None:
        head = dict(head, id=rid, _bin=[len(b) for b in blobs])
        data = (json.dumps(head, ensure_ascii=False, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
                + "\n").encode("utf-8")
        with out_lock:
            out.write(data)
            for b in blobs:
                out.write(b)
            out.flush()

    def handle(cmd: Dict[str, Any]) -> Tuple[Dict[str, Any], List[bytes]]:
        op = str(cmd.get("op") or "")
        if op.startswith("obs."):
            st = cmd.get("state")
            if isinstance(st, dict):
                engine.set_state(st.get("q"), st.get("tools"))
                if st.get("up") is not None:
                    lidar_box["up"] = tuple(float(v) for v in st["up"])
            if op == "obs.state":  # 只更新关节角（碰撞闸门用外部避障时每 0.1 s 一次）
                return {"ok": True, "running": engine.running}, []
            if cmd.get("config") is not None:
                engine.configure(cmd["config"])
            if op == "obs.grid":  # 碰撞闸门：全部体素，二进制
                if cmd.get("start") and not engine.running:
                    engine.start()
                return engine.grid_arrays()
            if op == "obs.start":
                engine.start()
            elif op == "obs.stop":
                engine.stop()
            elif op == "obs.clear":
                engine.clear()
            return engine.snapshot(with_grid=op == "obs.snapshot" and bool(cmd.get("grid"))), []
        if op == "cam.preview":
            jpeg, err = cam.preview_jpeg()
            return {"ok": jpeg is not None, "error": err}, ([jpeg] if jpeg else [])
        if op == "cam.match":
            with cam._match_lock:
                res = cam._match(cmd.get("body") or {})
            return {"ok": True}, [json.dumps(res, ensure_ascii=False).encode("utf-8")]
        if op == "cam.save":
            with cam._match_lock:
                return cam._save_cloud(), []
        if op == "cam.grab":
            from robot_platform.calib.handeye.config import load_config

            c = cam._camera(load_config())
            frame = c.grab(float(cmd.get("grab_s") or 2.0))
            if frame is None:
                return {"ok": False, "error": c.last_error or "没有画面"}, []
            return _frame_reply(frame)
        if op == "cam.status":
            c = cam._cam
            return {"ok": True, "camera_error": "" if c is None else (c.last_error or "")}, []
        return {"ok": False, "error": f"没有这个请求：{op}"}, []

    def run(cmd: Dict[str, Any]) -> None:
        try:
            head, blobs = handle(cmd)
        except Exception as exc:  # noqa: BLE001
            head, blobs = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}, []
        reply(cmd.get("id"), head, blobs)
        last_cmd[0] = time.monotonic()

    def idle_exit() -> None:
        while True:
            time.sleep(2.0)
            if not engine.running and time.monotonic() - last_cmd[0] > IDLE_EXIT_S:
                _exit_now()

    threading.Thread(target=idle_exit, name="perception-idle", daemon=True).start()
    for line in sys.stdin.buffer:
        last_cmd[0] = time.monotonic()
        try:
            cmd = json.loads(line.decode("utf-8"))
        except (ValueError, UnicodeDecodeError):
            continue
        if cmd.get("op") == "quit":
            break
        threading.Thread(target=run, args=(cmd,), name=f"perception-{cmd.get('op')}", daemon=True).start()
    out.flush()
    _exit_now()


# ====================================================================== 主进程侧
def worker_args(app) -> List[str]:
    """按主服务的实例、机型、DDS 设置拼子进程参数。"""
    from robot_platform.core import instance as instances

    inst = instances.active()
    s = app.settings
    args = ["--instance-root", str(inst.root), "--instance-name", inst.name,
            "--instance-settings", json.dumps(inst.settings, ensure_ascii=False),
            "--robot", app.profile.name, "--base-link", s.base_link,
            "--domain", str(int(getattr(s, "dds_domain", 0) or 0)),
            "--iface", str(getattr(s, "network_interface", "") or "")]
    sdk = getattr(s, "unitree_sdk_path", None)
    if sdk:
        args += ["--sdk", str(sdk)]
    if getattr(getattr(app, "backend", None), "name", "") == "mock":
        args.append("--mock")
    return args


WORKER_LOG = Path(tempfile.gettempdir()) / "rdp_perception_worker.log"
WORKER_LOG_MAX = 2_000_000


def _stderr_log():
    """子进程 stderr 进日志文件（崩了能看到原因）；太大就从头写。打不开就丢掉。"""
    try:
        mode = "wb" if WORKER_LOG.exists() and WORKER_LOG.stat().st_size > WORKER_LOG_MAX else "ab"
        f = open(WORKER_LOG, mode)
        f.write(f"\n==== {time.strftime('%Y-%m-%d %H:%M:%S')} 感知子进程启动 ====\n".encode("utf-8"))
        f.flush()
        return f
    except OSError:
        return subprocess.DEVNULL


class PerceptionWorker:
    """主服务里的句柄（全服务一个）：按需起子进程、发请求等回复；某个请求超时或子进程没了就杀掉，下次再起。"""

    def __init__(self, args_fn) -> None:
        self._args_fn = args_fn
        self._lock = threading.Lock()  # 起 / 停进程
        self._wlock = threading.Lock()  # 写 stdin
        self._proc: Optional[subprocess.Popen] = None
        self._pending: Dict[int, Tuple[subprocess.Popen, "queue.Queue"]] = {}  # id → (发给哪个进程, 等回复的队列)
        self._ids = itertools.count(1)
        self.last_error = ""
        self.starts = 0
        self._timeouts = 0  # 当前子进程连着超时的次数

    @property
    def alive(self) -> bool:
        p = self._proc
        return p is not None and p.poll() is None

    def _start(self) -> subprocess.Popen:
        env = dict(os.environ)
        env["PYTHONPATH"] = str(_SRC_DIR) + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
        env["PYTHONUNBUFFERED"] = "1"
        for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
            env.setdefault(k, str(WORKER_THREADS))
        log = _stderr_log()
        proc = subprocess.Popen(
            [sys.executable, "-m", "robot_platform.perception.perception_worker", *self._args_fn()],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log, env=env, bufsize=0,
            start_new_session=(os.name == "posix"))  # 自成进程组：强杀时连它 fork 的孙进程一起杀
        if log is not subprocess.DEVNULL:
            log.close()  # 子进程有自己的一份
        self.starts += 1
        threading.Thread(target=self._reader, args=(proc,), name="perception-worker-rx", daemon=True).start()
        return proc

    @staticmethod
    def _read_exact(f, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = f.read(n - len(buf))
            if not chunk:
                raise EOFError
            buf += chunk
        return bytes(buf)

    def _reader(self, proc: subprocess.Popen) -> None:
        """后台线程：阻塞读回复（读的时候不占 GIL），按 id 交给等它的请求。

        proc.stdout 是无缓冲的（bufsize=0），直接 readline 会一个字节一次系统调用、每个字节还要抢一次 GIL：
        卡片要的带体素的 JSON 动辄上 MB，主进程一忙就读不完，管道写满，子进程所有回复都卡在写上，
        请求接连超时、子进程被杀掉重开（外部障碍断流）。包一层缓冲读。"""
        f = io.BufferedReader(proc.stdout, buffer_size=1 << 20)
        try:
            while True:
                line = f.readline()
                if not line:
                    break
                head = json.loads(line.decode("utf-8"))
                blobs = [self._read_exact(f, int(n)) for n in head.pop("_bin", [])]
                ent = self._pending.get(head.get("id"))
                if ent is not None:
                    ent[1].put((head, blobs))
        except (EOFError, OSError, ValueError):
            pass
        # 子进程没了：发给它、还在等的请求都结束（已经发给新进程的不管）
        for p, q in list(self._pending.values()):
            if p is proc:
                q.put(None)

    def request(self, op: str, spawn: bool = True, timeout: Optional[float] = None,
                **payload) -> Tuple[Optional[Dict[str, Any]], List[bytes]]:
        """发一个请求等回复。没有子进程且 spawn=False 时返回 (None, [])；出错返回 ({"ok": False, ...}, [])。"""
        with self._lock:
            if not self.alive:
                if not spawn:
                    return None, []
                self._proc = self._start()
                self._timeouts = 0
            proc = self._proc
        rid = next(self._ids)
        q: "queue.Queue" = queue.Queue()
        self._pending[rid] = (proc, q)
        wait_s = timeout or TIMEOUTS.get(op, DEFAULT_TIMEOUT_S)
        try:
            try:
                with self._wlock:
                    proc.stdin.write((json.dumps(dict(payload, id=rid, op=op), ensure_ascii=False) + "\n").encode("utf-8"))
                    proc.stdin.flush()
                got = q.get(timeout=wait_s)
            except queue.Empty:
                got = False
                self._dump_stacks(proc, op, wait_s)
                if proc.poll() is None:
                    with self._lock:
                        self._timeouts += 1
                        n = self._timeouts
                    if n < KILL_AFTER_TIMEOUTS:
                        # 晚到的回复没人等，读线程会丢掉
                        self.last_error = f"感知子进程这次 {wait_s:.0f} s 没回（{op}，连着第 {n} 次），还在跑，先不重开"
                        return {"ok": False, "error": self.last_error}, []
            except (OSError, ValueError):
                got = False
            if not got:
                with self._lock:
                    self._timeouts = 0
                why = "没有回复" if got is False else "退出了"
                self.last_error = f"感知子进程{why}（{op}），已结束，下次请求时重开"
                with self._lock:
                    if self._proc is proc:
                        self._proc = None
                self._kill(proc)
                return {"ok": False, "error": self.last_error}, []
            self.last_error = ""
            with self._lock:
                self._timeouts = 0
            return got
        finally:
            self._pending.pop(rid, None)

    @staticmethod
    def _dump_stacks(proc: subprocess.Popen, op: str, wait_s: float) -> None:
        """超时：让子进程把各线程调用栈写进日志（WORKER_LOG），方便看卡在哪。"""
        if proc.poll() is not None or not hasattr(signal, "SIGUSR1"):
            return
        try:
            with open(WORKER_LOG, "ab") as f:
                f.write(f"\n---- {time.strftime('%H:%M:%S')} {op} {wait_s:.0f} s 没回，调用栈：\n".encode("utf-8"))
            os.kill(proc.pid, signal.SIGUSR1)
        except OSError:
            pass

    @staticmethod
    def _kill(proc: Optional[subprocess.Popen]) -> None:
        if proc is None:
            return

        def _do() -> None:
            try:
                try:
                    proc.stdin.write(b'{"op": "quit"}\n')
                    proc.stdin.flush()
                except (OSError, ValueError):
                    pass
                try:
                    proc.wait(3.0)
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    try:
                        proc.wait(2.0)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait(2.0)
            except Exception:  # noqa: BLE001
                pass
            if os.name == "posix":
                # 子进程自己退出时会收孙进程；卡死被强杀时收不了，这里按进程组补一刀
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except (OSError, ProcessLookupError):
                    pass

        threading.Thread(target=_do, name="perception-worker-stop", daemon=True).start()

    def close(self) -> None:
        with self._lock:
            proc, self._proc = self._proc, None
        self._kill(proc)


if __name__ == "__main__":
    worker_main()
