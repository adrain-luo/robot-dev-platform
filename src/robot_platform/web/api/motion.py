"""末端限速（每只手一个，存实例 state/tcp_speed.json，不上锁）和 TCP「按住移动」。

按住移动：页面按住按钮期间每约 100 ms 发一次 /api/tcp/hold（心跳），后端每 50 ms 一拍：
虚拟目标（TCP 点 + 姿态）按设定速度往前推，用阻尼最小二乘从上一拍的关节角走一小步解 IK，
再 set_target（照常过碰撞检查、末端限速）。虚拟目标最多领先实际指令 0.25 s 的行程，被拦 / 走不动时不会越推越远。
一小步走不动（奇异附近：关节要猛转、或一阶近似够不着）时「穿过奇异」：往前多看 3～10 mm（2～8°），
用多初值 IK 找一个保持朝向的解，确认关节直线插值时 TCP 基本还在原直线上、朝向基本不变，就按关节插值走过去，
再接着按住走；前方都找不到解（这个朝向下已到工作空间边界）才停。
松手发 /api/tcp/hold-stop；0.6 s 收不到心跳也停（网页卡了、断网）。心跳回复只带按住状态（不带运行配置快照），
页面等上一次回复再发下一次，避免请求排队把心跳拖断。每次停都记原因（hold.stop_reason），页面上提示。停下时手臂只把剩下那一小段走完。
"""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Any, Dict, Optional

import numpy as np

from robot_platform.control.arm_loop import PermissionErrorMotion
from robot_platform.core import instance as instances
from robot_platform.tasks.spatial_points import axis_angle_R

HOLD_TICK_S = 0.05
HOLD_BEAT_TIMEOUT_S = 0.6  # 心跳间隔超过它就停；领先量只有 HOLD_LEAD_S，放宽它不增加松手后的行程
HOLD_LEAD_S = 0.25
HOLD_MAX_MMS = 100.0
HOLD_MAX_DEGS = 30.0
HOLD_MAX_JOINT_STEP_RAD = 0.1  # 一拍（50 ms）里任一关节最多变这么多，超了就停（防止跳姿态）
TCP_SPEED_MAX_MMS = 500.0
HOLD_CROSS_MM = (3.0, 6.0, 10.0)  # 穿过奇异时往前看多远（平移）
HOLD_CROSS_DEG = (2.0, 4.0, 8.0)  # 同上（旋转）
HOLD_CROSS_MAX_JOINT_RAD = math.radians(45.0)  # 穿一次任一关节最多转这么多


def _rotvec(R: np.ndarray) -> np.ndarray:
    """旋转矩阵 → 旋转向量（轴 × 角）。"""
    c = float(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    th = math.acos(c)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if th < 1e-9:
        return 0.5 * w
    if math.pi - th < 1e-6:  # 接近 180°：取对角线最大的那列
        k = int(np.argmax(np.diag(R)))
        v = R[:, k] + np.eye(3)[k]
        return th * v / np.linalg.norm(v)
    return th / (2.0 * math.sin(th)) * w


def tcp_pose(model, q: np.ndarray, tcp: np.ndarray):
    t, R = model.fk(q)
    R = np.asarray(R, dtype=float)
    return np.asarray(t, dtype=float).reshape(3) + R @ tcp, R


def dls_step(model, q: np.ndarray, tcp: np.ndarray, c_t: np.ndarray, R_t: np.ndarray, limits: np.ndarray,
             iters: int = 3, w_ori: float = 0.3, lam: float = 0.02):
    """从 q 出发几步阻尼最小二乘，让 TCP 到 c_t、腕姿态到 R_t。返回 (q, 位置误差 mm, 姿态误差 °)。
    只用于每拍几毫米的小步（按住移动），比完整 IK 快两个数量级。"""
    q = np.asarray(q, dtype=float).copy()
    h = 1e-5
    for _ in range(iters):
        c, R = tcp_pose(model, q, tcp)
        e = np.r_[c_t - c, w_ori * _rotvec(R_t @ R.T)]
        if np.linalg.norm(e[:3]) < 1e-5 and np.linalg.norm(e[3:]) < 1e-5:
            break
        J = np.zeros((6, q.size))
        for j in range(q.size):
            qj = q.copy()
            qj[j] += h
            cj, Rj = tcp_pose(model, qj, tcp)
            J[:3, j] = (cj - c) / h
            J[3:, j] = w_ori * _rotvec(Rj @ R.T) / h
        dq = J.T @ np.linalg.solve(J @ J.T + (lam ** 2) * np.eye(6), e)
        q = np.clip(q + dq, limits[:, 0], limits[:, 1])
    c, R = tcp_pose(model, q, tcp)
    return q, float(np.linalg.norm(c_t - c) * 1000.0), float(np.degrees(np.linalg.norm(_rotvec(R_t @ R.T))))


def _interp_deviation(model, qa, qb, tcp, ca, cb, R_ref):
    """关节直线插值 qa → qb 时，TCP 离线段 ca→cb 最远多少 mm；R_ref 给了时再算腕朝向最多偏多少度。"""
    u = cb - ca
    uu = max(float(np.dot(u, u)), 1e-12)
    dev_mm = dev_deg = 0.0
    for s in np.linspace(0.0, 1.0, 25):
        c, R = tcp_pose(model, qa + (qb - qa) * s, tcp)
        t = float(np.clip(np.dot(c - ca, u) / uu, 0.0, 1.0))
        dev_mm = max(dev_mm, float(np.linalg.norm(c - (ca + t * u))) * 1000.0)
        if R_ref is not None:
            dev_deg = max(dev_deg, float(np.degrees(np.linalg.norm(_rotvec(R @ R_ref.T)))))
    return dev_mm, dev_deg


class _Hold:
    def __init__(self, arm: str, key: tuple) -> None:
        self.arm = arm
        self.key = key  # (mode, axis, sign, speed)
        self.beat = time.monotonic()
        self.stop = threading.Event()
        self.error = ""
        self.stop_reason = ""
        self.max_gap_s = 0.0  # 两次心跳之间最长隔了多久（诊断用）
        self.running = True
        self.moved_mm = 0.0
        self.moved_deg = 0.0
        self.crossed = 0  # 穿过奇异几次
        self.note = ""
        self.thread: Optional[threading.Thread] = None


class MotionMixin:
    # ---------------------------------------------------------------- 末端限速
    def _tcp_speed_doc(self) -> Dict[str, Optional[float]]:
        try:
            p = instances.path("tcp_speed")
            if p.is_file():
                d = json.loads(p.read_text(encoding="utf-8"))
                return {k: (None if d.get(k) in (None, 0) else float(d[k])) for k in ("left", "right")}
        except (OSError, ValueError, SystemExit):
            pass
        return {"left": None, "right": None}

    def tcp_speed_status(self) -> Dict[str, Optional[float]]:
        """各手末端限速 mm/s（None = 不限）。"""
        return self._tcp_speed_doc()

    def _tcp_point_or_none(self, arm: str):
        try:
            return self._tcp_for_arm(arm)[1]
        except ValueError:
            return None

    def attach_tcp_speed(self, loop) -> None:
        loop.tcp_point_fn = self._tcp_point_or_none
        for arm, mms in self._tcp_speed_doc().items():
            if arm in loop.arm_names:
                loop.set_tcp_speed(arm, None if not mms else mms / 1000.0)

    def set_tcp_speed(self, arm: str, mms) -> Dict[str, Optional[float]]:
        if arm not in ("left", "right"):
            raise ValueError("arm 只能是 left / right")
        v: Optional[float]
        if mms in (None, "", 0, "0"):
            v = None
        else:
            v = float(mms)
            if not math.isfinite(v) or v < 0:
                raise ValueError("末端限速要是非负数（0 或空 = 不限）")
            if v == 0:
                v = None
            elif not (1.0 <= v <= TCP_SPEED_MAX_MMS):
                raise ValueError(f"末端限速请在 1～{TCP_SPEED_MAX_MMS:.0f} mm/s（0 或空 = 不限）")
        doc = self._tcp_speed_doc()
        doc[arm] = v
        p = instances.path("tcp_speed")
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
        if self.loop is not None:
            self.loop.set_tcp_speed(arm, None if v is None else v / 1000.0)
        return doc

    # ---------------------------------------------------------------- 按住移动
    def _holds(self) -> Dict[str, _Hold]:
        h = getattr(self, "_tcp_holds", None)
        if h is None:
            h = self._tcp_holds = {}
            self._tcp_holds_lock = threading.Lock()
        return h

    def tcp_hold_status(self) -> Dict[str, Any]:
        return {arm: {"running": h.running, "error": h.error, "stop_reason": h.stop_reason, "mode": h.key[0],
                      "axis": h.key[1], "sign": h.key[2], "moved_mm": h.moved_mm, "moved_deg": h.moved_deg,
                      "max_gap_ms": h.max_gap_s * 1000.0, "crossed": h.crossed, "note": h.note}
                for arm, h in self._holds().items()}

    def tcp_hold(self, body: Dict[str, Any]) -> Dict[str, Any]:
        """按住期间的心跳（start=true 表示刚按下）：同一组参数就续命，换了方向 / 速度就重起一段。"""
        loop = self.require_loop()
        arm = self.body_arm(body)
        side = "左" if arm == "left" else "右"
        mode = str(body.get("mode") or "").strip().lower()
        axis = str(body.get("axis") or "").strip().lower()
        if mode not in ("translate", "rotate"):
            raise ValueError("mode 只能是 translate 或 rotate")
        if axis not in ("x", "y", "z"):
            raise ValueError("轴只能是 x / y / z（躯干系）")
        sign = 1.0 if float(body.get("sign") if body.get("sign") is not None else 1.0) >= 0 else -1.0
        if mode == "translate":
            speed = float(body.get("speed_mms") or 20.0)
            if not (0.5 <= speed <= HOLD_MAX_MMS):
                raise ValueError(f"平移速度请在 0.5～{HOLD_MAX_MMS:.0f} mm/s")
        else:
            speed = float(body.get("speed_degs") or 5.0)
            if not (0.5 <= speed <= HOLD_MAX_DEGS):
                raise ValueError(f"旋转速度请在 0.5～{HOLD_MAX_DEGS:.0f}°/s")
        key = (mode, axis, sign, speed)
        start = bool(body.get("start"))
        holds = self._holds()
        with self._tcp_holds_lock:
            h = holds.get(arm)
            if h is not None and h.running and h.key == key:
                now = time.monotonic()
                h.max_gap_s = max(h.max_gap_s, now - h.beat)
                h.beat = now
                return {"ok": True, "hold": self.tcp_hold_status()[arm]}
            if h is not None and not h.running and not start:
                # 已经停了（被拦 / 到不了 / 超时）：告诉页面别再发心跳
                return {"ok": False, "error": h.error or "按住移动已停止", "hold": self.tcp_hold_status()[arm]}
            if h is not None and h.running:
                h.stop.set()
                if h.thread is not None:
                    h.thread.join(timeout=1.0)
            st = loop.status()
            if not st.get("engaged"):
                raise PermissionErrorMotion("先接管再移动 TCP")
            a = st["arms"][arm]
            if a.get("float"):
                raise PermissionErrorMotion(f"{side}臂在拖拽，先退出拖拽再移动 TCP")
            if a.get("owner"):
                raise PermissionErrorMotion(f"{side}臂正被「{a['owner']}」使用")
            tcp_name, tcp = self._tcp_or_flange(arm)  # 没调用 TCP 就按法兰末端
            h = _Hold(arm, key)
            holds[arm] = h
            h.thread = threading.Thread(target=self._hold_run, args=(loop, h, tcp_name, np.asarray(tcp, float)),
                                        name=f"tcp-hold-{arm}", daemon=True)
            h.thread.start()
        return {"ok": True, "hold": self.tcp_hold_status()[arm]}

    def tcp_hold_stop(self, body: Dict[str, Any]) -> Dict[str, Any]:
        arm = self.body_arm(body)
        h = self._holds().get(arm)
        if h is not None:
            if h.running and not h.stop.is_set():
                h.stop_reason = str(body.get("reason") or "页面叫停")
            h.stop.set()
        return {"ok": True, "hold": self.tcp_hold_status().get(arm)}

    def tcp_hold_stop_all(self, arm: Optional[str] = None) -> None:
        """急停 / 停手：叫停按住移动（arm=None 两只手都停），等线程退出（最多 0.3 s）。"""
        for a, h in list(self._holds().items()):
            if arm in (None, a):
                if h.running and not h.stop.is_set():
                    h.stop_reason = "急停" if arm is None else "停手"
                h.stop.set()
                if h.thread is not None and h.thread is not threading.current_thread():
                    h.thread.join(timeout=0.3)

    def _hold_cross(self, model, q, tcp, mode, axis_vec, sign, limits, h: _Hold):
        """一小步走不动时往前多看几步找解（见模块说明）。返回 (q, c, R, 步长) 或 None。"""
        from robot_platform.tasks.spatial_points import solve_pose_ik_by_mode

        c, R = tcp_pose(model, q, tcp)
        for d in (HOLD_CROSS_MM if mode == "translate" else HOLD_CROSS_DEG):
            if h.stop.is_set():
                return None
            if mode == "translate":
                c_try, R_try = c + axis_vec * (sign * d / 1000.0), R
            else:
                c_try, R_try = c, axis_angle_R(axis_vec, sign * d) @ R
            q_try, _, _ = solve_pose_ik_by_mode("robust", model, q, tcp, c_try, R_try, n_random=6, n_ok_stop=2)
            q_try, miss, ori = dls_step(model, q_try, tcp, c_try, R_try, limits, iters=15)
            if miss > 0.5 or ori > 0.3 or float(np.max(np.abs(q_try - q))) > HOLD_CROSS_MAX_JOINT_RAD:
                continue
            if mode == "translate":
                dev_mm, dev_deg = _interp_deviation(model, q, q_try, tcp, c, c_try, R)
                ok = dev_mm <= max(2.0, 0.5 * d) and dev_deg <= 3.0
            else:  # 旋转：TCP 点基本不动
                dev_mm, _ = _interp_deviation(model, q, q_try, tcp, c, c_try, None)
                ok = dev_mm <= 2.0
            if ok:
                return q_try, c_try, R_try, d
        return None

    def _hold_run(self, loop, h: _Hold, tcp_name: str, tcp: np.ndarray) -> None:
        arm = h.arm
        mode, axis, sign, speed = h.key
        axis_vec = np.eye(3)[{"x": 0, "y": 1, "z": 2}[axis]]
        model = self.kin.arms[arm].model
        limits = loop.limits(arm)
        crossing = False
        try:
            q_t = np.asarray(loop.arm_status(arm)["desired_rad"], dtype=float)
            c_t, R_t = tcp_pose(model, q_t, tcp)
            R_lock, _ = self.work_pose_lock_for(arm, tcp_name)
            if mode == "translate":
                # 平移保持「现在」的腕姿态，不拉回锁定姿态 R_lock：可平转的锁（如吸盘向下）绕重力转过之后，
                # R_lock 还是记录时的朝向，按它求会一下子把转过的角度转回去（像被吸回固定姿态）。
                # 现在的姿态本来就满足锁（最多差一个绕自由轴的转角），所以平移时锁照样成立。
                v = speed / 1000.0
            else:
                free_axis = self.work_pose_free_axis() if R_lock is not None else None
                yaw_keep = free_axis is not None and axis == "z"
                if R_lock is not None and not yaw_keep:
                    self.unlock_work_pose("tcp_hold_rotate")
                if yaw_keep:
                    axis_vec = np.asarray(free_axis, dtype=float).reshape(3)
                    axis_vec = axis_vec / np.linalg.norm(axis_vec)
                w = math.radians(speed)
            c0, R0 = c_t.copy(), R_t.copy()
            crossing = False
            last = time.monotonic()
            while not h.stop.is_set():
                now = time.monotonic()
                if now - h.beat > HOLD_BEAT_TIMEOUT_S:
                    h.error = (f"{now - h.beat:.1f} s 没收到网页心跳（网络或页面卡顿），按住移动已停；"
                               f"之前心跳最长间隔 {h.max_gap_s * 1000:.0f} ms")
                    h.stop_reason = "心跳超时"
                    break
                dt = min(now - last, 3 * HOLD_TICK_S)
                last = now
                st = loop.arm_status(arm)
                if st.get("float") or st.get("owner"):
                    h.error = "这只手进入拖拽 / 被任务占用，按住移动已停"
                    break
                q_cmd = np.asarray(st["cmd_rad"], dtype=float)
                if crossing and float(np.max(np.abs(q_cmd - q_t))) < 1e-3:
                    crossing = False
                    h.note = ""
                c_cmd, R_cmd = tcp_pose(model, q_cmd, tcp)
                if mode == "translate":
                    # 领先量按实际能走的速度算（末端限速更小时按它），松手后剩下的不超过 HOLD_LEAD_S 的行程
                    lim = loop.tcp_speed.get(arm)
                    v_eff = min(v, lim) if lim else v
                    if np.linalg.norm(c_t - c_cmd) < v_eff * HOLD_LEAD_S:
                        c_t = c_t + axis_vec * (sign * v_eff * dt)
                else:
                    if np.linalg.norm(_rotvec(R_t @ R_cmd.T)) < w * HOLD_LEAD_S:
                        R_t = axis_angle_R(axis_vec, math.degrees(sign * w * dt)) @ R_t
                if crossing:  # 正在按关节插值穿过奇异：等它走到再接着推
                    time.sleep(max(0.0, HOLD_TICK_S - (time.monotonic() - now)))
                    continue
                q_new, miss_mm, ori_deg = dls_step(model, q_t, tcp, c_t, R_t, limits)
                jump = float(np.max(np.abs(q_new - q_t)))
                if miss_mm > 2.0 or ori_deg > 1.0 or jump > HOLD_MAX_JOINT_STEP_RAD:
                    # 一小步走不动：往前多看几步找能穿过去的解
                    h.note = "附近奇异，正在找穿过去的路…"
                    found = self._hold_cross(model, q_t, tcp, mode, axis_vec, sign, limits, h)
                    if h.stop.is_set():
                        break
                    if found is None:
                        unit = "mm" if mode == "translate" else "°"
                        steps = HOLD_CROSS_MM if mode == "translate" else HOLD_CROSS_DEG
                        h.error = (f"这个方向走不动了：保持朝向往前 {steps[0]:.0f}～{steps[-1]:.0f} {unit} 都找不到解"
                                   f"（到了这个朝向下的工作空间边界，或关节限位）。换个方向，或先转一下腕再走")
                        break
                    q_new, c_t, R_t, d = found
                    self._work_pose_motion = True
                    try:
                        loop.set_target(q_new, arm=arm)
                    finally:
                        self._work_pose_motion = False
                    q_t = q_new
                    crossing = True
                    h.crossed += 1
                    h.note = (f"穿过奇异：按关节插值往前走 {d:.0f} {'mm' if mode == 'translate' else '°'}"
                              f"（关节最多转 {math.degrees(float(np.max(np.abs(q_new - q_cmd)))):.0f}°）")
                    h.moved_mm = float(np.linalg.norm(c_t - c0) * 1000.0)
                    h.moved_deg = float(np.degrees(np.linalg.norm(_rotvec(R_t @ R0.T))))
                    last = time.monotonic()
                    continue
                if float(np.max(np.abs(q_new - q_t))) > 1e-6:
                    self._work_pose_motion = True
                    try:
                        loop.set_target(q_new, arm=arm)
                    finally:
                        self._work_pose_motion = False
                    q_t = q_new
                h.moved_mm = float(np.linalg.norm(c_t - c0) * 1000.0)
                h.moved_deg = float(np.degrees(np.linalg.norm(_rotvec(R_t @ R0.T))))
                time.sleep(max(0.0, HOLD_TICK_S - (time.monotonic() - now)))
        except (PermissionErrorMotion, ValueError, RuntimeError) as exc:
            h.error = str(exc)
        except Exception as exc:  # noqa: BLE001  线程里别静默死掉
            h.error = f"{type(exc).__name__}: {exc}"
        finally:
            h.running = False
            if crossing:  # 穿奇异那一段没走完就松手：停在当前指令角，不把剩下的大段走完
                try:
                    loop.set_target(np.asarray(loop.arm_status(arm)["cmd_rad"], dtype=float), arm=arm)
                except Exception:  # noqa: BLE001
                    pass
