"""吸后称重：手停稳时用关节力矩估吸住物体的质量，判空吸 / 双吸，可把它补进重力前馈消掉下沉。

做法（一个姿态、静止零点几秒，不走点）：
  τ_pd = kp·(q_cmd − q) − kd·dq + τ_ff         —— 和负载辨识同一个「实际力矩」来源
  r    = τ_pd − τ_臂(q) − Y(q)·θ_工具             —— 扣掉臂自重和已应用的工具负载，剩下的是吸住的东西
  r ≈ Y(q)·[1, c] · m                             —— 质心 c 固定在 TCP 点（吸盘吸住的地方），只解一个 m
一个姿态 7 个方程解 1 个未知数，主要靠肩、肘关节；残差给出 ± 估计。

去皮：空手时在同一姿态记一次 r₀，之后在离它 2° 以内称，用 r − r₀（模型偏差抵掉，更准）；
否则直接用模型（受工具负载辨识残差影响，一般几十克）。

补偿：把 m·[1, c] 叠到这只手当前的负载 θ 上（只进控制循环、不落盘），手会往回抬、下沉消掉；
「撤销补偿」或吸盘释放时恢复成原来那套。
"""

from __future__ import annotations

import threading
import time
from typing import Any, Dict, List, Optional

import numpy as np

from robot_platform.calib.payload import identify as iden

# 称重前等停稳：比去点的门槛略宽、窗口短（手已经停在提升点，只是确认一下）
WEIGH_STILL = {"still_dq_rad_s": 0.05, "still_drift_rad": 0.01, "still_window_s": 0.3, "settle_timeout_s": 3.0}
AVG_FRAMES = 10  # 静止时 10 帧平均（约 0.2–0.3 s）就够稳
TARE_MAX_DQ_RAD = 0.035  # 离去皮姿态这么远以内才用去皮差分（约 2°）
DEFAULT_EMPTY_KG = 0.05
HEAVY_RATIO = 1.6        # 有期望质量时：超过 1.6 倍判「可能吸了两个」
LIGHT_RATIO = 0.5


def _theta(m: float, com) -> np.ndarray:
    c = np.asarray(com, float).reshape(3)
    return np.array([m, m * c[0], m * c[1], m * c[2]], float)


def residual(sample: Dict[str, Any], grav, theta_base) -> Dict[str, Any]:
    """一帧（平均过的）采样 → 扣掉臂自重和工具负载后的剩余力矩。"""
    tau = iden.tau_from_pd(sample)
    if tau is None:
        raise RuntimeError("采样里没有指令角 / 前馈，算不了实际力矩")
    q = np.asarray(sample["q_meas"], float)
    g = sample.get("g_torso")
    model = grav.tau_arm(q, g)
    if theta_base is not None:
        model = model + grav.tau_payload(q, theta_base, g)
    return {"q": q, "g": g, "r": np.asarray(tau, float) - model}


def fit_mass(grav, q, g, r, com_tip) -> Dict[str, Any]:
    """质心固定在 com_tip（末端连杆系，米），最小二乘解一个质量。"""
    Y = grav.payload_regressor(q, g)
    a = Y @ np.concatenate([[1.0], np.asarray(com_tip, float).reshape(3)])
    aa = float(a @ a)
    if aa < 1e-9:
        raise RuntimeError("这个姿态下物体重量几乎不产生关节力矩（手臂竖直？），称不了；换个姿态")
    m = float(a @ r) / aa
    res = r - a * m
    dof = max(len(r) - 1, 1)
    sigma = float(np.sqrt(float(res @ res) / dof))
    return {
        "mass_kg": m,
        "sigma_kg": sigma / float(np.sqrt(aa)),
        "residual_rms_before_nm": float(np.sqrt(np.mean(r ** 2))),
        "residual_rms_after_nm": float(np.sqrt(np.mean(res ** 2))),
        "per_joint_nm": [float(v) for v in r],
        "lever_nm_per_kg": [float(v) for v in a],
    }


def judge(mass: float, sigma: float, expected_kg: Optional[float], empty_kg: float) -> Dict[str, str]:
    """空吸 / 已吸上 / 正常 / 偏轻 / 可能双吸。"""
    if mass < max(empty_kg, 2.0 * sigma):
        return {"verdict": "empty", "text": "空吸：没吸上东西"}
    if expected_kg and expected_kg > 0:
        if mass > HEAVY_RATIO * expected_kg:
            return {"verdict": "heavy", "text": f"偏重：是期望的 {mass / expected_kg:.1f} 倍，可能吸了两个"}
        if mass < LIGHT_RATIO * expected_kg:
            return {"verdict": "light", "text": f"偏轻：只有期望的 {mass / expected_kg:.0%}，可能没吸正 / 吸的不是它"}
        return {"verdict": "ok", "text": "正常：和期望质量相符"}
    return {"verdict": "loaded", "text": "已吸上"}


class WeighSession:
    """每只手：去皮记录、补偿前的那套负载、最近一次结果。"""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.tare: Dict[str, Dict[str, Any]] = {}
        self.base: Dict[str, Dict[str, Any]] = {}   # 补偿生效时，原来的 θ 和名字
        self.last: Dict[str, Dict[str, Any]] = {}
        self.expected_kg: Optional[float] = None
        self.empty_kg: float = DEFAULT_EMPTY_KG

    # —— 状态
    def status(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "tare": {a: {"at": t["at"], "q": t["q"]} for a, t in self.tare.items()},
                "compensated": {a: {"mass_kg": b["mass_kg"], "base_name": b["name"]} for a, b in self.base.items()},
                "last": dict(self.last),
                "expected_kg": self.expected_kg,
                "empty_kg": self.empty_kg,
            }

    def set_params(self, expected_kg=None, empty_kg=None) -> None:
        with self._lock:
            if expected_kg is not None:
                v = float(expected_kg)
                self.expected_kg = v if v > 0 else None
            if empty_kg is not None:
                self.empty_kg = max(0.0, float(empty_kg))

    def base_theta(self, view) -> Optional[np.ndarray]:
        """称重的基准：补偿生效时用补偿前那套，否则用这只手当前的负载。"""
        with self._lock:
            b = self.base.get(view.arm)
        if b is not None:
            return None if b["theta"] is None else np.asarray(b["theta"], float)
        th = view.payload_theta()
        return None if th is None else np.asarray(th, float)

    # —— 采样
    @staticmethod
    def _check_ready(view) -> None:
        st = view.status()
        if not st.get("engaged"):
            raise RuntimeError("先接管再称重（称的是保持力矩）")
        if st.get("float"):
            raise RuntimeError("这只手在拖拽，退出拖拽再称")
        if not st.get("gravity_ff", True):
            raise RuntimeError("重力前馈关着：称重和补偿都依赖它，先打开")
        if st.get("moving"):
            raise RuntimeError("这只手还在走，停稳了再称")
        owner = view.loop.owner(view.arm)
        if owner:
            raise RuntimeError(f"这只手正被「{owner}」占用，等它走完再称")

    def _sample(self, view, stop: threading.Event, still: bool) -> Dict[str, Any]:
        t0 = time.monotonic()
        st = iden.wait_still(view, stop, WEIGH_STILL) if still else {"timed_out": False}
        t1 = time.monotonic()
        avg = iden.average_samples(view, AVG_FRAMES, stop)
        t2 = time.monotonic()
        avg["still_s"], avg["sample_s"] = t1 - t0, t2 - t1
        avg["still_timed_out"] = bool(st.get("timed_out"))
        return avg

    def do_tare(self, view, grav, stop: threading.Event) -> Dict[str, Any]:
        self._check_ready(view)
        s = self._sample(view, stop, still=True)
        rr = residual(s, grav, self.base_theta(view))
        rec = {"q": rr["q"].tolist(), "r": rr["r"].tolist(), "at": time.strftime("%H:%M:%S")}
        with self._lock:
            self.tare[view.arm] = rec
        return {"ok": True, "message": f"已去皮（{'左' if view.arm == 'left' else '右'}手当前姿态）",
                "residual_rms_nm": float(np.sqrt(np.mean(rr["r"] ** 2)))}

    def clear_tare(self, arm: str) -> None:
        with self._lock:
            self.tare.pop(arm, None)

    def measure(self, view, grav, tcp_m, stop: threading.Event, *, still: bool = True) -> Dict[str, Any]:
        self._check_ready(view)
        t_all = time.monotonic()
        s = self._sample(view, stop, still=still)
        rr = residual(s, grav, self.base_theta(view))
        r = rr["r"]
        mode = "model"
        with self._lock:
            tare = self.tare.get(view.arm)
            expected, empty = self.expected_kg, self.empty_kg
        tare_dq = None
        if tare is not None:
            tare_dq = float(np.max(np.abs(rr["q"] - np.asarray(tare["q"], float))))
            if tare_dq <= TARE_MAX_DQ_RAD:
                r = r - np.asarray(tare["r"], float)
                mode = "tare"
        fit = fit_mass(grav, rr["q"], rr["g"], r, tcp_m)
        out = {
            "ok": True,
            "arm": view.arm,
            **fit,
            **judge(fit["mass_kg"], fit["sigma_kg"], expected, empty),
            "mode": mode,
            "mode_text": "去皮差分" if mode == "tare" else ("模型（去皮姿态离这里太远）" if tare is not None else "模型"),
            "tare_dq_deg": None if tare_dq is None else float(np.degrees(tare_dq)),
            "com_tip_m": [float(v) for v in np.asarray(tcp_m, float).reshape(3)],
            "expected_kg": expected,
            "empty_kg": empty,
            "q": rr["q"].tolist(),
            "timing": {"still_s": s["still_s"], "sample_s": s["sample_s"]},
            "still_timed_out": s["still_timed_out"],
            "at": time.strftime("%H:%M:%S"),
        }
        out["timing"]["total_s"] = time.monotonic() - t_all
        with self._lock:
            self.last[view.arm] = {k: out[k] for k in ("mass_kg", "sigma_kg", "verdict", "text", "mode", "at")}
        return out

    # —— 补偿
    def compensate(self, view, mass: float, tcp_m) -> Dict[str, Any]:
        """把吸住物体叠进这只手的负载前馈（只进控制循环，不写文件）。重复调用按最新质量覆盖。"""
        with self._lock:
            b = self.base.get(view.arm)
        if b is None:
            th = view.payload_theta()
            st = view.status()
            b = {"theta": th, "name": st.get("payload_name") or "", "mass_kg": 0.0}
        base = np.zeros(4) if b["theta"] is None else np.asarray(b["theta"], float)
        total = base + _theta(mass, tcp_m)
        name = f"{b['name'] or '无负载'} + 吸附物 {mass:.3f} kg"
        view.set_payload_theta(total.tolist(), name)
        with self._lock:
            self.base[view.arm] = {**b, "mass_kg": float(mass)}
        return {"payload_name": name, "theta": total.tolist()}

    def uncompensate(self, loop, arm: str) -> bool:
        """恢复补偿前那套负载。没补偿过返回 False。"""
        with self._lock:
            b = self.base.pop(arm, None)
        if b is None:
            return False
        loop.set_payload_theta(b["theta"], b["name"] or None, arm=arm)
        return True

    def uncompensate_all(self, loop) -> List[str]:
        return [a for a in list(self.base) if self.uncompensate(loop, a)]
