"""立柱高度闭环：读后端立柱高度（G1D 为 hispeed.y），发 HeightAdjust(vz)。

PD 参数对齐官方 g1d_height_control.cpp。
"""

from __future__ import annotations

import threading
import time
from typing import Any, Dict, Optional, Tuple

from robot_platform.hw.backends.base import LiftDriver, LiftReader
from robot_platform.calib import lift as lift_calib

_KP = 20.0
_KD = 0.3
_MAX_VZ = 0.8
_ARRIVE_TOL_M = 0.0015
_ARRIVE_STABLE = 12
_DT_S = 0.05
_HEIGHT_TIMEOUT_S = 0.6
# HeightAdjust vz=1 时的官方满速（mock 也按它积分）
FULL_SPEED_MM_S = 76.5
# 点动（键盘长按）：多久没收到续命就停；离行程两端多近就不再往那边走
JOG_DEADMAN_S = 0.5
_JOG_END_MARGIN_M = 0.002
# 点动的 HeightAdjust 失败后，这么久之内同方向再按就直接把原因返回给前端（不再静默回 ok）
_JOG_FAIL_REPORT_S = 30.0
# 宇树 SDK 的 RPC 错误码（unitree_sdk2py/rpc/internal.py）
_RPC_CODES = {3102: "发送失败", 3103: "接口没注册", 3104: "超时没回应", 3105: "接口版本不匹配",
              3106: "返回数据有误", 3107: "租约无效"}


def height_adjust_error(code: int, vz: float) -> str:
    """HeightAdjust 失败码 → 给人看的说明（往上超时多半是到了物理顶端）。"""
    what = _RPC_CODES.get(int(code), "失败")
    msg = f"立柱不响应{'升' if vz > 0 else '降' if vz < 0 else '停'}指令（升降服务{what}，HeightAdjust 返回 {code}）"
    if int(code) == 3104 and vz > 0:
        msg += "；多半已到物理顶端：「记为最低点」可能记高了，先降到底再重记"
    elif int(code) == 3104 and vz < 0:
        msg += "；多半已到物理底端：可以在这里「记为最低点」"
    return msg


class LiftController:
    def __init__(
        self,
        *,
        hispeed: LiftReader,
        agv: LiftDriver,
        stroke_max_m: float,
        default_zero_m: Optional[float] = None,
    ) -> None:
        self._hispeed = hispeed
        self._agv = agv
        self._stroke_max_m = float(stroke_max_m)
        # 出厂配置里的最低读数：运动范围按它算，不跟「记为最低点」走（记高了也还能降下去重记）
        self._default_zero_m = None if default_zero_m is None else float(default_zero_m)
        self._lock = threading.Lock()
        self._target_m: Optional[float] = None
        self._busy = False
        self._last_error: Optional[str] = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._jog_vz: Optional[float] = None  # 点动中：归一化速度
        self._jog_until = 0.0
        # 最近一次点动失败：(方向 ±1, 说明, 时刻)。stop() 不清它：松键会发 stop，下次按键仍要说出原因
        self._jog_fail: Optional[Tuple[int, str, float]] = None

    def status(self) -> Dict[str, Any]:
        st = self._hispeed.latest()
        zero = lift_calib.load_zero()
        with self._lock:
            target = self._target_m
            busy = self._busy
            err = self._last_error
        height = None if st is None else float(st.height_m)
        stroke = None if height is None else max(0.0, min(self._stroke_max_m, height - zero))
        with self._lock:
            jog = self._jog_vz
        return {
            "busy": busy,
            "jog_mm_s": None if jog is None else jog * FULL_SPEED_MM_S,
            "target_m": target,
            "target_mm": None if target is None else target * 1000.0,
            "height_m": height,
            "height_mm": None if height is None else height * 1000.0,
            "stroke_m": stroke,
            "stroke_mm": None if stroke is None else stroke * 1000.0,
            "zero_m": zero,
            "stroke_max_m": self._stroke_max_m,
            "stroke_max_mm": self._stroke_max_m * 1000.0,
            "move_lo_m": self.move_limits()[0],
            "move_hi_m": self.move_limits()[1],
            "error": err,
        }

    def current_height(self) -> Optional[float]:
        st = self._hispeed.latest()
        return None if st is None else float(st.height_m)

    def move_limits(self) -> Tuple[float, float]:
        """允许运动的高度范围 (lo, hi)：出厂最低读数、记下的最低点，各自往上一个行程，取两段的并集。

        G1D 立柱读数的零点每次开机都会变（不是绝对位置）：本次开机记下的最低点往上一个行程才是真顶，
        只按出厂值算会把上段锁死（读数整体上移后 + 一按就当到顶）。
        记错了（比真最低高）也不会把立柱锁在那个点上：出厂那段照样在范围里。
        没有出厂值时退回按记下的最低点算。
        """
        zero = lift_calib.load_zero()
        if self._default_zero_m is None:
            return zero, zero + self._stroke_max_m
        lo = self._default_zero_m
        hi = self._default_zero_m + self._stroke_max_m
        return min(lo, zero), max(hi, zero + self._stroke_max_m)

    def _end_block(self, vz: float, height: float) -> Optional[str]:
        """往 vz 方向已经到行程端：返回说明；否则 None。"""
        lo, hi = self.move_limits()
        if vz > 0 and height >= hi - _JOG_END_MARGIN_M:
            return f"立柱已到顶（读数 {height * 1000:.1f} mm，上限 {hi * 1000:.1f} mm），不能再升"
        if vz < 0 and height <= lo + _JOG_END_MARGIN_M:
            return f"立柱已到底（读数 {height * 1000:.1f} mm，下限 {lo * 1000:.1f} mm），不能再降"
        return None

    def clamp_height(self, height_m: float) -> float:
        lo, hi = self.move_limits()
        return max(lo, min(hi, float(height_m)))

    def goto(self, height_m: float) -> Dict[str, Any]:
        target = self.clamp_height(height_m)
        with self._lock:
            self._target_m = target
            self._jog_vz = None
            self._last_error = None
        self._ensure_thread()
        return {"ok": True, **self.status()}

    def jog(self, speed_mm_s: float, hold_s: float = JOG_DEADMAN_S) -> Dict[str, Any]:
        """按速度升降（正为升），hold_s 内没有再调就自动停；到行程两端自动停。"""
        cur = self.current_height()
        if cur is None:
            return {**self.status(), "ok": False, "error": "还没有立柱高度反馈"}
        vz = max(-1.0, min(1.0, float(speed_mm_s) / FULL_SPEED_MM_S))
        end = self._end_block(vz, cur)
        if end:  # 到头了：明说，别回 ok 让前端以为在动
            return {**self.status(), "ok": False, "error": end, "at_end": True}
        sign = 1 if vz > 0 else -1 if vz < 0 else 0
        with self._lock:
            fail = self._jog_fail
            self._jog_fail = None  # 只报一次：再按一次就重试
        if fail and fail[0] == sign and time.monotonic() - fail[2] < _JOG_FAIL_REPORT_S:
            return {**self.status(), "ok": False, "error": fail[1], "jog_failed": True}
        with self._lock:
            self._target_m = None
            self._jog_vz = vz
            self._jog_until = time.monotonic() + max(0.05, min(2.0, float(hold_s)))
            self._last_error = None
        self._ensure_thread()
        return {"ok": True, **self.status()}

    def step(self, delta_m: float) -> Dict[str, Any]:
        cur = self.current_height()
        if cur is None:
            return {**self.status(), "ok": False, "error": "还没有立柱高度反馈"}
        return self.goto(cur + float(delta_m))

    def stop(self) -> Dict[str, Any]:
        self._stop.set()
        with self._lock:
            self._target_m = None
            self._jog_vz = None
            self._busy = False
            self._last_error = None
        try:
            code = self._agv.stop_height()
        except Exception as exc:
            return {**self.status(), "ok": False, "error": f"{type(exc).__name__}: {exc}"}
        if code != 0:
            return {**self.status(), "ok": False, "error": f"HeightAdjust(0) 返回 {code}"}
        return {"ok": True, **self.status()}

    def _ensure_thread(self) -> None:
        t = self._thread
        if t is not None and t.is_alive() and self._stop.is_set():
            # 刚 stop 过、旧线程还在退出：等它退完再起新的，免得新目标被正在退出的线程吞掉
            t.join(timeout=0.5)
        self._stop.clear()
        t = self._thread
        if t is not None and t.is_alive():
            return
        self._thread = threading.Thread(target=self._loop, name="lift-pd", daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        prev_err = None
        prev_t = time.monotonic()
        arrive = 0
        with self._lock:
            self._busy = True
        try:
            while not self._stop.is_set():
                with self._lock:
                    target = self._target_m
                    jog = self._jog_vz
                    jog_until = self._jog_until
                if target is None and jog is None:
                    break
                st = self._hispeed.latest()
                age = self._hispeed.age_s()
                if st is None or age > _HEIGHT_TIMEOUT_S:
                    with self._lock:
                        self._last_error = "立柱高度超时"
                        self._jog_vz = None
                    self._agv.stop_height()
                    break
                height = float(st.height_m)
                if jog is not None:
                    lo, hi = self.move_limits()
                    at_top = jog > 0 and height >= hi - _JOG_END_MARGIN_M
                    at_bottom = jog < 0 and height <= lo + _JOG_END_MARGIN_M
                    if time.monotonic() > jog_until or at_top or at_bottom:
                        # 没续命（松键 / 断线）或到头：停
                        with self._lock:
                            if at_top or at_bottom or self._jog_until == jog_until:  # 到头，或期间没人续命
                                self._jog_vz = None
                        self._agv.stop_height()
                        break
                    code = self._agv.height_adjust(jog)
                    if code != 0:
                        msg = height_adjust_error(code, jog)
                        with self._lock:
                            self._last_error = msg
                            self._jog_fail = (1 if jog > 0 else -1, msg, time.monotonic())
                            self._jog_vz = None
                        self._agv.stop_height()
                        break
                    prev_err = None
                    time.sleep(_DT_S)
                    continue
                now = time.monotonic()
                dt = max(1e-3, now - prev_t)
                prev_t = now
                err = target - height
                d_err = 0.0 if prev_err is None else (err - prev_err) / dt
                prev_err = err
                vz = _KP * err + _KD * d_err
                vz = max(-_MAX_VZ, min(_MAX_VZ, vz))
                if abs(err) <= _ARRIVE_TOL_M:
                    vz = 0.0
                    arrive += 1
                else:
                    arrive = 0
                code = self._agv.height_adjust(vz)
                if code != 0:
                    with self._lock:
                        self._last_error = height_adjust_error(code, vz)
                    self._agv.stop_height()
                    break
                if arrive >= _ARRIVE_STABLE:
                    self._agv.stop_height()
                    with self._lock:
                        self._target_m = None
                    break
                time.sleep(_DT_S)
        except Exception as exc:
            with self._lock:
                self._last_error = f"{type(exc).__name__}: {exc}"
            try:
                self._agv.stop_height()
            except Exception:
                pass
        finally:
            with self._lock:
                self._busy = False
                # 线程正要退出时又来了新目标 / 点动续命（没被 stop、没出错）：接着跑
                again = (not self._stop.is_set() and self._last_error is None
                         and (self._target_m is not None or self._jog_vz is not None))
            if again:
                self._thread = threading.Thread(target=self._loop, name="lift-pd", daemon=True)
                self._thread.start()
                return
            try:
                self._agv.stop_height()
            except Exception:
                pass
