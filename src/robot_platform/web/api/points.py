"""空间点：/api/points/*、按 TCP 位姿限速到位并测量到位误差。"""

from __future__ import annotations

from typing import Any, Dict, Optional
import threading
import time

import numpy as np

from robot_platform.calib.payload import identify as iden
from robot_platform.control.arm_loop import ArmLoop, PermissionErrorMotion
from robot_platform.core.layout import get_arm
from robot_platform.tasks.spatial_points import pose_ori_miss_deg



def _external_mode(v, default):
    """请求里的 external：false = 只查自碰撞；"touch" = 外部障碍照常查、放过目标处末端压着的那块；其余 = 全查。"""
    if v is None:
        return default
    if v is False or str(v).lower() in ("false", "0", "off"):
        return False
    if str(v).lower() == "touch":
        return "touch"
    return True

class PointsMixin:
    def point_post(self, path: str, body: Dict[str, Any]) -> Dict[str, Any]:
        try:
            name = str(body.get("name") or "")
            note = str(body.get("note") or "")
            if path == "/api/points/save-fixed":
                # 固定点本身在躯干系；取点仍需当前 TCP 会话里的标定结果
                _, _, _ = self._active_tcp()
                fixed = (self.tcp.result or {}).get("fixed_point_m")
                if fixed is None:
                    raise ValueError("这个 TCP 没有标定固定点")
                status = self.points.save(name, fixed, note, source="tcp_fixed")
            elif path == "/api/points/save-now":
                # 用请求里那只手 + 该臂 TCP 算爪尖，但文件只存坐标
                arm = self.body_arm(body)
                _, tcp = self._tcp_for_arm(arm)
                st = self.reader().read_arm(get_arm(arm))
                t, R = self.kin.arms[arm].model.fk(st.q)
                status = self.points.save(name, t + R @ tcp, note, source="tcp_now")
            elif path == "/api/points/save-center":
                det = self.detect
                center = det.center_torso
                if center is None:
                    center = det.face_center_torso
                if center is None:
                    raise ValueError("还没有中心点：先在识别定位里做校准/中心点提取")
                note_out = (note or "").strip() or "识别定位中心点（绿）"
                status = self.points.save(name, center, note_out, source="detect_center")
                status["message"] = (
                    f"已记下中心点 [{float(center[0])*1000:.1f}, "
                    f"{float(center[1])*1000:.1f}, {float(center[2])*1000:.1f}] mm"
                )
            elif path == "/api/points/load":
                status = self.points.load(name)
            elif path == "/api/points/delete":
                status = self.points.delete(name)
            else:
                return {"ok": False, "error": "没有这个空间点接口"}
            return status
        except (ValueError, KeyError, FileNotFoundError, OSError) as exc:
            out = self.points.status()
            out["ok"] = False
            out["error"] = str(exc)
            return out

    def _pass_record(self, name: str, r: Dict[str, Any], point_arr: np.ndarray, model, R_lock) -> Dict[str, Any]:
        """一趟到位（首次 / 每次补偿）的耗时与误差，给工作流报告。"""
        err = (np.asarray(r["tcp_now"], dtype=float) - point_arr) * 1000.0
        ori = None
        if R_lock is not None:
            try:
                from robot_platform.tasks.spatial_points import pose_ori_miss_deg

                _, R = model.fk(np.asarray(r["q_meas"], dtype=float))
                ori = float(pose_ori_miss_deg(np.asarray(R_lock, dtype=float), np.asarray(R, dtype=float),
                                              self.work_pose_free_axis()))
            except Exception:  # noqa: BLE001 —— 报告字段，算不出就空着
                ori = None
        return {
            "name": name,
            "plan_s": float(r.get("plan_s") or 0.0),
            "move_s": float(r.get("move_s") or 0.0),
            "still_s": float(r.get("still_s") or 0.0),
            "settle_timed_out": bool(r.get("settle_timed_out")),
            "measured_miss_mm": float(r["measured_miss_mm"]),
            "err_vec_mm": [float(v) for v in err.tolist()],
            "ori_deg": ori,
            "via_pass": r.get("via_pass"),
            "detour": bool(r.get("detour")),
        }

    # 复用关节角的复核门槛：到点差 1 mm、姿态差 1° 以内才用（和重新逆解的精度同一档；超了就当没给，照常逆解）
    REUSE_MISS_MM = 1.0
    REUSE_ORI_DEG = 1.0

    def _reuse_q_hint(self, arm: str, model, tcp, point_arr, R_lock, q_hint):
        """q_hint 正解到目标点、姿态对、不撞自身：返回 (q, miss_mm, ori_deg|None)；否则 None。"""
        if q_hint is None:
            return None
        q = np.asarray(q_hint, dtype=float).reshape(-1)
        if q.size != model.n or not np.all(np.isfinite(q)):
            return None
        lim = self.loop.limits(arm) if getattr(self, "loop", None) is not None else None
        if lim is not None and (np.any(q < lim[:, 0] - 1e-6) or np.any(q > lim[:, 1] + 1e-6)):
            return None
        t, R = model.fk(q)
        tcp_now = np.asarray(t, dtype=float).reshape(3) + R @ np.asarray(tcp, dtype=float).reshape(3)
        miss = float(np.linalg.norm(tcp_now - point_arr) * 1000.0)
        if miss > self.REUSE_MISS_MM:
            return None
        ori = None
        if R_lock is not None:
            ori = pose_ori_miss_deg(R_lock, R, self.work_pose_free_axis())
            if ori > self.REUSE_ORI_DEG:
                return None
        if not self._self_clear(arm, q)[0]:
            return None
        return q, miss, ori

    def _tcp_pose_from_q(self, model, q, tcp_m) -> np.ndarray:
        t, R = model.fk(np.asarray(q, dtype=float).reshape(-1))
        tcp_vec = np.asarray(tcp_m, dtype=float).reshape(3)
        return np.asarray(t, dtype=float).reshape(3) + np.asarray(R, dtype=float).reshape(3, 3) @ tcp_vec

    def _goto_settle_measure(
        self,
        loop: ArmLoop,
        model,
        q_cmd,
        tcp_m,
        point_arr: np.ndarray,
        stop: threading.Event,
        via_q: Optional[np.ndarray] = None,
        via_external: bool = True,
    ) -> Dict[str, Any]:
        """限速走到 q_cmd，停稳后用电机角算 TCP 与目标差。

        via_q：先经过这个点、不停直接接着去 q_cmd（经过点那段按 via_external 查外部障碍，后一段按视图的设置）。"""
        still = {"still_dq_rad_s": 0.05, "still_drift_rad": 0.015, "still_window_s": 0.5, "settle_timeout_s": 12.0}
        self._work_pose_motion = True
        try:
            if via_q is None:
                settle = iden.wait_settle(
                    loop, q_cmd, stop, still,
                    detour=True,  # 到位类目标：直线会碰时按绕行折线走（「配置 → 避障」里关了绕行就只拦）
                )
            else:
                tp = time.monotonic()
                loop.set_waypoints([via_q, q_cmd], externals=[_external_mode(via_external, True), _external_mode(loop.external, True)],
                                   detour=True)  # 某段直线会碰（例如去提升点路上）就给那段规划绕行，仍然不停
                t0 = time.monotonic()
                via_pass = self._track_via_pass(loop, model, tcp_m, via_q, stop)
                t1 = time.monotonic()
                settle = iden.wait_still(loop, stop, still)
                t2 = time.monotonic()
                settle["settle_s"] = t2 - t0
                settle["plan_s"] = t0 - tp
                settle["move_s"] = t1 - t0
                settle["still_s"] = t2 - t1
                settle["via_pass"] = via_pass
        finally:
            self._work_pose_motion = False
        st = loop.status()
        if not st.get("engaged") or st.get("float"):
            raise PermissionErrorMotion("到位前已释放或进入拖拽")
        samp = loop.arm_sample(wait=True)
        q_meas = np.asarray(samp["q_meas"], dtype=float)
        if q_meas.size != model.n or not np.all(np.isfinite(q_meas)):
            raise ValueError(f"电机角无效：{q_meas.tolist()}")
        tcp_now = self._tcp_pose_from_q(model, q_meas, tcp_m)
        if not np.all(np.isfinite(tcp_now)):
            raise ValueError("FK 得到的 TCP 含非有限数")
        measured_miss_mm = float(np.linalg.norm(tcp_now - point_arr) * 1000.0)
        if not np.isfinite(measured_miss_mm):
            raise ValueError("实测误差不是有限数")
        return {
            "q_meas": q_meas,
            "tcp_now": tcp_now,
            "measured_miss_mm": measured_miss_mm,
            "settle_s": float(settle.get("settle_s") or 0.0),
            "settle_timed_out": bool(settle.get("timed_out")),
            "detour": settle.get("detour"),
            "plan_s": float(settle.get("plan_s") or 0.0),
            "move_s": float(settle.get("move_s") or 0.0),
            "still_s": float(settle.get("still_s") or 0.0),
            "via_pass": settle.get("via_pass"),
        }

    def _track_via_pass(self, loop, model, tcp_m, via_q, stop: threading.Event,
                        q_eps: float = 0.02, timeout_s: float = 90.0) -> Optional[Dict[str, Any]]:
        """等经过点折线走完（同 wait_cmd_caught），顺带每 ~50 ms 用电机角算 TCP，记下离经过点最近的那一刻：
        走到那儿用了多久、实际离经过点多远（不停，所以这是「擦身而过」的距离）。"""
        via_tcp = self._tcp_pose_from_q(model, via_q, tcp_m)
        t0 = time.monotonic()
        best = None
        while True:
            if stop.is_set():
                raise RuntimeError("已停止")
            now = time.monotonic()
            try:
                q = np.asarray(loop.arm_sample(wait=False)["q_meas"], dtype=float)
                if q.size == model.n and np.all(np.isfinite(q)):
                    d = float(np.linalg.norm(self._tcp_pose_from_q(model, q, tcp_m) - via_tcp) * 1000.0)
                    if best is None or d < best[0]:
                        best = (d, now - t0)
            except (RuntimeError, KeyError, ValueError):
                pass
            st = loop.status()
            cmd = np.asarray(st["cmd_rad"], float)
            des = np.asarray(st.get("final_rad") or st["desired_rad"], float)
            if not st.get("detour_left") and float(np.max(np.abs(des - cmd))) < q_eps:
                break
            if now - t0 > timeout_s:
                break
            time.sleep(0.05)
        if best is None:
            return None
        return {"closest_mm": best[0], "at_s": best[1]}

    @staticmethod
    def _parse_offset_mm(body: Dict[str, Any]) -> np.ndarray:
        off = body.get("offset_mm") or body.get("offset") or [0, 0, 0]
        try:
            if isinstance(off, dict):
                off_mm = np.array(
                    [float(off.get("x", 0)), float(off.get("y", 0)), float(off.get("z", 0))],
                    dtype=float,
                )
            else:
                off_mm = np.asarray(off, dtype=float).reshape(3)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"偏置无效：{exc}") from exc
        if not np.all(np.isfinite(off_mm)):
            raise ValueError("偏置含非有限数")
        return off_mm

    def _tcp_goto_target(
        self,
        loop: ArmLoop,
        arm: str,
        base_arr: np.ndarray,
        off_mm: np.ndarray,
        *,
        refine_on: bool = True,
        refine_thresh_mm: float = 1.5,
        refine_passes: int = 2,
        refine_gain: float = 1.0,
        external: bool = True,
        via_off_mm: Optional[np.ndarray] = None,
        via_external: bool = True,
        q_hint=None,
    ) -> Dict[str, Any]:
        """躯干系 base + 偏置 mm，可选误差补偿。不依赖已保存空间点。

        走点期间占用这只手（同一只手的点动 / 滑条 / 另一次碰点会被拒绝），另一只手照常可用。
        external=False：只查自碰撞、不看外部障碍（要碰到物体的那一段）。
        via_off_mm：先经过 base + via_off_mm（例如提升点），不停直接接着去目标；经过点那段按 via_external 查外部障碍。
        q_hint：已经解过的目标关节角（例如 ④ 回 ③ 解过的提升点）。正解复核到点、姿态对、不撞自身就直接用，省一次逆解。
        """
        view = loop.view(arm, "空间点碰点", external=external)
        with view.claim():
            return self._tcp_goto_target_claimed(
                view, arm, base_arr, off_mm, refine_on=refine_on, refine_thresh_mm=refine_thresh_mm,
                refine_passes=refine_passes, refine_gain=refine_gain, via_off_mm=via_off_mm,
                via_external=via_external, q_hint=q_hint,
            )

    def _tcp_goto_target_claimed(
        self,
        loop,
        arm: str,
        base_arr: np.ndarray,
        off_mm: np.ndarray,
        *,
        refine_on: bool,
        refine_thresh_mm: float,
        refine_passes: int,
        refine_gain: float,
        via_off_mm: Optional[np.ndarray] = None,
        via_external: bool = True,
        q_hint=None,
    ) -> Dict[str, Any]:
        tcp_name, tcp = self._tcp_for_arm(arm)
        model = self.kin.arms[arm].model
        base_arr = np.asarray(base_arr, dtype=float).reshape(3)
        off_mm = np.asarray(off_mm, dtype=float).reshape(3)
        point_arr = base_arr + off_mm / 1000.0
        R_lock, _ = self.work_pose_lock_for(arm, tcp_name)
        self.motion_stop.clear()
        stop = self.motion_stop
        t_start = time.monotonic()
        q0 = np.asarray(self.reader().read_arm(loop.layout).q, dtype=float)
        tcp_start = self._tcp_pose_from_q(model, q0, tcp)
        ori_lim = 3.0 if R_lock is not None else 999.0
        via_q = None
        via_arr = None
        via_miss = via_ori = None
        timing: Dict[str, Any] = {}
        if via_off_mm is not None:
            via_arr = base_arr + np.asarray(via_off_mm, dtype=float).reshape(3) / 1000.0
            # 提升点要查外部障碍：压到了就按「可平转」绕竖直轴转着找一组不撞的（碰点从它接着解，转角跟着它）
            t_ik = time.monotonic()
            via_q, via_miss, via_ori, via_note = self._solve_tcp_motion_free(
                arm, model, q0, tcp, via_arr, R_lock, external=via_external is True)
            timing["ik_via_s"] = time.monotonic() - t_ik
            if via_miss > 3.0 or (via_ori is not None and via_ori > ori_lim):
                return {"ok": False, "error": f"到不了经过点（提升点），规划 TCP 还差 {via_miss:.1f} mm"
                                              + (f"，姿态还差 {via_ori:.1f}°" if via_ori is not None else "")}
            q0 = via_q  # 目标从经过点解，取离它最近的那组（两段之间关节变化最小）
        t_ik = time.monotonic()
        reused = self._reuse_q_hint(arm, model, tcp, point_arr, R_lock, q_hint) if via_q is None else None
        if reused is not None:
            q, plan_miss_mm, plan_ori = reused
            ik_note = "复用已解过的关节角（正解复核通过），没再解逆解"
        else:
            q, plan_miss_mm, plan_ori, ik_note = self._solve_tcp_motion_free(
                arm, model, q0, tcp, point_arr, R_lock, external=loop.external is True)
        timing["ik_target_s"] = time.monotonic() - t_ik
        timing["ik_reused"] = reused is not None
        if via_q is not None and via_note:
            ik_note = f"提升点：{via_note}" + (f"；{ik_note}" if ik_note else "")
        if plan_miss_mm > 3.0 or (plan_ori is not None and plan_ori > ori_lim):
            msg = f"从这个姿态到不了该点，规划 TCP 还差 {plan_miss_mm:.1f} mm"
            if plan_ori is not None:
                msg += f"，姿态还差 {plan_ori:.1f}°"
            return {
                "ok": False,
                "error": msg,
                "miss_mm": plan_miss_mm,
                "plan_miss_mm": plan_miss_mm,
                "plan_ori_deg": plan_ori,
            }

        from robot_platform.collision.guard import CollisionBlocked

        try:
            first = self._goto_settle_measure(loop, model, q, tcp, point_arr, stop, via_q=via_q,
                                              via_external=via_external)
        except CollisionBlocked as exc:
            if ik_note:  # 拦下时把选逆解的过程（转了几度 / 转了也避不开）一起说
                raise CollisionBlocked(f"{exc}\n{ik_note}") from None
            raise
        measured_before_mm = float(first["measured_miss_mm"])
        passes = [self._pass_record("first", first, point_arr, model, R_lock)]
        refine_passes_n = 0
        max_refine = int(refine_passes) if refine_on else 0
        max_refine = max(0, min(max_refine, 3))
        gain = max(0.2, min(float(refine_gain), 1.5))
        thresh = float(refine_thresh_mm)
        cur = first
        while cur["measured_miss_mm"] > thresh and refine_passes_n < max_refine:
            if stop.is_set():
                raise RuntimeError("已停止")
            err = point_arr - cur["tcp_now"]
            aim = point_arr + gain * err
            t_ik = time.monotonic()
            q2, plan2, _ori2 = self._solve_tcp_motion(model, cur["q_meas"], tcp, aim, R_lock)
            ik_s = time.monotonic() - t_ik
            if plan2 > 5.0:
                break
            if float(np.max(np.abs(q2 - cur["q_meas"]))) < 5e-4:
                break
            cur = self._goto_settle_measure(loop, model, q2, tcp, point_arr, stop)
            refine_passes_n += 1
            rec = self._pass_record(f"refine{refine_passes_n}", cur, point_arr, model, R_lock)
            rec["ik_s"] = ik_s
            passes.append(rec)
            if cur["measured_miss_mm"] > measured_before_mm * 1.15 + 1.0:
                break

        tcp_now = cur["tcp_now"]
        timing["total_s"] = time.monotonic() - t_start
        timing["passes"] = passes
        err_vec = (tcp_now - point_arr) * 1000.0
        return {
            "ok": True,
            "timing": timing,
            "err_vec_mm": [float(v) for v in err_vec.tolist()],
            "measured_ori_deg": passes[-1].get("ori_deg"),
            "start_tcp_mm": [float(v) * 1000.0 for v in tcp_start.tolist()],
            "travel_mm": float(np.linalg.norm(point_arr - tcp_start) * 1000.0),
            "via_target_mm": None if via_arr is None else [float(v) * 1000.0 for v in via_arr.tolist()],
            "via_q_rad": None if via_q is None else [float(v) for v in np.asarray(via_q, float).tolist()],
            "via_plan_miss_mm": None if via_miss is None else float(via_miss),
            "via_plan_ori_deg": None if via_ori is None else float(via_ori),
            "miss_mm": float(plan_miss_mm),
            "plan_miss_mm": float(plan_miss_mm),
            "plan_ori_deg": None if plan_ori is None else float(plan_ori),
            "measured_miss_mm": float(cur["measured_miss_mm"]),
            "measured_before_mm": measured_before_mm,
            "refine_passes": refine_passes_n,
            "refine": bool(refine_on),
            "refine_mode": "error_compensate" if refine_on else "off",
            "work_pose_locked": bool(R_lock is not None),
            "work_pose_name": self.work_pose.active_name if R_lock is not None else "",
            "measured_tcp_m": [float(v) for v in tcp_now.tolist()],
            "measured_tcp_mm": [float(v) * 1000.0 for v in tcp_now.tolist()],
            "settle_s": float(cur["settle_s"]),
            "settle_timed_out": bool(cur["settle_timed_out"]),
            "detour": first.get("detour") or cur.get("detour"),
            "ik_note": ik_note,
            "goto_arm": arm,
            "goto_tcp": tcp_name,
            "offset_mm": [float(v) for v in off_mm.tolist()],
            "target_m": [float(v) for v in point_arr.tolist()],
            "target_mm": [float(v) * 1000.0 for v in point_arr.tolist()],
            "base_mm": [float(v) * 1000.0 for v in base_arr.tolist()],
        }

    def point_goto(self, body: Dict[str, Any], loop: ArmLoop) -> Dict[str, Any]:
        try:
            name = str(body.get("name") or self.points.active_name or "")
            if not name:
                return {"ok": False, "error": "先选一个空间点"}
            if not self.points.doc or self.points.active_name != name:
                self.points.load(name)
            doc = self.points.doc or {}
            point = doc.get("point_m")
            if point is None:
                return {"ok": False, "error": "这个空间点没有坐标"}
            off_mm = self._parse_offset_mm(body)
            refine_on = body.get("refine")
            refine_on = True if refine_on is None else bool(refine_on)
            out = self._tcp_goto_target(
                loop,
                self.body_arm(body),
                np.asarray(point, dtype=float).reshape(3),
                off_mm,
                refine_on=refine_on,
                refine_thresh_mm=float(body.get("refine_thresh_mm") or 1.5),
                refine_passes=int(body.get("refine_passes") or 2),
                refine_gain=float(body.get("refine_gain") or 1.0),
                # 去空间点本来就是去摸那个点：外部障碍照常查、照常绕，只放过目标处末端压着的那块（物体表面）
                external=_external_mode(body.get("external"), "touch"),
            )
            status = self.points.status()
            status.update(out)
            return status
        except (ValueError, KeyError, FileNotFoundError, OSError, PermissionErrorMotion) as exc:
            out = self.points.status()
            out["ok"] = False
            out["error"] = str(exc)
            return out
        except RuntimeError as exc:
            out = self.points.status()
            out["ok"] = False
            out["error"] = str(exc)
            return out

    def point_goto_xyz(self, body: Dict[str, Any], loop: ArmLoop) -> Dict[str, Any]:
        """工作流等：直接给躯干系目标点（米）+ 偏置 mm，不落盘空间点。"""
        try:
            raw = body.get("point_m") or body.get("target_m")
            if raw is None and body.get("point_mm") is not None:
                raw = np.asarray(body.get("point_mm"), dtype=float).reshape(3) / 1000.0
            if raw is None:
                return {"ok": False, "error": "缺少 point_m / point_mm"}
            base = np.asarray(raw, dtype=float).reshape(3)
            if not np.all(np.isfinite(base)):
                return {"ok": False, "error": "目标点含非有限数"}
            off_mm = self._parse_offset_mm(body)
            refine_on = body.get("refine")
            refine_on = True if refine_on is None else bool(refine_on)
            return self._tcp_goto_target(
                loop,
                self.body_arm(body),
                base,
                off_mm,
                refine_on=refine_on,
                refine_thresh_mm=float(body.get("refine_thresh_mm") or 1.5),
                refine_passes=int(body.get("refine_passes") or 2),
                refine_gain=float(body.get("refine_gain") or 1.0),
                # 碰点的最后一段本来就要碰到物体：external=false 时只查自碰撞，不看外部障碍
                external=_external_mode(body.get("external"), True),
                # 先经过 point + via_offset_mm（提升点）、不停直接去目标；经过点那段按 via_external 查外部障碍
                via_off_mm=None if body.get("via_offset_mm") is None else self._parse_offset_mm(
                    {"offset_mm": body.get("via_offset_mm")}),
                via_external=_external_mode(body.get("via_external"), True),
                q_hint=body.get("q_hint_rad"),
            )
        except (ValueError, KeyError, FileNotFoundError, OSError, PermissionErrorMotion) as exc:
            return {"ok": False, "error": str(exc)}
        except RuntimeError as exc:
            return {"ok": False, "error": str(exc)}
