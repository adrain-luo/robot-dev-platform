"""TCP：标定会话接口 /api/tcp/*、TCP 点动（躯干系平移 / 绕红点旋转）、按臂取当前 TCP。"""

from __future__ import annotations

import json
from typing import Any, Dict

import numpy as np

from robot_platform.calib import tcp as tcp_calib
from robot_platform.calib import tool_model
from robot_platform.control.arm_loop import PermissionErrorMotion
from robot_platform.core.layout import get_arm
from robot_platform.tasks.spatial_points import axis_angle_R, solve_tcp_pose_ik
from robot_platform.tasks.work_pose import delete_all_for_tcp as delete_work_poses_for_tcp


class TcpMixin:
    def tool_models_post(self, path: str, body: Dict[str, Any]) -> Dict[str, Any]:
        """末端模型（STL）：list / upload / update / delete。出错照常抛，由 tcp_post 统一回错。"""
        msg = ""
        if path == "/api/tcp/tool-models/upload":
            d = tool_model.save(str(body.get("name") or ""), str(body.get("arm") or ""),
                                str(body.get("unit") or "mm"), str(body.get("data_b64") or ""),
                                mount=body.get("mount"), note=str(body.get("note") or ""),
                                filename=str(body.get("filename") or ""), force=bool(body.get("force")))
            msg = f"已导入「{d['name']}」：{d['triangles']} 个三角面，{d['bytes'] / 1e6:.2f} MB"
        elif path == "/api/tcp/tool-models/update":
            d = tool_model.update(str(body.get("name") or ""), unit=body.get("unit"), mount=body.get("mount"),
                                  arm=body.get("arm"), note=body.get("note"))
            msg = f"已保存「{d['name']}」的安装位置"
        elif path == "/api/tcp/tool-models/add-box":
            name = str(body.get("name") or "")
            tcp_name = str(body.get("tcp_name") or "")
            tpath = tcp_calib._result_path(tcp_name)
            if not tpath.is_file():
                raise ValueError(f"没有 TCP「{tcp_name}」")
            full = json.loads(tpath.read_text(encoding="utf-8"))
            r = tool_model.add_box_to_tcp(name, full, str(body.get("box_name") or "吸盘"))
            b = r["box"]
            msg = (f"已给「{name}」补方块「{b['name']}」到 TCP「{tcp_name}」的深度："
                   f"{b['size_mm'][0]:.0f} × {b['size_mm'][1]:.0f} mm，伸出 {b['size_mm'][2] - tool_model.BOX_OVERLAP_MM:.0f} mm"
                   "（存在末端模型里，跟着 STL 走；碰撞检查和外部障碍去本体都算它）")
        elif path == "/api/tcp/tool-models/edit-box":
            name = str(body.get("name") or "")
            r = tool_model.edit_box(name, int(body.get("index") or 0), body.get("length_mm"), body.get("width_mm"),
                                    body.get("extend_mm"))
            b = r["box"]
            msg = (f"已改「{name}」的方块「{b['name']}」：{b['size_mm'][0]:.1f} × {b['size_mm'][1]:.1f} mm，"
                   f"伸出 {b['size_mm'][2] - tool_model.BOX_OVERLAP_MM:.1f} mm")
        elif path == "/api/tcp/tool-models/clear-boxes":
            name = str(body.get("name") or "")
            r = tool_model.clear_boxes(name)
            msg = f"已清掉「{name}」的 {r['removed']} 块补的方块"
        elif path == "/api/tcp/tool-models/delete":
            name = str(body.get("name") or "")
            tool_model.delete(name)
            users = [t["name"] for t in tcp_calib.list_saved() if t.get("tool_model") == name]
            msg = f"已删除末端模型「{name}」" + (f"（{len(users)} 个 TCP 还记着它，三维里不再显示模型，TCP 点照常可用）"
                                                 if users else "")
        elif path != "/api/tcp/tool-models/list":
            return {"ok": False, "error": "没有这个末端模型接口"}
        return {"ok": True, "list": tool_model.list_models(), "message": msg}

    def tcp_post(self, path: str, body: Dict[str, Any]) -> Dict[str, Any]:
        try:
            if path == "/api/tcp/record":
                arm = self.body_arm(body, self.tcp.arm or None)
                layout = get_arm(arm)
                st = self.reader().read_arm(layout)
                scene = self.kin.arm_scene(arm, st.q)
                T = np.asarray(scene["wrist_T"], dtype=float)
                status = self.tcp.record(arm, layout.tip_link, st.q, T[:3, :3], T[:3, 3])
            elif path == "/api/tcp/undo":
                status = self.tcp.undo()
            elif path == "/api/tcp/clear":
                status = self.tcp.clear()
            elif path == "/api/tcp/solve":
                status = self.tcp.solve()
            elif path == "/api/tcp/save":
                status = self.tcp.save(str(body.get("name") or ""), str(body.get("note") or ""))
            elif path == "/api/tcp/load":
                status = self.tcp.load(str(body.get("name") or ""))
                if self.tcp.arm in ("left", "right"):
                    self.work_pose_lock_for(self.tcp.arm, self.tcp.active_name or "")
            elif path == "/api/tcp/mirror":
                status = self.tcp.mirror(
                    str(body.get("name") or ""),
                    force=bool(body.get("force")),
                )
            elif path == "/api/tcp/delete":
                name = str(body.get("name") or "")
                n_wp = delete_work_poses_for_tcp(name)
                if self.work_pose.locked and self.work_pose.tcp_name == name:
                    self.work_pose.unlock()
                status = self.tcp.delete(name)
                status["deleted_work_poses"] = int(n_wp)
                status["message"] = (
                    f"已删除「{name}」"
                    + (f"及 {n_wp} 个工作姿态" if n_wp else "")
                )
            elif path == "/api/tcp/new-flange":
                arm = self.body_arm(body)
                layout = get_arm(arm)
                status = self.tcp.new_flange(str(body.get("name") or ""), layout.name, layout.tip_link,
                                             str(body.get("note") or ""), force=bool(body.get("force")))
            elif path == "/api/tcp/new-point":
                arm = self.body_arm(body)
                layout = get_arm(arm)
                tool = str(body.get("tool_model") or "")
                if tool:
                    tool_model.load(tool)  # 名字不对就报错
                status = self.tcp.new_point(str(body.get("name") or ""), layout.name, layout.tip_link,
                                            body.get("tcp_mm"), tool_model=tool, pick=body.get("pick"),
                                            note=str(body.get("note") or ""), force=bool(body.get("force")))
            elif path.startswith("/api/tcp/tool-models"):
                return self.tool_models_post(path, body)
            elif path == "/api/tcp/edit-save":
                status = self.tcp.save_edit(
                    str(body.get("src") or ""), body.get("tcp_mm"), str(body.get("mode") or ""),
                    name=str(body.get("name") or ""),
                    note=None if body.get("note") is None else str(body.get("note")),
                    force=bool(body.get("force")),
                )
            elif path == "/api/tcp/jog":
                return self.tcp_jog(body)
            elif path == "/api/tcp/hold":
                return self.tcp_hold(body)
            elif path == "/api/tcp/hold-stop":
                return self.tcp_hold_stop(body)
            else:
                return {"ok": False, "error": "没有这个 TCP 接口"}
            return status
        except FileExistsError as exc:
            out = self.tcp.status()
            out["ok"] = False
            out["error"] = str(exc)
            out["exists"] = True
            return out
        except (ValueError, KeyError, FileNotFoundError, OSError, PermissionErrorMotion) as exc:
            out = self.tcp.status()
            out["ok"] = False
            out["error"] = str(exc)
            return out
        except RuntimeError as exc:
            out = self.tcp.status()
            out["ok"] = False
            out["error"] = str(exc)
            return out

    def tcp_jog(self, body: Dict[str, Any]) -> Dict[str, Any]:
        """TCP 点动（body.arm 指定哪只手）：躯干系平移（保姿态）或绕 TCP 点旋转（轴沿躯干）。"""
        loop = self.require_loop()
        arm = self.body_arm(body)
        side = "左" if arm == "left" else "右"
        st = loop.status()
        if not st.get("engaged"):
            raise PermissionErrorMotion("先接管再点动 TCP")
        if st["arms"][arm].get("float"):
            raise PermissionErrorMotion(f"{side}臂在拖拽，先退出拖拽再点动 TCP")
        tcp_name, tcp = self._tcp_or_flange(arm)
        model = self.kin.arms[arm].model
        mode = str(body.get("mode") or "").strip().lower()
        axis = str(body.get("axis") or "").strip().lower()
        if axis not in ("x", "y", "z"):
            raise ValueError("轴只能是 x / y / z（躯干系）")
        try:
            sign = float(body.get("sign") if body.get("sign") is not None else 1.0)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"方向无效：{exc}") from exc
        sign = 1.0 if sign >= 0.0 else -1.0
        ax_i = {"x": 0, "y": 1, "z": 2}[axis]
        axis_vec = np.zeros(3, dtype=float)
        axis_vec[ax_i] = 1.0

        q0 = np.asarray(self.reader().read_arm(loop.layout(arm)).q, dtype=float)
        t, R = model.fk(q0)
        tcp = np.asarray(tcp, dtype=float).reshape(3)
        c = np.asarray(t, dtype=float).reshape(3) + R @ tcp

        R_lock, _ = self.work_pose_lock_for(arm, tcp_name)

        if mode == "translate":
            try:
                step_mm = float(body.get("step_mm") if body.get("step_mm") is not None else 5.0)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"平移步长无效：{exc}") from exc
            if not (0.2 <= step_mm <= 50.0):
                raise ValueError("平移步长请在 0.2～50 mm")
            delta = axis_vec * (sign * step_mm / 1000.0)
            c_tgt = c + delta
            if R_lock is not None:
                R_tgt = np.asarray(R_lock, dtype=float).reshape(3, 3)
            else:
                R_tgt = R.copy()
            keep_lock = R_lock is not None
            free_axis = self.work_pose_free_axis() if keep_lock else None
            self._work_pose_motion = True
            try:
                q, miss_mm, ori_deg = solve_tcp_pose_ik(model, q0, tcp, c_tgt, R_tgt, free_axis=free_axis)
                if miss_mm > 3.0 or ori_deg > 3.0:
                    raise ValueError(
                        f"平移不到：位置还差 {miss_mm:.1f} mm，姿态还差 {ori_deg:.1f}°"
                    )
                loop.set_target(q, arm=arm)
            finally:
                self._work_pose_motion = False
            label = {"x": ("前", "后"), "y": ("左", "右"), "z": ("上", "下")}[axis]
            dir_name = label[0] if sign > 0 else label[1]
            out = self.tcp.status()
            out["ok"] = True
            out["mode"] = "translate"
            out["axis"] = axis
            out["sign"] = sign
            out["step_mm"] = step_mm
            out["dir"] = dir_name
            out["plan_miss_mm"] = float(miss_mm)
            out["plan_ori_deg"] = float(ori_deg)
            out["work_pose_locked"] = keep_lock
            out["arm"] = arm
            out["message"] = f"{side}臂 TCP {dir_name} {step_mm:g} mm（躯干 {axis.upper()}）"
            return out

        if mode == "rotate":
            try:
                step_deg = float(body.get("step_deg") if body.get("step_deg") is not None else 5.0)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"旋转步长无效：{exc}") from exc
            if not (0.2 <= step_deg <= 30.0):
                raise ValueError("旋转步长请在 0.2～30°")
            # 可平转姿态绕 z 转：绕重力方向转、锁不解（绕重力本来就不约束）；其余旋转会改姿态，解锁
            free_axis = self.work_pose_free_axis() if R_lock is not None else None
            yaw_keep = free_axis is not None and axis == "z"
            if R_lock is not None and not yaw_keep:
                self.unlock_work_pose("tcp_jog_rotate")
                free_axis = None
            R_delta = axis_angle_R(free_axis if yaw_keep else axis_vec, sign * step_deg)
            R_tgt = R_delta @ R
            c_tgt = c.copy()
            q, miss_mm, ori_deg = solve_tcp_pose_ik(model, q0, tcp, c_tgt, R_tgt)
            if miss_mm > 3.0 or ori_deg > 3.0:
                raise ValueError(
                    f"旋转不到：位置还差 {miss_mm:.1f} mm，姿态还差 {ori_deg:.1f}°"
                )
            loop.set_target(q, arm=arm)
            out = self.tcp.status()
            out["ok"] = True
            out["mode"] = "rotate"
            out["axis"] = axis
            out["sign"] = sign
            out["step_deg"] = step_deg
            out["plan_miss_mm"] = float(miss_mm)
            out["plan_ori_deg"] = float(ori_deg)
            out["work_pose_locked"] = yaw_keep
            out["arm"] = arm
            around = "重力（竖直）" if yaw_keep else f"躯干 {axis.upper()}"
            out["message"] = (
                f"{side}臂 TCP 绕{around} {'+' if sign > 0 else '−'}{step_deg:g}°（红点不动"
                + ("，可平转姿态保持锁定）" if yaw_keep else "）")
            )
            return out

        raise ValueError("mode 只能是 translate 或 rotate")

    def _active_tcp(self) -> tuple:
        result = self.tcp.result or {}
        tcp = result.get("tcp_m")
        if not self.tcp.arm or tcp is None:
            raise ValueError("先在 TCP 卡片里调用一个结果")
        return self.tcp.arm, self.tcp.active_name or self.tcp.tip_link, np.asarray(tcp, dtype=float)

    def _tcp_or_flange(self, arm: str) -> tuple:
        """点动 / 按住移动用：有生效 TCP 用它，没有就用法兰末端（名字空、偏置 0）。"""
        try:
            return self._tcp_for_arm(arm)
        except ValueError:
            return "", np.zeros(3)

    def _tcp_for_arm(self, arm: str) -> tuple:
        """该臂当前生效的 TCP（只读文件，不动 TCP 标定会话），返回 (tcp_name, tcp_m)。"""
        arm = "left" if arm == "left" else "right"
        doc = tcp_calib.load_active_doc(arm) or {}
        tcp = (doc.get("result") or {}).get("tcp_m")
        if str(doc.get("arm") or "") != arm or tcp is None:
            side = "左" if arm == "left" else "右"
            raise ValueError(f"先为{side}臂调用一套 TCP")
        return str(doc.get("name") or doc.get("tip_link") or ""), np.asarray(tcp, dtype=float)
