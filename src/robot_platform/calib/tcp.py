"""固定点 TCP：腕部转开时工作点不动，求工作点在腕坐标系里的位置。

命名结果写在实例的 calib/tcp/{名字}.json，可再调用。"""

from __future__ import annotations

import json
import re
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np

from robot_platform.core.robot_profile import active as active_profile

from robot_platform.core import instance as instances


def results_dir() -> Path:
    return instances.path("tcp_results")


def _active_path() -> Path:
    return results_dir() / "_active.json"
_NAME_RE = re.compile(r"^[\w\-\u4e00-\u9fff.]{1,48}$")
# 躯干 y=0 镜像：位置/固定点反射；腕系偏置 y 取反；关节同姿态集符号
_MIRROR_S = np.diag([1.0, -1.0, 1.0])


def _check_name(name: str) -> str:
    name = (name or "").strip()
    if not _NAME_RE.match(name):
        raise ValueError("名字只能用中英文、数字、_ - .，1～48 个字符")
    return name


def _result_path(name: str) -> Path:
    return results_dir() / f"{_check_name(name)}.json"


def _mirror_dst_name(src_name: str, dst_arm: str) -> str:
    suffix = "左" if dst_arm == "left" else "右"
    return _check_name(f"{src_name}_{suffix}")


def _mirror_vec3(v) -> List[float]:
    a = np.asarray(v, dtype=float).reshape(3)
    return (_MIRROR_S @ a).tolist()


def _mirror_R(R) -> List[List[float]]:
    Rm = _MIRROR_S @ np.asarray(R, dtype=float).reshape(3, 3) @ _MIRROR_S
    return Rm.tolist()


def _mirror_q(q) -> List[float]:
    qa = np.asarray(q, dtype=float).reshape(-1)
    sign = np.asarray(active_profile().mirror_q_sign, dtype=float)
    if sign.size == 0:
        raise ValueError(f"{active_profile().name} 没有配置 mirror_q_sign，不能镜像")
    if qa.size != sign.size:
        raise ValueError(f"镜像需要 {sign.size} 轴关节角样本")
    return (qa * sign).tolist()


def list_saved() -> List[Dict[str, Any]]:
    if not results_dir().is_dir():
        return []
    out = []
    for path in sorted(results_dir().glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True):
        if path.name.startswith("_"):
            continue
        try:
            doc = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        res = doc.get("result") or {}
        residual = res.get("residual_mm") or {}
        tcp_m = res.get("tcp_m")
        out.append({
            "name": doc.get("name") or path.stem,
            "arm": doc.get("arm") or "",
            "tip_link": doc.get("tip_link") or "",
            "n": doc.get("n") or len(doc.get("samples") or []),
            "residual_max_mm": residual.get("max"),
            "note": doc.get("note") or "",
            "saved_at": doc.get("saved_at") or "",
            "tcp_mm": None if tcp_m is None else [float(v) * 1000.0 for v in tcp_m],
            "source": doc.get("source") or ("mirror" if doc.get("mirrored_from") else "pivot"),
            "tool_model": doc.get("tool_model") or "",
        })
    return out


def _read_active_map() -> Dict[str, str]:
    """左右臂各自生效的 TCP 名。兼容旧格式 {"name": "..."}。"""
    out = {"left": "", "right": ""}
    if not _active_path().is_file():
        return out
    try:
        doc = json.loads(_active_path().read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return out
    if not isinstance(doc, dict):
        return out
    if "left" in doc or "right" in doc:
        out["left"] = str(doc.get("left") or "")
        out["right"] = str(doc.get("right") or "")
        return out
    # 旧版只有一个 name：按结果文件里的 arm 归位
    name = str(doc.get("name") or "")
    if not name:
        return out
    path = results_dir() / f"{name}.json"
    arm = ""
    if path.is_file():
        try:
            arm = str(json.loads(path.read_text(encoding="utf-8")).get("arm") or "")
        except (OSError, json.JSONDecodeError):
            arm = ""
    if arm in ("left", "right"):
        out[arm] = name
    else:
        out["right"] = name
    return out


def _write_active_map(active: Dict[str, str]) -> None:
    results_dir().mkdir(parents=True, exist_ok=True)
    left = str(active.get("left") or "")
    right = str(active.get("right") or "")
    if not left and not right:
        if _active_path().is_file():
            _active_path().unlink()
        return
    _active_path().write_text(
        json.dumps({"left": left, "right": right}, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )


def _set_active_for_arm(arm: str, name: str) -> None:
    arm = "left" if arm == "left" else "right"
    m = _read_active_map()
    m[arm] = str(name or "")
    _write_active_map(m)


def load_active_doc(arm: str) -> Optional[Dict[str, Any]]:
    """只读：该臂当前生效的 TCP 结果文件（不改 TCP 标定会话）。没有就返回 None。"""
    name = _read_active_map().get("left" if arm == "left" else "right") or ""
    if not name or not _result_path(name).is_file():
        return None
    try:
        return json.loads(_result_path(name).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None


def _clear_active_name(name: str) -> None:
    m = _read_active_map()
    changed = False
    for arm in ("left", "right"):
        if m.get(arm) == name:
            m[arm] = ""
            changed = True
    if changed:
        _write_active_map(m)


def solve_pivot(samples: List[Dict[str, Any]]) -> Dict[str, Any]:
    """每个样本带腕在躯干下的 R、t。返回工作点（腕系）和固定点（躯干系）。"""
    n = len(samples)
    if n < 3:
        raise ValueError("至少记 3 个姿态，而且每次要把腕转开")
    A = np.zeros((3 * n, 6))
    b = np.zeros(3 * n)
    rots = []
    for i, sample in enumerate(samples):
        R = np.asarray(sample["R"], dtype=float).reshape(3, 3)
        t = np.asarray(sample["t_m"], dtype=float).reshape(3)
        rots.append(R)
        A[3 * i : 3 * i + 3, 0:3] = R
        A[3 * i : 3 * i + 3, 3:6] = -np.eye(3)
        b[3 * i : 3 * i + 3] = -t
    sol, _, _, svals = np.linalg.lstsq(A, b, rcond=None)
    tcp = sol[:3]
    fixed = sol[3:]
    err_mm = []
    for sample in samples:
        R = np.asarray(sample["R"], dtype=float).reshape(3, 3)
        t = np.asarray(sample["t_m"], dtype=float).reshape(3)
        err_mm.append(float(np.linalg.norm(R @ tcp + t - fixed) * 1000.0))
    err = np.asarray(err_mm)
    spread = 0.0
    for i in range(n):
        for j in range(i + 1, n):
            R = rots[i] @ rots[j].T
            c = float(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
            spread = max(spread, float(np.degrees(np.arccos(c))))
    warning = ""
    if spread < 25.0:
        warning = f"腕部最大只转开 {spread:.0f}°，沿转轴方向的工作点会不准。"
    if float(svals[-1]) < 1e-3:
        warning = (warning + " " if warning else "") + "这组姿态解不出完整的工作点，再换几个方向。"
    return {
        "tcp_m": tcp.tolist(),
        "tcp_mm": (tcp * 1000.0).tolist(),
        "fixed_point_m": fixed.tolist(),
        "fixed_mm": (fixed * 1000.0).tolist(),
        "residual_mm": {"mean": float(err.mean()), "max": float(err.max()), "each": err_mm},
        "wrist_spread_deg": spread,
        "warning": warning,
    }


def _manual_result(tcp_m) -> Dict[str, Any]:
    """手动新建 / 修正的 TCP：只有偏置，没有标定固定点与残差。"""
    tcp = [float(v) for v in tcp_m]
    return {
        "tcp_m": tcp,
        "tcp_mm": [v * 1000.0 for v in tcp],
        "fixed_point_m": None,
        "fixed_mm": None,
        "residual_mm": None,
        "wrist_spread_deg": None,
        "warning": "",
        "manual": True,
    }


class TcpSession:
    def __init__(self) -> None:
        self.arm = ""
        self.tip_link = ""
        self.samples: List[Dict[str, Any]] = []
        self.result: Optional[Dict[str, Any]] = None
        self.active_name = ""
        self.note = ""

    def status(self) -> Dict[str, Any]:
        active = _read_active_map()
        return {
            "ok": True,
            "arm": self.arm,
            "tip_link": self.tip_link,
            "n": len(self.samples),
            "result": self.result,
            "active_name": self.active_name,
            "active_left": active.get("left") or "",
            "active_right": active.get("right") or "",
            "note": self.note,
            "saved": list_saved(),
        }

    def restore_active(self, arm: Optional[str] = None) -> None:
        """恢复某臂生效的 TCP；未指定臂时优先右、再左。"""
        active = _read_active_map()
        if arm in ("left", "right"):
            name = active.get(arm) or ""
        else:
            name = active.get("right") or active.get("left") or ""
        if not name or not _result_path(name).is_file():
            return
        self._apply_doc(json.loads(_result_path(name).read_text(encoding="utf-8")))

    def restore_for_arm(self, arm: str) -> None:
        self.restore_active(arm)

    def save(self, name: str, note: str = "") -> Dict[str, Any]:
        if self.result is None:
            raise ValueError("先计算，再命名保存")
        if self.arm not in ("left", "right"):
            raise ValueError("先记录某一侧手臂的姿态")
        name = _check_name(name)
        results_dir().mkdir(parents=True, exist_ok=True)
        doc = {
            "name": name,
            "saved_at": datetime.now().isoformat(timespec="seconds"),
            "arm": self.arm,
            "tip_link": self.tip_link,
            "base_link": "torso_link",
            "note": (note or "").strip(),
            "n": len(self.samples),
            "samples": self.samples,
            "result": self.result,
        }
        _result_path(name).write_text(json.dumps(doc, indent=2, ensure_ascii=False), encoding="utf-8")
        self.active_name = name
        self.note = doc["note"]
        _set_active_for_arm(self.arm, name)
        return self.status()

    def load(self, name: str) -> Dict[str, Any]:
        path = _result_path(name)
        if not path.is_file():
            raise FileNotFoundError(f"没有 TCP 结果 {name}")
        self._apply_doc(json.loads(path.read_text(encoding="utf-8")))
        if self.arm not in ("left", "right"):
            raise ValueError(f"「{name}」没有左右臂标记，不能调用")
        _set_active_for_arm(self.arm, self.active_name)
        return self.status()

    def clear_active(self, arm: str) -> Dict[str, Any]:
        """这只手不用 TCP（末端为空）：清掉它的生效项，结果文件不删。"""
        if arm not in ("left", "right"):
            raise ValueError("先选左臂或右臂")
        _set_active_for_arm(arm, "")
        if self.arm == arm:
            self.samples.clear()
            self.arm = ""
            self.tip_link = ""
            self.result = None
            self.active_name = ""
            self.note = ""
            self.restore_active()
        return self.status()

    def delete(self, name: str) -> Dict[str, Any]:
        path = _result_path(name)
        if not path.is_file():
            raise FileNotFoundError(f"没有 TCP 结果 {name}")
        path.unlink()
        _clear_active_name(name)
        if self.active_name == name:
            self.samples.clear()
            self.arm = ""
            self.tip_link = ""
            self.result = None
            self.active_name = ""
            self.note = ""
        return self.status()

    def mirror(self, name: str, force: bool = False) -> Dict[str, Any]:
        """关于躯干 y=0 镜像到另一只手，生成新名「原名_左/右」。不改当前应用。"""
        src_name = _check_name(name)
        path = _result_path(src_name)
        if not path.is_file():
            raise FileNotFoundError(f"没有 TCP 结果 {src_name}")
        doc = json.loads(path.read_text(encoding="utf-8"))
        src_arm = str(doc.get("arm") or "")
        if src_arm not in ("left", "right"):
            raise ValueError(f"「{src_name}」没有左右臂标记，不能镜像")
        if not doc.get("result") or doc["result"].get("tcp_m") is None:
            raise ValueError(f"「{src_name}」没有可用的 TCP 结果")
        dst_arm = "left" if src_arm == "right" else "right"
        dst_name = _mirror_dst_name(src_name, dst_arm)
        dst_path = _result_path(dst_name)
        if dst_path.is_file() and not force:
            raise FileExistsError(f"TCP「{dst_name}」已存在")
        tip = f"{dst_arm}_wrist_yaw_link"
        samples_out: List[Dict[str, Any]] = []
        for sample in doc.get("samples") or []:
            samples_out.append({
                "q_rad": _mirror_q(sample.get("q_rad")),
                "R": _mirror_R(sample.get("R")),
                "t_m": _mirror_vec3(sample.get("t_m")),
            })
        res = dict(doc["result"])
        res["tcp_m"] = _mirror_vec3(res.get("tcp_m"))
        res["tcp_mm"] = [float(v) * 1000.0 for v in res["tcp_m"]]
        if res.get("fixed_point_m") is not None:
            res["fixed_point_m"] = _mirror_vec3(res.get("fixed_point_m"))
            res["fixed_mm"] = [float(v) * 1000.0 for v in res["fixed_point_m"]]
        src_side = "左" if src_arm == "left" else "右"
        dst_side = "左" if dst_arm == "left" else "右"
        note_src = str(doc.get("note") or "").strip()
        note = f"由{src_side}臂「{src_name}」关于 y=0 镜像。"
        if note_src:
            note = f"{note} 原备注：{note_src}"
        out_doc = {
            "name": dst_name,
            "saved_at": datetime.now().isoformat(timespec="seconds"),
            "arm": dst_arm,
            "tip_link": tip,
            "base_link": "torso_link",
            "note": note[:80],
            "n": len(samples_out),
            "samples": samples_out,
            "result": res,
            "mirrored_from": {"name": src_name, "arm": src_arm},
        }
        results_dir().mkdir(parents=True, exist_ok=True)
        dst_path.write_text(json.dumps(out_doc, indent=2, ensure_ascii=False), encoding="utf-8")
        status = self.status()
        status["mirrored_name"] = dst_name
        status["mirrored_arm"] = dst_arm
        status["message"] = f"已镜像为「{dst_name}」（{dst_side}臂）"
        return status

    def new_flange(self, name: str, arm: str, tip_link: str, note: str = "", force: bool = False) -> Dict[str, Any]:
        """以腕末端中心（腕坐标系原点，偏置 0）新建一个 TCP，作为手动修正的起点。不改当前应用。"""
        name = _check_name(name)
        if arm not in ("left", "right"):
            raise ValueError("先选左臂或右臂")
        path = _result_path(name)
        if path.is_file() and not force:
            raise FileExistsError(f"TCP「{name}」已存在")
        now = datetime.now().isoformat(timespec="seconds")
        doc = {
            "name": name,
            "saved_at": now,
            "arm": arm,
            "tip_link": tip_link,
            "base_link": "torso_link",
            "note": (note or "").strip()[:80] or "腕末端中心（偏置 0），待修正",
            "n": 0,
            "samples": [],
            "result": _manual_result([0.0, 0.0, 0.0]),
            "source": "flange",
            "edits": [],
        }
        results_dir().mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(doc, indent=2, ensure_ascii=False), encoding="utf-8")
        if self.active_name == name:
            self._apply_doc(doc)
        side = "左" if arm == "left" else "右"
        status = self.status()
        status["message"] = f"已新建「{name}」：{side}臂腕末端中心，偏置 [0, 0, 0] mm"
        status["saved_name"] = name
        return status

    def new_point(self, name: str, arm: str, tip_link: str, tcp_mm, tool_model: str = "",
                  pick: Optional[Dict[str, Any]] = None, note: str = "", force: bool = False) -> Dict[str, Any]:
        """标称 TCP：在末端模型（STL）上选出的点，腕坐标系毫米。不改当前应用；覆盖的是已应用的就重新加载。"""
        name = _check_name(name)
        if arm not in ("left", "right"):
            raise ValueError("先选左臂或右臂")
        try:
            mm = np.asarray(tcp_mm, dtype=float).reshape(3)
        except (TypeError, ValueError):
            raise ValueError("TCP 点需要 3 个数（毫米）")
        if not np.all(np.isfinite(mm)) or float(np.max(np.abs(mm))) > 500.0:
            raise ValueError("TCP 点每轴须是有限数，且不超过 ±500 mm")
        path = _result_path(name)
        if path.is_file() and not force:
            raise FileExistsError(f"TCP「{name}」已存在")
        side = "左" if arm == "left" else "右"
        doc = {
            "name": name,
            "saved_at": datetime.now().isoformat(timespec="seconds"),
            "arm": arm,
            "tip_link": tip_link,
            "base_link": "torso_link",
            "note": (note or "").strip()[:80] or (f"在末端模型「{tool_model}」上选点（标称）" if tool_model else "手工录入"),
            "n": 0,
            "samples": [],
            "result": _manual_result((mm / 1000.0).tolist()),
            "source": "stl",
            "tool_model": str(tool_model or ""),
            "pick": pick or {},
            "edits": [],
        }
        results_dir().mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(doc, indent=2, ensure_ascii=False), encoding="utf-8")
        active = _read_active_map()
        if self.active_name == name or active.get(arm) == name:
            self._apply_doc(doc)
        status = self.status()
        status["message"] = (f"已保存「{name}」：{side}臂标称 TCP [{', '.join(f'{v:.1f}' for v in mm)}] mm"
                             "（还没应用，到「管理」里勾选应用）")
        status["saved_name"] = name
        return status

    def save_edit(self, src: str, tcp_mm, mode: str, name: str = "", note: Optional[str] = None,
                  force: bool = False) -> Dict[str, Any]:
        """保存修正后的偏置（腕坐标系，毫米）。mode=overwrite 覆盖原名；saveas 另存为 name。

        偏置一改，原标定的固定点与残差就不再对应它，一并清掉；修正历史记在 edits 里。
        覆盖的若是某臂当前应用的 TCP，立即重新加载（红点跟着变）。
        """
        src = _check_name(src)
        path = _result_path(src)
        if not path.is_file():
            raise FileNotFoundError(f"没有 TCP 结果 {src}")
        try:
            new_mm = np.asarray(tcp_mm, dtype=float).reshape(3)
        except (TypeError, ValueError):
            raise ValueError("偏置需要 3 个数（毫米）")
        if not np.all(np.isfinite(new_mm)) or float(np.max(np.abs(new_mm))) > 500.0:
            raise ValueError("偏置每轴须是有限数，且不超过 ±500 mm")
        doc = json.loads(path.read_text(encoding="utf-8"))
        old_m = (doc.get("result") or {}).get("tcp_m") or [0.0, 0.0, 0.0]
        old_mm = np.asarray(old_m, dtype=float) * 1000.0
        if mode == "overwrite":
            dst = src
        elif mode == "saveas":
            dst = _check_name(name)
            if dst == src:
                raise ValueError("另存需要一个新名字；要改原名请用覆盖保存")
            if _result_path(dst).is_file() and not force:
                raise FileExistsError(f"TCP「{dst}」已存在")
        else:
            raise ValueError("mode 只能是 overwrite 或 saveas")
        now = datetime.now().isoformat(timespec="seconds")
        edits = list(doc.get("edits") or [])
        edits.append({
            "at": now,
            "from_mm": [round(float(v), 3) for v in old_mm],
            "to_mm": [round(float(v), 3) for v in new_mm],
            "delta_mm": [round(float(v), 3) for v in new_mm - old_mm],
        })
        out = dict(doc)
        out["name"] = dst
        out["saved_at"] = now
        out["result"] = _manual_result((new_mm / 1000.0).tolist())
        out["edits"] = edits[-50:]
        out["source"] = doc.get("source") if doc.get("source") in ("flange", "stl") else "edited"
        if mode == "saveas":
            out["edited_from"] = src
            out.pop("mirrored_from", None)
        if note is not None:
            out["note"] = str(note).strip()[:80]
        results_dir().mkdir(parents=True, exist_ok=True)
        _result_path(dst).write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")
        active = _read_active_map()
        if self.active_name == dst or active.get(str(out.get("arm"))) == dst:
            self._apply_doc(out)
        d = new_mm - old_mm
        verb = "已覆盖" if mode == "overwrite" else "已另存为"
        status = self.status()
        status["message"] = (f"{verb}「{dst}」：偏置 [{', '.join(f'{v:.1f}' for v in new_mm)}] mm"
                             f"（变化 [{', '.join(f'{v:+.1f}' for v in d)}]）")
        status["saved_name"] = dst
        return status

    def _apply_doc(self, doc: Dict[str, Any]) -> None:
        self.arm = str(doc.get("arm") or "")
        self.tip_link = str(doc.get("tip_link") or "")
        self.samples = list(doc.get("samples") or [])
        self.result = doc.get("result")
        self.active_name = str(doc.get("name") or "")
        self.note = str(doc.get("note") or "")

    def record(self, arm: str, tip_link: str, q, R, t) -> Dict[str, Any]:
        q = np.asarray(q, dtype=float).reshape(-1)
        if self.arm and arm != self.arm:
            side = "左" if self.arm == "left" else "右"
            raise ValueError(f"这组是{side}臂的，先清空再记另一只")
        for sample in self.samples:
            if float(np.max(np.abs(np.asarray(sample["q_rad"]) - q))) < 0.02:
                raise ValueError("这个姿态和已记的太近，先把腕转开")
        self.arm = arm
        self.tip_link = tip_link
        self.result = None
        self.active_name = ""
        self.samples.append({
            "q_rad": q.tolist(),
            "R": np.asarray(R, dtype=float).reshape(3, 3).tolist(),
            "t_m": np.asarray(t, dtype=float).reshape(3).tolist(),
        })
        return self.status()

    def undo(self) -> Dict[str, Any]:
        if self.samples:
            self.samples.pop()
        self.result = None
        self.active_name = ""
        if not self.samples:
            self.arm = ""
            self.tip_link = ""
        return self.status()

    def clear(self) -> Dict[str, Any]:
        # 只清空当前标定会话，不改左右各自已生效的命名结果
        self.samples.clear()
        self.arm = ""
        self.tip_link = ""
        self.result = None
        self.active_name = ""
        self.note = ""
        return self.status()

    def solve(self) -> Dict[str, Any]:
        self.result = solve_pivot(self.samples)
        self.active_name = ""
        return self.status()
