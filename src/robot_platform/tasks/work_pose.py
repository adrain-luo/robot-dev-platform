"""工作姿态：与 TCP 绑定的腕部方向（躯干系 R），可锁定供碰点/棋盘使用。"""

from __future__ import annotations

import json
import re
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np

from robot_platform.core import instance as instances


def poses_dir() -> Path:
    return instances.path("work_poses")


def ik_mode_path() -> Path:
    return instances.path("pose_ik_mode")
# single=旧：当前角一枪局部 IK；robust=新：多初值全姿态 IK；luo=罗-IK：SLSQP 紧约束 + 代价挑解（需 scipy）
IK_MODES = ("single", "robust", "luo")
IK_LABELS = {"single": "单次局部", "robust": "多初值", "luo": "罗-IK"}
# 姿态里不约束的转动：""=三轴全锁；"gravity_z"=可平转，绕重力方向（竖直）转不限
FREE_MODES = ("", "gravity_z")
FREE_LABELS = {"": "全锁", "gravity_z": "可平转（绕重力 z）"}


def check_free(free) -> str:
    free = str(free or "").strip()
    if free not in FREE_MODES:
        raise ValueError(f"不认识的姿态自由度 {free!r}，只能是 {FREE_MODES}")
    return free
_NAME_RE = re.compile(r"^[\w\-\u4e00-\u9fff.]{1,48}$")
_TCP_DIR_RE = re.compile(r"^[\w\-\u4e00-\u9fff.]{1,48}$")


def _read_ik_mode() -> str:
    try:
        if ik_mode_path().is_file():
            mode = str(json.loads(ik_mode_path().read_text(encoding="utf-8")).get("mode") or "")
            if mode in IK_MODES:
                return mode
    except (OSError, json.JSONDecodeError, TypeError):
        pass
    return "robust"


def _write_ik_mode(mode: str) -> None:
    ik_mode_path().parent.mkdir(parents=True, exist_ok=True)
    ik_mode_path().write_text(
        json.dumps({"mode": mode}, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )


def _check_name(name: str) -> str:
    name = (name or "").strip()
    if not _NAME_RE.match(name):
        raise ValueError("名字只能用中英文、数字、_ - .，1～48 个字符")
    return name


def _check_tcp_dir(tcp_name: str) -> str:
    tcp_name = (tcp_name or "").strip()
    if not _TCP_DIR_RE.match(tcp_name):
        raise ValueError("TCP 名无效，无法作为工作姿态目录")
    return tcp_name


def _dir(tcp_name: str) -> Path:
    return poses_dir() / _check_tcp_dir(tcp_name)


def _path(tcp_name: str, name: str) -> Path:
    return _dir(tcp_name) / f"{_check_name(name)}.json"


def list_for_tcp(tcp_name: str) -> List[Dict[str, Any]]:
    if not tcp_name:
        return []
    d = _dir(tcp_name)
    if not d.is_dir():
        return []
    out = []
    for path in sorted(d.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True):
        if path.name.startswith("_"):
            continue
        try:
            doc = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        out.append({
            "name": doc.get("name") or path.stem,
            "tcp_name": doc.get("tcp_name") or tcp_name,
            "arm": doc.get("arm") or "",
            "note": doc.get("note") or "",
            "free": doc.get("free") or "",
            "saved_at": doc.get("saved_at") or "",
        })
    return out


def list_all() -> List[Dict[str, Any]]:
    if not poses_dir().is_dir():
        return []
    out: List[Dict[str, Any]] = []
    for d in sorted(poses_dir().iterdir()):
        if not d.is_dir():
            continue
        out.extend(list_for_tcp(d.name))
    return out


def delete_all_for_tcp(tcp_name: str) -> int:
    """删除某 TCP 目录下全部工作姿态，返回删除的文件数。"""
    if not tcp_name:
        return 0
    try:
        d = _dir(tcp_name)
    except ValueError:
        return 0
    if not d.is_dir():
        return 0
    n = 0
    for path in list(d.glob("*.json")):
        try:
            path.unlink()
            n += 1
        except OSError:
            continue
    try:
        d.rmdir()
    except OSError:
        pass
    return n


class WorkPoseSession:
    def __init__(self) -> None:
        self.locked = False
        self.active_name = ""
        self.tcp_name = ""
        self.arm = ""
        self.R_lock: Optional[np.ndarray] = None
        self.q_seed: Optional[np.ndarray] = None  # 记下/调用时的关节角，供多初值 IK
        self.q_saved: Optional[np.ndarray] = None  # 姿态文件里记录时的关节角（逆解撞自身时换它当参照）
        self.note = ""
        self.free = ""  # 见 FREE_MODES
        self.ik_mode = _read_ik_mode()

    def set_ik_mode(self, mode: str) -> Dict[str, Any]:
        mode = str(mode or "").strip()
        if mode not in IK_MODES:
            raise ValueError("姿态 IK 只能是 single（单次局部）、robust（多初值）或 luo（罗-IK）")
        if mode == "luo":
            from robot_platform.tasks.luo_ik import scipy_available

            if not scipy_available():
                raise ValueError("罗-IK 需要 scipy，这台机器上没有；先装 scipy 或继续用多初值")
        self.ik_mode = mode
        _write_ik_mode(mode)
        return self.status()

    def status(self, tcp_name: str = "") -> Dict[str, Any]:
        tcp = tcp_name or self.tcp_name
        return {
            "ok": True,
            "locked": bool(self.locked),
            # 仅锁定时有名字；未锁定固定为「无」语义（空字符串）
            "active_name": self.active_name if self.locked else "",
            "tcp_name": self.tcp_name if self.locked else "",
            "arm": self.arm if self.locked else "",
            "note": self.note if self.locked else "",
            "free": self.free if self.locked else "",
            "R": self.R_lock.tolist() if (self.locked and self.R_lock is not None) else None,
            "ik_mode": self.ik_mode,
            "saved": list_for_tcp(tcp) if tcp else [],
            "saved_all": list_all(),
        }

    def unlock(self) -> Dict[str, Any]:
        self.locked = False
        self.active_name = ""
        self.tcp_name = ""
        self.arm = ""
        self.R_lock = None
        self.q_seed = None
        self.q_saved = None
        self.note = ""
        self.free = ""
        return self.status()

    def unlock_if_tcp_mismatch(self, tcp_name: str) -> bool:
        """当前锁定姿态不属于该 TCP 时解锁。返回是否发生了解锁。"""
        if not self.locked:
            return False
        if (tcp_name or "") != (self.tcp_name or ""):
            self.unlock()
            return True
        return False

    def save(
        self,
        name: str,
        tcp_name: str,
        arm: str,
        R,
        q=None,
        note: str = "",
        free: str = "",
    ) -> Dict[str, Any]:
        name = _check_name(name)
        free = check_free(free)
        tcp_name = _check_tcp_dir(tcp_name)
        arm = "left" if arm == "left" else "right"
        Rm = np.asarray(R, dtype=float).reshape(3, 3)
        if not np.all(np.isfinite(Rm)):
            raise ValueError("姿态旋转不是有限数")
        # 轻微正交化
        u, _, vt = np.linalg.svd(Rm)
        Rm = u @ vt
        if np.linalg.det(Rm) < 0:
            u[:, -1] *= -1
            Rm = u @ vt
        d = _dir(tcp_name)
        d.mkdir(parents=True, exist_ok=True)
        doc: Dict[str, Any] = {
            "name": name,
            "saved_at": datetime.now().isoformat(timespec="seconds"),
            "tcp_name": tcp_name,
            "arm": arm,
            "base_link": "torso_link",
            "tip_link": f"{arm}_wrist_yaw_link",
            "R": Rm.tolist(),
            "note": (note or "").strip(),
        }
        if free:
            doc["free"] = free
        if q is not None:
            qa = np.asarray(q, dtype=float).reshape(-1)
            if np.all(np.isfinite(qa)):
                doc["q_rad"] = qa.tolist()
        _path(tcp_name, name).write_text(json.dumps(doc, indent=2, ensure_ascii=False), encoding="utf-8")
        return self.status(tcp_name)

    def load_doc(self, tcp_name: str, name: str) -> Dict[str, Any]:
        path = _path(tcp_name, name)
        if not path.is_file():
            raise FileNotFoundError(f"没有工作姿态 {tcp_name}/{name}")
        return json.loads(path.read_text(encoding="utf-8"))

    def delete(self, tcp_name: str, name: str) -> Dict[str, Any]:
        path = _path(tcp_name, name)
        if not path.is_file():
            raise FileNotFoundError(f"没有工作姿态 {tcp_name}/{name}")
        path.unlink()
        if self.locked and self.active_name == name and self.tcp_name == tcp_name:
            self.unlock()
        return self.status(tcp_name)

    def apply_lock(self, doc: Dict[str, Any], q_now=None) -> None:
        Rm = np.asarray(doc["R"], dtype=float).reshape(3, 3)
        if not np.all(np.isfinite(Rm)):
            raise ValueError("姿态文件里的 R 无效")
        self.locked = True
        self.active_name = str(doc.get("name") or "")
        self.tcp_name = str(doc.get("tcp_name") or "")
        self.arm = str(doc.get("arm") or "")
        self.R_lock = Rm
        self.note = str(doc.get("note") or "")
        self.free = check_free(doc.get("free"))
        self.q_seed = None
        self.q_saved = None
        if doc.get("q_rad") is not None:
            qs = np.asarray(doc["q_rad"], dtype=float).reshape(-1)
            if np.all(np.isfinite(qs)):
                self.q_saved = qs
        for cand in (q_now, doc.get("q_rad")):
            if cand is None:
                continue
            qa = np.asarray(cand, dtype=float).reshape(-1)
            if np.all(np.isfinite(qa)):
                self.q_seed = qa
                break
