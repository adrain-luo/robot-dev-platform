"""末端模型：导入的末端 STL 和它在腕末端法兰（*_wrist_yaw_link 系）上的安装位置。

存在实例的 calib/tool_models/{名字}.stl + {名字}.json。一个末端可以对应多个 TCP（TCP 记录里的 tool_model 指向它）。

安装位置：STL 里的点 p（按 unit 换成米）→ 腕坐标系 R·p + t，
t = xyz_mm / 1000，R = Rz(yaw)·Ry(pitch)·Rx(roll)（绕腕系固定轴依次转 roll、pitch、yaw，单位度）。
只用于三维显示和在模型上选 TCP 点；TCP 点本身按腕坐标系存，和这里的安装位置无关。
"""

from __future__ import annotations

import base64
import json
import re
import struct
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np

from robot_platform.core import instance as instances

UNITS = {"mm": 0.001, "cm": 0.01, "m": 1.0}
MAX_BYTES = 30 * 1024 * 1024
_NAME_RE = re.compile(r"^[\w\-一-鿿.]{1,48}$")


def models_dir() -> Path:
    return instances.path("tool_models")


def _check_name(name: str) -> str:
    name = (name or "").strip()
    if not _NAME_RE.match(name):
        raise ValueError("名字只能用中英文、数字、_ - .，1～48 个字符")
    return name


def _meta_path(name: str) -> Path:
    return models_dir() / f"{_check_name(name)}.json"


def stl_path(name: str) -> Path:
    return models_dir() / f"{_check_name(name)}.stl"


def _check_mount(mount: Optional[Dict[str, Any]]) -> Dict[str, List[float]]:
    mount = mount or {}
    try:
        xyz = np.asarray(mount.get("xyz_mm") or [0, 0, 0], dtype=float).reshape(3)
        rpy = np.asarray(mount.get("rpy_deg") or [0, 0, 0], dtype=float).reshape(3)
    except (TypeError, ValueError):
        raise ValueError("安装位置要 3 个平移（mm）和 3 个转角（°）")
    if not (np.all(np.isfinite(xyz)) and np.all(np.isfinite(rpy))):
        raise ValueError("安装位置含非有限数")
    if float(np.max(np.abs(xyz))) > 500.0:
        raise ValueError("安装平移每轴不超过 ±500 mm")
    out = {"xyz_mm": [round(float(v), 3) for v in xyz], "rpy_deg": [round(float(v), 3) for v in rpy]}
    # 页面上的直观参数（朝外轴 + 绕腕 X 转 + 绕腕 Y、Z 微倾），rpy_deg 是由它们算出来的；原样存着，下次打开照填
    axis = mount.get("axis")
    if axis is not None:
        if axis not in ("+X", "-X", "+Y", "-Y", "+Z", "-Z"):
            raise ValueError("朝外轴只能是 ±X、±Y、±Z")
        try:
            spin = float(mount.get("spin_deg") or 0.0)
            tilt = [float(v) for v in (mount.get("tilt_deg") or [0, 0])][:2]
        except (TypeError, ValueError):
            raise ValueError("绕轴转角要是数")
        out.update(axis=axis, spin_deg=round(spin, 3), tilt_deg=[round(v, 3) for v in tilt])
    return out


def stl_info(data: bytes) -> Dict[str, Any]:
    """粗查 STL：二进制按头里的三角形数核对长度；否则要像 ASCII（solid … facet）。返回 {format, triangles}。"""
    if len(data) < 15:
        raise ValueError("文件太小，不是 STL")
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n == len(data) and n > 0:
            return {"format": "binary", "triangles": int(n)}
    head = data[:1024].decode("ascii", errors="ignore").lstrip().lower()
    if head.startswith("solid") and b"facet" in data[:200000]:
        return {"format": "ascii", "triangles": int(data.count(b"facet normal") or data.count(b"facet"))}
    raise ValueError("不是有效的 STL（二进制长度对不上，也不像 ASCII STL）")


def _read_meta(path: Path) -> Optional[Dict[str, Any]]:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None


def list_models() -> List[Dict[str, Any]]:
    d = models_dir()
    if not d.is_dir():
        return []
    out = []
    for path in sorted(d.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True):
        doc = _read_meta(path)
        if not doc or not (d / f"{path.stem}.stl").is_file():
            continue
        out.append(doc)
    return out


def load(name: str) -> Dict[str, Any]:
    path = _meta_path(name)
    doc = _read_meta(path) if path.is_file() else None
    if doc is None or not stl_path(name).is_file():
        raise FileNotFoundError(f"没有末端模型「{name}」")
    return doc


def save(name: str, arm: str, unit: str, data_b64: str, mount: Optional[Dict[str, Any]] = None,
         note: str = "", filename: str = "", force: bool = False) -> Dict[str, Any]:
    name = _check_name(name)
    if arm not in ("left", "right"):
        raise ValueError("先选左手或右手")
    if unit not in UNITS:
        raise ValueError("单位只能是 mm、cm 或 m")
    if _meta_path(name).is_file() and not force:
        raise FileExistsError(f"末端模型「{name}」已存在")
    try:
        data = base64.b64decode(data_b64 or "", validate=True)
    except (ValueError, TypeError):
        raise ValueError("文件内容不是有效的 base64")
    if len(data) > MAX_BYTES:
        raise ValueError(f"文件太大（{len(data) / 1e6:.1f} MB），上限 {MAX_BYTES // (1024 * 1024)} MB")
    extra: Dict[str, Any] = {}
    if data[:2] == b"PK":  # URDF 包：拼成一个 STL，单位按 URDF 规定是米
        pkg = urdf_package_to_stl(data)
        data = pkg.pop("stl")
        unit = "m"
        extra = {"source": "urdf", **pkg}
    info = stl_info(data)
    doc = {
        **extra,
        "name": name,
        "arm": arm,
        "unit": unit,
        "mount": _check_mount(mount),
        "note": (note or "").strip()[:80],
        "filename": Path(filename or "").name[:120],
        "bytes": len(data),
        **info,
        "saved_at": datetime.now().isoformat(timespec="seconds"),
    }
    models_dir().mkdir(parents=True, exist_ok=True)
    stl_path(name).write_bytes(data)
    _meta_path(name).write_text(json.dumps(doc, indent=2, ensure_ascii=False), encoding="utf-8")
    return doc


def update(name: str, unit: Optional[str] = None, mount: Optional[Dict[str, Any]] = None,
           arm: Optional[str] = None, note: Optional[str] = None) -> Dict[str, Any]:
    doc = load(name)
    if unit is not None:
        if unit not in UNITS:
            raise ValueError("单位只能是 mm、cm 或 m")
        doc["unit"] = unit
    if mount is not None:
        doc["mount"] = _check_mount(mount)
    if arm is not None:
        if arm not in ("left", "right"):
            raise ValueError("先选左手或右手")
        doc["arm"] = arm
    if note is not None:
        doc["note"] = str(note).strip()[:80]
    doc["saved_at"] = datetime.now().isoformat(timespec="seconds")
    _meta_path(name).write_text(json.dumps(doc, indent=2, ensure_ascii=False), encoding="utf-8")
    return doc


def _parse_stl(data: bytes) -> np.ndarray:
    """STL → (n, 3, 3) 三角形顶点（文件原单位）。"""
    info = stl_info(data)
    if info["format"] == "binary":
        n = info["triangles"]
        rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
        return rec["v"].astype(float).reshape(n, 3, 3)
    vals = re.findall(rb"vertex\s+(\S+)\s+(\S+)\s+(\S+)", data)
    v = np.asarray([[float(a), float(b), float(c)] for a, b, c in vals], dtype=float)
    return v[: len(v) // 3 * 3].reshape(-1, 3, 3)


def _write_stl(tris: np.ndarray, title: str = "tool") -> bytes:
    tris = np.asarray(tris, dtype=np.float32).reshape(-1, 3, 3)
    nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ln = np.linalg.norm(nrm, axis=1, keepdims=True)
    nrm = np.where(ln > 0, nrm / np.maximum(ln, 1e-30), 0).astype(np.float32)
    rec = np.zeros(len(tris), dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    rec["n"] = nrm
    rec["v"] = tris.reshape(-1, 9)
    head = title.encode("ascii", errors="ignore")[:80].ljust(80, b" ")
    return head + struct.pack("<I", len(tris)) + rec.tobytes()


def _rpy_R(rpy) -> np.ndarray:
    r, p, y = (float(v) for v in rpy)
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def _origin_T(el) -> np.ndarray:
    T = np.eye(4)
    o = el.find("origin") if el is not None else None
    if o is not None:
        T[:3, 3] = [float(v) for v in (o.get("xyz") or "0 0 0").split()]
        T[:3, :3] = _rpy_R((o.get("rpy") or "0 0 0").split())
    return T


def urdf_package_to_stl(zip_bytes: bytes) -> Dict[str, Any]:
    """末端的 URDF 包（zip：urdf + meshes）→ 合成一个 STL（米，根连杆系）+ 质量 / 质心。

    只支持固定连接（末端本身不动）；各连杆的 visual 网格按连杆位姿和 visual origin、scale 摆好再拼起来。
    """
    import io
    import zipfile
    import xml.etree.ElementTree as ET

    try:
        zf = zipfile.ZipFile(io.BytesIO(zip_bytes))
    except zipfile.BadZipFile:
        raise ValueError("不是有效的 zip")
    names = [n for n in zf.namelist() if not n.endswith("/")]
    urdfs = [n for n in names if n.lower().endswith(".urdf")]
    if not urdfs:
        raise ValueError("zip 里没有 .urdf 文件")
    try:
        root_el = ET.fromstring(zf.read(urdfs[0]))
    except ET.ParseError as exc:
        raise ValueError(f"URDF 解析失败：{exc}")
    links = {l.get("name"): l for l in root_el.findall("link")}
    parent_of: Dict[str, tuple] = {}
    for j in root_el.findall("joint"):
        if (j.get("type") or "fixed") != "fixed":
            raise ValueError(f"末端 URDF 里有活动关节「{j.get('name')}」，只支持固定连接的末端")
        child = j.find("child").get("link")
        parent_of[child] = (j.find("parent").get("link"), _origin_T(j))
    roots = [n for n in links if n not in parent_of]
    if len(roots) != 1:
        raise ValueError("URDF 要有且只有一个根连杆")

    def link_T(name: str) -> np.ndarray:
        T = np.eye(4)
        while name in parent_of:
            parent, Tj = parent_of[name]
            T = Tj @ T
            name = parent
        return T

    def find_mesh(fn: str) -> bytes:
        rel = fn.split("://", 1)[-1]  # package://pkg/meshes/x.STL → pkg/meshes/x.STL
        parts = rel.split("/")
        for k in range(len(parts)):  # 从长到短按后缀匹配 zip 里的路径
            suf = "/".join(parts[k:]).lower()
            hit = [n for n in names if n.lower().endswith(suf)]
            if hit:
                return zf.read(hit[0])
        raise ValueError(f"zip 里找不到网格 {fn}")

    tris_all = []
    mass, mcom = 0.0, np.zeros(3)
    for lname, link in links.items():
        T_link = link_T(lname)
        for vis in link.findall("visual"):
            mesh = vis.find("geometry/mesh")
            if mesh is None:
                continue
            tris = _parse_stl(find_mesh(mesh.get("filename") or ""))
            scale = np.asarray([float(v) for v in (mesh.get("scale") or "1 1 1").split()], dtype=float)
            T = T_link @ _origin_T(vis)
            pts = tris.reshape(-1, 3) * scale
            tris_all.append(((T[:3, :3] @ pts.T).T + T[:3, 3]).reshape(-1, 3, 3))
        inert = link.find("inertial")
        if inert is not None and inert.find("mass") is not None:
            m = float(inert.find("mass").get("value") or 0.0)
            com = (T_link @ _origin_T(inert))[:3, 3]
            mass += m
            mcom += m * com
    if not tris_all:
        raise ValueError("URDF 里没有带网格的 visual")
    tris = np.concatenate(tris_all)
    out = {"stl": _write_stl(tris, root_el.get("name") or "tool"), "triangles": int(len(tris)),
           "urdf": Path(urdfs[0]).name, "links": len(links)}
    if mass > 0:
        out["inertial"] = {"mass_kg": round(mass, 4), "com_mm": [round(float(v) * 1000.0, 2) for v in mcom / mass]}
    return out


# 补方块：末端朝 TCP 那一面取多厚的一层顶点当底面轮廓；方块往模型里多伸进去一点，和模型接上不留缝
BOX_SLAB_MM = 5.0
BOX_OVERLAP_MM = 2.0


def _mount_Rt(doc: Dict[str, Any]):
    mt = doc.get("mount") or {}
    R = _rpy_R(np.radians([float(v) for v in (mt.get("rpy_deg") or [0, 0, 0])]))
    t = np.asarray(mt.get("xyz_mm") or [0, 0, 0], dtype=float) / 1000.0
    return R, t


def model_vertices_wrist(name: str) -> np.ndarray:
    """模型全部顶点（腕末端连杆系，米）。"""
    doc = load(name)
    R, t = _mount_Rt(doc)
    V = _parse_stl(stl_path(name).read_bytes()).reshape(-1, 3) * UNITS.get(doc.get("unit") or "mm", 0.001)
    return V @ R.T + t


def fit_box(V: np.ndarray, tcp_m, toward_m=None) -> Dict[str, Any]:
    """末端缺的那一块（例如吸盘）：从模型朝 TCP 的那一面一直补到 TCP 的深度。

    V：模型顶点（腕系，米）；tcp_m：TCP 点；toward_m：伸出方向的起点（在模型面上选的点，TCP 在它外面），
    没有就用离 TCP 最近的模型顶点。方向 w = 起点 → TCP；底面轮廓 = 模型在 w 方向最外那一层（BOX_SLAB_MM 厚）
    顶点在垂直面上的外接矩形（面积最小）；方块沿 w 从这一层（往里多 BOX_OVERLAP_MM）到 TCP。
    返回腕系的 center_m、axes（三行：e1, e2, w）、size_m。"""
    V = np.asarray(V, dtype=float).reshape(-1, 3)
    tcp = np.asarray(tcp_m, dtype=float).reshape(3)
    if toward_m is not None:
        start = np.asarray(toward_m, dtype=float).reshape(3)
    else:
        start = V[int(np.argmin(np.linalg.norm(V - tcp, axis=1)))]
    w = tcp - start
    if float(np.linalg.norm(w)) < 1e-3:
        raise ValueError("TCP 就在模型表面上（离选点不到 1 mm），没有缺的那一块要补")
    w /= np.linalg.norm(w)
    s = V @ w
    s_face = float(s.max())
    s_tcp = float(tcp @ w)
    if s_tcp <= s_face + 1e-3:
        raise ValueError("TCP 没有伸出模型外面，不用补方块")
    slab = V[s >= s_face - BOX_SLAB_MM / 1000.0]
    # 垂直 w 的平面：取面积最小的外接矩形（0.5° 一档转着找；主成分方向对近似正方形的面不稳）
    a = np.array([1.0, 0, 0]) if abs(w[0]) < 0.9 else np.array([0, 1.0, 0])
    u0 = np.cross(w, a); u0 /= np.linalg.norm(u0)
    v0 = np.cross(w, u0)
    P2 = np.c_[slab @ u0, slab @ v0]
    ang = np.radians(np.arange(0.0, 90.0, 0.5))
    D = np.c_[np.cos(ang), np.sin(ang)]
    q1, q2 = P2 @ D.T, P2 @ np.c_[-D[:, 1], D[:, 0]].T
    area = (q1.max(0) - q1.min(0)) * (q2.max(0) - q2.min(0))
    d1 = D[int(np.argmin(area + 1e-12 * np.arange(len(ang))))]
    e1 = d1[0] * u0 + d1[1] * v0
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(w, e1)
    p1, p2 = slab @ e1, slab @ e2
    lo = np.array([p1.min(), p2.min(), s_face - BOX_OVERLAP_MM / 1000.0])
    hi = np.array([p1.max(), p2.max(), s_tcp])
    axes = np.vstack([e1, e2, w])
    mid = 0.5 * (lo + hi)
    return {"center_m": axes.T @ mid, "axes": axes, "size_m": hi - lo}


def box_corners(center, axes, size) -> np.ndarray:
    """方块 8 个角（和 center 同一坐标系）。axes 三行是方块的三根轴。"""
    c = np.asarray(center, dtype=float).reshape(3)
    A = np.asarray(axes, dtype=float).reshape(3, 3)
    h = 0.5 * np.asarray(size, dtype=float).reshape(3)
    out = []
    for i in (-1, 1):
        for j in (-1, 1):
            for k in (-1, 1):
                out.append(c + (i * h[0]) * A[0] + (j * h[1]) * A[1] + (k * h[2]) * A[2])
    return np.asarray(out)


def add_box_to_tcp(name: str, tcp_doc: Dict[str, Any], box_name: str = "吸盘") -> Dict[str, Any]:
    """按某个 TCP 给末端模型补一个方块碰撞体，存进模型 json 的 boxes（模型系 mm：跟着 STL 和安装位置走）。

    同一个 TCP 再补一次就替换掉原来那块。"""
    doc = load(name)
    tcp_mm = ((tcp_doc.get("result") or {}).get("tcp_mm"))
    if not tcp_mm:
        raise ValueError("这个 TCP 没有结果点")
    tcp_m = np.asarray(tcp_mm, dtype=float) / 1000.0
    pick = tcp_doc.get("pick") or {}
    pts = pick.get("points_mm") or []
    toward = None
    if pts:
        p = np.mean(np.asarray(pts, dtype=float).reshape(-1, 3), axis=0) / 1000.0
        if float(np.linalg.norm(p - tcp_m)) >= 1e-3:
            toward = p
    box = fit_box(model_vertices_wrist(name), tcp_m, toward)
    # 腕系 → 模型系（毫米，已按单位换算）：p_model = Rᵀ (p_wrist − t)
    R, t = _mount_Rt(doc)
    center_model = R.T @ (box["center_m"] - t)
    axes_model = (R.T @ box["axes"].T).T
    entry = {
        "name": (box_name or "吸盘").strip()[:24] or "吸盘",
        "tcp": str(tcp_doc.get("name") or ""),
        "center_mm": [round(float(v) * 1000.0, 3) for v in center_model],
        "axes": [[round(float(v), 6) for v in row] for row in axes_model],
        "size_mm": [round(float(v) * 1000.0, 2) for v in box["size_m"]],
    }
    boxes = [b for b in (doc.get("boxes") or []) if not (entry["tcp"] and b.get("tcp") == entry["tcp"])]
    boxes.append(entry)
    doc["boxes"] = boxes
    doc["saved_at"] = datetime.now().isoformat(timespec="seconds")
    _meta_path(name).write_text(json.dumps(doc, indent=2, ensure_ascii=False), encoding="utf-8")
    return {"model": doc, "box": entry}


BOX_MIN_MM = 1.0
BOX_MAX_MM = 500.0


def resize_box(box: Dict[str, Any], length_mm: float, width_mm: float, extend_mm: float) -> Dict[str, Any]:
    """改方块的长（第一根轴）、宽（第二根轴）、伸出（贴模型那面往外多长，不含往模型里接的 BOX_OVERLAP_MM）。

    贴着模型的那一面不动：底面中心不动、往外伸的那头跟着伸出变。"""
    vals = [float(length_mm), float(width_mm), float(extend_mm)]
    if not all(np.isfinite(vals)) or not all(BOX_MIN_MM <= v <= BOX_MAX_MM for v in vals):
        raise ValueError(f"长、宽、伸出要在 {BOX_MIN_MM:.0f}～{BOX_MAX_MM:.0f} mm 之间")
    c = np.asarray(box["center_mm"], dtype=float)
    w = np.asarray(box["axes"], dtype=float)[2]
    s = np.asarray(box["size_mm"], dtype=float)
    face = c - 0.5 * s[2] * w  # 贴模型那一面（往模型里多接的那头）的中心
    depth = vals[2] + BOX_OVERLAP_MM
    out = dict(box)
    out["center_mm"] = [round(float(v), 3) for v in face + 0.5 * depth * w]
    out["size_mm"] = [round(vals[0], 2), round(vals[1], 2), round(depth, 2)]
    out["manual"] = True
    return out


def edit_box(name: str, index: int, length_mm: float, width_mm: float, extend_mm: float) -> Dict[str, Any]:
    doc = load(name)
    boxes = list(doc.get("boxes") or [])
    if not 0 <= int(index) < len(boxes):
        raise ValueError("没有这块方块，先点「补方块」")
    boxes[int(index)] = resize_box(boxes[int(index)], length_mm, width_mm, extend_mm)
    doc["boxes"] = boxes
    doc["saved_at"] = datetime.now().isoformat(timespec="seconds")
    _meta_path(name).write_text(json.dumps(doc, indent=2, ensure_ascii=False), encoding="utf-8")
    return {"model": doc, "box": boxes[int(index)]}


def clear_boxes(name: str) -> Dict[str, Any]:
    doc = load(name)
    n = len(doc.get("boxes") or [])
    doc["boxes"] = []
    doc["saved_at"] = datetime.now().isoformat(timespec="seconds")
    _meta_path(name).write_text(json.dumps(doc, indent=2, ensure_ascii=False), encoding="utf-8")
    return {"model": doc, "removed": n}


def boxes_ref(doc: Dict[str, Any]) -> tuple:
    """模型 json 的 boxes → 只含基本类型的元组（进碰撞 ref、可哈希）：((center_mm, axes, size_mm), ...)。"""
    out = []
    for b in doc.get("boxes") or []:
        try:
            c = tuple(float(v) for v in b["center_mm"])
            a = tuple(tuple(float(v) for v in row) for row in b["axes"])
            s = tuple(float(v) for v in b["size_mm"])
        except (KeyError, TypeError, ValueError):
            continue
        if len(c) == 3 and len(a) == 3 and all(len(r) == 3 for r in a) and len(s) == 3:
            out.append((c, a, s))
    return tuple(out)


def delete(name: str) -> None:
    load(name)
    stl_path(name).unlink(missing_ok=True)
    _meta_path(name).unlink(missing_ok=True)
