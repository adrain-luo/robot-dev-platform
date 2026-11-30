"""末端模型（STL）导入、安装位置、下载，和在模型上选出的标称 TCP。"""

import base64
import struct
import urllib.request


def _cube_stl(size_mm: float = 20.0) -> bytes:
    """二进制 STL：一个立方体（12 个三角面）。"""
    s = size_mm
    v = [(0, 0, 0), (s, 0, 0), (s, s, 0), (0, s, 0), (0, 0, s), (s, 0, s), (s, s, s), (0, s, s)]
    faces = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
             (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    out = bytearray(b"cube".ljust(80, b" "))
    out += struct.pack("<I", len(faces))
    for f in faces:
        out += struct.pack("<3f", 0, 0, 0)
        for i in f:
            out += struct.pack("<3f", *v[i])
        out += b"\0\0"
    return bytes(out)


def _model(lst, name):
    return next((m for m in lst if m["name"] == name), None)


def test_upload_update_download_delete(mock_server):
    c = mock_server
    data = _cube_stl()
    body = {"name": "tm_cube", "arm": "right", "unit": "mm", "filename": "cube.stl",
            "data_b64": base64.b64encode(data).decode(), "mount": {"xyz_mm": [0, 0, 0], "rpy_deg": [0, 90, 0]}}
    code, d = c.post("/api/tcp/tool-models/upload", body)
    assert d["ok"], d
    m = _model(d["list"], "tm_cube")
    assert m["triangles"] == 12 and m["format"] == "binary" and m["unit"] == "mm"
    assert m["mount"]["rpy_deg"] == [0.0, 90.0, 0.0]
    # 重名要 force
    code, d = c.post("/api/tcp/tool-models/upload", body)
    assert d["ok"] is False and d.get("exists")
    # 不是 STL
    code, d = c.post("/api/tcp/tool-models/upload", {**body, "name": "tm_bad", "data_b64": base64.b64encode(b"x" * 200).decode()})
    assert d["ok"] is False and "STL" in d["error"]
    # 改安装位置 / 单位
    code, d = c.post("/api/tcp/tool-models/update", {"name": "tm_cube", "unit": "m",
                                                      "mount": {"xyz_mm": [5, 0, -2], "rpy_deg": [0, 0, 0]}})
    assert d["ok"], d
    m = _model(d["list"], "tm_cube")
    assert m["unit"] == "m" and m["mount"]["xyz_mm"] == [5.0, 0.0, -2.0]
    code, d = c.post("/api/tcp/tool-models/update", {"name": "tm_cube", "mount": {"xyz_mm": [900, 0, 0]}})
    assert d["ok"] is False and "500" in d["error"]
    # 下载回来的是原文件
    with urllib.request.urlopen(c.base + "/api/tcp/tool-model.stl?name=tm_cube", timeout=10) as r:
        assert r.read() == data
    # 删除
    code, d = c.post("/api/tcp/tool-models/delete", {"name": "tm_cube"})
    assert d["ok"] and _model(d["list"], "tm_cube") is None


def test_new_point_tcp(mock_server):
    c = mock_server
    c.post("/api/tcp/tool-models/upload", {"name": "tm_tool", "arm": "right", "unit": "mm", "force": True,
                                           "data_b64": base64.b64encode(_cube_stl()).decode()})
    code, st = c.post("/api/tcp/new-point", {"name": "pt_stl", "arm": "right", "tcp_mm": [180.5, 0, -10],
                                             "tool_model": "tm_tool", "pick": {"mode": "single"}})
    assert st["ok"], st
    s = next(t for t in st["saved"] if t["name"] == "pt_stl")
    assert s["tcp_mm"] == [180.5, 0.0, -10.0] and s["source"] == "stl" and s["tool_model"] == "tm_tool"
    # 重名、模型不存在、越界
    code, st = c.post("/api/tcp/new-point", {"name": "pt_stl", "arm": "right", "tcp_mm": [1, 2, 3]})
    assert st["ok"] is False and st.get("exists")
    code, st = c.post("/api/tcp/new-point", {"name": "pt_stl2", "arm": "right", "tcp_mm": [1, 2, 3], "tool_model": "nope"})
    assert st["ok"] is False and "末端模型" in st["error"]
    code, st = c.post("/api/tcp/new-point", {"name": "pt_stl3", "arm": "right", "tcp_mm": [700, 0, 0]})
    assert st["ok"] is False
    # 修正后来源仍是 stl，模型关联保留
    code, st = c.post("/api/tcp/edit-save", {"src": "pt_stl", "tcp_mm": [182, 0, -10], "mode": "overwrite"})
    s = next(t for t in st["saved"] if t["name"] == "pt_stl")
    assert st["ok"] and s["source"] == "stl" and s["tool_model"] == "tm_tool" and s["tcp_mm"][0] == 182.0


def _urdf_zip(joint_type: str = "fixed") -> bytes:
    """两个连杆、固定关节（子连杆沿 x 平移 0.1 m），网格用米，根连杆带质量。"""
    import io
    import zipfile

    urdf = f"""<robot name="t">
  <link name="base_link">
    <inertial><origin xyz="0 0 -0.05"/><mass value="0.2"/></inertial>
    <visual><geometry><mesh filename="package://t/meshes/a.STL"/></geometry></visual>
  </link>
  <link name="tip">
    <inertial><origin xyz="0 0 0"/><mass value="0.2"/></inertial>
    <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="package://t/meshes/a.STL" scale="0.001 0.001 0.001"/></geometry></visual>
  </link>
  <joint name="j" type="{joint_type}"><parent link="base_link"/><child link="tip"/><origin xyz="0.1 0 0" rpy="0 0 0"/></joint>
</robot>"""
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as z:
        z.writestr("t/urdf/t.urdf", urdf)
        z.writestr("t/meshes/a.STL", _cube_stl(0.02))  # 0.02 m 的方块
    return buf.getvalue()


def test_upload_urdf_package(mock_server):
    from robot_platform.calib import tool_model as tm

    c = mock_server
    code, d = c.post("/api/tcp/tool-models/upload", {"name": "tm_urdf", "arm": "left", "unit": "mm", "force": True,
                                                      "data_b64": base64.b64encode(_urdf_zip()).decode()})
    assert d["ok"], d
    m = _model(d["list"], "tm_urdf")
    assert m["unit"] == "m" and m["source"] == "urdf" and m["triangles"] == 24 and m["links"] == 2
    assert m["inertial"]["mass_kg"] == 0.4 and m["inertial"]["com_mm"] == [50.0, 0.0, -25.0]
    with urllib.request.urlopen(c.base + "/api/tcp/tool-model.stl?name=tm_urdf", timeout=10) as r:
        v = tm._parse_stl(r.read()).reshape(-1, 3)
    # 根连杆的方块 0..0.02；子连杆的方块按 0.001 缩放、平移到 x=0.1
    assert abs(v[:, 0].max() - 0.1000200) < 1e-6 and abs(v[:, 2].max() - 0.02) < 1e-6
    # 活动关节不支持
    bad = _urdf_zip("revolute")
    code, d = c.post("/api/tcp/tool-models/upload", {"name": "tm_bad2", "arm": "left", "unit": "m",
                                                      "data_b64": base64.b64encode(bad).decode()})
    assert d["ok"] is False and "固定连接" in d["error"]


def test_add_box_to_tcp_via_api(mock_server):
    c = mock_server
    c.post("/api/tcp/tool-models/upload", {"name": "tm_box", "arm": "right", "unit": "mm", "force": True,
                                           "data_b64": base64.b64encode(_cube_stl()).decode(),
                                           "mount": {"xyz_mm": [40, 0, 0], "rpy_deg": [0, 0, 0]}})
    # 立方体在腕系 x 40~60、y 0~20、z 0~20；TCP 在底面（z=0）下面 30 mm，选点在底面上
    code, st = c.post("/api/tcp/new-point", {"name": "pt_box", "arm": "right", "tcp_mm": [50, 10, -30],
                                             "tool_model": "tm_box", "force": True,
                                             "pick": {"mode": "single", "points_mm": [[50, 10, 0]]}})
    assert st["ok"], st
    code, d = c.post("/api/tcp/tool-models/add-box", {"name": "tm_box", "tcp_name": "pt_box"})
    assert code == 200 and d["ok"], d
    b = _model(d["list"], "tm_box")["boxes"]
    assert len(b) == 1 and b[0]["tcp"] == "pt_box"
    assert sorted(round(v) for v in b[0]["size_mm"]) == [20, 20, 32]  # 20×20 底面，伸出 30 + 接缝 2
    # 再补一次替换，不叠加
    code, d = c.post("/api/tcp/tool-models/add-box", {"name": "tm_box", "tcp_name": "pt_box"})
    assert len(_model(d["list"], "tm_box")["boxes"]) == 1
    # 改尺寸：长宽伸出
    code, d = c.post("/api/tcp/tool-models/edit-box", {"name": "tm_box", "index": 0, "length_mm": 30,
                                                       "width_mm": 25, "extend_mm": 40})
    assert d["ok"], d
    assert _model(d["list"], "tm_box")["boxes"][0]["size_mm"] == [30.0, 25.0, 42.0]
    code, d = c.post("/api/tcp/tool-models/edit-box", {"name": "tm_box", "index": 3, "length_mm": 30,
                                                       "width_mm": 25, "extend_mm": 40})
    assert not d["ok"]
    # 改安装位置不丢方块（存在模型系）
    code, d = c.post("/api/tcp/tool-models/update", {"name": "tm_box", "mount": {"xyz_mm": [45, 0, 0], "rpy_deg": [0, 0, 0]}})
    assert len(_model(d["list"], "tm_box")["boxes"]) == 1
    code, d = c.post("/api/tcp/tool-models/clear-boxes", {"name": "tm_box"})
    assert d["ok"] and _model(d["list"], "tm_box")["boxes"] == []
    code, d = c.post("/api/tcp/tool-models/add-box", {"name": "tm_box", "tcp_name": "没有"})
    assert not d["ok"]
