"""前端版本号：页面里带着加载时的版本，/api/version 回当前版本；静态文件一变版本就变（旧页面据此提示刷新）。"""

import re
import urllib.request

from robot_platform.web import routes


def test_static_build_changes_with_file_content(tmp_path, monkeypatch):
    js = tmp_path / "js"
    js.mkdir()
    f = js / "01-a.js"
    f.write_text("let a = 1;\n", encoding="utf-8")
    monkeypatch.setattr(routes, "APP_JS_DIR", js)
    monkeypatch.setattr(routes, "_BUILD", {"key": None, "id": ""})
    b1 = routes.static_build()
    assert re.fullmatch(r"[0-9a-f]{12}", b1)
    assert routes.static_build() == b1  # 没动就不变
    f.write_text("let a = 2;\n", encoding="utf-8")
    assert routes.static_build() != b1


def test_page_carries_build_and_version_matches(mock_server):
    c = mock_server
    with urllib.request.urlopen(c.base + "/", timeout=10) as r:
        html = r.read().decode("utf-8")
    m = re.search(r'<meta name="rdp-build" content="([0-9a-f]{12})">', html)
    assert m, "页面里没有版本号"
    assert c.get("/api/version")["build"] == m.group(1)
