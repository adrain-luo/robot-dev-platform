"""主服务这边的相机：实际取图、预览、匹配都在感知子进程（perception_worker），这里只转发。

- RemoteCameraMixin：放在 HandEyeAPI 的最前面，覆盖 _camera / preview_jpeg / _match / _save_cloud；
  app 为 None（测试里直接 HandEyeAPI(None)）时退回 CameraCloudMixin 的进程内实现。
- RemoteCamera：给手眼采集、棋盘触摸用的取图对象，接口同 HeadCamera（grab / grab_pair / kind /
  last_error / close），图从子进程整张传过来。
匹配结果原样转发子进程编好的 JSON 字节（RawJson），主服务不再解析、不再编码（20 万点有好几 MB）。
"""

from __future__ import annotations

from typing import Any, Dict, Optional, Tuple

import numpy as np

from robot_platform.calib.handeye.config import effective_camera
from robot_platform.perception.camera import Frame, camera_kind
from robot_platform.web.http_util import RawJson


class RemoteCamera:
    def __init__(self, worker, kind: str) -> None:
        self._worker = worker
        self.kind = kind
        self.last_error = ""

    def grab(self, timeout: float = 2.0) -> Optional[Frame]:
        head, blobs = self._worker.request("cam.grab", timeout=float(timeout) + 6.0, grab_s=float(timeout))
        if not head or not head.get("ok"):
            self.last_error = (head or {}).get("error") or "没有画面"
            return None
        arrays: Dict[str, np.ndarray] = {}
        for meta, blob in zip(head.get("arrays") or [], blobs):
            arrays[meta["name"]] = np.frombuffer(blob, dtype=np.dtype(meta["dtype"])).reshape(meta["shape"]).copy()
        if "color" not in arrays:
            self.last_error = "子进程没给彩色图"
            return None
        self.last_error = ""
        return Frame(color=arrays["color"], right=arrays.get("right"), depth=arrays.get("depth"),
                     info=head.get("info") or {})

    def grab_pair(self, timeout: float = 2.0) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        f = self.grab(timeout)
        if f is None:
            return None
        if f.right is None:
            self.last_error = "当前相机不是双目，没有右目"
            return None
        return f.color, f.right

    def close(self) -> None:
        pass


class RemoteCameraMixin:
    def _perception(self):
        app = getattr(self, "app", None)
        return getattr(app, "perception", None) if app is not None else None

    def _camera(self, cfg: Dict[str, Any]):
        w = self._perception()
        if w is None:
            return super()._camera(cfg)
        kind = camera_kind(effective_camera(cfg, mock=self._is_mock())["camera_source"])
        with self._lock:
            if not isinstance(self._cam, RemoteCamera):
                self._cam = RemoteCamera(w, kind)
            self._cam.kind = kind
            return self._cam

    def preview_jpeg(self) -> Tuple[Optional[bytes], str]:
        w = self._perception()
        if w is None:
            return super().preview_jpeg()
        head, blobs = w.request("cam.preview")
        err = "" if head and head.get("ok") and blobs else ((head or {}).get("error") or "没有画面")
        if isinstance(self._cam, RemoteCamera):
            self._cam.last_error = err  # 双目卡片的状态里显示
        return (blobs[0] if not err else None), err

    def _match(self, body: Dict[str, Any]):
        w = self._perception()
        if w is None:
            return super()._match(body)
        head, blobs = w.request("cam.match", body=body or {})
        if head and head.get("ok") and blobs:
            return RawJson(blobs[0])
        return {"ok": False, "error": (head or {}).get("error") or "匹配失败"}

    def _save_cloud(self) -> Dict[str, Any]:
        w = self._perception()
        if w is None:
            return super()._save_cloud()
        head, _blobs = w.request("cam.save")
        head = dict(head or {"ok": False, "error": "保存失败"})
        head.pop("id", None)
        return head

    def close(self) -> None:
        if self._perception() is None:
            super().close()
        self._cam = None
