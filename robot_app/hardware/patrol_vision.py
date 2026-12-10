from __future__ import annotations

import io
import math
import os
from pathlib import Path
import queue
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple


FALLEN_BOOK_LABELS = frozenset({
    "book",
    "books",
    "cardboard box",
    "box",
    "package",
    "parcel",
    "carton",
    "fallen_book",
})


def is_fallen_book_label(label: Any) -> bool:
    """Return True when a detection label represents a fallen book or book box."""
    if not label:
        return False
    return str(label).strip().lower() in FALLEN_BOOK_LABELS


_DEFAULT_FALLEN_ONNX_PATH = Path(__file__).resolve().parents[1] / "models" / "fallen_books_v1.onnx"
_FALLEN_ONNX_LOCK = threading.Lock()
_FALLEN_ONNX_SESSION: Any = None
_FALLEN_ONNX_INIT_DONE = False


def _get_fallen_onnx_session(model_path: Optional[Path] = None) -> Any:
    global _FALLEN_ONNX_SESSION, _FALLEN_ONNX_INIT_DONE
    if model_path is None and _FALLEN_ONNX_INIT_DONE:
        return _FALLEN_ONNX_SESSION
    with _FALLEN_ONNX_LOCK:
        if model_path is None and _FALLEN_ONNX_INIT_DONE:
            return _FALLEN_ONNX_SESSION
        resolved = Path(model_path or os.getenv("LIBOT_FALLEN_BOOK_MODEL_PATH") or _DEFAULT_FALLEN_ONNX_PATH)
        session = None
        if resolved.is_file():
            try:
                import onnxruntime as ort
                session = ort.InferenceSession(str(resolved), providers=["CPUExecutionProvider"])
            except Exception:
                session = None
        if model_path is None:
            _FALLEN_ONNX_SESSION = session
            _FALLEN_ONNX_INIT_DONE = True
        return session


def _nms_xyxy(boxes: Any, scores: Any, iou_thresh: float = 0.45) -> List[int]:
    import numpy as np

    if boxes.shape[0] == 0:
        return []
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    order = scores.argsort()[::-1]
    keep: List[int] = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        union = areas[i] + areas[order[1:]] - inter + 1e-6
        inds = np.where((inter / union) <= iou_thresh)[0]
        order = order[inds + 1]
    return keep


def detect_fallen_books_onnx(
    frame_or_jpeg: Any,
    *,
    conf_thresh: float = 0.55,
    iou_thresh: float = 0.45,
    model_path: Optional[Path] = None,
) -> List[Dict[str, Any]]:
    """Run YOLOv8 ONNX inference to detect fallen books on the floor ([x, y, w, h])."""
    session = _get_fallen_onnx_session(model_path=model_path)
    if session is None or frame_or_jpeg is None:
        return []

    import numpy as np
    from PIL import Image

    if isinstance(frame_or_jpeg, (bytes, bytearray)):
        img = Image.open(io.BytesIO(frame_or_jpeg)).convert("RGB")
    elif isinstance(frame_or_jpeg, Image.Image):
        img = frame_or_jpeg.convert("RGB")
    else:
        img = Image.fromarray(np.asarray(frame_or_jpeg)).convert("RGB")

    w, h = img.size
    inp = session.get_inputs()[0]
    imgsz = int(inp.shape[2]) if len(inp.shape) >= 4 and isinstance(inp.shape[2], int) else 512

    scale = min(imgsz / max(w, 1), imgsz / max(h, 1))
    nw, nh = int(round(w * scale)), int(round(h * scale))
    pad_x = (imgsz - nw) / 2.0
    pad_y = (imgsz - nh) / 2.0

    canvas = Image.new("RGB", (imgsz, imgsz), (114, 114, 114))
    resized = img.resize((nw, nh), Image.Resampling.BILINEAR)
    canvas.paste(resized, (int(pad_x), int(pad_y)))

    tensor = np.asarray(canvas, dtype=np.float32).transpose(2, 0, 1)[None, ...] / 255.0
    outputs = session.run(None, {inp.name: tensor})[0]  # (1, 4 + nc, N)
    preds = outputs[0].T
    if preds.shape[1] < 5:
        return []

    class_scores = preds[:, 4:]
    cls_ids = np.argmax(class_scores, axis=1)
    scores = class_scores[np.arange(preds.shape[0]), cls_ids]
    mask = scores >= conf_thresh
    if not np.any(mask):
        return []

    preds = preds[mask]
    scores = scores[mask]
    cx, cy, bw, bh = preds[:, 0], preds[:, 1], preds[:, 2], preds[:, 3]
    x1 = np.clip((cx - bw / 2.0 - int(pad_x)) / scale, 0, w - 1)
    y1 = np.clip((cy - bh / 2.0 - int(pad_y)) / scale, 0, h - 1)
    x2 = np.clip((cx + bw / 2.0 - int(pad_x)) / scale, 0, w - 1)
    y2 = np.clip((cy + bh / 2.0 - int(pad_y)) / scale, 0, h - 1)
    boxes = np.stack([x1, y1, x2, y2], axis=1)

    keep = _nms_xyxy(boxes, scores, iou_thresh=iou_thresh)
    rgb_arr = np.asarray(img)
    results: List[Dict[str, Any]] = []
    for i in keep:
        bx1, by1, bx2, by2 = [int(round(v)) for v in boxes[i]]
        bw_i, bh_i = bx2 - bx1, by2 - by1
        if bw_i < 10 or bh_i < 10:
            continue
        if not _is_on_floor_not_shelf(rgb_arr, bx1, by1, bw_i, bh_i, w, h):
            continue
        results.append({
            "label": "fallen_book",
            "confidence": round(float(scores[i]), 4),
            "box": [bx1, by1, bw_i, bh_i],
        })
    return results


def _is_on_floor_not_shelf(
    rgb: Any,
    bx: int,
    by: int,
    bw: int,
    bh: int,
    img_w: int,
    img_h: int,
) -> bool:
    """Reject boxes above the floor horizon or resting on a red bookshelf rail."""
    import numpy as np

    cy_norm = (by + bh / 2.0) / max(img_h, 1)
    bottom_norm = (by + bh) / max(img_h, 1)
    if cy_norm < 0.52 or bottom_norm < 0.58:
        return False

    y1 = min(img_h - 1, by + bh)
    y2 = min(img_h, by + bh + max(8, int(bh * 0.25)))
    if y2 > y1:
        strip = rgb[y1:y2, max(0, bx):min(img_w, bx + bw)].astype(np.int16)
        if strip.size > 0:
            r, g, b = strip[:, :, 0], strip[:, :, 1], strip[:, :, 2]
            red_below = float(np.mean((r > 135) & ((r - g) > 55) & ((r - b) > 55)))
            if red_below > 0.12:
                return False
    return True


@dataclass(frozen=True)
class FrameSample:
    """Single cached camera frame and metadata stored in RAM."""

    jpeg_bytes: bytes
    captured_at: float
    angular_z: float = 0.0
    sequence: int = 0
    detections: Tuple[Dict[str, Any], ...] = field(default_factory=tuple)
    width: int = 1280
    height: int = 720


class FrameRingBuffer:
    """Thread-safe RAM ring buffer that selects low-motion-blur frames without blocking."""

    def __init__(self, maxlen: int = 6) -> None:
        self._lock = threading.Lock()
        self._buffer: deque[FrameSample] = deque(maxlen=max(1, int(maxlen)))

    def push(
        self,
        jpeg_bytes: bytes,
        *,
        angular_z: float = 0.0,
        sequence: int = 0,
        detections: Optional[List[Dict[str, Any]]] = None,
        width: int = 1280,
        height: int = 720,
        captured_at: Optional[float] = None,
    ) -> FrameSample:
        sample = FrameSample(
            jpeg_bytes=jpeg_bytes,
            captured_at=time.monotonic() if captured_at is None else float(captured_at),
            angular_z=float(angular_z),
            sequence=int(sequence),
            detections=tuple(dict(d) for d in (detections or [])),
            width=int(width or 1280),
            height=int(height or 720),
        )
        with self._lock:
            self._buffer.append(sample)
        return sample

    def latest(self) -> Optional[FrameSample]:
        with self._lock:
            return self._buffer[-1] if self._buffer else None

    def best_sharp_frame(self, window: int = 3, max_age_sec: float = 1.5) -> Optional[FrameSample]:
        """Return the frame with lowest |angular_z| among recent frames in RAM."""
        now = time.monotonic()
        with self._lock:
            if not self._buffer:
                return None
            recent = list(self._buffer)[-max(1, int(window)):]
        fresh = [s for s in recent if (now - s.captured_at) <= max_age_sec]
        candidates = fresh or recent
        return min(candidates, key=lambda s: (abs(s.angular_z), -s.captured_at))

    def clear(self) -> None:
        with self._lock:
            self._buffer.clear()


class SpatialLatch:
    """Deduplicates patrol incidents by category within a spatial radius per execution."""

    DEFAULT_RADIUS_BY_CATEGORY = {
        "FALLEN_BOOK": 0.7,
        "OBSTACLE_AVOIDED": 0.9,
        "OBSTACLE_BLOCKING": 0.6,
    }

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._latched: Dict[Tuple[str, str], List[Tuple[float, float]]] = {}

    def try_latch(
        self,
        execution_id: str,
        category: str,
        pose: Optional[Dict[str, Any]],
        *,
        radius_m: Optional[float] = None,
    ) -> bool:
        """Return True and record the point if no similar incident is nearby."""
        if not isinstance(pose, dict) or "x" not in pose or "y" not in pose:
            return True
        try:
            x = float(pose["x"])
            y = float(pose["y"])
        except (TypeError, ValueError):
            return True
        if not (math.isfinite(x) and math.isfinite(y)):
            return True

        cat = str(category or "OTHER").upper()
        exec_key = str(execution_id or "default")
        radius = float(radius_m) if radius_m is not None else self.DEFAULT_RADIUS_BY_CATEGORY.get(cat, 0.75)
        key = (exec_key, cat)

        with self._lock:
            points = self._latched.setdefault(key, [])
            if any(math.hypot(x - px, y - py) <= radius for px, py in points):
                return False
            points.append((x, y))
            return True

    def reset(self, execution_id: Optional[str] = None) -> None:
        with self._lock:
            if execution_id is None:
                self._latched.clear()
            else:
                exec_key = str(execution_id)
                for key in [k for k in self._latched if k[0] == exec_key]:
                    self._latched.pop(key, None)


def estimate_object_pose(
    robot_pose: Optional[Dict[str, Any]],
    bbox: Optional[Any],
    *,
    frame_width: int = 1280,
    frame_height: int = 720,
    horizontal_fov_rad: float = 1.08,
    min_dist_m: float = 0.45,
    max_dist_m: float = 2.0,
) -> Optional[Dict[str, float]]:
    """Project a floor-level bounding box [x, y, w, h] into map {x, y} coordinates."""
    if not isinstance(robot_pose, dict) or "x" not in robot_pose or "y" not in robot_pose:
        return None
    try:
        rx = float(robot_pose["x"])
        ry = float(robot_pose["y"])
        theta = float(robot_pose.get("theta", 0.0))
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(rx) and math.isfinite(ry) and math.isfinite(theta)):
        return None

    bearing_offset = 0.0
    distance_m = 1.0
    if isinstance(bbox, (list, tuple)) and len(bbox) == 4 and frame_width > 0 and frame_height > 0:
        try:
            bx, by, bw, bh = (float(v) for v in bbox)
            cx = bx + bw / 2.0
            bottom_norm = min(max((by + bh) / float(frame_height), 0.15), 1.0)
            # Objects lower in the frame (bottom_norm -> 1.0) are closer to the robot.
            distance_m = max_dist_m - (bottom_norm - 0.15) / 0.85 * (max_dist_m - min_dist_m)
            distance_m = min(max(distance_m, min_dist_m), max_dist_m)
            bearing_offset = -((cx / float(frame_width)) - 0.5) * horizontal_fov_rad
        except (TypeError, ValueError):
            pass

    world_angle = theta + bearing_offset
    return {
        "x": round(rx + distance_m * math.cos(world_angle), 3),
        "y": round(ry + distance_m * math.sin(world_angle), 3),
    }


def decode_qr_from_jpeg_crop(
    jpeg_bytes: Optional[bytes],
    bbox: Optional[Any] = None,
    *,
    padding_ratio: float = 0.2,
) -> Optional[str]:
    """Opportunistically decode a QR code from a JPEG frame (optionally cropped to bbox)."""
    if not jpeg_bytes:
        return None
    try:
        from PIL import Image
        from pyzbar.pyzbar import ZBarSymbol, decode
    except Exception:
        return None

    try:
        img = Image.open(io.BytesIO(jpeg_bytes))
        if isinstance(bbox, (list, tuple)) and len(bbox) == 4:
            bx, by, bw, bh = (float(v) for v in bbox)
            if bw > 4 and bh > 4:
                pad_x = bw * padding_ratio
                pad_y = bh * padding_ratio
                left = max(0, int(bx - pad_x))
                top = max(0, int(by - pad_y))
                right = min(img.width, int(bx + bw + pad_x))
                bottom = min(img.height, int(by + bh + pad_y))
                if right > left and bottom > top:
                    img = img.crop((left, top, right, bottom))
        codes = decode(img, symbols=[ZBarSymbol.QRCODE])
        for code in codes:
            value = code.data.decode("utf-8", errors="ignore").strip()
            if value:
                return value
    except Exception:
        return None
    return None


class AsyncEvidenceQueue:
    """Background worker queue for uploading patrol evidence JSON without blocking Nav2."""

    def __init__(
        self,
        upload_fn: Callable[[Dict[str, Any]], Any],
        *,
        max_retries: int = 2,
        retry_delay_sec: float = 0.5,
        on_result: Optional[Callable[[Dict[str, Any], str, Optional[str]], None]] = None,
    ) -> None:
        self._upload_fn = upload_fn
        self._max_retries = max(0, int(max_retries))
        self._retry_delay_sec = max(0.05, float(retry_delay_sec))
        self._on_result = on_result
        self._queue: queue.Queue[Optional[Dict[str, Any]]] = queue.Queue()
        self._lock = threading.Lock()
        self._uploaded_count = 0
        self._failed_count = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(
            target=self._worker,
            name="patrol-evidence-uploader",
            daemon=True,
        )
        self._thread.start()

    @property
    def uploaded_count(self) -> int:
        with self._lock:
            return self._uploaded_count

    @property
    def failed_count(self) -> int:
        with self._lock:
            return self._failed_count

    def enqueue(self, job: Dict[str, Any]) -> None:
        if self._stop.is_set():
            return
        self._queue.put(dict(job))

    def flush(self, timeout_sec: float = 2.0) -> bool:
        """Wait up to timeout_sec for queued items to finish uploading."""
        deadline = time.monotonic() + max(0.0, float(timeout_sec))
        while time.monotonic() < deadline:
            if self._queue.unfinished_tasks == 0:
                return True
            time.sleep(0.02)
        return self._queue.unfinished_tasks == 0

    def stop(self, timeout_sec: float = 2.0) -> None:
        self._stop.set()
        self._queue.put(None)
        self._thread.join(timeout=max(0.1, float(timeout_sec)))

    def _worker(self) -> None:
        while True:
            job = self._queue.get()
            if job is None:
                self._queue.task_done()
                break
            status = "FAILED"
            error_msg: Optional[str] = None
            try:
                for attempt in range(self._max_retries + 1):
                    try:
                        res = self._upload_fn(job)
                        if isinstance(res, dict) and str(res.get("upload_status", "")).upper() == "FAILED":
                            error_msg = str(res.get("upload_error") or "Upload returned FAILED.")
                            raise RuntimeError(error_msg)
                        status = "UPLOADED"
                        error_msg = None
                        break
                    except Exception as exc:
                        error_msg = str(exc)
                        if attempt < self._max_retries and not self._stop.is_set():
                            time.sleep(self._retry_delay_sec * (attempt + 1))
                with self._lock:
                    if status == "UPLOADED":
                        self._uploaded_count += 1
                    else:
                        self._failed_count += 1
                if self._on_result is not None:
                    try:
                        self._on_result(job, status, error_msg)
                    except Exception:
                        pass
            finally:
                self._queue.task_done()
