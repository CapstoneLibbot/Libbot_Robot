from __future__ import annotations

from collections import deque
import math
import os
from pathlib import Path
import threading
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from PIL import Image, ImageDraw, ImageEnhance, ImageFilter, ImageOps

_DEFAULT_ONNX_PATH = Path(__file__).resolve().parents[1] / "models" / "books_v1.onnx"
_ONNX_LOCK = threading.Lock()
_ONNX_SESSION: Any = None
_ONNX_INIT_DONE = False


def _get_onnx_session() -> Any:
    global _ONNX_SESSION, _ONNX_INIT_DONE
    if _ONNX_INIT_DONE:
        return _ONNX_SESSION
    with _ONNX_LOCK:
        if _ONNX_INIT_DONE:
            return _ONNX_SESSION
        model_path = Path(os.getenv("LIBOT_SHELF_MODEL_PATH") or _DEFAULT_ONNX_PATH)
        if model_path.is_file():
            try:
                import onnxruntime as ort
                _ONNX_SESSION = ort.InferenceSession(str(model_path), providers=["CPUExecutionProvider"])
            except Exception:
                _ONNX_SESSION = None
        _ONNX_INIT_DONE = True
        return _ONNX_SESSION


def _nms_boxes(boxes: np.ndarray, scores: np.ndarray, iou_thresh: float = 0.45) -> List[int]:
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


def _detect_books_onnx(
    rgb: np.ndarray,
    tiers: Dict[str, Any],
    conf_thresh: float = 0.35,
) -> Optional[List[Dict[str, Any]]]:
    session = _get_onnx_session()
    if session is None:
        return None
    inp = session.get_inputs()[0]
    imgsz = int(inp.shape[2]) if len(inp.shape) >= 4 and isinstance(inp.shape[2], int) else 512

    h, w = rgb.shape[:2]
    scale = min(imgsz / max(w, 1), imgsz / max(h, 1))
    nw, nh = int(round(w * scale)), int(round(h * scale))
    pad_x = (imgsz - nw) / 2.0
    pad_y = (imgsz - nh) / 2.0

    canvas = Image.new("RGB", (imgsz, imgsz), (114, 114, 114))
    resized = Image.fromarray(rgb).resize((nw, nh), Image.Resampling.BILINEAR)
    canvas.paste(resized, (int(pad_x), int(pad_y)))

    tensor = np.asarray(canvas, dtype=np.float32).transpose(2, 0, 1)[None, ...] / 255.0
    outputs = session.run(None, {inp.name: tensor})[0]  # (1, 4 + nc, N)
    preds = outputs[0].T  # (N, 4 + nc)
    if preds.shape[1] < 5:
        return []

    class_scores = preds[:, 4:]
    cls_ids = np.argmax(class_scores, axis=1)
    scores = class_scores[np.arange(preds.shape[0]), cls_ids]
    mask = scores >= conf_thresh
    if not np.any(mask):
        return []

    preds = preds[mask]
    cls_ids = cls_ids[mask]
    scores = scores[mask]

    cx, cy, bw, bh = preds[:, 0], preds[:, 1], preds[:, 2], preds[:, 3]
    x1 = np.clip((cx - bw / 2.0 - int(pad_x)) / scale, 0, w - 1)
    y1 = np.clip((cy - bh / 2.0 - int(pad_y)) / scale, 0, h - 1)
    x2 = np.clip((cx + bw / 2.0 - int(pad_x)) / scale, 0, w - 1)
    y2 = np.clip((cy + bh / 2.0 - int(pad_y)) / scale, 0, h - 1)
    boxes = np.stack([x1, y1, x2, y2], axis=1)

    keep = _nms_boxes(boxes, scores, iou_thresh=0.45)
    books: List[Dict[str, Any]] = []
    for i in keep:
        bx1, by1, bx2, by2 = [int(round(v)) for v in boxes[i]]
        if (bx2 - bx1) < 12 or (by2 - by1) < 12:
            continue
        bcx = int((bx1 + bx2) / 2)
        bcy = int((by1 + by2) / 2)
        if tiers.get("divider_source") == "red_bar":
            if bcy < tiers["top_bar_bottom"] or bcy > tiers["bottom_bar_top"]:
                continue
        is_tilted = int(cls_ids[i]) == 1
        books.append({
            "level_number": 2 if bcy < tiers["divider_y"] else 1,
            "bbox": [bx1, by1, bx2, by2],
            "center_x": bcx,
            "center_y": bcy,
            "width": bx2 - bx1,
            "height": by2 - by1,
            "tilt_angle_deg": 15.0 if is_tilted else 0.0,
            "is_tilted": is_tilted,
            "confidence": round(float(scores[i]), 3),
            "detector": "yolov8_onnx",
        })

    books.sort(key=lambda b: (-b["level_number"], b["center_x"]))
    return books


def _to_rgb_array(frame: Any) -> np.ndarray:
    if isinstance(frame, Image.Image):
        return np.asarray(frame.convert("RGB"), dtype=np.uint8)
    arr = np.asarray(frame)
    if arr.ndim == 2:
        return np.stack([arr, arr, arr], axis=-1).astype(np.uint8)
    if arr.shape[2] == 4:
        return arr[:, :, :3].astype(np.uint8)
    return arr.astype(np.uint8)


def _red_frame_mask(rgb: np.ndarray) -> np.ndarray:
    """Detect red/orange plastic bookshelf structure pixels."""
    r = rgb[:, :, 0].astype(np.int16)
    g = rgb[:, :, 1].astype(np.int16)
    b = rgb[:, :, 2].astype(np.int16)
    return (r >= 135) & ((r - g) >= 42) & ((r - b) >= 42)


def _group_bands(indices: np.ndarray, max_gap: int = 4) -> List[Tuple[int, int]]:
    if indices.size == 0:
        return []
    bands: List[Tuple[int, int]] = []
    start = int(indices[0])
    prev = int(indices[0])
    for idx in indices[1:]:
        val = int(idx)
        if val - prev <= max_gap:
            prev = val
        else:
            bands.append((start, prev))
            start = val
            prev = val
    bands.append((start, prev))
    return bands


def detect_shelf_tiers(rgb: np.ndarray) -> Dict[str, Any]:
    """Locate the red horizontal shelf bars to separate Tier 2 (top) and Tier 1 (bottom)."""
    h, w = rgb.shape[:2]
    red_mask = _red_frame_mask(rgb)

    # Shelf horizontal span from vertical/overall red density
    col_ratio = red_mask.mean(axis=0)
    active_cols = np.where(col_ratio >= 0.08)[0]
    if active_cols.size >= 10:
        x_min = max(0, int(active_cols[0]))
        x_max = min(w - 1, int(active_cols[-1]))
    else:
        x_min, x_max = 0, w - 1

    span_w = max(1, x_max - x_min + 1)
    row_ratio = red_mask[:, x_min : x_max + 1].mean(axis=1)

    # Find horizontal red bands: solid horizontal bars have high continuous red density (>= 0.50)
    bar_threshold = 0.50 if float(row_ratio.max()) >= 0.55 else 0.30
    bar_rows = np.where(row_ratio >= bar_threshold)[0]
    bands = _group_bands(bar_rows, max_gap=max(2, int(h * 0.008)))

    # Filter out tiny 1-2px noise bands if thicker bars exist
    scored_bands = []
    for y0, y1 in bands:
        thickness = y1 - y0 + 1
        peak_ratio = float(row_ratio[y0 : y1 + 1].max())
        center = int(round((y0 + y1) / 2.0))
        scored_bands.append({
            "y0": y0,
            "y1": y1,
            "center": center,
            "thickness": thickness,
            "peak_ratio": peak_ratio,
        })

    # Middle divider bar sits in [25%, 72%] of frame height; when multiple bars exist,
    # prefer the bar closest to the vertical center (0.48 * h) rather than the bottom bar.
    mid_candidates = [
        b for b in scored_bands
        if int(h * 0.25) <= b["center"] <= int(h * 0.72) and b["thickness"] >= 3
    ]
    if mid_candidates:
        mid_bar = max(
            mid_candidates,
            key=lambda b: b["peak_ratio"] - 0.6 * abs(b["center"] / max(h, 1) - 0.46),
        )
        divider_y = mid_bar["center"]
        divider_top = mid_bar["y0"]
        divider_bottom = mid_bar["y1"]
        divider_source = "red_bar"
    else:
        divider_y = int(h * 0.50)
        divider_top = divider_y - 2
        divider_bottom = divider_y + 2
        divider_source = "fallback_mid"

    top_candidates = [b for b in scored_bands if b["center"] < divider_top - int(h * 0.14)]
    top_bar_bottom = min((b["y1"] for b in top_candidates), default=int(h * 0.04))

    bottom_candidates = [b for b in scored_bands if b["center"] > divider_bottom + int(h * 0.14)]
    bottom_bar_top = max((b["y0"] for b in bottom_candidates), default=int(h * 0.96))

    return {
        "frame_width": int(w),
        "frame_height": int(h),
        "divider_y": int(divider_y),
        "divider_top": int(divider_top),
        "divider_bottom": int(divider_bottom),
        "top_bar_bottom": int(top_bar_bottom),
        "bottom_bar_top": int(bottom_bar_top),
        "shelf_x_min": int(x_min),
        "shelf_x_max": int(x_max),
        "divider_source": divider_source,
        "coverage_complete": divider_source == "red_bar" and bool(top_candidates) and bool(bottom_candidates),
        "span_width": int(span_w),
    }


def _connected_components(mask: np.ndarray, min_pixels: int = 35) -> List[np.ndarray]:
    """Fast 4-connected components returning (N, 2) array of (y, x) coordinates per blob."""
    h, w = mask.shape
    visited = np.zeros((h, w), dtype=bool)
    ys, xs = np.where(mask)
    components: List[np.ndarray] = []

    for start_y, start_x in zip(ys.tolist(), xs.tolist()):
        if visited[start_y, start_x]:
            continue
        visited[start_y, start_x] = True
        queue = deque([(start_y, start_x)])
        pts: List[Tuple[int, int]] = []
        while queue:
            cy, cx = queue.popleft()
            pts.append((cy, cx))
            if cy > 0 and mask[cy - 1, cx] and not visited[cy - 1, cx]:
                visited[cy - 1, cx] = True
                queue.append((cy - 1, cx))
            if cy + 1 < h and mask[cy + 1, cx] and not visited[cy + 1, cx]:
                visited[cy + 1, cx] = True
                queue.append((cy + 1, cx))
            if cx > 0 and mask[cy, cx - 1] and not visited[cy, cx - 1]:
                visited[cy, cx - 1] = True
                queue.append((cy, cx - 1))
            if cx + 1 < w and mask[cy, cx + 1] and not visited[cy, cx + 1]:
                visited[cy, cx + 1] = True
                queue.append((cy, cx + 1))
        if len(pts) >= min_pixels:
            components.append(np.asarray(pts, dtype=np.int32))
    return components


def _compute_tilt_from_points(pts_yx: np.ndarray) -> Tuple[float, bool]:
    """Compute deviation angle (degrees) from horizontal/vertical axes using PCA."""
    if len(pts_yx) < 20:
        return 0.0, False
    coords = pts_yx[:, ::-1].astype(np.float64)  # (x, y)
    centered = coords - coords.mean(axis=0, keepdims=True)
    cov = np.cov(centered, rowvar=False)
    eigvals, eigvecs = np.linalg.eigh(cov)
    major = eigvecs[:, int(np.argmax(eigvals))]
    minor = eigvecs[:, int(np.argmin(eigvals))]
    elongation = float(math.sqrt(max(eigvals.max(), 1e-6) / max(eigvals.min(), 1e-6)))
    if elongation < 1.25:
        return 0.0, False

    raw_angle = math.degrees(math.atan2(major[1], major[0]))  # -180..180
    # Distance to nearest 0 / 90 / -90 / 180 axis
    mod90 = abs(raw_angle) % 90.0
    tilt_deg = min(mod90, 90.0 - mod90)
    # Signed angle relative to nearest axis for optional deskewing
    nearest_axis = round(raw_angle / 90.0) * 90.0
    signed_tilt = raw_angle - nearest_axis
    is_tilted = tilt_deg >= 6.5 and elongation >= 1.20
    _ = minor
    return round(float(signed_tilt), 1), bool(is_tilted)


def _book_foreground_mask(rgb: np.ndarray) -> np.ndarray:
    """Highlight warm cardboard/book surfaces while excluding gray floor/wall & red shelf."""
    r = rgb[:, :, 0].astype(np.int16)
    g = rgb[:, :, 1].astype(np.int16)
    b = rgb[:, :, 2].astype(np.int16)

    red_frame = _red_frame_mask(rgb)
    luminance = 0.299 * r + 0.587 * g + 0.114 * b
    # Cardboard boxes have warm tan/brown hue (R > G > B), excluding bright cream/white walls & neutral gray floor
    warm_cardboard = (
        (r >= 85)
        & (g >= 65)
        & ((r - b) >= 24)
        & ((r - g) >= 5)
        & ((r - g) <= 46)
    )
    return warm_cardboard & (~red_frame) & (luminance >= 68) & (luminance <= 210)


def detect_book_objects(
    rgb: np.ndarray,
    tiers: Dict[str, Any],
    seed_qr_rects: Optional[List[List[int]]] = None,
) -> List[Dict[str, Any]]:
    """Detect individual book objects on Tier 1 and Tier 2 and estimate tilt."""
    h, w = rgb.shape[:2]
    # Downsample to ~240px width for fast, noise-resistant connected-components
    scale = min(1.0, 240.0 / max(w, 1))
    sw = max(32, int(round(w * scale)))
    sh = max(32, int(round(h * scale)))
    small_rgb = np.asarray(Image.fromarray(rgb).resize((sw, sh), Image.Resampling.BILINEAR), dtype=np.uint8)

    fg_small = _book_foreground_mask(small_rgb)
    red_small = _red_frame_mask(small_rgb)

    # Paint decoded QR sticker rects into fg_small (extended 3px upward) so white QR labels
    # stay fused with the cardboard book body above them instead of splitting into 2 objects.
    qr_protect = np.zeros_like(fg_small)
    for rect in seed_qr_rects or []:
        qx1 = max(0, int(round(rect[0] * scale)))
        qy1 = max(0, int(round(rect[1] * scale)) - 3)
        qx2 = min(sw - 1, int(round(rect[2] * scale)))
        qy2 = min(sh - 1, int(round(rect[3] * scale)) + 1)
        if qx2 > qx1 and qy2 > qy1:
            fg_small[qy1 : qy2 + 1, qx1 : qx2 + 1] = True
            qr_protect[qy1 : qy2 + 1, qx1 : qx2 + 1] = True

    # Clear outside shelf interior (inset slightly to ignore outer poles/side cardboard liners)
    inset_s = max(4, int(round(tiers["span_width"] * scale * 0.05)))
    x_min_s = max(0, int(round(tiers["shelf_x_min"] * scale)) + inset_s)
    x_max_s = min(sw - 1, int(round(tiers["shelf_x_max"] * scale)) - inset_s)
    if x_max_s > x_min_s + 10:
        fg_small[:, :x_min_s] = False
        fg_small[:, x_max_s + 1 :] = False

    # Suppress red bars + small margin
    div_top_s = max(0, int(round(tiers["divider_top"] * scale)) - 1)
    div_bot_s = min(sh - 1, int(round(tiers["divider_bottom"] * scale)) + 1)
    top_bot_s = max(0, int(round(tiers["top_bar_bottom"] * scale)) + 1)
    bot_top_s = min(sh - 1, int(round(tiers["bottom_bar_top"] * scale)) - 1)

    fg_small[:top_bot_s, :] = False
    fg_small[bot_top_s:, :] = False
    fg_small[div_top_s : div_bot_s + 1, :] = False

    # Separate touching side-by-side books along dark vertical shadow valleys
    gray_small = (
        0.299 * small_rgb[:, :, 0].astype(np.float32)
        + 0.587 * small_rgb[:, :, 1].astype(np.float32)
        + 0.114 * small_rgb[:, :, 2].astype(np.float32)
    )
    valley = np.zeros_like(fg_small)
    valley[:, 2:-2] = (
        (gray_small[:, 2:-2] + 8.0 < gray_small[:, :-4])
        & (gray_small[:, 2:-2] + 8.0 < gray_small[:, 4:])
    )

    # Bridge 1-2px gaps vertically (e.g. QR sticker), keep horizontal book gaps split
    closed = fg_small.copy()
    closed[1:-1, :] |= fg_small[:-2, :] & fg_small[2:, :]
    closed &= ~red_small
    closed &= (~valley) | qr_protect
    closed[div_top_s : div_bot_s + 1, :] = False

    min_area_small = max(40, int(sw * sh * 0.0020))
    components = _connected_components(closed, min_pixels=min_area_small)

    books: List[Dict[str, Any]] = []
    for pts in components:
        y1_s, x1_s = int(pts[:, 0].min()), int(pts[:, 1].min())
        y2_s, x2_s = int(pts[:, 0].max()), int(pts[:, 1].max())
        bw_s = x2_s - x1_s + 1
        bh_s = y2_s - y1_s + 1

        # Reject thin border slivers, giant background blobs, or side-wall cardboard liners on poles
        if bw_s < 10 or bh_s < 10:
            continue
        if bw_s > int(sw * 0.70):
            continue
        col_red_left = float(red_small[y1_s:y2_s + 1, max(0, x1_s - 4):max(1, x1_s)].mean()) if x1_s > 0 else 0.0
        col_red_right = float(red_small[y1_s:y2_s + 1, min(sw - 1, x2_s + 1):min(sw, x2_s + 5)].mean()) if x2_s + 1 < sw else 0.0
        near_pole = (
            (x1_s <= x_min_s + max(4, int(sw * 0.04)))
            or (x2_s >= x_max_s - max(4, int(sw * 0.04)))
            or col_red_left >= 0.35
            or col_red_right >= 0.35
        )
        if near_pole and bw_s < max(16, int(sw * 0.07)) and bh_s > bw_s * 1.8:
            continue

        x1 = max(0, int(round(x1_s / scale)))
        y1 = max(0, int(round(y1_s / scale)))
        x2 = min(w - 1, int(round((x2_s + 1) / scale)))
        y2 = min(h - 1, int(round((y2_s + 1) / scale)))
        cx = int((x1 + x2) / 2)
        cy = int((y1 + y2) / 2)

        level_number = 2 if cy < tiers["divider_y"] else 1
        signed_tilt, is_tilted = _compute_tilt_from_points(pts)

        books.append({
            "level_number": level_number,
            "bbox": [x1, y1, x2, y2],
            "center_x": cx,
            "center_y": cy,
            "width": x2 - x1,
            "height": y2 - y1,
            "tilt_angle_deg": signed_tilt,
            "is_tilted": is_tilted,
            "area_px": int((x2 - x1) * (y2 - y1)),
        })

    # Sort Tier 2 left-to-right, then Tier 1 left-to-right
    books.sort(key=lambda b: (-b["level_number"], b["center_x"]))
    return books


def _decode_qr_with_pyzbar(pil_img: Image.Image, encoding: str) -> List[Dict[str, Any]]:
    try:
        from pyzbar.pyzbar import ZBarSymbol, decode
    except ImportError:
        return []

    found: List[Dict[str, Any]] = []
    for code in decode(pil_img, symbols=[ZBarSymbol.QRCODE]):
        value = code.data.decode(encoding, errors="ignore").strip()
        if not value:
            continue
        polygon = getattr(code, "polygon", None) or []
        qr_tilt_deg = 0.0
        if len(polygon) >= 2:
            p0, p1 = polygon[0], polygon[1]
            edge_angle = math.degrees(math.atan2(p1.y - p0.y, p1.x - p0.x))
            nearest = round(edge_angle / 90.0) * 90.0
            qr_tilt_deg = round(edge_angle - nearest, 1)
        found.append({
            "qr_code": value,
            "left": int(code.rect.left),
            "top": int(code.rect.top),
            "width": int(code.rect.width),
            "height": int(code.rect.height),
            "qr_tilt_deg": qr_tilt_deg,
        })
    return found


def _decode_qr_with_cv2(rgb_crop: np.ndarray) -> List[Dict[str, Any]]:
    try:
        import cv2
    except ImportError:
        return []
    detector = cv2.QRCodeDetector()
    ok, decoded_info, points, _ = detector.detectAndDecodeMulti(rgb_crop)
    if not ok or points is None:
        return []
    found: List[Dict[str, Any]] = []
    for text, pts in zip(decoded_info, points):
        val = str(text or "").strip()
        if not val:
            continue
        xs = pts[:, 0]
        ys = pts[:, 1]
        x1, y1 = int(xs.min()), int(ys.min())
        x2, y2 = int(xs.max()), int(ys.max())
        found.append({
            "qr_code": val,
            "left": x1,
            "top": y1,
            "width": max(1, x2 - x1),
            "height": max(1, y2 - y1),
        })
    return found


def _decode_upscaled_region(
    pil_full: Image.Image,
    cx1: int,
    cy1: int,
    cx2: int,
    cy2: int,
    divider_y: int,
    encoding: str,
) -> List[Dict[str, Any]]:
    crop = pil_full.crop((cx1, cy1, cx2, cy2))
    gray_crop = ImageOps.autocontrast(ImageOps.grayscale(crop), cutoff=1)
    sharpened = gray_crop.filter(ImageFilter.SHARPEN)
    enhanced = ImageEnhance.Contrast(sharpened).enhance(1.6)
    upscaled = enhanced.resize((enhanced.width * 2, enhanced.height * 2), Image.Resampling.BICUBIC)
    hits = _decode_qr_with_pyzbar(upscaled, encoding)
    if not hits:
        hits = _decode_qr_with_cv2(np.asarray(upscaled.convert("RGB")))
    results: List[Dict[str, Any]] = []
    for hit in hits:
        hx = cx1 + int((hit["left"] + hit["width"] / 2) * 0.5)
        hy = cy1 + int((hit["top"] + hit["height"] / 2) * 0.5)
        results.append({
            "qr_code": hit["qr_code"],
            "center_x": hx,
            "center_y": hy,
            "rect": [
                cx1 + int(hit["left"] * 0.5),
                cy1 + int(hit["top"] * 0.5),
                cx1 + int((hit["left"] + hit["width"]) * 0.5),
                cy1 + int((hit["top"] + hit["height"]) * 0.5),
            ],
            "level_number": 2 if hy < divider_y else 1,
            "qr_tilt_deg": float(hit.get("qr_tilt_deg", 0.0)),
        })
    return results


def _decode_qrs_multi_stage(
    rgb: np.ndarray,
    books: List[Dict[str, Any]],
    divider_y: int,
    encoding: str = "utf-8",
) -> List[Dict[str, Any]]:
    """Decode QRs on full frame + enhanced/deskewed book crops, deduplicated by (qr_code, level)."""
    h, w = rgb.shape[:2]
    pil_full = Image.fromarray(rgb)
    raw_hits: List[Dict[str, Any]] = []

    # 1. Full-frame pass (original + contrast enhanced)
    for variant in (pil_full, ImageEnhance.Contrast(ImageOps.grayscale(pil_full)).enhance(1.6)):
        for hit in _decode_qr_with_pyzbar(variant, encoding):
            cx = hit["left"] + hit["width"] // 2
            cy = hit["top"] + hit["height"] // 2
            raw_hits.append({
                "qr_code": hit["qr_code"],
                "center_x": cx,
                "center_y": cy,
                "rect": [hit["left"], hit["top"], hit["left"] + hit["width"], hit["top"] + hit["height"]],
                "level_number": 2 if cy < divider_y else 1,
                "qr_tilt_deg": float(hit.get("qr_tilt_deg", 0.0)),
            })

    # 2. Per-book crop pass (boosts tilted/small QR codes, including stickers at bottom of standing books)
    for book in books:
        x1, y1, x2, y2 = book["bbox"]
        pad_x = max(10, int((x2 - x1) * 0.14))
        pad_top = max(8, int((y2 - y1) * 0.12))
        pad_bottom = max(28, int((y2 - y1) * 0.48))
        cx1, cy1 = max(0, x1 - pad_x), max(0, y1 - pad_top)
        cx2, cy2 = min(w, x2 + pad_x), min(h, y2 + pad_bottom)
        raw_hits.extend(_decode_upscaled_region(pil_full, cx1, cy1, cx2, cy2, divider_y, encoding))

    # 3. Tier-strip fallback: if a tier had no detected book boxes or no QR hits yet
    # (e.g. lying-down boxes missed by ONNX), upscale the full tier strip 2x.
    for level_num, ty1, ty2 in ((2, 0, min(h, divider_y + 20)), (1, max(0, divider_y - 20), h)):
        if ty2 - ty1 < 24:
            continue
        has_tier_books = any(b.get("level_number") == level_num for b in books)
        has_tier_hits = any(item["level_number"] == level_num for item in raw_hits)
        if has_tier_books and has_tier_hits:
            continue
        raw_hits.extend(_decode_upscaled_region(pil_full, 0, ty1, w, ty2, divider_y, encoding))

    deduped: Dict[Tuple[str, int], Dict[str, Any]] = {}
    for item in raw_hits:
        key = (item["qr_code"].casefold(), int(item["level_number"]))
        if key not in deduped:
            deduped[key] = item
    return list(deduped.values())


def analyze_shelf_frame(
    frame: Any,
    encoding: str = "utf-8",
    include_missing_qr: bool = False,
) -> Dict[str, Any]:
    """Full shelf camera pipeline: tier divider -> full-frame QRs -> book objects + tilt -> crop QRs."""
    rgb = _to_rgb_array(frame)
    tiers = detect_shelf_tiers(rgb)

    # Prefer trained YOLOv8 ONNX model when available; otherwise fall back to heuristic color/QR fusion
    books = _detect_books_onnx(rgb, tiers)
    if books is None:
        pil_full = Image.fromarray(rgb)
        seed_qr_rects: List[List[int]] = []
        for variant in (pil_full, ImageEnhance.Contrast(ImageOps.grayscale(pil_full)).enhance(1.6)):
            for hit in _decode_qr_with_pyzbar(variant, encoding):
                seed_qr_rects.append([hit["left"], hit["top"], hit["left"] + hit["width"], hit["top"] + hit["height"]])
        books = detect_book_objects(rgb, tiers, seed_qr_rects=seed_qr_rects)

    qr_items = _decode_qrs_multi_stage(rgb, books, tiers["divider_y"], encoding=encoding)

    # If a wide book region contains multiple QRs (adjacent touching books), split horizontally
    split_books: List[Dict[str, Any]] = []
    for book in books:
        x1, y1, x2, y2 = book["bbox"]
        margin = 16
        inside_qrs = sorted(
            [
                qr for qr in qr_items
                if qr["level_number"] == book["level_number"]
                and (x1 - margin) <= qr["center_x"] <= (x2 + margin)
                and (y1 - margin) <= qr["center_y"] <= (y2 + margin)
            ],
            key=lambda q: q["center_x"],
        )
        if len(inside_qrs) <= 1:
            split_books.append(book)
            continue
        y_span = max(q["center_y"] for q in inside_qrs) - min(q["center_y"] for q in inside_qrs)
        x_span = max(q["center_x"] for q in inside_qrs) - min(q["center_x"] for q in inside_qrs)
        if y_span > x_span and y_span > 24:
            q_sorted_y = sorted(inside_qrs, key=lambda q: q["center_y"])
            y_bounds = [y1]
            for i in range(len(q_sorted_y) - 1):
                y_bounds.append(int((q_sorted_y[i]["center_y"] + q_sorted_y[i + 1]["center_y"]) / 2))
            y_bounds.append(y2)
            for i in range(len(q_sorted_y)):
                sy1, sy2 = y_bounds[i], y_bounds[i + 1]
                split_books.append({
                    **book,
                    "bbox": [x1, sy1, x2, sy2],
                    "center_y": int((sy1 + sy2) / 2),
                    "height": max(1, sy2 - sy1),
                })
            continue
        boundaries = [x1]
        for i in range(len(inside_qrs) - 1):
            boundaries.append(int((inside_qrs[i]["center_x"] + inside_qrs[i + 1]["center_x"]) / 2))
        boundaries.append(x2)
        for i in range(len(inside_qrs)):
            sx1, sx2 = boundaries[i], boundaries[i + 1]
            split_books.append({
                **book,
                "bbox": [sx1, y1, sx2, y2],
                "center_x": int((sx1 + sx2) / 2),
                "width": max(1, sx2 - sx1),
            })

    books = split_books

    # Match each QR item to a book bounding box
    unmatched_qrs: List[Dict[str, Any]] = []
    matched_qr_keys: set[Tuple[str, int]] = set()
    enriched_books: List[Dict[str, Any]] = []

    for idx, book in enumerate(books, start=1):
        x1, y1, x2, y2 = book["bbox"]
        margin = 16
        matched_qr: Optional[Dict[str, Any]] = None
        for qr in qr_items:
            qkey = (qr["qr_code"].casefold(), qr["level_number"])
            if qkey in matched_qr_keys:
                continue
            if (x1 - margin) <= qr["center_x"] <= (x2 + margin) and (y1 - margin) <= qr["center_y"] <= (y2 + 28):
                matched_qr = qr
                matched_qr_keys.add(qkey)
                break
        if matched_qr is None:
            for qr in qr_items:
                qkey = (qr["qr_code"].casefold(), qr["level_number"])
                if qkey in matched_qr_keys or qr["level_number"] != book["level_number"]:
                    continue
                if (x1 - 12) <= qr["center_x"] <= (x2 + 12):
                    matched_qr = qr
                    matched_qr_keys.add(qkey)
                    qrect = qr["rect"]
                    x1 = min(x1, qrect[0])
                    y1 = min(y1, qrect[1])
                    x2 = max(x2, qrect[2])
                    y2 = max(y2, qrect[3])
                    book["bbox"] = [x1, y1, x2, y2]
                    break

        if matched_qr is None and not include_missing_qr:
            continue
        status = "OK" if matched_qr else "MISSING_QR"
        box_tilt = float(book["tilt_angle_deg"])
        qr_tilt = float(matched_qr.get("qr_tilt_deg", 0.0)) if matched_qr else 0.0
        # Prefer physical box tilt; only fall back to QR polygon tilt when strongly tilted (>= 13deg)
        # to avoid perspective distortion near frame edges falsely flagging upright books.
        use_qr_tilt = abs(qr_tilt) >= 13.0 and abs(qr_tilt) > abs(box_tilt)
        effective_tilt = qr_tilt if use_qr_tilt else box_tilt
        effective_is_tilted = bool(book["is_tilted"]) or abs(qr_tilt) >= 13.0
        enriched_books.append({
            "book_index": idx,
            "level_number": book["level_number"],
            "bbox": book["bbox"],
            "center_x": book["center_x"],
            "center_y": book["center_y"],
            "is_tilted": effective_is_tilted,
            "tilt_angle_deg": round(effective_tilt, 1),
            "qr_code": matched_qr["qr_code"] if matched_qr else None,
            "status": status,
        })

    for qr in qr_items:
        qkey = (qr["qr_code"].casefold(), qr["level_number"])
        if qkey not in matched_qr_keys:
            unmatched_qrs.append(qr)
            enriched_books.append({
                "book_index": len(enriched_books) + 1,
                "level_number": qr["level_number"],
                "bbox": qr["rect"],
                "center_x": qr["center_x"],
                "center_y": qr["center_y"],
                "is_tilted": False,
                "tilt_angle_deg": 0.0,
                "qr_code": qr["qr_code"],
                "status": "QR_ONLY",
            })

    summary = {
        "total_books": len(enriched_books),
        "ok_count": sum(1 for b in enriched_books if b["status"] in ("OK", "QR_ONLY")),
        "missing_qr_count": sum(1 for b in enriched_books if b["status"] == "MISSING_QR"),
        "tilted_count": sum(1 for b in enriched_books if b["is_tilted"]),
        "tier_1_count": sum(1 for b in enriched_books if b["level_number"] == 1),
        "tier_2_count": sum(1 for b in enriched_books if b["level_number"] == 2),
    }

    return {
        "tiers": tiers,
        "books": enriched_books,
        "qr_items": qr_items,
        "unmatched_qrs": unmatched_qrs,
        "summary": summary,
    }


def draw_debug_overlay(frame: Any, analysis: Dict[str, Any]) -> Image.Image:
    """Draw tier divider line, book boxes, tilt status, and QR/missing-QR labels."""
    rgb = _to_rgb_array(frame)
    img = Image.fromarray(rgb)
    draw = ImageDraw.Draw(img)
    tiers = analysis["tiers"]

    # Draw Tier divider line
    dy = tiers["divider_y"]
    w = tiers["frame_width"]
    draw.line([(0, dy), (w, dy)], fill=(0, 220, 255), width=3)
    draw.text((12, max(4, dy - 18)), f"TIER 2 (ABOVE) | divider y={dy} ({tiers['divider_source']})", fill=(0, 220, 255))
    draw.text((12, min(tiers["frame_height"] - 18, dy + 6)), "TIER 1 (BELOW)", fill=(0, 220, 255))

    for book in analysis["books"]:
        x1, y1, x2, y2 = book["bbox"]
        if book["status"] == "MISSING_QR":
            color = (239, 68, 68)  # Red
        elif book["is_tilted"]:
            color = (245, 158, 11)  # Amber
        else:
            color = (34, 197, 94)  # Green

        draw.rectangle([x1, y1, x2, y2], outline=color, width=3)
        parts = [f"T{book['level_number']} #{book['book_index']}"]
        if book["qr_code"]:
            parts.append(book["qr_code"])
        else:
            parts.append("NO_QR")
        if book["is_tilted"]:
            parts.append(f"TILT {book['tilt_angle_deg']}deg")
        label = " | ".join(parts)
        draw.rectangle([x1, max(0, y1 - 16), min(w, x1 + len(label) * 7 + 8), y1], fill=color)
        draw.text((x1 + 4, max(0, y1 - 14)), label, fill=(255, 255, 255))

    return img
