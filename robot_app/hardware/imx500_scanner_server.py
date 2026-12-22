from __future__ import annotations

import argparse
import base64
import io
import json
import math
import os
import threading
import time
import uuid
from collections import deque
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from socketserver import StreamRequestHandler, ThreadingTCPServer
from typing import Any

from hardware.qr_code_reader import decode_qr_codes
from hardware.shelf_vision import analyze_shelf_frame, draw_debug_overlay


def _imx500_cameras() -> list[tuple[int, dict[str, Any]]]:
    from picamera2 import Picamera2

    camera_info = Picamera2.global_camera_info()
    return [
        (index, info)
        for index, info in enumerate(camera_info)
        if "imx500" in str(info.get("Model", info.get("model", ""))).lower()
    ]


class CameraFrames:
    """Owns the camera once and shares its frames with streaming and barcode scans."""

    def __init__(
        self,
        width: int = 1280,
        height: int = 720,
        jpeg_quality: int = 75,
        fps: float = 10.0,
    ):
        self.width = width
        self.height = height
        self.jpeg_quality = jpeg_quality
        self.fps = max(fps, 1.0)
        self._condition = threading.Condition()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._frame: Any = None
        self._jpeg: bytes | None = None
        self._sequence = 0
        self._obstacle_detections: list[dict[str, Any]] = []
        self._obstacle_model_error: str | None = None
        self._error: str | None = None
        self.obstacle_threshold = min(max(float(os.getenv("LIBOT_IMX500_OBSTACLE_THRESHOLD", "0.55")), 0.0), 1.0)
        self._last_inference: dict[str, Any] | None = None

    def start(self) -> None:
        with self._condition:
            if self._thread is not None:
                return
            self._thread = threading.Thread(target=self._capture_loop, name="imx500-capture", daemon=True)
            self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        with self._condition:
            self._condition.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=5)

    def wait_for_frame(self, after_sequence: int = -1, timeout: float = 5.0) -> tuple[int, Any, bytes]:
        self.start()
        deadline = time.monotonic() + max(timeout, 0.0)
        with self._condition:
            while self._sequence <= after_sequence or self._jpeg is None:
                if self._error:
                    raise RuntimeError(self._error)
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("Timed out waiting for an IMX500 frame.")
                self._condition.wait(remaining)
            return self._sequence, self._frame, self._jpeg

    def probe(self) -> dict[str, Any]:
        try:
            cameras = _imx500_cameras()
            return {"status": "ok", "device": "imx500", "camera_count": len(cameras)} if cameras else {
                "status": "error", "message": "No IMX500 AI Camera was detected."
            }
        except Exception as exc:
            return {"status": "error", "message": str(exc)}

    def capture(self) -> dict[str, Any]:
        sequence, _, jpeg = self.wait_for_frame(timeout=5.0)
        return {"status": "captured", "sequence": sequence, "image_base64": base64.b64encode(jpeg).decode("ascii")}

    def inspect_shelf(
        self,
        with_overlay: bool = False,
        save_raw_dir: str | None = None,
        file_prefix: str = "shelf",
    ) -> dict[str, Any]:
        sequence, frame, raw_jpeg = self.wait_for_frame(timeout=5.0)
        saved_path: str | None = None
        if save_raw_dir:
            try:
                from pathlib import Path
                target_dir = Path(save_raw_dir)
                target_dir.mkdir(parents=True, exist_ok=True)
                stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
                safe_prefix = "".join(c if c.isalnum() or c in "-_" else "_" for c in file_prefix)[:40] or "shelf"
                out_file = target_dir / f"{safe_prefix}_{stamp}_f{sequence}.jpg"
                out_file.write_bytes(raw_jpeg)
                saved_path = str(out_file)
            except Exception:
                saved_path = None

        analysis = analyze_shelf_frame(frame)
        result: dict[str, Any] = {
            "status": "ok",
            "sequence": sequence,
            "tiers": analysis["tiers"],
            "books": analysis["books"],
            "summary": analysis["summary"],
        }
        if saved_path:
            result["saved_raw_path"] = saved_path
        if with_overlay:
            overlay = draw_debug_overlay(frame, analysis)
            buf = io.BytesIO()
            overlay.save(buf, format="JPEG", quality=88)
            result["overlay_jpeg"] = buf.getvalue()
        return result

    def capture_obstacle(self) -> dict[str, Any]:
        with self._condition:
            sequence = self._sequence
        deadline = time.monotonic() + 8.0
        result = None
        while time.monotonic() < deadline:
            try:
                self.wait_for_frame(after_sequence=sequence, timeout=max(0.1, deadline - time.monotonic()))
            except TimeoutError:
                if result is None:
                    raise
                break
            with self._condition:
                sequence = self._sequence
                result = {"status": "captured", "sequence": sequence,
                          "image_base64": base64.b64encode(self._jpeg).decode("ascii"),
                          "detections": list(self._obstacle_detections), "width": self.width,
                          "model_error": self._obstacle_model_error}
            if not result["model_error"] or "unavailable (ValueError)" not in result["model_error"]:
                break
        if result is None:
            raise TimeoutError("No camera frame available for obstacle evidence.")
        return result

    def scan(
        self,
        timeout_sec: float,
        scan_type: str = "BARCODE",
        multiple: bool = False,
        quiet_period_sec: float = 0.75,
    ) -> dict[str, Any]:
        started = time.monotonic()
        sequence = -1
        try:
            deadline = started + max(timeout_sec, 0.0)
            last_new_code_at = started
            items: dict[tuple[str, int], dict[str, Any]] = {}
            while time.monotonic() <= deadline:
                remaining = deadline - time.monotonic()
                sequence, frame, _ = self.wait_for_frame(sequence, min(max(remaining, 0.05), 2.0))
                if str(scan_type).upper() == "QR":
                    for item in decode_qr_codes(frame):
                        key = (item["qr_code"].casefold(), item["level_number"])
                        if key not in items:
                            items[key] = item
                            last_new_code_at = time.monotonic()
                    if multiple and items and time.monotonic() - last_new_code_at >= max(quiet_period_sec, 0.1):
                        break
                    if not multiple and items:
                        return {"status": "scanned", "value": next(iter(items.values()))["qr_code"], "source": "imx500"}
                else:
                    from PIL import Image
                    from pyzbar.pyzbar import decode

                    for code in decode(Image.fromarray(frame)):
                        value = code.data.decode("utf-8", errors="ignore").strip()
                        if value:
                            return {"status": "scanned", "value": value, "source": "imx500"}
            if multiple:
                result_items = list(items.values())
                return {
                    "status": "scanned" if result_items else "no_data",
                    "value": None,
                    "items": result_items,
                    "source": "imx500",
                    "duration_ms": int((time.monotonic() - started) * 1000),
                }
            return {"status": "timeout", "value": None, "source": "imx500"}
        except TimeoutError:
            return {"status": "timeout", "value": None, "source": "imx500"}
        except Exception as exc:
            return {"status": "error", "value": None, "source": "imx500", "message": str(exc)}

    def _capture_loop(self) -> None:
        camera = None
        try:
            from picamera2 import Picamera2
            from PIL import Image

            cameras = _imx500_cameras()
            if not cameras:
                raise RuntimeError("No IMX500 AI Camera was detected.")
            detector = None
            intrinsics = None
            try:
                from picamera2.devices import IMX500
                from picamera2.devices.imx500 import NetworkIntrinsics
                model = os.getenv("LIBOT_IMX500_OBSTACLE_MODEL", "/usr/share/imx500-models/imx500_network_ssd_mobilenetv2_fpnlite_320x320_pp.rpk")
                detector = IMX500(model)
                intrinsics = detector.network_intrinsics or NetworkIntrinsics()
                intrinsics.task = "object detection"
                if intrinsics.labels is None:
                    from pathlib import Path
                    intrinsics.labels = Path(__file__).with_name("coco_labels.txt").read_text(encoding="utf-8").splitlines()
                intrinsics.update_with_defaults()
                camera_index = detector.camera_num
            except Exception as exc:
                self._obstacle_model_error = f"IMX500 obstacle model unavailable ({type(exc).__name__})."
                detector = None
                camera_index = cameras[0][0]
            camera = Picamera2(camera_index)
            camera.configure(camera.create_preview_configuration(
                # Picamera2's RGB888 array is BGR-ordered; BGR888 yields RGB bytes for Pillow.
                main={"size": (self.width, self.height), "format": "BGR888"}
            ))
            camera.start()
            while not self._stop.is_set():
                captured_at = time.monotonic()
                request = camera.capture_request()
                try:
                    frame = request.make_array("main")
                    detections = []
                    model_error = self._obstacle_model_error
                    if detector is not None:
                        try:
                            metadata = request.get_metadata()
                            outputs = detector.get_outputs(metadata, add_batch=True)
                            if outputs is None:
                                raise ValueError("Inference output unavailable for this frame")
                            labels = intrinsics.labels
                            if intrinsics.ignore_dash_labels:
                                labels = [label for label in labels if label and label != "-"]
                            boxes, scores, classes = outputs[0][0], outputs[1][0], outputs[2][0]
                            input_w, input_h = detector.get_input_size()
                            if intrinsics.bbox_normalization:
                                boxes = boxes / input_h
                            if intrinsics.bbox_order == "xy":
                                boxes = boxes[:, [1, 0, 3, 2]]
                            for box, score, category in zip(boxes, scores, classes):
                                score, category = float(score), int(category)
                                if score < self.obstacle_threshold or not 0 <= category < len(labels) or labels[category] == "-":
                                    continue
                                x, y, w, h = detector.convert_inference_coords(box, metadata, camera)
                                detections.append({"label": labels[category], "confidence": score,
                                                   "box": [int(x), int(y), int(w), int(h)]})
                            model_error = None
                        except Exception as exc:
                            model_error = f"IMX500 inference unavailable ({type(exc).__name__})."
                finally:
                    request.release()
                output = io.BytesIO()
                Image.fromarray(frame).save(output, format="JPEG", quality=self.jpeg_quality)
                jpeg = output.getvalue()
                with self._condition:
                    self._frame = frame
                    self._jpeg = jpeg
                    self._obstacle_detections = detections
                    self._obstacle_model_error = model_error
                    self._sequence += 1
                    self._condition.notify_all()
                self._stop.wait(max(0.0, (1.0 / self.fps) - (time.monotonic() - captured_at)))
        except Exception as exc:
            with self._condition:
                self._error = str(exc)
                self._condition.notify_all()
        finally:
            if camera is not None:
                try:
                    camera.stop()
                    camera.close()
                except Exception:
                    pass


class ScannerRequestHandler(StreamRequestHandler):
    @staticmethod
    def _handle_inspect_shelf(camera: CameraFrames, payload: Dict[str, Any]) -> Dict[str, Any]:
        result = camera.inspect_shelf(
            with_overlay=bool(payload.get("with_overlay", True)),
            save_raw_dir=str(payload["save_raw_dir"]) if payload.get("save_raw_dir") else None,
            file_prefix=str(payload.get("file_prefix") or "shelf"),
        )
        overlay_jpeg = result.pop("overlay_jpeg", None)
        if overlay_jpeg is not None:
            result["image_base64"] = base64.b64encode(overlay_jpeg).decode("ascii")
        return result

    @staticmethod
    def _handle_scan(camera: CameraFrames, payload: Dict[str, Any]) -> Dict[str, Any]:
        try:
            timeout_sec = min(max(float(payload.get("timeout_sec", 5)), 0.0), 120.0)
            quiet_period_sec = min(max(float(payload.get("quiet_period_sec", 0.75)), 0.1), 5.0)
        except (TypeError, ValueError):
            return {"status": "error", "message": "timeout_sec and quiet_period_sec must be numeric."}
        scan_type = str(payload.get("scan_type", "BARCODE")).upper()
        if scan_type not in {"BARCODE", "QR", "RFID", "CAMERA"}:
            return {"status": "error", "message": f"Unsupported scan_type '{scan_type}'."}
        return camera.scan(timeout_sec, scan_type, bool(payload.get("multiple", False)), quiet_period_sec)

    _COMMAND_HANDLERS: Dict[str, Any] = {
        "ping": lambda camera, _payload: camera.probe(),
        "capture_obstacle": lambda camera, _payload: camera.capture_obstacle(),
        "capture": lambda camera, _payload: camera.capture(),
        "inspect_shelf": _handle_inspect_shelf.__func__,
        "scan": _handle_scan.__func__,
    }

    def handle(self) -> None:
        camera: CameraFrames = self.server.camera  # type: ignore[attr-defined]
        try:
            request = self.rfile.readline(65536)
            payload = json.loads(request.decode("utf-8")) if request else {}
            if not isinstance(payload, dict):
                response = {"status": "error", "message": "Request must be a JSON object."}
            else:
                handler = self._COMMAND_HANDLERS.get(str(payload.get("command") or ""))
                response = handler(camera, payload) if handler else {"status": "error", "message": "Unsupported scanner command."}
        except Exception as exc:
            response = {"status": "error", "message": str(exc)}
        self.wfile.write(json.dumps(response, ensure_ascii=False).encode("utf-8") + b"\n")


class ScannerServer(ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, address: tuple[str, int], camera: CameraFrames):
        self.camera = camera
        super().__init__(address, ScannerRequestHandler)


class CameraStreamHandler(BaseHTTPRequestHandler):
    server_version = "LiBotCamera/1.0"

    def do_GET(self) -> None:
        server: CameraStreamServer = self.server  # type: ignore[assignment]
        if server.token and self.headers.get("Authorization") != f"Bearer {server.token}":
            self.send_error(401, "Camera stream token is missing or invalid.")
            return
        if self.path == "/health":
            payload = json.dumps(server.camera.probe()).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)
            return
        if self.path == "/snapshot.jpg":
            try:
                _, _, jpeg = server.camera.wait_for_frame(timeout=5)
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpeg)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpeg)
            except Exception as exc:
                self.send_error(503, str(exc))
            return
        if self.path == "/inspect-shelf":
            try:
                result = server.camera.inspect_shelf(with_overlay=False)
                payload = json.dumps(result, ensure_ascii=False).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(payload)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(payload)
            except Exception as exc:
                self.send_error(503, str(exc))
            return
        if self.path == "/inspect-shelf.jpg":
            try:
                result = server.camera.inspect_shelf(with_overlay=True)
                jpeg = result["overlay_jpeg"]
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpeg)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpeg)
            except Exception as exc:
                self.send_error(503, str(exc))
            return
        if self.path != "/stream.mjpg":
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
        self.send_header("Pragma", "no-cache")
        self.end_headers()
        sequence = -1
        try:
            while True:
                sequence, _, jpeg = server.camera.wait_for_frame(sequence, timeout=10)
                self.wfile.write(
                    b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                    + str(len(jpeg)).encode("ascii") + b"\r\n\r\n" + jpeg + b"\r\n"
                )
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:
            print(f"Camera stream ended: {exc}", flush=True)

    def log_message(self, format: str, *args: Any) -> None:
        print(f"Camera HTTP {self.address_string()}: {format % args}", flush=True)


class CameraStreamServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, address: tuple[str, int], camera: CameraFrames, token: str | None):
        self.camera = camera
        self.token = token
        super().__init__(address, CameraStreamHandler)


def main() -> None:
    parser = argparse.ArgumentParser(description="Host scanner and realtime stream for the LiBot IMX500 AI Camera.")
    parser.add_argument("--host", default="127.0.0.1", help="Barcode scanner TCP bind address.")
    parser.add_argument("--port", type=int, default=9011, help="Barcode scanner TCP port.")
    parser.add_argument("--stream-host", default="0.0.0.0", help="Realtime camera HTTP bind address.")
    parser.add_argument("--stream-port", type=int, default=9012, help="Realtime camera HTTP port.")
    parser.add_argument("--stream-fps", type=float, default=10.0, help="MJPEG frame rate (default: 10).")
    parser.add_argument("--stream-token", default=os.getenv("LIBOT_CAMERA_STREAM_TOKEN"))
    args = parser.parse_args()

    try:
        from hardware.shelf_vision import _get_onnx_session
        _get_onnx_session()
    except Exception:
        pass

    camera = CameraFrames(fps=args.stream_fps)
    scanner = ScannerServer((args.host, args.port), camera)
    stream = CameraStreamServer((args.stream_host, args.stream_port), camera, args.stream_token)
    stream_thread = threading.Thread(target=stream.serve_forever, name="camera-http", daemon=True)
    stream_thread.start()
    print(f"IMX500 scanner listening on {args.host}:{args.port}", flush=True)
    print(f"IMX500 realtime stream listening on {args.stream_host}:{args.stream_port}", flush=True)
    if not args.stream_token and args.stream_host not in {"127.0.0.1", "::1", "localhost"}:
        print("WARNING: realtime camera stream has no token; restrict port 9012 to the backend host.", flush=True)
    try:
        scanner.serve_forever()
    finally:
        scanner.server_close()
        stream.shutdown()
        stream.server_close()
        camera.stop()


if __name__ == "__main__":
    main()
