from __future__ import annotations

import json
import logging
import math
import os
import socket
import threading
import time
import uuid
from typing import Any, Dict, Optional
from urllib.parse import urlparse

from core.context import RobotContext
from hardware.barcode_scanner import BarcodeScanner
from steps.base_step import BaseStep

logger = logging.getLogger(__name__)


class ScanStep(BaseStep):
    """Step Type: SCAN"""

    def __init__(self, config: Optional[Dict[str, Any]] = None):
        super().__init__(config)
        self.sensor = self.config.get("sensor", "camera")
        self.scan_type = str(self.config.get("scan_type", "BARCODE")).upper()
        self.target_type = str(self.config.get("target_type", "BOOK")).upper()
        self.continuous = bool(self.config.get("continuous", False))
        self.timeout_sec = float(self.config.get("timeout_sec", 5.0))
        self.context_key = self.config.get("context_key", "scan_input")
        self.output_key = self.config.get("output_key", "scanned_code")
        self.expected_prefix = self.config.get("expected_prefix")
        self.expected_value = self.config.get("expected_value")
        scanner_settings = {
            "device": self.config.get("device", self.sensor),
            "mock_value": self.config.get("mock_value"),
            "encoding": self.config.get("encoding", "utf-8"),
            "baudrate": self.config.get("baudrate", 9600),
            "quiet_period_sec": self.config.get("quiet_period_sec", 0.75),
        }
        self.scanner = BarcodeScanner(scanner_settings)
    def execute(self, context: RobotContext) -> Any:
        op = str(self.config.get("operation") or self.config.get("action") or self.name or "").upper()
        if op == "SWEEP_AND_SCAN_SHELF" or self.config.get("sweep_shelf"):
            return self._sweep_and_scan_shelf(context)
        if not self.config.get("_inventory_shelf_scan"):
            return self._scan_once(context)
        if context.get("workflow_cancelled") or context.get("low_battery_preempt_requested"):
            from hardware.inventory_detection import finish_inventory_detection
            finish_inventory_detection(context, sweep_completed=False)
            return {"status": "error", "type": "SCAN", "scan_status": "FAILED", "message": "Inventory scan cancelled."}
        self._start_inventory_detection(context)
        result = self._scan_once(context)
        if result.get("status") != "scanned":
            from hardware.inventory_detection import finish_inventory_detection
            finish_inventory_detection(context, sweep_completed=False)
            return result
        previous = context.get("inventory_scanned_items")
        if not isinstance(previous, list):
            from hardware.inventory_detection import finish_inventory_detection
            finish_inventory_detection(context, sweep_completed=False)
            return {"status": "error", "type": "SCAN", "scan_status": "FAILED", "message": "Inventory scan state is missing."}
        items = list(previous)
        seen = {(item["qr_code"].casefold(), item["level_number"]) for item in items}
        for item in result.get("scanned_items", []):
            key = (item["qr_code"].casefold(), item["level_number"])
            if key not in seen:
                seen.add(key)
                items.append(item)
        context.set("inventory_scanned_items", items)
        if context.get("inventory_scan_complete") and not items:
            from hardware.inventory_detection import finish_inventory_detection
            finish_inventory_detection(context, sweep_completed=False)
            return {"status": "error", "type": "SCAN", "scan_status": "FAILED",
                    "message": "No books were read across the shelf; inventory cannot be verified safely."}
        result["scanned_items"] = items
        result["scanned_count"] = len(items)
        result["scan_status"] = "COMPLETED" if items else "NO_DATA"
        context.set("last_scan", result)
        if context.get("inventory_scan_complete"):
            from hardware.inventory_detection import finish_inventory_detection
            visual_check = finish_inventory_detection(context, sweep_completed=True)
            if visual_check is not None:
                result["visual_check_status"] = visual_check.get("status")
        return result

    def _start_inventory_detection(self, context: RobotContext) -> None:
        runtime_id = str(context.get("runtime_id") or "real").lower()
        if runtime_id == "sim":
            return

        shelf = context.get("current_shelf")
        if not isinstance(shelf, dict):
            return
        shelf_id = str(shelf.get("shelf_id") or "")
        current = context.get("_inventory_detection_reporter")
        if current is not None and str(getattr(current, "shelf_id", "")) == shelf_id:
            return
        if current is not None:
            from hardware.inventory_detection import finish_inventory_detection
            finish_inventory_detection(context, sweep_completed=False)

        detector = self.config.get("_inventory_visual_detector")
        detector = detector if isinstance(detector, dict) else {}
        backend_base_url = str(
            os.getenv("LIBOT_BACKEND_URL")
            or detector.get("backend_base_url")
            or self.config.get("backend_base_url")
            or context.get("backend_base_url")
            or ""
        ).strip().rstrip("/")
        job_id = str(context.get("job_id") or context.get("task_id") or "")
        execution_id = str(context.get("execution_id") or job_id)
        try:
            threshold = float(detector.get("threshold", 0.70))
        except (TypeError, ValueError):
            threshold = 0.70
        from hardware.inventory_detection import InventoryDetectionReporter
        reporter = InventoryDetectionReporter(
            scanner_device=str(detector.get("device") or self.config.get("device") or ""),
            backend_base_url=backend_base_url,
            job_id=job_id,
            execution_id=execution_id,
            shelf_id=shelf_id,
            shelf_code=str(shelf.get("shelf_code") or shelf.get("shelf_name") or shelf_id),
            threshold=threshold,
            mqtt_transport=self.config.get("_mqtt_transport"),
        )
        context.set("_inventory_detection_reporter", reporter)
        reporter.start()

    def _scan_once(self, context: RobotContext) -> Any:
        started_at = time.monotonic()
        default_queue = "patrol_observation_queue" if self.sensor == "patrol_observation" else "scan_queue"
        queue_key = str(self.config.get("queue_key", default_queue))
        runtime_id = str(context.get("runtime_id", "") or "").lower()
        context_value = context.pop_next(queue_key) if runtime_id == "sim" else None
        if runtime_id != "sim" and self.sensor != "patrol_observation":
            # Legacy one-step callers that do not name a runtime may inject an
            # explicit test/manual value; dispatched jobs always set runtime_id.
            context_value = context.get(self.context_key) if not runtime_id else None
        if context_value is None and self.sensor == "patrol_observation":
            context_value = context.get(self.context_key)
        scan_result = self._from_context(context_value)
        if scan_result is None and (runtime_id == "sim" or self.sensor == "patrol_observation"):
            scan_result = {"status": "timeout", "value": None, "source": "simulated" if runtime_id == "sim" else self.sensor}
        if scan_result is None:
            scan_result = self.scanner.scan(
                self.timeout_sec,
                scan_type=self.scan_type,
                multiple=self.continuous and self.scan_type == "QR" and self.target_type == "BOOK",
            )

        if self.scan_type == "QR" and self.target_type == "BOOK":
            return self._execute_qr_book_scan(scan_result, context, started_at)

        value = scan_result.get("value")
        expected_value = self.resolve(context, self.expected_value) if self.expected_value is not None else None
        validation_error = (
            "Expected scan value could not be resolved."
            if self.expected_value is not None and expected_value in (None, "")
            else self._validate(value, expected_value)
        )
        status = scan_result.get("status", "timeout")
        if validation_error is not None:
            status = "error"

        payload = {
            "status": status,
            "type": "SCAN",
            "sensor": self.sensor,
            "result": value if value is not None else "no_data",
            "value": value,
            "source": scan_result.get("source", self.sensor),
            "message": validation_error or scan_result.get("message"),
            "duration_ms": int((time.monotonic() - started_at) * 1000),
        }
        context.set("last_scan", payload)
        if status == "scanned":
            context.set(self.output_key, value)
        return payload

    def _from_context(self, context_value: Any) -> Optional[Dict[str, Any]]:
        if context_value in (None, ""):
            return None
        if isinstance(context_value, list):
            return {"status": "scanned", "items": context_value, "source": self.context_key}
        if isinstance(context_value, dict):
            value = context_value.get("items", context_value.get("scanned_items",
                    context_value.get("value", context_value.get("result"))))
            if value is None and self.sensor == "patrol_observation":
                value = context_value
            return {
                "status": context_value.get("status", "scanned"),
                "value": value,
                "items": value if isinstance(value, list) else context_value.get("items"),
                "source": self.context_key,
                "message": context_value.get("message"),
            }
        return {
            "status": "scanned",
            "value": str(context_value),
            "source": self.context_key,
        }

    def _execute_qr_book_scan(
        self,
        scan_result: Dict[str, Any],
        context: RobotContext,
        started_at: float,
    ) -> Dict[str, Any]:
        raw_items = scan_result.get("items")
        if raw_items is None:
            raw_items = scan_result.get("value")
        if raw_items is None:
            raw_items = []
        if isinstance(raw_items, (str, dict)):
            raw_items = [raw_items]
        if not isinstance(raw_items, list):
            return self._qr_scan_error("QR scanner returned an invalid item list.", started_at, scan_result)

        items: list[dict[str, Any]] = []
        seen: set[tuple[str, int]] = set()
        for raw_item in raw_items:
            if isinstance(raw_item, str):
                qr_code, level_number = raw_item.strip(), 1
                center_x = center_y = None
            elif isinstance(raw_item, dict):
                qr_code = str(raw_item.get("qr_code", raw_item.get("qrCode", raw_item.get("value", "")))).strip()
                center_x = raw_item.get("center_x", raw_item.get("centerX"))
                center_y = raw_item.get("center_y", raw_item.get("centerY"))
                level_number = raw_item.get("level_number", raw_item.get("levelNumber"))
                if level_number is None and isinstance(center_y, (int, float)):
                    level_number = 2 if center_y < 360 else 1
                if level_number is None:
                    level_number = 1
            else:
                return self._qr_scan_error("QR scanner returned an item with an invalid shape.", started_at, scan_result)

            if not qr_code:
                continue
            try:
                level_number = int(level_number)
            except (TypeError, ValueError):
                return self._qr_scan_error("QR item has an invalid level number.", started_at, scan_result)
            if level_number not in (1, 2):
                return self._qr_scan_error("QR item level number must be 1 or 2.", started_at, scan_result)
            validation_error = self._validate(qr_code)
            if validation_error:
                return self._qr_scan_error(validation_error, started_at, scan_result)
            key = (qr_code.casefold(), level_number)
            if key in seen:
                continue
            seen.add(key)
            items.append({
                "qr_code": qr_code,
                "level_number": level_number,
                "center_x": center_x,
                "center_y": center_y,
            })

        scanner_status = str(scan_result.get("status", "timeout")).lower()
        if scanner_status == "error":
            return self._qr_scan_error(scan_result.get("message") or "QR camera scan failed.", started_at, scan_result)

        scan_status = "COMPLETED" if items else "NO_DATA"
        payload = {
            "status": "scanned",
            "type": "SCAN",
            "sensor": self.sensor,
            "scan_type": "QR",
            "target_type": "BOOK",
            "scan_status": scan_status,
            "result": items if items else "no_data",
            "value": None,
            "scanned_items": items,
            "scanned_count": len(items),
            "source": scan_result.get("source", self.sensor),
            "message": scan_result.get("message"),
            "duration_ms": int((time.monotonic() - started_at) * 1000),
        }
        context.set("last_scan", payload)
        context.set(self.output_key, items)
        return payload

    def _qr_scan_error(self, message: str, started_at: float, scan_result: Dict[str, Any]) -> Dict[str, Any]:
        payload = {
            "status": "error",
            "type": "SCAN",
            "sensor": self.sensor,
            "scan_type": "QR",
            "target_type": "BOOK",
            "scan_status": "FAILED",
            "result": "error",
            "value": None,
            "scanned_items": [],
            "scanned_count": 0,
            "source": scan_result.get("source", self.sensor),
            "message": str(message),
            "duration_ms": int((time.monotonic() - started_at) * 1000),
        }
        return payload

    def _validate(self, value: Any, expected_value: Any = None) -> Optional[str]:
        if value in (None, ""):
            return None
        if expected_value is not None and str(value) != str(expected_value):
            return "Scanned barcode does not match the selected book."
        if self.expected_prefix and not str(value).startswith(str(self.expected_prefix)):
            return f"Scanned value does not start with expected prefix '{self.expected_prefix}'."
        return None

    def _sweep_and_scan_shelf(self, context: RobotContext) -> Dict[str, Any]:
        started_at = time.monotonic()
        shelf = context.get("current_shelf")
        if not isinstance(shelf, dict):
            return {
                "status": "error",
                "type": "SCAN",
                "scan_status": "FAILED",
                "message": "current_shelf is missing from context.",
            }

        start_ep = shelf.get("start_endpoint") or shelf.get("endpoint") or {}
        end_ep = shelf.get("end_endpoint") or start_ep
        try:
            sx, sy = float(start_ep["x"]), float(start_ep["y"])
            stheta = float(start_ep.get("theta", 0.0))
            ex, ey = float(end_ep["x"]), float(end_ep["y"])
        except (KeyError, TypeError, ValueError):
            return {
                "status": "error",
                "type": "SCAN",
                "scan_status": "FAILED",
                "message": "Shelf start/end coordinates are invalid.",
            }

        step_width_m = max(0.15, float(self.config.get("step_width_m", 0.35)))
        settle_sec = max(0.7, float(self.config.get("settle_ms", 700)) / 1000.0)
        burst_frames = max(1, int(self.config.get("burst_frames", 3)))
        length = math.hypot(ex - sx, ey - sy)
        segments = 1 if length < 0.05 else max(1, math.ceil(length / step_width_m) + 1)

        shelf_motion = self.config.get("_shelf_motion")
        if shelf_motion is None and self.config.get("_runtime_gateway") is not None:
            from hardware.shelf_motion import ShelfMotionController
            shelf_motion = ShelfMotionController(
                self.config.get("_runtime_gateway"),
                self.config.get("_inventory_scan_settings"),
            )
        seen_qrs: Dict[tuple[str, int], Dict[str, Any]] = {}
        missing_qr_books: list[Dict[str, Any]] = []
        tilted_books: list[Dict[str, Any]] = []
        shelf_code = str(shelf.get("shelf_code") or shelf.get("shelf_name") or shelf.get("shelf_id") or "shelf")
        dataset_dir = str(
            self.config.get("dataset_dir")
            or os.getenv("LIBOT_DATASET_DIR")
            or "/home/admin/Libbot/dataset_books"
        )
        save_dataset = bool(
            self.config.get("save_dataset_photos", os.getenv("LIBOT_SAVE_DATASET_PHOTOS", "0") == "1")
        )
        segments_completed = 0
        reached_end = length < 0.05

        def _process_inspection(inspection: Dict[str, Any], seg_number: int) -> None:
            if inspection.get("status") != "ok":
                return
            books = inspection.get("books") or []
            seg_has_issue = False
            for book in books:
                lvl = int(book.get("level_number", 1))
                is_tilted = bool(book.get("is_tilted", False))
                tilt_deg = float(book.get("tilt_angle_deg", 0.0))
                qr = book.get("qr_code")
                if qr:
                    key = (str(qr).casefold(), lvl)
                    if key not in seen_qrs:
                        seen_qrs[key] = {
                            "qr_code": str(qr),
                            "level_number": lvl,
                            "is_tilted": is_tilted,
                            "tilt_angle_deg": tilt_deg,
                        }
                    if is_tilted:
                        seg_has_issue = True
                        tilted_books.append({
                            "qr_code": str(qr),
                            "level_number": lvl,
                            "tilt_angle_deg": tilt_deg,
                            "segment": seg_number,
                        })
                elif book.get("status") == "MISSING_QR":
                    seg_has_issue = True
                    missing_qr_books.append({
                        "level_number": lvl,
                        "bbox": book.get("bbox"),
                        "is_tilted": is_tilted,
                        "tilt_angle_deg": tilt_deg,
                        "segment": seg_number,
                    })

            if seg_has_issue and inspection.get("image_base64"):
                self._upload_inventory_evidence(
                    context=context,
                    shelf=shelf,
                    image_base64=str(inspection["image_base64"]),
                    tilted_books=tilted_books,
                    missing_qr_books=missing_qr_books,
                )

        def _inspect_burst(seg_number: int) -> None:
            for attempt in range(burst_frames):
                if context.get("workflow_cancelled") or context.get("low_battery_preempt_requested"):
                    return
                prev_qrs = len(seen_qrs)
                insp = self._inspect_live_frame(
                    save_raw_dir=dataset_dir if save_dataset and attempt == 0 else None,
                    file_prefix=f"{shelf_code}_seg{seg_number}",
                )
                _process_inspection(insp, seg_number)
                # Stop early once we already have QR hits and an additional frame finds nothing new
                if attempt >= 1 and len(seen_qrs) > 0 and len(seen_qrs) == prev_qrs:
                    break
                if attempt + 1 < burst_frames:
                    time.sleep(0.15)

        use_continuous_sweep = False

        if use_continuous_sweep:
            # Capture initial frame at start_endpoint before moving
            self._report_sweep_progress(context, 1, segments, shelf)
            if settle_sec > 0:
                time.sleep(settle_sec)
            _process_inspection(
                self._inspect_live_frame(
                    save_raw_dir=dataset_dir if save_dataset else None,
                    file_prefix=f"{shelf_code}_seg1",
                ),
                1,
            )
            segments_completed = 1

            state_lock = threading.Lock()
            inspect_state = {"next_dist": step_width_m, "seg_num": 1, "busy": False}
            worker_threads: list[threading.Thread] = []

            def _capture_async(seg_number: int) -> None:
                try:
                    insp = self._inspect_live_frame(
                        save_raw_dir=dataset_dir if save_dataset else None,
                        file_prefix=f"{shelf_code}_seg{seg_number}",
                    )
                    with state_lock:
                        _process_inspection(insp, seg_number)
                finally:
                    with state_lock:
                        inspect_state["busy"] = False

            def _on_progress(traveled_m: float, _fraction: float) -> None:
                with state_lock:
                    if inspect_state["busy"] or traveled_m < inspect_state["next_dist"]:
                        return
                    if inspect_state["seg_num"] >= segments - 1:
                        return
                    inspect_state["seg_num"] += 1
                    seg_num = inspect_state["seg_num"]
                    inspect_state["next_dist"] = traveled_m + step_width_m
                    inspect_state["busy"] = True
                self._report_sweep_progress(context, seg_num, segments, shelf)
                t = threading.Thread(target=_capture_async, args=(seg_num,), daemon=True)
                worker_threads.append(t)
                t.start()

            try:
                sweep_timeout = max(30.0, self.timeout_sec - max(0.0, time.monotonic() - started_at) - 5.0)
                shelf_motion.sweep_along_shelf(
                    start={"x": sx, "y": sy, "theta": stheta},
                    end={"x": ex, "y": ey, "theta": float(end_ep.get("theta", stheta))},
                    context=context,
                    on_progress=_on_progress,
                    max_duration_sec=sweep_timeout,
                )
                reached_end = True
            except Exception as exc:
                for t in worker_threads:
                    t.join(timeout=2.0)
                logger.warning("SWEEP_AND_SCAN_SHELF motion failed on shelf %s: %s", shelf_code, exc)
                return {
                    "status": "error",
                    "type": "SCAN",
                    "scan_status": "FAILED",
                    "message": f"Shelf sweep failed before reaching end_endpoint: {exc}",
                    "segments_completed": inspect_state["seg_num"],
                    "reached_end": False,
                    "scanned_items": list(seen_qrs.values()),
                    "scanned_count": len(seen_qrs),
                }

            for t in worker_threads:
                t.join(timeout=5.0)

            # Capture final frame cleanly after stopping at end_endpoint
            self._report_sweep_progress(context, segments, segments, shelf)
            if settle_sec > 0:
                time.sleep(settle_sec)
            _process_inspection(
                self._inspect_live_frame(
                    save_raw_dir=dataset_dir if save_dataset else None,
                    file_prefix=f"{shelf_code}_seg{segments}",
                ),
                segments,
            )
            segments_completed = segments
        else:
            for seg_idx in range(segments):
                if context.get("workflow_cancelled") or context.get("low_battery_preempt_requested"):
                    return {
                        "status": "error",
                        "type": "SCAN",
                        "scan_status": "FAILED",
                        "message": "Inventory sweep cancelled.",
                    }
                if seg_idx > 0 and shelf_motion is not None:
                    fraction = min(seg_idx / max(segments - 1, 1), 1.0)
                    target = {
                        "x": sx + (ex - sx) * fraction,
                        "y": sy + (ey - sy) * fraction,
                        "theta": stheta,
                    }
                    try:
                        shelf_motion.move_to(target, context)
                        shelf_motion.wait_stopped(context)
                    except Exception as exc:
                        logger.warning(
                            "SWEEP_AND_SCAN_SHELF segment %d/%d failed on shelf %s: %s",
                            seg_idx + 1, segments, shelf_code, exc,
                        )
                        return {
                            "status": "error",
                            "type": "SCAN",
                            "scan_status": "FAILED",
                            "message": f"Shelf sweep failed at segment {seg_idx + 1}/{segments}: {exc}",
                            "segments_completed": segments_completed,
                            "reached_end": False,
                            "scanned_items": list(seen_qrs.values()),
                            "scanned_count": len(seen_qrs),
                        }

                self._report_sweep_progress(context, seg_idx + 1, segments, shelf)

                if settle_sec > 0:
                    time.sleep(settle_sec)

                _inspect_burst(seg_idx + 1)
                segments_completed = seg_idx + 1
            reached_end = segments_completed >= segments

        scanned_items = list(seen_qrs.values())
        context.set("scanned_items", scanned_items)
        context.set("missing_qr_books", missing_qr_books)
        context.set("tilted_books", tilted_books)
        result = {
            "status": "scanned",
            "type": "SCAN",
            "scan_status": "COMPLETED",
            "scanned_items": scanned_items,
            "scanned_count": len(scanned_items),
            "missing_qr_books": missing_qr_books,
            "missing_qr_count": len(missing_qr_books),
            "tilted_books": tilted_books,
            "tilted_count": len(tilted_books),
            "segments_completed": segments_completed,
            "reached_end": reached_end,
            "duration_ms": int((time.monotonic() - started_at) * 1000),
        }
        context.set("last_scan", result)
        return result

    def _inspect_live_frame(
        self,
        save_raw_dir: Optional[str] = None,
        file_prefix: str = "shelf",
    ) -> Dict[str, Any]:
        device = str(self.config.get("device") or os.getenv("LIBOT_SCANNER_DEVICE") or "imx500-tcp://127.0.0.1:9011")
        parsed = urlparse(device)
        host = parsed.hostname or "127.0.0.1"
        port = parsed.port or 9011
        try:
            with socket.create_connection((host, port), timeout=5.0) as conn:
                conn.settimeout(12.0)
                req_payload: Dict[str, Any] = {"command": "inspect_shelf", "with_overlay": True}
                if save_raw_dir:
                    req_payload["save_raw_dir"] = save_raw_dir
                    req_payload["file_prefix"] = file_prefix
                conn.sendall(json.dumps(req_payload).encode("utf-8") + b"\n")
                chunks: list[bytes] = []
                while True:
                    chunk = conn.recv(65536)
                    if not chunk:
                        break
                    chunks.append(chunk)
                    if b"\n" in chunk:
                        break
            raw = b"".join(chunks).decode("utf-8").strip()
            data = json.loads(raw) if raw else {}
            return data if isinstance(data, dict) else {"status": "error"}
        except Exception as exc:
            return {"status": "error", "message": str(exc)}

    def _upload_inventory_evidence(
        self,
        context: RobotContext,
        shelf: Dict[str, Any],
        image_base64: str,
        tilted_books: list[Dict[str, Any]],
        missing_qr_books: list[Dict[str, Any]],
    ) -> None:
        mqtt_transport = self.config.get("_mqtt_transport")
        base_url = str(os.getenv("LIBOT_BACKEND_URL") or context.get("backend_base_url") or "").strip().rstrip("/")
        if mqtt_transport is None or not base_url:
            return
        max_tilt = max((abs(float(b.get("tilt_angle_deg", 0.0))) for b in tilted_books), default=0.0)
        body = {
            "jobId": str(context.get("job_id") or context.get("task_id") or ""),
            "executionId": str(context.get("execution_id") or ""),
            "runtimeId": str(context.get("runtime_id") or "real"),
            "shelfId": str(shelf.get("shelf_id") or ""),
            "shelfCode": str(shelf.get("shelf_code") or shelf.get("shelf_name") or ""),
            "observationId": str(uuid.uuid4()),
            "confidence": 0.90,
            "tiltDegrees": max_tilt,
            "imageBase64": image_base64,
            "missingQrCount": len(missing_qr_books),
        }
        try:
            mqtt_transport.request_http("POST", f"{base_url}/api/workflow-data/inventory/evidence", body, timeout=10.0)
        except Exception:
            pass

    def _report_sweep_progress(
        self,
        context: RobotContext,
        segment_index: int,
        segment_count: int,
        shelf: Dict[str, Any],
    ) -> None:
        mqtt_transport = self.config.get("_mqtt_transport")
        job_id = str(context.get("job_id") or context.get("task_id") or "")
        execution_id = str(context.get("execution_id") or "")
        if mqtt_transport is None or not job_id or not execution_id:
            return
        body = {
            "jobId": job_id,
            "executionId": execution_id,
            "runtimeId": str(context.get("runtime_id") or "real"),
            "status": "RUNNING",
            "currentStepId": str(self.config.get("id") or "I50"),
            "stepName": str(self.name or "SWEEP_AND_SCAN_SHELF"),
            "stepType": "SCAN",
            "result": {
                "shelf_id": str(shelf.get("shelf_id") or ""),
                "segment_index": segment_index,
                "segment_count": segment_count,
            },
        }
        try:
            mqtt_transport.publish_event("job.execution.state", body, timeout=5.0)
        except Exception:
            pass
