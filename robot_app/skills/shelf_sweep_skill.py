from __future__ import annotations

import math
import threading
from typing import Any, Dict, List, Optional

from skills.base_skill import BaseSkill, SkillResult
from state.blackboard import Blackboard


class ShelfSweepInventorySkill(BaseSkill):
    """Executes resilient bookshelf inventory: approach -> LiDAR align -> 0.15m sweep -> scan/vision."""

    name = "shelf_sweep_inventory"
    DEFAULT_SEGMENT_M = 0.15

    def __init__(
        self,
        navigator: Any,
        shelf_motion: Any,
        scanner: Any,
        *,
        vision_inspector: Any = None,
        media_client: Any = None,
        rpc_client: Any = None,
        segment_length_m: float = DEFAULT_SEGMENT_M,
    ) -> None:
        self._navigator = navigator
        self._shelf_motion = shelf_motion
        self._scanner = scanner
        self._vision_inspector = vision_inspector
        self._media_client = media_client
        self._rpc_client = rpc_client
        self._segment_length_m = max(0.05, float(segment_length_m))

    @classmethod
    def build_sweep_targets(
        cls,
        start: Dict[str, Any],
        end: Optional[Dict[str, Any]],
        *,
        segment_length_m: float = DEFAULT_SEGMENT_M,
    ) -> List[Dict[str, float]]:
        sx, sy = float(start.get("x", 0.0)), float(start.get("y", 0.0))
        theta = float(start.get("theta", 0.0))
        if not end:
            return [{"x": sx, "y": sy, "theta": theta}]
        ex, ey = float(end.get("x", sx)), float(end.get("y", sy))
        etheta = float(end.get("theta", theta))
        distance = math.hypot(ex - sx, ey - sy)
        if distance < 1e-4:
            return [{"x": sx, "y": sy, "theta": theta}]
        steps = max(1, math.ceil(distance / segment_length_m))
        return [
            {
                "x": sx + (ex - sx) * (idx / steps),
                "y": sy + (ey - sy) * (idx / steps),
                "theta": etheta if idx == steps else theta,
            }
            for idx in range(steps + 1)
        ]

    def execute(
        self,
        blackboard: Blackboard,
        params: Optional[Dict[str, Any]] = None,
        *,
        cancel_event: Optional[threading.Event] = None,
        preempt_event: Optional[threading.Event] = None,
    ) -> SkillResult:
        p = params or {}
        shelves = p.get("shelves") or blackboard.get("shelves")
        if not shelves:
            single = p.get("shelf") or blackboard.get("current_shelf")
            if isinstance(single, dict):
                shelves = [single]

        if not isinstance(shelves, list) or not shelves:
            return SkillResult(
                "FAILED",
                error_code="INVALID_INPUT",
                error_message="Shelf sweep requires shelves or current_shelf with start_endpoint.",
            )

        completed_shelves: list[Dict[str, Any]] = []
        failed_shelves: list[Dict[str, Any]] = []

        for shelf in shelves:
            interrupted = self.is_interrupted(cancel_event, preempt_event)
            if interrupted is not None:
                self._safe_stop()
                return SkillResult(
                    interrupted,
                    data={"completed_shelves": completed_shelves, "failed_shelves": failed_shelves},
                )

            outcome = self._sweep_single_shelf(
                shelf,
                blackboard,
                cancel_event=cancel_event,
                preempt_event=preempt_event,
            )
            if outcome["status"] in {"CANCELLED", "PREEMPTED"}:
                return SkillResult(
                    outcome["status"],
                    data={"completed_shelves": completed_shelves, "failed_shelves": failed_shelves},
                )
            if outcome["status"] == "SUCCEEDED":
                completed_shelves.append(outcome)
            else:
                failed_shelves.append(outcome)
                self._report_shelf_error(shelf, outcome)

        return SkillResult(
            "SUCCEEDED" if completed_shelves or not failed_shelves else "FAILED",
            data={
                "completed_shelves": completed_shelves,
                "failed_shelves": failed_shelves,
                "segments_scanned": sum(item.get("segments_scanned", 0) for item in completed_shelves),
                "scans": [scan for item in completed_shelves for scan in item.get("scans", [])],
            },
            error_code=None if completed_shelves else "ALL_SHELVES_FAILED",
            error_message=None if completed_shelves else "Every shelf in inventory failed.",
        )

    def _sweep_single_shelf(
        self,
        shelf: Any,
        blackboard: Blackboard,
        *,
        cancel_event: Optional[threading.Event],
        preempt_event: Optional[threading.Event],
    ) -> Dict[str, Any]:
        if not isinstance(shelf, dict) or not isinstance(shelf.get("start_endpoint"), dict):
            return {"status": "FAILED", "shelf_id": None, "error_code": "INVALID_SHELF", "error": "Missing start_endpoint."}

        shelf_id = shelf.get("shelf_id")
        start = shelf["start_endpoint"]
        end = shelf.get("end_endpoint")
        nav_result = self._navigator.navigate(start)
        if str(nav_result.get("move_status", "")).upper() != "COMPLETED":
            return {
                "status": "FAILED",
                "shelf_id": shelf_id,
                "error_code": "SHELF_APPROACH_FAILED",
                "error": "Failed to reach shelf start_endpoint.",
            }

        try:
            align_info = self._shelf_motion.align_to_shelf(start, blackboard)
            targets = self.build_sweep_targets(start, end, segment_length_m=self._segment_length_m)
            scans: list[Dict[str, Any]] = []
            for index, target in enumerate(targets):
                interrupted = self.is_interrupted(cancel_event, preempt_event)
                if interrupted is not None:
                    self._safe_stop()
                    return {"status": interrupted, "shelf_id": shelf_id, "scans": scans}

                if index > 0:
                    self._shelf_motion.move_to(target, blackboard)
                self._shelf_motion.wait_stopped(blackboard)
                scan_data = self._scanner.scan(shelf=shelf, segment_index=index, target=target)
                scans.append(scan_data)

            return {
                "status": "SUCCEEDED",
                "shelf_id": shelf_id,
                "alignment": align_info,
                "segments_scanned": len(scans),
                "scans": scans,
            }
        except Exception as exc:
            self._safe_stop()
            return {
                "status": "FAILED",
                "shelf_id": shelf_id,
                "error_code": "SHELF_ALIGNMENT_FAILED",
                "error": str(exc),
            }

    def _report_shelf_error(self, shelf: Dict[str, Any], outcome: Dict[str, Any]) -> None:
        if self._rpc_client is None:
            return
        try:
            self._rpc_client.request_operation(
                "inventory.report",
                {
                    "shelfId": shelf.get("shelf_id"),
                    "status": "FAILED",
                    "errorCode": outcome.get("error_code"),
                    "errorMessage": outcome.get("error"),
                },
                timeout=5.0,
            )
        except Exception:
            pass

    def _safe_stop(self) -> None:
        try:
            if hasattr(self._shelf_motion, "stop"):
                self._shelf_motion.stop()
        except Exception:
            pass
