from __future__ import annotations

import threading
from typing import Any, Dict, List, Optional

from skills.base_skill import BaseSkill, SkillResult
from state.blackboard import Blackboard


class PatrolSkill(BaseSkill):
    """Patrols one or more waypoints: waits for temporary obstacles, captures/skips persistent ones."""

    name = "patrol"

    def __init__(
        self,
        navigator: Any,
        obstacle_monitor: Any = None,
        *,
        media_client: Any = None,
        rpc_client: Any = None,
        temporary_wait_sec: float = 4.0,
    ) -> None:
        self._navigator = navigator
        self._obstacle_monitor = obstacle_monitor
        self._media_client = media_client
        self._rpc_client = rpc_client
        self._temporary_wait_sec = max(0.5, float(temporary_wait_sec))

    def execute(
        self,
        blackboard: Blackboard,
        params: Optional[Dict[str, Any]] = None,
        *,
        cancel_event: Optional[threading.Event] = None,
        preempt_event: Optional[threading.Event] = None,
    ) -> SkillResult:
        p = params or {}
        waypoints = p.get("waypoints") or blackboard.get("patrol_waypoints")
        if not waypoints:
            if any(k in p for k in ("x", "y", "endpoint_id")):
                waypoints = [dict(p)]
        if not isinstance(waypoints, list) or not waypoints:
            return SkillResult("FAILED", error_code="INVALID_TARGET", error_message="Missing patrol target.")

        incidents: list[Dict[str, Any]] = []
        visited: list[Dict[str, Any]] = []
        skipped: list[Dict[str, Any]] = []

        for target in waypoints:
            interrupted = self.is_interrupted(cancel_event, preempt_event)
            if interrupted is not None:
                return SkillResult(interrupted, data={"visited": visited, "skipped": skipped, "incidents": incidents})

            outcome = self._patrol_single_waypoint(target)
            if outcome["status"] == "CANCELLED":
                return SkillResult("CANCELLED", data={"visited": visited, "skipped": skipped, "incidents": incidents})
            if outcome["status"] == "SUCCEEDED":
                visited.append(target)
            else:
                skipped.append(target)
                if outcome.get("incident"):
                    incidents.append(outcome["incident"])

        return SkillResult(
            "SUCCEEDED" if visited or not skipped else "FAILED",
            data={
                "visited": visited,
                "skipped": skipped,
                "incidents": incidents,
            },
            error_code=None if visited else "PATROL_ALL_BLOCKED",
            error_message=None if visited else "All patrol waypoints were blocked.",
        )

    def _patrol_single_waypoint(self, target: Dict[str, Any]) -> Dict[str, Any]:
        if self._obstacle_monitor is not None and hasattr(self._obstacle_monitor, "start"):
            self._obstacle_monitor.start(target)

        try:
            nav_result = self._navigator.navigate(target)
            status = str(nav_result.get("move_status", "")).upper()
            if status == "COMPLETED":
                return {"status": "SUCCEEDED"}
            if status == "CANCELLED":
                return {"status": "CANCELLED"}

            # Temporary obstacle check: wait briefly and retry once if cleared.
            if self._obstacle_monitor is not None and hasattr(self._obstacle_monitor, "wait_for_clear"):
                if self._obstacle_monitor.wait_for_clear(timeout_sec=self._temporary_wait_sec):
                    retry_result = self._navigator.navigate(target)
                    if str(retry_result.get("move_status", "")).upper() == "COMPLETED":
                        return {"status": "SUCCEEDED"}

            # Persistent obstacle: capture evidence + report patrol.observation, then skip waypoint.
            incident: Dict[str, Any] = {"target": target, "error_code": nav_result.get("error_code", "PATROL_BLOCKED")}
            if self._obstacle_monitor is not None and hasattr(self._obstacle_monitor, "capture_incident"):
                incident = self._obstacle_monitor.capture_incident(target)
            self._report_incident(incident)
            return {"status": "SKIPPED", "incident": incident}
        finally:
            if self._obstacle_monitor is not None and hasattr(self._obstacle_monitor, "stop"):
                try:
                    self._obstacle_monitor.stop()
                except Exception:
                    pass

    def _report_incident(self, incident: Dict[str, Any]) -> None:
        if self._media_client is not None and incident.get("image_bytes"):
            try:
                self._media_client.post_bytes(
                    "/api/patrol/evidence",
                    incident["image_bytes"],
                    content_type="image/jpeg",
                )
            except Exception:
                pass
        if self._rpc_client is not None:
            try:
                payload = {k: v for k, v in incident.items() if k != "image_bytes"}
                self._rpc_client.request_operation("patrol.observation", payload, timeout=5.0)
            except Exception:
                pass
