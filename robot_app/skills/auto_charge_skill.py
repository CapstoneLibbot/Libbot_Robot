from __future__ import annotations

import threading
from typing import Any, Dict, Optional

from skills.base_skill import BaseSkill, SkillResult
from state.blackboard import Blackboard


class AutoChargeSkill(BaseSkill):
    """Safely stops active motion/sensors and navigates to the charging/park dock."""

    name = "auto_charge"

    def __init__(self, navigator: Any, motion_safety: Any = None) -> None:
        self._navigator = navigator
        self._motion_safety = motion_safety

    def execute(
        self,
        blackboard: Blackboard,
        params: Optional[Dict[str, Any]] = None,
        *,
        cancel_event: Optional[threading.Event] = None,
        preempt_event: Optional[threading.Event] = None,
    ) -> SkillResult:
        if cancel_event is not None and cancel_event.is_set():
            return SkillResult("CANCELLED")

        if self._motion_safety is not None:
            self._motion_safety.stop(reason="auto_charge_preempt")

        dock_target = dict((params or {}).get("dock_target") or blackboard.get("dock_target") or {})
        if not dock_target:
            return SkillResult(
                "FAILED",
                error_code="DOCK_UNAVAILABLE",
                error_message="No charging or park endpoint configured.",
            )

        nav_result = self._navigator.navigate(dock_target)
        if str(nav_result.get("move_status", "")).upper() == "COMPLETED":
            return SkillResult("SUCCEEDED", data={"dock_target": dock_target, **nav_result})
        return SkillResult(
            "FAILED",
            data=dict(nav_result),
            error_code=str(nav_result.get("error_code") or "AUTO_CHARGE_NAV_FAILED"),
            error_message=str(nav_result.get("error_message") or "Failed to reach charging dock."),
        )
