from __future__ import annotations

import threading
from typing import Any, Dict, Optional

from ros.localization_service import LocalizationService
from ros.zone_mask_builder import ZoneMaskBuilder
from skills.base_skill import BaseSkill, SkillResult
from state.blackboard import Blackboard


class NavigateSkill(BaseSkill):
    """Navigates to a target pose with zone validation and AMCL recovery."""

    name = "navigate"

    def __init__(
        self,
        navigator: Any,
        *,
        localization_service: Optional[LocalizationService] = None,
        zones_provider: Any = None,
        max_retries: int = 1,
    ) -> None:
        self._navigator = navigator
        self._localization = localization_service
        self._zones_provider = zones_provider
        self._max_retries = max(0, int(max_retries))

    def execute(
        self,
        blackboard: Blackboard,
        params: Optional[Dict[str, Any]] = None,
        *,
        cancel_event: Optional[threading.Event] = None,
        preempt_event: Optional[threading.Event] = None,
    ) -> SkillResult:
        target = dict(params or {})
        if not target:
            return SkillResult("FAILED", error_code="INVALID_TARGET", error_message="Missing navigation target.")

        if self._zones_provider is not None:
            zones = self._zones_provider() or []
            blocked_zone = ZoneMaskBuilder.blocking_action(zones, "GOAL", target)
            if blocked_zone is not None:
                return SkillResult(
                    "FAILED",
                    error_code="ZONE_BLOCKED",
                    error_message=f"Target pose is inside {blocked_zone} zone.",
                )

        attempts = 0
        while True:
            interrupted = self.is_interrupted(cancel_event, preempt_event)
            if interrupted is not None:
                return SkillResult(interrupted)

            result = self._navigator.navigate(target)
            status = str(result.get("move_status", "")).upper()
            if status == "COMPLETED":
                return SkillResult("SUCCEEDED", data=dict(result))
            if status == "CANCELLED":
                return SkillResult("CANCELLED", data=dict(result))

            if attempts < self._max_retries and self._localization is not None:
                attempts += 1
                if self._localization.state != "LOCALIZED":
                    self._localization.trigger_global_localization()
                    continue

            return SkillResult(
                "FAILED",
                data=dict(result),
                error_code=str(result.get("error_code") or "NAVIGATION_FAILED"),
                error_message=str(result.get("error_message") or "Navigation failed."),
            )
