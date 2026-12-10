from __future__ import annotations

from dataclasses import dataclass, field
import threading
from typing import Any, Dict, Optional

from state.blackboard import Blackboard


@dataclass
class SkillResult:
    status: str  # "SUCCEEDED", "FAILED", "CANCELLED", "PREEMPTED"
    data: Dict[str, Any] = field(default_factory=dict)
    error_code: Optional[str] = None
    error_message: Optional[str] = None

    @property
    def succeeded(self) -> bool:
        return self.status == "SUCCEEDED"

    def to_dict(self) -> Dict[str, Any]:
        payload: Dict[str, Any] = {"status": self.status, **self.data}
        if self.error_code:
            payload["error_code"] = self.error_code
        if self.error_message:
            payload["error_message"] = self.error_message
        return payload


class BaseSkill:
    """Base class for modular, preemptible robot behavior skills."""

    name: str = "base_skill"

    def execute(
        self,
        blackboard: Blackboard,
        params: Optional[Dict[str, Any]] = None,
        *,
        cancel_event: Optional[threading.Event] = None,
        preempt_event: Optional[threading.Event] = None,
    ) -> SkillResult:
        raise NotImplementedError

    @staticmethod
    def is_interrupted(
        cancel_event: Optional[threading.Event],
        preempt_event: Optional[threading.Event],
    ) -> Optional[str]:
        if cancel_event is not None and cancel_event.is_set():
            return "CANCELLED"
        if preempt_event is not None and preempt_event.is_set():
            return "PREEMPTED"
        return None
