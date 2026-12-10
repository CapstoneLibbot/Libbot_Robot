from __future__ import annotations

from typing import Any, Dict, Optional

from hardware.motion_safety import MotionSafetyController


class MotionSafetyHAL:
    """Unified emergency/safety stop interface supporting twist_mux (/cmd_vel_stop) or fallback."""

    def __init__(
        self,
        settings: Optional[Dict[str, Any]] = None,
        *,
        stop_publisher: Any = None,
    ) -> None:
        merged = dict(settings or {})
        merged.setdefault("topic", "/cmd_vel_stop")
        self._controller = MotionSafetyController(merged)
        self._stop_publisher = stop_publisher

    def bind_publisher(self, publisher: Any) -> None:
        self._stop_publisher = publisher

    def stop(self, reason: str = "safety_stop") -> Dict[str, Any]:
        if self._stop_publisher is not None:
            try:
                from geometry_msgs.msg import Twist
                self._stop_publisher.publish(Twist())
                return {"status": "sent", "method": "twist_mux_stop", "reason": reason}
            except Exception as exc:
                return {"status": "error", "method": "twist_mux_stop", "reason": reason, "message": str(exc)}
        return self._controller.stop(reason=reason)
