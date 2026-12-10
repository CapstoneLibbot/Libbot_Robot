from __future__ import annotations

from typing import Any, Callable, Dict, Optional

from hardware.ui_controller import UIController


class DisplayHAL:
    """Unified touchscreen/UI interface wrapping UIController."""

    def __init__(
        self,
        settings: Optional[Dict[str, Any]] = None,
        event_callback: Optional[Callable[[str, Any], None]] = None,
    ) -> None:
        self._ui = UIController(settings, event_callback=event_callback)

    def show_screen(self, screen: str, data: Any = None, event_type: Optional[str] = None) -> None:
        self._ui.show_screen(screen, data=data, event_type=event_type)

    def show(self, message: str) -> None:
        self._ui.show(message)

    def probe(self) -> Dict[str, Any]:
        return self._ui.probe()
