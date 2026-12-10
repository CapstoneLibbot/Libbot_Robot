from __future__ import annotations

from typing import Any, Callable, Dict, Optional

CommandHandler = Callable[[Dict[str, Any]], Optional[Dict[str, Any]]]


class CommandRouter:
    """Routes Backend MQTT commands to registered domain handlers."""

    def __init__(self) -> None:
        self._handlers: Dict[str, CommandHandler] = {}
        self._fallback: Optional[CommandHandler] = None

    def register(self, command: str, handler: CommandHandler) -> None:
        self._handlers[command.strip().lower()] = handler

    def register_many(self, mapping: Dict[str, CommandHandler]) -> None:
        for command, handler in mapping.items():
            self.register(command, handler)

    def set_fallback(self, handler: CommandHandler) -> None:
        self._fallback = handler

    def dispatch(self, payload: Any) -> Optional[Dict[str, Any]]:
        if not isinstance(payload, dict):
            return None
        command = str(payload.get("command", "")).strip().lower()
        handler = self._handlers.get(command)
        if handler is not None:
            return handler(payload)
        if self._fallback is not None:
            return self._fallback(payload)
        return None
