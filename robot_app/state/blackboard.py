from __future__ import annotations

from dataclasses import dataclass, field
import threading
from typing import Any, Dict

_MISSING = object()


def resolve_path(data: Any, path: str, default: Any = None) -> Any:
    """Resolve a flat key or dot-separated path against nested dicts."""
    if not path:
        return default
    if isinstance(data, dict) and path in data:
        return data[path]
    current = data
    for part in path.split("."):
        if isinstance(current, dict) and part in current:
            current = current[part]
        else:
            return default
    return current


@dataclass
class Blackboard:
    """Typed job state separating workflow-visible variables from internal runtime state."""

    public_vars: Dict[str, Any] = field(default_factory=dict)
    internal_state: Dict[str, Any] = field(default_factory=dict)
    step_results: Dict[str, Any] = field(default_factory=dict)
    metadata: Dict[str, Any] = field(default_factory=dict)
    events: list[Dict[str, Any]] = field(default_factory=list)
    lock: threading.RLock = field(default_factory=threading.RLock, repr=False)

    @property
    def variables(self) -> Dict[str, Any]:
        return self.public_vars

    def set(self, key: str, value: Any) -> None:
        with self.lock:
            if str(key).startswith("_"):
                self.internal_state[key] = value
            else:
                self.public_vars[key] = value

    def get(self, key: str, default: Any = None) -> Any:
        with self.lock:
            if str(key).startswith("_"):
                return resolve_path(self.internal_state, key, default)
            found = resolve_path(self.public_vars, key, _MISSING)
            if found is not _MISSING:
                return found
            return resolve_path(self.internal_state, key, default)

    def set_internal(self, key: str, value: Any) -> None:
        with self.lock:
            self.internal_state[key] = value

    def get_internal(self, key: str, default: Any = None) -> Any:
        with self.lock:
            return self.internal_state.get(key, default)

    def pop_next(self, key: str) -> Any:
        with self.lock:
            value = self.public_vars.get(key)
            if not isinstance(value, list) or not value:
                return None
            return value.pop(0)

    def set_step_result(self, step_name: str, value: Any) -> None:
        with self.lock:
            self.step_results[step_name] = value

    def get_step_result(self, step_name: str, default: Any = None) -> Any:
        with self.lock:
            return self.step_results.get(step_name, default)

    def update_metadata(self, **kwargs: Any) -> None:
        with self.lock:
            self.metadata.update(kwargs)

    def update_variables(self, values: Dict[str, Any]) -> None:
        with self.lock:
            for key, value in values.items():
                self.set(key, value)

    def push_event(self, event_type: str, data: Any = None) -> None:
        with self.lock:
            self.events.append({"event_type": event_type, "data": data})

    def pop_event(self, event_type: str) -> Any:
        with self.lock:
            for index, event in enumerate(self.events):
                if event.get("event_type") == event_type:
                    return self.events.pop(index).get("data")
        return None

    def snapshot(self) -> Dict[str, Any]:
        with self.lock:
            return {
                "variables": dict(self.public_vars),
                "step_results": dict(self.step_results),
                "metadata": dict(self.metadata),
                "pending_events": list(self.events),
            }
