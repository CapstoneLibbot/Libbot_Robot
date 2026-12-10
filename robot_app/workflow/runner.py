from __future__ import annotations

import re
import threading
import time
from typing import Any, Callable, Dict, List, Optional

from state.blackboard import Blackboard, resolve_path

_VAR_PATTERN = re.compile(r"\$\{([A-Za-z0-9_.]+)\}")
_VALID_STEP_TYPES = {
    "MOVE",
    "SCAN",
    "PROCESS_DATA",
    "EVALUATE",
    "DISPLAY",
    "WAIT",
    "NOTIFY",
    "OPEN_CAMERA",
    "CAPTURE_IMAGE",
    "END",
}


class WorkflowRunner:
    """Clean DAG/transition workflow executor compliant with Backend workflow contract."""

    def __init__(
        self,
        step_handlers: Optional[Dict[str, Callable[[Dict[str, Any], Blackboard, threading.Event, threading.Event], Dict[str, Any]]]] = None,
        *,
        event_publisher: Optional[Callable[[str, Dict[str, Any]], None]] = None,
    ) -> None:
        self._step_handlers = dict(step_handlers or {})
        self._event_publisher = event_publisher
        self._lock = threading.RLock()
        self._executions: Dict[str, Dict[str, Any]] = {}
        self._cancel_events: Dict[str, threading.Event] = {}
        self._preempt_events: Dict[str, threading.Event] = {}
        self._blackboards: Dict[str, Blackboard] = {}
        self._active_execution_id: Optional[str] = None

    def register_handler(self, step_type: str, handler: Any) -> None:
        self._step_handlers[step_type.strip().upper()] = handler

    @staticmethod
    def resolve_params(value: Any, blackboard: Blackboard) -> Any:
        if isinstance(value, str):
            full = _VAR_PATTERN.fullmatch(value.strip())
            if full:
                return blackboard.get(full.group(1), value)
            return _VAR_PATTERN.sub(
                lambda m: str(blackboard.get(m.group(1), m.group(0))),
                value,
            )
        if isinstance(value, list):
            return [WorkflowRunner.resolve_params(item, blackboard) for item in value]
        if isinstance(value, dict):
            return {k: WorkflowRunner.resolve_params(v, blackboard) for k, v in value.items()}
        return value

    @staticmethod
    def validate_steps(steps: List[Any]) -> Optional[str]:
        if not isinstance(steps, list) or not steps:
            return "Workflow must define at least one step."
        for idx, step in enumerate(steps):
            if not isinstance(step, dict):
                return f"Step at index {idx} must be an object."
            step_type = str(step.get("type", "")).strip().upper()
            if step_type not in _VALID_STEP_TYPES:
                return f"Unsupported step type '{step_type}'."
        return None

    def start_workflow(self, request: Dict[str, Any]) -> Dict[str, Any]:
        steps = request.get("steps") or []
        validation_error = self.validate_steps(steps)
        if validation_error:
            return {"status": "error", "error": validation_error}

        execution_id = str(request.get("execution_id") or f"exec-{int(time.time() * 1000)}")
        task_id = request.get("task_id") or request.get("job_id")
        initial_context = request.get("initial_context") or {}

        with self._lock:
            if self._active_execution_id and self._executions[self._active_execution_id]["status"] == "running":
                return {"status": "rejected", "error": "Another workflow execution is already running."}

            bb = Blackboard()
            if isinstance(initial_context, dict):
                bb.update_variables(initial_context)
            bb.set_internal("_execution_id", execution_id)
            bb.set_internal("_job_id", task_id)
            if request.get("runtime_id") is not None:
                bb.set_internal("_runtime_id", request.get("runtime_id"))
            cancel_ev = threading.Event()
            preempt_ev = threading.Event()
            self._blackboards[execution_id] = bb
            self._cancel_events[execution_id] = cancel_ev
            self._preempt_events[execution_id] = preempt_ev
            self._active_execution_id = execution_id
            self._executions[execution_id] = {
                "executionId": execution_id,
                "taskId": task_id,
                "status": "running",
                "currentStep": None,
                "results": [],
                "error": None,
            }

        self._emit("job.execution.state", {"executionId": execution_id, "state": "ACCEPTED"})
        thread = threading.Thread(
            target=self._run_loop,
            args=(execution_id, list(steps), task_id),
            daemon=True,
        )
        thread.start()
        return {"status": "accepted", "execution_id": execution_id}

    def cancel_workflow(self, execution_id: str) -> Dict[str, Any]:
        with self._lock:
            target_id = execution_id or self._active_execution_id
            if not target_id or target_id not in self._cancel_events:
                return {"status": "error", "error": "Execution not found."}
            self._cancel_events[target_id].set()
        return {"status": "accepted", "execution_id": target_id}

    def request_preempt(self, execution_id: Optional[str] = None) -> bool:
        with self._lock:
            target_id = execution_id or self._active_execution_id
            if not target_id or target_id not in self._preempt_events:
                return False
            self._preempt_events[target_id].set()
            return True

    def submit_event(self, event_type: str, data: Any = None, execution_id: str = "") -> Dict[str, Any]:
        with self._lock:
            target_id = execution_id or self._active_execution_id
            bb = self._blackboards.get(target_id or "")
        if bb is None:
            return {"status": "error", "error": "No active execution for event."}
        bb.push_event(event_type, data)
        return {"status": "accepted", "execution_id": target_id, "event_type": event_type}

    def get_execution(self, execution_id: str) -> Dict[str, Any]:
        with self._lock:
            record = self._executions.get(execution_id)
            if record is None:
                return {"status": "error", "error": "Execution not found."}
            return {"status": "ok", "execution": dict(record)}

    def _run_loop(self, execution_id: str, steps: List[Dict[str, Any]], task_id: Any) -> None:
        bb = self._blackboards[execution_id]
        cancel_ev = self._cancel_events[execution_id]
        preempt_ev = self._preempt_events[execution_id]

        steps_by_id = {str(step.get("id") or idx): step for idx, step in enumerate(steps)}
        current_idx = 0
        current_id = str(steps[0].get("id") or 0)
        final_status = "COMPLETED"
        final_error: Optional[str] = None
        step_seq = 0

        while current_id is not None:
            step_seq += 1
            bb.set_internal("_step_seq", step_seq)
            if cancel_ev.is_set():
                final_status = "CANCELLED"
                break
            if preempt_ev.is_set():
                final_status = "PREEMPTED"
                break

            step = steps_by_id.get(current_id)
            if step is None:
                final_status = "FAILED"
                final_error = f"Missing step '{current_id}'."
                break

            step_type = str(step.get("type", "")).strip().upper()
            step_name = str(step.get("name") or current_id)
            with self._lock:
                self._executions[execution_id]["currentStep"] = step_name
            self._emit("job.execution.state", {"executionId": execution_id, "state": "STEP_STARTED", "step": step_name})

            resolved_step = dict(step)
            raw_params = step.get("params")
            if not isinstance(raw_params, dict) and isinstance(step.get("configuration"), dict):
                cfg = step["configuration"]
                raw_params = cfg.get("params") if isinstance(cfg.get("params"), dict) else cfg
            if isinstance(raw_params, dict):
                resolved_step["params"] = self.resolve_params(raw_params, bb)

            handler = self._step_handlers.get(step_type)
            if step_type == "END":
                end_params = resolved_step.get("params") if isinstance(resolved_step.get("params"), dict) else {}
                end_status = str(step.get("result_status") or end_params.get("result_status") or "SUCCEEDED").upper()
                result = {"status": end_status, "workflow_status": end_status}
                final_status = "COMPLETED" if end_status == "SUCCEEDED" else "FAILED"
                self._append_result(execution_id, step_name, result)
                break

            if handler is None:
                result = {"status": "FAILED", "error": f"No handler for step type '{step_type}'."}
            else:
                try:
                    result = handler(resolved_step, bb, cancel_ev, preempt_ev)
                except Exception as exc:
                    result = {"status": "FAILED", "error": str(exc)}

            self._append_result(execution_id, step_name, result)
            self._apply_output_mapping(step, result, bb)

            outcome = str(result.get("status", "SUCCEEDED")).upper()
            if outcome == "CANCELLED" or cancel_ev.is_set():
                final_status = "CANCELLED"
                self._emit("job.execution.state", {"executionId": execution_id, "state": "CANCELLED", "step": step_name})
                break

            succeeded = outcome in {"SUCCEEDED", "COMPLETED", "TRUE", "OK"}
            self._emit(
                "job.execution.state",
                {
                    "executionId": execution_id,
                    "state": "STEP_COMPLETED" if succeeded else "STEP_FAILED",
                    "step": step_name,
                },
            )

            next_id = self._pick_next_step(step, outcome, steps, current_idx)
            if next_id is None:
                if not succeeded:
                    final_status = "FAILED"
                    final_error = str(result.get("error") or result.get("error_message") or "Step failed.")
                break
            current_id = next_id
            current_idx = next((i for i, s in enumerate(steps) if str(s.get("id") or i) == next_id), current_idx + 1)

        with self._lock:
            self._executions[execution_id]["status"] = "completed"
            self._executions[execution_id]["finalStatus"] = final_status
            self._executions[execution_id]["error"] = final_error
            if self._active_execution_id == execution_id:
                self._active_execution_id = None

        self._emit(
            "job.execution.completed",
            {
                "executionId": execution_id,
                "taskId": task_id,
                "status": final_status,
                "error": final_error,
            },
        )

    def _append_result(self, execution_id: str, step_name: str, result: Dict[str, Any]) -> None:
        with self._lock:
            self._executions[execution_id]["results"].append({"step": step_name, "result": result})

    @staticmethod
    def _apply_output_mapping(step: Dict[str, Any], result: Dict[str, Any], bb: Blackboard) -> None:
        mapping = step.get("output_mapping")
        if not isinstance(mapping, dict):
            return
        sentinel = object()
        for source_path, target_var in mapping.items():
            value = resolve_path(result, str(source_path), sentinel)
            if value is not sentinel:
                bb.set(str(target_var), value)

    @staticmethod
    def _pick_next_step(
        step: Dict[str, Any],
        outcome: str,
        steps: List[Dict[str, Any]],
        current_idx: int,
    ) -> Optional[str]:
        transitions = step.get("transitions") or {}
        if outcome == "TIMEOUT" and transitions.get("on_timeout"):
            return str(transitions["on_timeout"])
        if outcome == "TRUE" and transitions.get("on_true"):
            return str(transitions["on_true"])
        if outcome == "FALSE" and transitions.get("on_false"):
            return str(transitions["on_false"])
        if outcome == "EVENT" and transitions.get("on_event"):
            return str(transitions["on_event"])
        if outcome in {"SUCCEEDED", "COMPLETED", "TRUE", "OK"} and transitions.get("on_success"):
            return str(transitions["on_success"])
        if outcome not in {"SUCCEEDED", "COMPLETED", "TRUE", "OK"} and transitions.get("on_error"):
            return str(transitions["on_error"])
        if not transitions and current_idx + 1 < len(steps):
            return str(steps[current_idx + 1].get("id") or (current_idx + 1))
        return None

    def _emit(self, operation: str, payload: Dict[str, Any]) -> None:
        if self._event_publisher is not None:
            try:
                self._event_publisher(operation, payload)
            except Exception:
                pass
