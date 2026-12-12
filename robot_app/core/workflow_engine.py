from __future__ import annotations

import json
import copy
import math
import os
import shutil
import threading
import time
import uuid
from datetime import datetime, timezone
from typing import Any, Dict, List, Optional
from urllib import request

from core.context import RobotContext
from hardware.barcode_scanner import BarcodeScanner
from steps import (
    BaseStep,
    CaptureImageStep,
    DisplayStep,
    EndStep,
    EvaluateStep,
    MoveStep,
    NotifyStep,
    OpenCameraStep,
    ProcessDataStep,
    ScanStep,
    WaitStep,
)


class WorkflowEngine:
    """Manages a list of steps and coordinates execution using RobotContext."""

    STEP_TYPES = {
        "MOVE": MoveStep,
        "SCAN": ScanStep,
        "PROCESS_DATA": ProcessDataStep,
        "EVALUATE": EvaluateStep,
        "DISPLAY": DisplayStep,
        "WAIT": WaitStep,
        "NOTIFY": NotifyStep,
        "OPEN_CAMERA": OpenCameraStep,
        "CAPTURE_IMAGE": CaptureImageStep,
        "END": EndStep,
    }

    def __init__(self, settings: Dict[str, Any], runtime_gateway: Any = None, mqtt_transport: Any = None):
        self.settings = settings
        self.runtime_gateway = runtime_gateway
        self.mqtt_transport = mqtt_transport
        self.context = RobotContext()
        self.steps: List[BaseStep] = []
        self.lock = threading.RLock()
        self.executions: Dict[str, Dict[str, Any]] = {}
        self._active_navigation: Optional[MoveStep] = None
        self._queued_auto_charge: Optional[Dict[str, Any]] = None
        self._idle_wait_events: Dict[str, threading.Event] = {}

    def load_default_workflow(self) -> None:
        workflow_steps = self.settings.get("workflow", {}).get("steps", [])
        self.steps = [self.create_step(step_def) for step_def in workflow_steps]

    def create_step(self, step_def: Dict[str, Any]) -> BaseStep:
        enriched_step = self._with_default_step_config(step_def)
        if (str(enriched_step.get("type", "")).upper() == "WAIT"
                and self.runtime_gateway is not None
                and getattr(self.runtime_gateway, "use_sim_time", False)):
            enriched_step["_simulation_speed_provider"] = self._simulation_speed
        if self.runtime_gateway is not None:
            enriched_step["_zone_action_checker"] = self.runtime_gateway.navigation_zone_blocking_action
            enriched_step["_runtime_gateway"] = self.runtime_gateway
        enriched_step["_event_callback"] = self._submit_touch_event
        if self.mqtt_transport is not None:
            enriched_step["_mqtt_transport"] = self.mqtt_transport
        step_type = str(enriched_step.get("type", "")).upper()
        step_class = self.STEP_TYPES.get(step_type)
        if step_class is None:
            raise ValueError(f"Unsupported workflow step type: {step_type or '<missing>'}")
        return step_class(enriched_step)

    def _simulation_speed(self) -> float:
        try:
            return min(4.0, max(1.0, float(self.runtime_gateway.simulation_speed)))
        except (AttributeError, TypeError, ValueError):
            return 1.0

    def run(self) -> None:
        self.run_steps([step.config for step in self.steps])

    def add_step(self, step_def: Dict[str, Any]) -> None:
        self.steps.append(self.create_step(step_def))

    def execute_step(self, step_def: Dict[str, Any]) -> Dict[str, Any]:
        started_at = datetime.now(timezone.utc).isoformat()
        configuration = step_def.get("params") if isinstance(step_def.get("params"), dict) else step_def
        execution_mode = str(self.context.get("execution_mode") or "real").lower()
        if (execution_mode != "sim"
                and str(step_def.get("type", "")).upper() == "SCAN"
                and str(configuration.get("sensor", "")).lower() == "patrol_observation"
                and self.runtime_gateway is not None):
            observation = self.runtime_gateway.wait_for_patrol_observation(
                float(configuration.get("timeout_sec", 10))
            )
            if observation is not None:
                self.context.set(str(configuration.get("context_key", "patrol_observation")), observation)
        step = self.create_step(step_def)
        if isinstance(step, MoveStep):
            with self.lock:
                self._active_navigation = step
        try:
            result = step.execute(self.context)
        finally:
            if isinstance(step, MoveStep):
                with self.lock:
                    if self._active_navigation is step:
                        self._active_navigation = None
        if str(step_def.get("type", "")).upper() == "SCAN" and str(configuration.get("sensor", "")).lower() == "patrol_observation":
            self.context.set(str(configuration.get("context_key", "patrol_observation")), None)
        with self.lock:
            self.context.set_step_result(step.name, result)
        step_type = str(step.step_type).upper()
        succeeded = self._result_succeeded(step_type, result, configuration)
        finished_at = datetime.now(timezone.utc).isoformat()
        error = None if succeeded else str(result.get("message") or result.get("error") or "Step failed.") if isinstance(result, dict) else "Step failed."
        step_id = self._step_identifier(step_def) or step.name
        return {
            "step_id": step_id,
            "type": step_type,
            "status": "SUCCEEDED" if succeeded else "FAILED",
            "data": result,
            "error": error,
            "attempt": 1,
            "started_at": started_at,
            "finished_at": finished_at,
            # Retain the legacy names while backend consumers migrate to the envelope.
            "engine_status": "ok",
            "step": step.name,
            "step_type": step_type,
            "result": result,
        }

    @staticmethod
    def _step_identifier(step: Dict[str, Any], fallback_index: Optional[int] = None) -> str:
        for key in ("id", "sequence", "name"):
            value = step.get(key)
            if value is not None and str(value).strip() != "":
                return str(value).strip()
        return str(fallback_index) if fallback_index is not None else ""

    @staticmethod
    def _step_name(step: Dict[str, Any], fallback_id: str = "") -> str:
        for key in ("name", "type"):
            value = step.get(key)
            if value is not None and str(value).strip() != "":
                return str(value).strip()
        return fallback_id

    @staticmethod
    def _result_succeeded(step_type: str, result: Any, configuration: Optional[Dict[str, Any]] = None) -> bool:
        if not isinstance(result, dict):
            return True
        if step_type == "MOVE":
            may_continue = bool((configuration or {}).get("continue_on_failure"))
            return result.get("status") == "ok" and (
                result.get("move_status") == "COMPLETED" or may_continue
            )
        if step_type == "SCAN":
            return result.get("status") == "scanned"
        if step_type == "END":
            return str(result.get("workflow_status", "")).upper() in {"SUCCEEDED", "FAILED", "CANCELLED"}
        return result.get("status") not in {"error", "failed", "timeout"}

    def _apply_output_mapping(self, step_def: Dict[str, Any], step_result: Dict[str, Any]) -> None:
        mapping = step_def.get("output_mapping", {})
        if not isinstance(mapping, dict):
            return
        result = step_result.get("result", {})
        for source_path, context_key in mapping.items():
            value: Any = result
            found = True
            for part in str(source_path).split("."):
                if not isinstance(value, dict) or part not in value:
                    found = False
                    break
                value = value[part]
            if context_key and found:
                self.context.set(str(context_key), value)

    def _step_succeeded(
        self,
        step_result: Dict[str, Any],
        step_def: Optional[Dict[str, Any]] = None,
    ) -> bool:
        step_type = step_result.get("step_type")
        result = step_result.get("result", {})

        if step_type == "MOVE":
            params = step_def.get("params", step_def) if isinstance(step_def, dict) else {}
            may_continue = isinstance(params, dict) and bool(params.get("continue_on_failure"))
            return (
                result.get("status") == "ok"
                and (result.get("move_status") == "COMPLETED" or may_continue)
            )

        if step_type == "SCAN":
            return result.get("status") == "scanned"

        if step_type == "END":
            return self._result_succeeded("END", result)

        if step_type == "WAIT":
            if result.get("status") in {"waited", "event"}:
                return True
            transitions = step_def.get("transitions", {}) if isinstance(step_def, dict) else {}
            if not isinstance(transitions, dict):
                transitions = {}
            transitions = {**step_def, **transitions} if isinstance(step_def, dict) else transitions
            return result.get("status") == "timeout" and bool(
                transitions.get("on_timeout", transitions.get("on_timeout_step"))
            )

        return result.get("status") not in {
            "error",
            "failed",
            "timeout",
        }
    def run_steps(
        self,
        step_defs: List[Dict[str, Any]],
        fail_fast: bool = True,
        job_id: Optional[str] = None,
    ) -> Dict[str, Any]:
        try:
            step_defs = self._expand_inventory_workflow(step_defs)
        except (TypeError, ValueError) as exc:
            return {"status": "error", "job_id": job_id, "requested_count": len(step_defs),
                    "completed_count": 0, "failed_step": None, "error": str(exc), "results": []}
        validation_error = self._validate_steps(step_defs)
        if validation_error:
            return {"status": "error", "job_id": job_id, "requested_count": len(step_defs),
                    "completed_count": 0, "failed_step": None, "error": validation_error, "results": []}
        results = []
        failed_step = None
        failure_message = None
        indexed = {
            self._step_identifier(step, index): (index, step)
            for index, step in enumerate(step_defs)
        }
        index = 0
        visited = 0
        endpoint_targets = self.context.get("target_endpoints")
        route_factor = len(endpoint_targets) + 2 if isinstance(endpoint_targets, list) else 4
        for definition in step_defs:
            params = definition.get("params", {})
            payload = params.get("payload", {}) if isinstance(params, dict) else {}
            shelves = payload.get("shelves") if isinstance(payload, dict) else None
            if isinstance(shelves, list):
                route_factor = max(route_factor, len(shelves) + 2)
        maximum_steps = max(len(step_defs) * min(max(route_factor, 4), 502), 1)
        budgeted_shelves = set()

        while 0 <= index < len(step_defs) and visited < maximum_steps:
            if job_id is not None and (
                    self._is_cancelled(job_id)
                    or self._is_low_battery_preempt_requested(job_id)):
                break
            step_def = step_defs[index]
            self.context.update_metadata(step_visit_id=str(uuid.uuid4()))
            if job_id is not None:
                self._set_current_step(job_id, step_def)
            try:
                step_result = self.execute_step(step_def)
            except Exception as exc:
                err_step_id = self._step_identifier(step_def, index) or f"step-{index + 1}"
                step_result = {
                    "step_id": err_step_id,
                    "type": str(step_def.get("type", "")).upper(),
                    "status": "FAILED",
                    "data": {"status": "error", "message": str(exc)},
                    "error": str(exc),
                    "attempt": 1,
                    "started_at": datetime.now(timezone.utc).isoformat(),
                    "finished_at": datetime.now(timezone.utc).isoformat(),
                    "engine_status": "ok",
                    "step": self._step_name(step_def, err_step_id),
                    "step_type": str(step_def.get("type", "")).upper(),
                    "result": {"status": "error", "message": str(exc)},
                }
            self._apply_output_mapping(step_def, step_result)
            results.append(step_result)
            visited += 1
            succeeded = self._step_succeeded(step_result, step_def)
            move_params = step_def.get("params") if isinstance(step_def.get("params"), dict) else step_def
            inventory_move = step_def.get("name") == "MOVE_TO_INVENTORY_SHELF" or (
                step_def.get("type") == "MOVE" and move_params.get("target") == "${selected_shelf.start_endpoint}")
            if succeeded and inventory_move and self.context.get("inventory_scan_segments"):
                shelf = self.context.get("current_shelf") or {}
                shelf_id = str(shelf.get("shelf_id", ""))
                if shelf_id and shelf_id not in budgeted_shelves:
                    budgeted_shelves.add(shelf_id)
                    maximum_steps += 3 * int(self.context.get("inventory_scan_segments")) + 15
            if job_id is not None:
                with self.lock:
                    execution = self.executions.get(job_id)
                    if execution is not None:
                        execution["last_result"] = step_result.get("result")
                        if succeeded:
                            execution["last_error"] = None
                        else:
                            detail = step_result.get("result", {})
                            execution["last_error"] = detail.get("message") or detail.get("error") or f"Step {step_result.get('step')} failed."
                            print(
                                f"[Workflow {job_id}] Step {execution.get('current_step')} ({step_result.get('step_type')}) FAILED: {execution['last_error']}",
                                flush=True,
                            )
                self._publish_execution(
                    job_id,
                    "STEP_COMPLETED" if succeeded else "STEP_FAILED",
                    result=step_result.get("result"),
                    error=None if succeeded else str(step_result.get("result", {}).get("message") or step_result.get("result", {}).get("error") or f"Step {step_result.get('step')} failed."),
                )

            # A low-battery request takes effect only after the current step returns.
            if job_id is not None and self._is_low_battery_preempt_requested(job_id):
                break

            if str(step_result.get("step_type", "")).upper() == "END":
                if step_result.get("result", {}).get("workflow_status") != "SUCCEEDED":
                    failed_step = failed_step or step_result.get("step")
                    failure_message = failure_message or step_result.get("result", {}).get("message") or "Workflow ended with a failure status."
                else:
                    failed_step = None
                    failure_message = None
                break

            next_id = self._next_step_id(step_def, step_result, succeeded)
            if next_id is not None:
                if step_result.get("result", {}).get("status") in {"error", "failed"}:
                    failed_step = failed_step or step_result.get("step")
                    detail = step_result.get("result", {})
                    failure_message = failure_message or detail.get("message") or detail.get("error") or f"Step {step_result.get('step')} failed."
                target = indexed.get(str(next_id))
                if target is None:
                    failed_step = step_result.get("step")
                    step_result["transition_error"] = f"Unknown target step: {next_id}"
                    failure_message = step_result["transition_error"]
                    break
                index = target[0]
                continue

            if not succeeded:
                failed_step = step_result.get("step")
                detail = step_result.get("result", {})
                failure_message = failure_message or detail.get("message") or detail.get("error") or f"Step {step_result.get('step')} failed."
            if not succeeded and fail_fast:
                break
            index += 1

        if visited >= maximum_steps and index < len(step_defs):
            failed_step = failed_step or "workflow_transition_limit"
            failure_message = failure_message or "Workflow transition limit was reached."

        # A failed move, cancellation, or transition limit can leave the shelf
        # detector active before the final QR scan gets a chance to stop it.
        from hardware.inventory_detection import finish_inventory_detection
        finish_inventory_detection(self.context, sweep_completed=False)

        low_battery_preempted = job_id is not None and self._is_low_battery_preempt_requested(job_id)
        cancelled = job_id is not None and self._is_cancelled(job_id)
        return {
            "status": "cancelled" if cancelled or low_battery_preempted else "error" if failed_step else "ok",
            "job_id": job_id,
            "requested_count": len(step_defs),
            "completed_count": len(results),
            "failed_step": failed_step,
            "error": "LOW_BATTERY: job interrupted at a safe step boundary." if low_battery_preempted else failure_message,
            "results": results,
        }

    @staticmethod
    def _expand_inventory_workflow(steps: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
        """Expand the backend's inventory scan into actual robot-side steps."""
        expanded = copy.deepcopy(steps)
        scan = next((s for s in expanded if isinstance(s, dict) and
                     s.get("type") == "SCAN" and (s.get("name") == "SCAN_QR_ON_BOTH_SHELF_LEVELS"
                         or (isinstance(s.get("params"), dict) and (s["params"].get("_inventory_shelf_scan")
                             or s["params"].get("sweep_shelf"))))), None)
        move = next((s for s in expanded if isinstance(s, dict) and
                     s.get("type") == "MOVE" and (s.get("name") == "MOVE_TO_INVENTORY_SHELF"
                         or (isinstance(s.get("params"), dict) and s["params"].get("target") == "${selected_shelf.start_endpoint}"))), None)
        if scan is None or move is None or not isinstance(scan.get("params"), dict):
            return expanded
        move_params = move.get("params") if isinstance(move.get("params"), dict) else move
        scan_params = scan.get("params") if isinstance(scan.get("params"), dict) else scan
        shelf_scan_enabled = (
            bool(move_params.get("_inventory_shelf_scan"))
            or move_params.get("movement_mode") == "MOVE_ALONG_SHELF"
            or bool(scan_params.get("_inventory_shelf_scan"))
        )
        if not shelf_scan_enabled:
            return expanded
        if (move.get("transitions") or {}).get("on_success") != scan.get("id"):
            raise ValueError("Inventory MOVE must transition to the inventory SCAN.")
        transitions = scan.get("transitions") or {}
        verify_id, error_id = transitions.get("on_success"), transitions.get("on_error")
        if not verify_id or not error_id:
            raise ValueError("Inventory SCAN must specify success and error transitions.")
        existing = {str(s.get("id")) for s in expanded}
        prefix = "__inventory_scan"
        while any(f"{prefix}_{suffix}" in existing for suffix in ("move", "scan", "evaluate")):
            prefix += "_"
        move_id, scan_id, evaluate_id = (f"{prefix}_{suffix}" for suffix in ("move", "scan", "evaluate"))
        scan["params"]["_inventory_shelf_scan"] = True
        scan["transitions"]["on_success"] = evaluate_id
        repeated_scan = copy.deepcopy(scan)
        repeated_scan.update(id=scan_id, name="SCAN_INVENTORY_POSITION")
        repeated_scan["transitions"]["on_success"] = evaluate_id
        lateral = {"id": move_id, "type": "MOVE", "name": "MOVE_ALONG_INVENTORY_SHELF",
                   "params": {"movement_mode": "MOVE_ALONG_SHELF"}, "output_mapping": {},
                   "transitions": {"on_success": scan_id, "on_error": error_id, "on_timeout": error_id}, "policy": {}}
        evaluate = {"id": evaluate_id, "type": "EVALUATE", "name": "CHECK_INVENTORY_SHELF_END",
                    "params": {"left": "${inventory_scan_complete}", "operator": "EQUAL", "right": True},
                    "output_mapping": {}, "transitions": {"on_true": verify_id, "on_false": move_id, "on_error": error_id}, "policy": {}}
        expanded.extend([lateral, repeated_scan, evaluate])
        return expanded

    def _next_step_id(
        self,
        step_def: Dict[str, Any],
        step_result: Dict[str, Any],
        succeeded: bool,
    ) -> Any:
        transitions = step_def.get("transitions", {})
        if not isinstance(transitions, dict):
            transitions = {}
        transitions = {**step_def, **transitions}
        result = step_result.get("result", {})
        step_type = str(step_result.get("step_type", "")).upper()

        if step_type == "EVALUATE":
            if result.get("status") == "error":
                return transitions.get("on_error")
            if result.get("result"):
                return transitions.get("on_true", transitions.get("on_true_step"))
            return transitions.get("on_false", transitions.get("on_false_step"))
        if step_type == "WAIT":
            status = result.get("status")
            if status == "event":
                return transitions.get("on_event", transitions.get("on_success"))
            if status == "timeout":
                return transitions.get("on_timeout", transitions.get("on_timeout_step"))
            if status == "cancelled":
                return transitions.get("on_cancel", transitions.get("on_cancel_step"))
        if succeeded:
            return transitions.get("on_success")
        if result.get("status") == "timeout":
            return transitions.get("on_timeout", transitions.get("on_timeout_step", transitions.get("on_error")))
        return transitions.get("on_error")

    def _run_execution(self, job_id: str, steps: List[Dict[str, Any]]) -> None:
        with self.lock:
            execution = self.executions.get(job_id, {})
            cancelled_before_start = execution.get("status") == "cancelled"
            self.executions[job_id] = {
                **execution,
                "status": "cancelled" if cancelled_before_start else "running",
                "job_id": job_id,
                "execution_mode": execution.get("execution_mode") or self.context.get("execution_mode"),
                "current_step": None,
                "current_step_name": None,
                "current_step_type": None,
                "expected_event_type": None,
                "allowed_values": [],
            }
        result = ({"status": "cancelled", "job_id": job_id, "requested_count": len(steps),
                   "completed_count": 0, "failed_step": None}
                  if cancelled_before_start else self.run_steps(steps, job_id=job_id))
        if (not cancelled_before_start
                and self._is_low_battery_preempt_requested(job_id)
                and result.get("status") != "cancelled"):
            result["status"] = "cancelled"
            result["error"] = "LOW_BATTERY: job interrupted at a safe step boundary."
        completion_reported = False
        should_return_to_park = result.get("status") in {"ok", "error"}
        if should_return_to_park:
            idle_wait_event = self._prepare_for_next_task_wait(job_id, result)
            # Report the terminal job state before the idle grace period so the UI can
            # update immediately while the robot stays available for another task.
            completion_reported = self._report_completion_with_retries(job_id, result)
            if idle_wait_event is not None:
                should_return_to_park = self._wait_for_next_task(job_id, idle_wait_event, result)
        if should_return_to_park:
            self._return_to_wait_point(job_id, result)
        final_status = "cancelled" if result.get("status") == "cancelled" else "completed" if result.get("status") == "ok" else "failed"
        with self.lock:
            self.executions[job_id] = {
                **self.executions.get(job_id, {}),
                "status": final_status,
                "expected_event_type": None,
                "allowed_values": [],
                "result": result,
            }
        if not completion_reported:
            self._publish_execution(job_id, final_status.upper(), result=result)
            self._report_completion_with_retries(job_id, result)
        with self.lock:
            queued_charge = self._queued_auto_charge if self.executions.get(job_id, {}).get("low_battery_preempt_requested") else None
            if queued_charge is not None:
                self._queued_auto_charge = None
        if queued_charge is not None:
            self._start_workflow(queued_charge, allow_safe_queue=True)

    def _prepare_for_next_task_wait(self, job_id: str, result: Dict[str, Any]) -> Optional[threading.Event]:
        with self.lock:
            execution = self.executions.get(job_id)
            if execution is None:
                return None
            execution_mode = str(execution.get("execution_mode") or self.context.get("execution_mode") or "real").lower()
            workflow_type = str(execution.get("workflow_type") or "").upper()
            if (
                execution_mode != "real"
                or execution.get("is_auto_charge")
                or workflow_type == "ROBOT_RETURN_AND_CHARGING"
            ):
                return None

            wait_event = threading.Event()
            execution["status"] = "completed" if result.get("status") == "ok" else "failed"
            execution["result"] = result
            execution["waiting_for_next_task"] = True
            self._idle_wait_events[job_id] = wait_event
            return wait_event

    def _wait_for_next_task(
        self,
        job_id: str,
        wait_event: threading.Event,
        workflow_result: Dict[str, Any],
    ) -> bool:
        wait_event.wait(timeout=120.0)

        with self.lock:
            task_received = wait_event.is_set()
            if self._idle_wait_events.get(job_id) is wait_event:
                self._idle_wait_events.pop(job_id, None)
            execution = self.executions.get(job_id)
            if execution is not None:
                execution["waiting_for_next_task"] = False
                # Reserve the robot for the PARK trip atomically with closing the task window.
                if not task_received and execution.get("status") in {"completed", "failed"}:
                    execution["status"] = "running"

        workflow_result["next_task_wait"] = {
            "status": "new_task_received" if task_received else "timeout",
            "message": (
                "A new task arrived; the robot will stay available for it."
                if task_received
                else "No new task arrived in 2 minutes; the robot will return to PARK."
            ),
        }
        return not task_received

    def _return_to_wait_point(self, job_id: str, workflow_result: Dict[str, Any]) -> None:
        if workflow_result.get("status") not in {"ok", "error"}:
            return
        with self.lock:
            execution = dict(self.executions.get(job_id, {}))
        execution_mode = str(execution.get("execution_mode") or self.context.get("execution_mode") or "real").lower()
        workflow_type = str(execution.get("workflow_type") or "").upper()
        if execution_mode != "real" or execution.get("is_auto_charge") or workflow_type == "ROBOT_RETURN_AND_CHARGING":
            return

        def record_skip(message: str) -> None:
            detail = {"status": "skipped", "message": message}
            workflow_result["return_to_wait_point"] = detail
            with self.lock:
                current = self.executions.get(job_id)
                if current is not None:
                    current["return_to_wait_point"] = detail
                    current["last_error"] = message
            print(f"Could not return to PARK: {message}", flush=True)

        if self._is_cancelled(job_id) or self._is_low_battery_preempt_requested(job_id):
            record_skip("Return was preempted by cancellation or low-battery handling.")
            return

        get_park_endpoint = getattr(self.runtime_gateway, "get_park_endpoint", None)
        if not callable(get_park_endpoint):
            record_skip("Runtime gateway cannot resolve a PARK point.")
            return
        try:
            target = get_park_endpoint()
        except Exception as exc:
            record_skip(str(exc))
            return

        if self._is_cancelled(job_id) or self._is_low_battery_preempt_requested(job_id):
            record_skip("Return was preempted by cancellation or low-battery handling.")
            return

        step_def = {
            "id": "__return_to_wait_point",
            "name": "Return to PARK",
            "type": "MOVE",
            "params": {
                "target": {key: target[key] for key in ("x", "y", "theta", "endpoint_id")},
                "speed_mode": "NORMAL",
                "obstacle_policy": "WAIT_RESUME",
                "timeout_sec": 180,
            },
        }
        self._set_current_step(job_id, step_def)
        try:
            step_result = self.execute_step(step_def)
        except Exception as exc:
            now = datetime.now(timezone.utc).isoformat()
            step_result = {
                "step_id": step_def["id"],
                "type": "MOVE",
                "status": "FAILED",
                "data": {"status": "error", "message": str(exc)},
                "error": str(exc),
                "attempt": 1,
                "started_at": now,
                "finished_at": now,
                "engine_status": "ok",
                "step": step_def["name"],
                "step_type": "MOVE",
                "result": {"status": "error", "message": str(exc)},
            }

        succeeded = self._step_succeeded(step_result, step_def)
        step_detail = step_result.get("result", {})
        error = None if succeeded else str(
            step_detail.get("message") or step_detail.get("error") or "Could not reach the PARK point."
        )
        detail = {
            "status": "completed" if succeeded else "failed",
            "endpoint_name": target["name"],
            "endpoint_id": target["endpoint_id"],
            "message": error,
            "result": step_detail,
        }
        workflow_result["return_to_wait_point"] = detail
        workflow_result.setdefault("results", []).append(step_result)
        workflow_result["requested_count"] = int(workflow_result.get("requested_count", 0)) + 1
        workflow_result["completed_count"] = int(workflow_result.get("completed_count", 0)) + 1
        with self.lock:
            current = self.executions.get(job_id)
            if current is not None:
                current["return_to_wait_point"] = detail
                current["last_result"] = step_detail
                current["last_error"] = error
        self._publish_execution(
            job_id,
            "STEP_COMPLETED" if succeeded else "STEP_FAILED",
            result=step_detail,
            error=error,
        )

    def _set_current_step(self, job_id: str, step_def: Dict[str, Any]) -> None:
        step_type = str(step_def.get("type", "WAIT")).upper()
        waits_for_event = (
            step_type == "WAIT"
            and str(step_def.get("wait_for", "")).upper() == "USER_TOUCH"
            and bool(step_def.get("event_type"))
        )
        with self.lock:
            execution = self.executions.get(job_id)
            if execution is None:
                return
            step_run_id = str(uuid.uuid4())
            step_id = self._step_identifier(step_def)
            execution.update({
                "current_step": step_id,
                "current_step_run_id": step_run_id,
                "current_step_name": self._step_name(step_def, step_id),
                "current_step_type": step_type,
                "expected_event_type": (
                    str(step_def.get("event_type")).upper() if waits_for_event else None
                ),
                "allowed_values": list(step_def.get("allowed_values") or []) if waits_for_event else [],
                "result_variable": step_def.get("result_variable") if waits_for_event else None,
                "step_status": "waiting" if waits_for_event else "running",
            })
        self._publish_execution(job_id, "WAITING" if waits_for_event else "RUNNING")

    def _publish_execution(
        self,
        job_id: str,
        status: str,
        result: Any = None,
        error: Optional[str] = None,
    ) -> None:
        with self.lock:
            execution = dict(self.executions.get(job_id, {}))
        if result is None:
            result = execution.get("last_result")
        job_id = execution.get("job_id")
        base_url = str(os.getenv("LIBOT_BACKEND_URL") or self.context.get("backend_base_url") or "").strip().rstrip("/")
        if not base_url or not job_id:
            return
        if error is None:
            error = execution.get("last_error")
        body = {
            "execution_mode": self.context.get("execution_mode") or execution.get("execution_mode"),
            "status": status,
            "stepId": execution.get("current_step"),
            "stepRunId": execution.get("current_step_run_id"),
            "stepName": execution.get("current_step_name"),
            "stepType": execution.get("current_step_type"),
            "expectedEventType": execution.get("expected_event_type"),
            "allowedValues": execution.get("allowed_values") or [],
            "expectedBookId": execution.get("assigned_book_id"),
            "result": result,
            "error": error,
        }
        if self.mqtt_transport is not None:
            attempts = 2 if str(status).upper() in {"STEP_COMPLETED", "STEP_FAILED", "WAITING", "COMPLETED", "FAILED", "CANCELLED"} else 1
            for attempt in range(attempts):
                try:
                    self.mqtt_transport.publish_event("job.execution.state", {"jobId": job_id, **body}, timeout=5.0)
                    return
                except Exception as exc:
                    self.context.update_metadata(execution_callback_error=str(exc))
                    if attempt + 1 < attempts:
                        time.sleep(0.5)
            return
        callback = request.Request(
            f"{base_url}/api/jobs/{job_id}/execution/events/state",
            data=json.dumps(body).encode("utf-8"),
            method="POST",
            headers={"Content-Type": "application/json"},
        )
        try:
            with request.urlopen(callback, timeout=5):
                pass
        except OSError as exc:
            self.context.update_metadata(execution_callback_error=str(exc))

    def _report_completion_with_retries(self, job_id: Any, result: Dict[str, Any]) -> bool:
        # Attempt to report completion up to 3 times, with increasing delays between attempts.
        for attempt in range(3):
            if self._report_completion(job_id, result):
                return True
            if not (os.getenv("LIBOT_BACKEND_URL") or self.context.get("backend_base_url")) or not job_id:
                return False
            if attempt < 2:
                time.sleep(0.5 * (attempt + 1))
        return False

    def _report_completion(self, job_id: Any, result: Dict[str, Any]) -> bool:
        base_url = str(
            os.getenv("LIBOT_BACKEND_URL") or self.context.get("backend_base_url") or ""
        ).strip().rstrip("/")
        if not base_url or not job_id:
            return False
        body = {
            "status": "CANCELLED" if result.get("status") == "cancelled" else "SUCCEEDED" if result.get("status") == "ok" else "FAILED",
            "message": result.get("error") or result.get("failed_step")
                or (result.get("return_to_wait_point") or {}).get("message"),
        }
        if self.mqtt_transport is not None:
            for delay in (0.0, 1.0, 2.0, 4.0):
                if delay > 0:
                    time.sleep(delay)
                try:
                    self.mqtt_transport.publish_event(
                        "job.execution.completed", {"jobId": job_id, **body}, timeout=10.0,
                    )
                    return True
                except Exception as exc:
                    self.context.update_metadata(completion_callback_error=str(exc))
            return False
        callback = request.Request(
            f"{base_url}/api/jobs/{job_id}/execution/completed",
            data=json.dumps(body).encode("utf-8"),
            method="POST",
            headers={"Content-Type": "application/json"},
        )
        try:
            with request.urlopen(callback, timeout=10):
                pass
            return True
        except OSError as exc:
            self.context.update_metadata(completion_callback_error=str(exc))
            return False

    def _is_cancelled(self, job_id: str) -> bool:
        with self.lock:
            execution = self.executions.get(job_id, {})
            return execution.get("status") == "cancelled"

    def _is_low_battery_preempt_requested(self, job_id: str) -> bool:
        with self.lock:
            return bool(self.executions.get(job_id, {}).get("low_battery_preempt_requested"))

    def _submit_touch_event(self, event_type: str, data: Any) -> None:
        with self.lock:
            active = next((key for key, item in self.executions.items() if item.get("status") in {"accepted", "running"}), None)
        if active:
            self._submit_event(event_type.upper(), data, active)

    def _validate_steps(self, steps: List[Any]) -> Optional[str]:
        if not steps:
            return "Workflow must contain at least one step."
        identifiers = []
        for index, definition in enumerate(steps):
            if not isinstance(definition, dict):
                return f"Step {index + 1} must be an object."
            step_type = str(definition.get("type", "")).upper()
            if step_type not in self.STEP_TYPES:
                return f"Step {index + 1} has unsupported type '{step_type}'."
            if "params" in definition:
                if not isinstance(definition.get("params"), dict):
                    return f"Step {index + 1} params must be an object."
                has_id = isinstance(definition.get("id"), str) and bool(definition["id"].strip())
                has_sequence = isinstance(definition.get("sequence"), str) and bool(definition["sequence"].strip())
                if not (has_id or has_sequence):
                    return f"Step {index + 1} envelope is missing 'id' or 'sequence'."
                if has_id and not has_sequence and "name" not in definition:
                    return f"Step {index + 1} envelope is missing 'name'."
                for field in ("output_mapping", "transitions", "policy"):
                    if field not in definition:
                        return f"Step {index + 1} envelope is missing '{field}'."
                if not isinstance(definition.get("output_mapping"), dict):
                    return f"Step {index + 1} output_mapping must be an object."
                if not isinstance(definition.get("transitions"), dict):
                    return f"Step {index + 1} transitions must be an object."
                if not isinstance(definition.get("policy"), dict):
                    return f"Step {index + 1} policy must be an object."
            identifiers.append(self._step_identifier(definition, index))
        if len(set(identifiers)) != len(identifiers):
            return "Workflow step ids must be unique."
        known = set(identifiers)
        transition_names = {
            "on_success", "on_error", "on_timeout", "on_event", "on_cancel",
            "on_true", "on_false", "on_true_step", "on_false_step", "on_timeout_step", "on_cancel_step"
        }
        for identifier, definition in zip(identifiers, steps):
            transitions = definition.get("transitions", {})
            if not isinstance(transitions, dict):
                return f"Step '{identifier}' transitions must be an object."
            transition_values = dict(definition)
            transition_values.update(transitions)
            for name, target in transition_values.items():
                if name.lower().startswith("on_") and name not in transition_names:
                    return f"Step '{identifier}' has unsupported transition '{name}'."
                if name in transition_names and name != name.lower():
                    return f"Step '{identifier}' transition names must use lowercase snake_case."
                if name in transition_names and target is not None and not isinstance(target, str):
                    return f"Step '{identifier}' transition '{name}' must name a step id."
                if name in transition_names and target is not None and target not in known:
                    return f"Step '{identifier}' transitions to unknown step '{target}'."
        return None

    def _preflight(
        self,
        require_hardware: bool,
        allow_active_workflow: bool = False,
        require_robot_ui: bool = True,
    ) -> Dict[str, Any]:
        execution_mode = str(os.getenv("LIBOT_EXECUTION_MODE") or self.settings.get("runtime", {}).get("id", "real")).lower()
        checks: Dict[str, Any] = {"execution_mode": execution_mode}
        with self.lock:
            active_workflow = any(item.get("status") in {"accepted", "running"} for item in self.executions.values())
            if not allow_active_workflow and active_workflow:
                return self._error("The robot is already running another workflow.", "PREFLIGHT_FAILED", checks=checks)
        if allow_active_workflow:
            checks["active_workflow"] = active_workflow
        if self.runtime_gateway is None or getattr(self.runtime_gateway, "_node", None) is None:
            return self._error("ROS/Nav2 runtime is unavailable.", "PREFLIGHT_FAILED", checks=checks)
        if getattr(self.runtime_gateway, "error", None):
            return self._error(str(self.runtime_gateway.error), "PREFLIGHT_FAILED", checks=checks)
        try:
            if not self.runtime_gateway.navigation_ready(timeout_sec=2.0):
                return self._error("Nav2 navigate_to_pose action server is unavailable.", "PREFLIGHT_FAILED", checks=checks)
        except Exception as exc:
            return self._error(f"Nav2 preflight failed: {exc}", "PREFLIGHT_FAILED", checks=checks)
        checks["navigation"] = "ready"

        if require_hardware and execution_mode == "real":
            hardware = self.settings.get("hardware", {})
            scanner = hardware.get("scanner", {})
            scanner_device = str(scanner.get("device", "")).lower()
            if not scanner.get("enabled", False) or not scanner_device.startswith("imx500"):
                return self._error("Physical workflow requires the configured IMX500 camera scanner.", "PREFLIGHT_FAILED", checks=checks)
            from hardware.barcode_scanner import BarcodeScanner
            scanner_check = BarcodeScanner(scanner).probe()
            checks["scanner"] = scanner_check
            if scanner_check.get("status") != "ready":
                return self._error(scanner_check.get("message", "IMX500 camera is unavailable."), "PREFLIGHT_FAILED", checks=checks)
            if require_robot_ui:
                ui = hardware.get("ui", {})
                if not ui.get("enabled", False) or str(ui.get("driver", "tkinter")).lower() != "tkinter":
                    return self._error("Physical workflow requires the robot display/touchscreen.", "PREFLIGHT_FAILED", checks=checks)
                if str(ui.get("driver", "tkinter")).lower() == "tkinter" and not os.getenv("DISPLAY") and os.name != "nt":
                    return self._error("DISPLAY is not set for the robot touchscreen.", "PREFLIGHT_FAILED", checks=checks)
                from hardware.ui_controller import UIController
                ui_check = UIController.probe()
                checks["display"] = ui_check
                if ui_check.get("status") != "ready":
                    return self._error(ui_check.get("message", "Touchscreen display is unavailable."), "PREFLIGHT_FAILED", checks=checks)
            else:
                checks["display"] = "not_required_for_workflow"
            speaker = hardware.get("speaker", {})
            if not speaker.get("enabled", False) or not (shutil.which("espeak-ng") or shutil.which("espeak")):
                return self._error("Physical workflow requires an enabled speaker and espeak-ng/espeak.", "PREFLIGHT_FAILED", checks=checks)
            if os.name != "nt" and not os.path.exists("/dev/snd"):
                return self._error("Physical workflow speaker device /dev/snd is unavailable.", "PREFLIGHT_FAILED", checks=checks)
            checks["speaker"] = "ready"
        else:
            checks["sensors"] = "simulated"
        return {"status": "ok", "checks": checks}

    def _start_workflow(self, request: Dict[str, Any], allow_safe_queue: bool = False) -> Dict[str, Any]:
        steps = request.get("steps")
        if not isinstance(steps, list):
            return self._error("start_workflow requires a steps array.")
        job_id = str(request.get("job_id") or "").strip()
        if not job_id:
            return self._error("start_workflow requires job_id.", "INVALID_WORKFLOW")
        if "initial_context" in request:
            return self._error("initial_context is not supported; put workflow data in step params.", "INVALID_WORKFLOW")
        workflow_type = str(request.get("workflow_type") or "").upper()
        guidance = workflow_type in {"SEARCH_AND_GUIDE_TO_BOOK", "SEARCH_AND_GUIDE_TO_FACILITY"}
        if guidance:
            if any(
                    not isinstance(step, dict) or not isinstance(step.get("sequence"), str)
                    or not step["sequence"].strip() or "id" in step for step in steps):
                return self._error("Guidance requires job_id and sequence-based steps without id.", "INVALID_WORKFLOW")
        steps = copy.deepcopy(steps)
        for step in steps:
            if isinstance(step, dict) and "sequence" in step:
                step.setdefault("id", str(step["sequence"]))
                step.setdefault("name", str(step["sequence"]))
        validation_error = self._validate_steps(steps)
        if validation_error:
            return self._error(validation_error, "INVALID_WORKFLOW")
        execution_mode = str(request.get("execution_mode") or getattr(self.mqtt_transport, "execution_mode", "")
                             or os.getenv("LIBOT_EXECUTION_MODE") or self.settings.get("runtime", {}).get("id", "real")).lower()
        runtime_context = {
            "backend_base_url": str(os.getenv("LIBOT_BACKEND_URL") or request.get("backend_base_url") or ""),
            "execution_mode": execution_mode,
        }
        # Preserve charging behavior for workflows using the current step contract.
        if not workflow_type and any(str(step.get("type", "")).upper() == "NOTIFY"
                                     and "điểm sạc" in str((step.get("params") or {}).get("content", "")).lower()
                                     for step in steps if isinstance(step, dict)):
            workflow_type = "ROBOT_RETURN_AND_CHARGING"
        pose = getattr(self.runtime_gateway, "pose", None)
        if isinstance(pose, dict) and "x" in pose and "y" in pose:
            runtime_context["current_pose"] = {"x": pose["x"], "y": pose["y"], "theta": pose.get("theta", pose.get("yaw", 0.0))}
        if allow_safe_queue and execution_mode != "real":
            return self._error("Automatic charging is available only for the real runtime.")

        queued = False
        with self.lock:
            for idle_wait_event in self._idle_wait_events.values():
                idle_wait_event.set()

            active = next(
                ((active_id, item) for active_id, item in self.executions.items()
                 if item.get("status") in {"accepted", "running"}),
                None,
            )
            if active and allow_safe_queue:
                active_id, active_execution = active
                if active_execution.get("is_auto_charge"):
                    return {"status": "accepted", "job_id": active_id, "already_charging": True}
                if self._queued_auto_charge is not None:
                    return self._error("A low-battery charging workflow is already queued.")
                self._queued_auto_charge = dict(request)
                active_execution["low_battery_preempt_requested"] = True
                self.context.set("low_battery_preempt_requested", True)
                self.executions[job_id] = {
                    "status": "queued",
                    "job_id": job_id,
                    "execution_mode": execution_mode,
                    "is_auto_charge": True,
                }
                queued = True
            elif active:
                return self._error("The robot is already running another workflow.")
            else:
                current = self.executions.get(job_id)
                if current and current.get("status") in {"accepted", "running"}:
                    return self._error(f"Execution {job_id} is already running.")
                self.context = RobotContext()
                self.context.update_variables(runtime_context)
                self.context.set("job_id", job_id)
                self.executions[job_id] = {
                    "status": "accepted",
                    "job_id": job_id,
                    "execution_mode": request.get("execution_mode", self.context.get("execution_mode")),
                    "workflow_type": workflow_type,
                    "assigned_book_id": None,
                    "current_step": None,
                    "current_step_name": None,
                    "current_step_type": None,
                    "expected_event_type": None,
                    "allowed_values": [],
                    "is_auto_charge": bool(allow_safe_queue),
                }

        if queued:
            self._publish_execution(job_id, "QUEUED", result={"message": "Waiting for the current safe step to finish.", "preemptedJobId": active[0]})
            return {"status": "accepted", "job_id": job_id, "queued": True}

        thread = threading.Thread(
            target=self._run_execution,
            args=(job_id, steps),
            daemon=True,
        )
        self._publish_execution(job_id, "ACCEPTED")
        thread.start()
        return {"status": "accepted", "job_id": job_id}

    def handle_request(self, request: Any) -> Dict[str, Any]:
        if isinstance(request, list):
            return self.run_steps(request)
        if not isinstance(request, dict):
            return self._error("Request must be a JSON object or an array of steps.")

        command = str(request.get("command", request.get("action", ""))).lower()
        if not command and "type" in request:
            command = "run_step"

        if command in {"ping", "health"}:
            return {
                "status": "ok",
                "message": "libot workflow engine is running",
                "step_types": sorted(self.STEP_TYPES.keys()),
            }

        if command == "preflight_workflow":
            return self._preflight(
                bool(request.get("require_hardware", False)),
                allow_active_workflow=bool(request.get("allow_active_workflow", False)),
                require_robot_ui=bool(request.get("require_robot_ui", True)),
            )

        if command == "cancel_workflow":
            job_id = str(request.get("job_id") or "")
            with self.lock:
                execution = self.executions.get(job_id)
                if execution is None:
                    return self._error("Workflow execution was not found.")
                if execution.get("status") not in {"accepted", "running"}:
                    return self._error("Workflow is not active.")
                execution["status"] = "cancelled"
                self.context.set("workflow_cancelled", True)
                self.context.push_event("WORKFLOW_CANCELLED", {"status": "cancelled"})
                active_navigation = self._active_navigation
            if active_navigation is not None:
                active_navigation.stop()
            if self.runtime_gateway is not None:
                self.runtime_gateway.cancel_active_navigation()
            self._publish_execution(job_id, "CANCELLED")
            return {"status": "accepted", "job_id": job_id}

        if command == "run_workflow":
            steps = request.get("steps")

            if not isinstance(steps, list):
                return self._error(
                    "run_workflow requires a steps array."
                )

            return self.run_steps(
                steps,
                fail_fast=bool(request.get("fail_fast", True)),
                job_id=request.get("job_id"),
            )
        if command == "start_workflow":
            return self._start_workflow(request)
        if command == "start_auto_charge":
            return self._start_workflow(request, allow_safe_queue=True)
        if command == "run_step":
            step_def = request.get("step", request if "type" in request else None)
            if not isinstance(step_def, dict):
                return self._error("run_step requires a step object or top-level type.")
            return self.execute_step(step_def)

        if command == "run_workflow":
            steps = request.get("steps")
            if not isinstance(steps, list):
                return self._error("run_workflow requires a steps array.")
            return self.run_steps(steps)

        if command == "load_workflow":
            steps = request.get("steps")
            if not isinstance(steps, list):
                return self._error("load_workflow requires a steps array.")
            with self.lock:
                self.steps = [self.create_step(step_def) for step_def in steps]
            return {
                "status": "ok",
                "count": len(self.steps),
            }

        if command == "get_context":
            return {
                "status": "ok",
                "context": self.context.snapshot(),
            }

        if command == "set_context":
            values = request.get("values", request.get("variables"))
            if not isinstance(values, dict):
                return self._error("set_context requires values or variables object.")
            with self.lock:
                self.context.update_variables(values)
            return {
                "status": "ok",
                "context": self.context.snapshot(),
            }

        if command == "submit_event":
            event_type = request.get("event_type")
            if not event_type:
                return self._error("submit_event requires event_type.", "INVALID_EVENT_DATA")
            return self._submit_event(
                str(event_type).upper(),
                request.get("data", request.get("value")),
                str(request.get("job_id") or ""),
            )

        if command == "get_execution":
            job_id = str(request.get("job_id") or "")
            with self.lock:
                execution = self.executions.get(job_id)
                if execution is None:
                    return self._error(f"Execution {job_id or '<missing>'} was not found.")
                execution_snapshot = dict(execution)
                execution_snapshot["currentStep"] = execution_snapshot.pop("current_step", None)
                execution_snapshot["currentStepName"] = execution_snapshot.pop("current_step_name", None)
                execution_snapshot["currentStepType"] = execution_snapshot.pop("current_step_type", None)
                execution_snapshot["expectedEventType"] = execution_snapshot.pop("expected_event_type", None)
                execution_snapshot["allowedValues"] = execution_snapshot.pop("allowed_values", [])
                execution_snapshot["expectedBookId"] = execution_snapshot.pop("assigned_book_id", None)
                execution_snapshot.pop("result_variable", None)
            return {"status": "ok", "job_id": job_id, "execution": execution_snapshot}

        if command == "supported_step_types":
            return {
                "status": "ok",
                "step_types": sorted(self.STEP_TYPES.keys()),
            }

        return self._error(f"Unsupported command: {command or '<missing>'}")

    def _submit_event(self, event_type: str, data: Any, requested_job_id: str = "") -> Dict[str, Any]:
        with self.lock:
            if requested_job_id:
                candidate = self.executions.get(requested_job_id)
                active = (requested_job_id, candidate) if candidate and candidate.get("status") in {"accepted", "running"} else None
            else:
                active = next(
                    (
                        (job_id, execution)
                        for job_id, execution in self.executions.items()
                        if execution.get("status") in {"accepted", "running"}
                    ),
                    None,
                )
            if active is None:
                return self._error(
                    "There is no active workflow waiting for an event.",
                    "NO_ACTIVE_EXECUTION",
                )

            job_id, execution = active
            expected_event_type = execution.get("expected_event_type")
            if not expected_event_type or event_type != expected_event_type:
                return self._error(
                    f"Workflow expects event '{expected_event_type or '<none>'}', not '{event_type}'.",
                    "UNEXPECTED_EVENT",
                    current_step=execution.get("current_step"),
                    expected_event_type=expected_event_type,
                )

            selected = self._event_value(data, execution.get("result_variable"))
            execution_mode = str(execution.get("execution_mode") or self.context.get("execution_mode") or "").lower()
            if event_type == "BOOK_SELECTED":
                expected_book_id = self.context.get("book_id")
                if execution_mode == "sim":
                    if expected_book_id and str(selected) != str(expected_book_id):
                        self.context.set("book_item_id", None)
                    self.context.set("book_id", selected)
                elif expected_book_id and str(selected) != str(expected_book_id):
                    return self._error(
                        "Selected book does not match the book assigned to this execution.",
                        "INVALID_EVENT_DATA",
                    )
            allowed_values = execution.get("allowed_values") or []
            if allowed_values and selected not in allowed_values:
                return self._error(
                    f"Value '{selected}' is not allowed at step {execution.get('current_step')}.",
                    "INVALID_EVENT_DATA",
                    current_step=execution.get("current_step"),
                    allowed_values=allowed_values,
                )

            if selected == "START_GUIDANCE" and self.context.get("book_detail") is not None:
                target_error = self._validate_book_navigation_target()
                if target_error is not None:
                    return self._error(
                        target_error,
                        "INVALID_NAVIGATION_TARGET",
                        current_step=execution.get("current_step"),
                    )

            self.context.push_event(event_type, data)
            return {
                "status": "accepted",
                "job_id": job_id,
                "current_step": execution.get("current_step"),
                "event_type": event_type,
            }

    def _event_value(self, data: Any, result_variable: Any = None) -> Any:
        if not isinstance(data, dict):
            return data
        if result_variable and result_variable in data:
            return data[result_variable]
        for key in (
            "value", "action", "selectedBookId", "selected_book_id", "bookId", "book_id",
            "facilityId", "facility_id", "selectedFacilityId", "selected_facility_id", "observation", "rating",
        ):
            if key in data:
                return data[key]
        return data

    def _validate_book_navigation_target(self) -> Optional[str]:
        book_detail = self.context.get("book_detail")
        location = book_detail.get("location") if isinstance(book_detail, dict) else None
        endpoint = location.get("endpoint") if isinstance(location, dict) else None
        if not isinstance(endpoint, dict):
            return "The selected book has no active navigation endpoint."

        for coordinate in ("x", "y", "theta"):
            value = endpoint.get(coordinate)
            try:
                if value is None or not math.isfinite(float(value)):
                    raise ValueError
            except (TypeError, ValueError):
                return f"The selected book endpoint has an invalid {coordinate} coordinate."
        return None

    def _error(self, message: str, code: Optional[str] = None, **details: Any) -> Dict[str, Any]:
        result = {
            "status": "error",
            "message": message,
        }
        if code:
            result["code"] = code
        result.update(details)
        return result

    def _with_default_step_config(self, step_def: Dict[str, Any]) -> Dict[str, Any]:
        if not isinstance(step_def, dict):
            raise ValueError("Workflow step definition must be an object.")
        if "params" in step_def:
            params = step_def.get("params")
            if not isinstance(params, dict):
                raise ValueError("Workflow step params must be an object.")
            enriched = dict(params)
            for key in ("id", "name", "type", "output_mapping", "transitions", "policy"):
                if key in step_def:
                    enriched[key] = step_def[key]
        else:
            enriched = dict(step_def)
        step_id = str(enriched.get("id") or step_def.get("id") or "").strip()
        step_overrides = self.context.get("step_overrides")
        if step_id and isinstance(step_overrides, dict):
            override = step_overrides.get(step_id)
            if isinstance(override, dict):
                for o_key, o_val in override.items():
                    if o_val is not None and o_val != "":
                        enriched[o_key] = o_val
        step_type = str(enriched.get("type", "WAIT")).upper()
        hardware = self.settings.get("hardware", {})

        if (enriched.get("_inventory_shelf_scan")
                or enriched.get("movement_mode") == "MOVE_ALONG_SHELF"
                or (step_type == "SCAN" and (
                    str(enriched.get("operation", "")).upper() == "SWEEP_AND_SCAN_SHELF"
                    or bool(enriched.get("sweep_shelf"))
                ))):
            enriched["_inventory_shelf_scan"] = True
            enriched["_inventory_scan_settings"] = hardware.get("inventory_scan", {})
            enriched["backend_base_url"] = (self.settings.get("backend", {}).get("base_url")
                                             or self.settings.get("runtime", {}).get("backend_url"))

        if step_type == "SCAN":
            scanner = hardware.get("scanner", {})
            if (self.context.metadata.get("inventory_local_scope") or isinstance(self.context.get("selected_shelf"), dict)) and not enriched.get("_inventory_shelf_scan"):
                enriched.setdefault("timeout_sec", 120)
            execution_mode = str(self.context.get("execution_mode") or "real").lower()
            enriched["_execution_mode"] = execution_mode
            if execution_mode == "real" and str(enriched.get("sensor", "camera")).lower() != "patrol_observation":
                enriched["device"] = scanner.get("device", enriched.get("device", enriched.get("sensor", "camera")))
            elif execution_mode == "sim":
                enriched["device"] = "simulation"
            else:
                enriched.setdefault("device", scanner.get("device", enriched.get("sensor", "camera")))
            enriched.setdefault("timeout_sec", scanner.get("timeout_sec", 5))
            enriched.setdefault("vision_mode", scanner.get("vision_mode", "local"))
            if enriched.get("_inventory_shelf_scan"):
                enriched["_inventory_visual_detector"] = {
                    "device": scanner.get("device"),
                    "threshold": scanner.get("patrol_threshold", 0.70),
                    "backend_base_url": (self.settings.get("backend", {}).get("base_url")
                                         or self.settings.get("runtime", {}).get("backend_url")),
                }

        if step_type == "MOVE" and (
            enriched.get("scan_while_moving")
            or str(enriched.get("speed_mode", enriched.get("speed", ""))).upper() == "PATROL"
        ):
            scanner = hardware.get("scanner", {})
            enriched["_patrol_camera"] = {
                "device": scanner.get("device"),
            }
            backend = self.settings.get("backend", {}).get("base_url") or self.settings.get("runtime", {}).get("backend_url")
            if backend:
                enriched.setdefault("backend_base_url", backend)

        if step_type == "WAIT":
            motion_safety = hardware.get("motion_safety")
            if motion_safety and "motion_safety" not in enriched:
                enriched["motion_safety"] = motion_safety
            if hardware.get("ui") and "ui" not in enriched:
                enriched["ui"] = hardware["ui"]

        if step_type == "DISPLAY" and "ui" not in enriched:
            enriched["ui"] = hardware.get("ui", {})

        if step_type == "NOTIFY" and "speaker" not in enriched:
            enriched["speaker"] = hardware.get("speaker", {})

        if step_type == "PROCESS_DATA":
            enriched["_execution_mode"] = str(self.context.get("execution_mode") or "real").lower()
            backend = self.settings.get("backend", {})
            if backend.get("base_url"):
                enriched.setdefault("backend_base_url", backend["base_url"])
            if str(enriched.get("action", enriched.get("operation", ""))).upper() == "CAPTURE_PATROL_ENDPOINT":
                scanner = hardware.get("scanner", {})
                enriched["_patrol_capture"] = {
                    "device": scanner.get("device"),
                }
                enriched.setdefault("timeout_sec", 55)

        return enriched
