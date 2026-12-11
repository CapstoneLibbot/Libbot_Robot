from __future__ import annotations

import math
import os
import threading
import time
from typing import Any, Dict, Iterable, Optional, Tuple

from core.context import RobotContext
from hardware.navigation import NavigationController
from steps.base_step import BaseStep


class MoveStep(BaseStep):
    """Step Type: MOVE

    Executes AMR navigation on a 2D map through the navigation HAL.
    """

    SPEED_MODES = {"NORMAL", "SLOW_GUIDE", "PATROL"}
    OBSTACLE_POLICIES = {"WAIT_RESUME", "REROUTE", "DETECT_AND_WAIT"}
    OBSTACLE_POLICY_ALIASES = {"WAIT": "WAIT_RESUME"}
    INVENTORY_TARGET_SEGMENT_M = 0.15

    def __init__(self, config: Optional[Dict[str, Any]] = None):
        super().__init__(config)
        self.target = self.config.get("target")
        self.endpoint_id = self.config.get("endpoint_id")
        self.speed_mode = self._normalize_enum(self.config.get("speed_mode", self.config.get("speed")), "NORMAL")
        self.obstacle_policy = self._normalize_obstacle_policy(self.config.get("obstacle_policy"))
        self.scan_while_moving = bool(self.config.get("scan_while_moving", False))
        self.timeout_sec = self._extract_optional_int(self.config.get("timeout_sec"))
        self.path_id = self.config.get("path_id")
        self.navigation = NavigationController()
        self._cancel_requested = threading.Event()
        self._patrol_obstacle_monitor = None
        self.zone_action_checker = self.config.get("_zone_action_checker")
        self.runtime_gateway = self.config.get("_runtime_gateway")
        self.shelf_motion = None
        scan_settings = self.config.get("_inventory_scan_settings") or {}
        if (self.config.get("movement_mode") == "MOVE_ALONG_SHELF" or self.config.get("require_lidar_shelf_alignment")
                or scan_settings.get("require_lidar_shelf_alignment", False)):
            from hardware.shelf_motion import ShelfMotionController
            self.shelf_motion = ShelfMotionController(self.runtime_gateway, self.config.get("_inventory_scan_settings"))

    def stop(self) -> None:
        self._cancel_requested.set()
        if self._patrol_obstacle_monitor is not None:
            self._patrol_obstacle_monitor.abort()
        self.navigation.stop()
        if self.shelf_motion is not None:
            self.shelf_motion.stop()

    def _move_inventory_segment(self, context: RobotContext) -> Dict[str, Any]:
        started_at = time.monotonic()
        target = None
        try:
            start, end = context.get("inventory_scan_start"), context.get("inventory_scan_end")
            segments = int(context.get("inventory_scan_segments") or 0)
            index = int(context.get("inventory_scan_index") or 0)
            if not isinstance(start, dict) or not isinstance(end, dict) or not 0 <= index < segments <= 1000:
                raise ValueError("Inventory scan segment state is invalid.")
            length = math.hypot(end["x"] - start["x"], end["y"] - start["y"])
            if not math.isfinite(length) or length <= 0:
                raise ValueError("Inventory scan endpoint distance is invalid.")
            fraction = min((index + 1) * self.INVENTORY_TARGET_SEGMENT_M / length, 1.0)
            if index + 1 == segments:
                fraction = 1.0
            target = {"x": start["x"] + (end["x"] - start["x"]) * fraction,
                      "y": start["y"] + (end["y"] - start["y"]) * fraction,
                      "theta": start["theta"]}
            is_final = index + 1 == segments
            if is_final:
                target["_final_scan_endpoint"] = True
            initial_pose = self.runtime_gateway._lookup_map_pose()
            if not initial_pose:
                raise RuntimeError("Robot pose unavailable before inventory movement.")
            for attempt in range(3 if is_final else 1):
                self.shelf_motion.move_to(target, context)
                self.shelf_motion.wait_stopped(context)
                alignment = self.shelf_motion.align_and_shift_path(context)
                target["x"] += alignment["shift_x"]
                target["y"] += alignment["shift_y"]
                actual_pose = self.runtime_gateway._lookup_map_pose()
                if not actual_pose:
                    raise RuntimeError("Robot pose unavailable after inventory movement.")
                if not is_final:
                    break
                lateral_error = abs(((target["x"] - actual_pose["x"]) * (end["x"] - start["x"])
                                     + (target["y"] - actual_pose["y"]) * (end["y"] - start["y"])) / length)
                if lateral_error <= 0.02:
                    break
            else:
                raise RuntimeError("Robot did not reach the final shelf endpoint within 2 cm.")
            context.set("inventory_scan_index", index + 1)
            context.set("inventory_scan_complete", index + 1 == segments)
            context.set("current_pose", actual_pose)
            context.set("move_status", "COMPLETED")
            displacement = math.hypot(actual_pose["x"] - initial_pose["x"], actual_pose["y"] - initial_pose["y"])
            return {"status": "ok", "type": "MOVE", "move_status": "COMPLETED", "target": target,
                    "final_pose": actual_pose, "start_pose": initial_pose, "actual_displacement_m": displacement,
                    "segment_index": index + 1, "segment_count": segments,
                    "shelf_clearance_m": alignment["clearance_m"]}
        except (ValueError, TypeError, KeyError, RuntimeError, OSError, ImportError) as exc:
            self.stop()
            return self._error_payload(
                context, str(exc), error_code="SHELF_MOTION_FAILED" if target else "INVALID_INPUT",
                target=target, nav2_result_code=None,
                duration_ms=int((time.monotonic() - started_at) * 1000),
            )

    def _normalize_enum(self, value: Any, default: str) -> str:
        if value is None:
            return default
        return str(value).upper()

    def _normalize_obstacle_policy(self, value: Any) -> str:
        policy = self._normalize_enum(value, "WAIT_RESUME")
        return self.OBSTACLE_POLICY_ALIASES.get(policy, policy)

    def _extract_optional_int(self, value: Any) -> Optional[int]:
        if value is None:
            return None
        try:
            return int(value)
        except (TypeError, ValueError):
            return None

    def _extract_numeric(self, value: Any, default: float = 0.0) -> float:
        try:
            return float(value)
        except (TypeError, ValueError):
            return float(default)

    def _normalize_target(self, raw_target: Any) -> Optional[Dict[str, Any]]:
        if raw_target is None:
            return None

        if isinstance(raw_target, dict):
            if "x" in raw_target or "y" in raw_target:
                target = {
                    "x": self._extract_numeric(raw_target.get("x"), 0.0),
                    "y": self._extract_numeric(raw_target.get("y"), 0.0),
                }
                if raw_target.get("endpoint_id") is not None:
                    target["endpoint_id"] = raw_target["endpoint_id"]
                elif raw_target.get("id") is not None:
                    target["endpoint_id"] = raw_target["id"]
                if raw_target.get("theta") is not None:
                    target["theta"] = self._extract_numeric(raw_target.get("theta"), 0.0)
                return target

            nested = raw_target.get("target") or raw_target.get("destination") or raw_target.get("endpoint")
            if nested is not None:
                return self._normalize_target(nested)

            if "endpoint_id" in raw_target or "id" in raw_target:
                target = {"endpoint_id": raw_target.get("endpoint_id", raw_target.get("id"))}
                if raw_target.get("x") is not None:
                    target["x"] = self._extract_numeric(raw_target.get("x"), 0.0)
                if raw_target.get("y") is not None:
                    target["y"] = self._extract_numeric(raw_target.get("y"), 0.0)
                return target

            return None

        if isinstance(raw_target, (list, tuple)):
            if len(raw_target) >= 2:
                return {
                    "x": self._extract_numeric(raw_target[0], 0.0),
                    "y": self._extract_numeric(raw_target[1], 0.0),
                }
            return None

        if isinstance(raw_target, str):
            return {"endpoint_id": raw_target}

        return None

    def _resolve_target(
        self,
        context: RobotContext,
    ) -> Optional[Dict[str, Any]]:
        
        if self.target is not None:
            normalized = self._normalize_target(self.resolve(context, self.target))

            if normalized is not None:
                return normalized

        if self.endpoint_id is not None:
            runtime_destination = self._normalize_target(context.get("destination"))
            if runtime_destination is not None and "x" in runtime_destination and "y" in runtime_destination:
                runtime_destination["endpoint_id"] = self.resolve(context, self.endpoint_id)
                return runtime_destination
            return {
                "endpoint_id": self.resolve(context, self.endpoint_id),
            }

        # Context chỉ là fallback.
        candidate_keys: Iterable[str] = (
            "destination",
            "target_endpoint_id",
            "selected_facility_id",
            "current_shelf_endpoint",
            "target_shelves",
            "endpoint_id",
            "target",
        )

        for key in candidate_keys:
            value = context.get(key)

            if value is not None:
                normalized = self._normalize_target(value)

                if normalized is not None:
                    return normalized

        return None

    def _resolve_goal(self, context: RobotContext) -> Tuple[Optional[Dict[str, Any]], Optional[str]]:
        target = self._resolve_target(context)
        if target is None:
            return None, "No valid endpoint_id, target, or path_id was provided for the move step."

        destination = dict(target)
        if "endpoint_id" in destination and not destination.get("endpoint_id"):
            return None, "endpoint_id must be a non-empty string."

        if "x" not in destination or "y" not in destination:
            return (
                None,
                "MOVE requires x and y. "
                "endpoint_id is only used for identification.",
            )

        if "x" in destination or "y" in destination:
            x_value = self._extract_numeric(destination.get("x"), 0.0)
            y_value = self._extract_numeric(destination.get("y"), 0.0)
            target_pose = {
                "x": x_value,
                "y": y_value,
                "theta": self._extract_numeric(destination.get("theta"), 0.0),
            }
            if destination.get("endpoint_id") is not None:
                target_pose["endpoint_id"] = destination["endpoint_id"]
            return {"target": target_pose, "path_id": self.resolve(context, self.path_id)}, None

        return {"target": {"endpoint_id": destination["endpoint_id"]}, "path_id": self.resolve(context, self.path_id)}, None

    def _validate_navigation_options(self) -> Optional[str]:
        if self.speed_mode not in self.SPEED_MODES:
            return f"Invalid speed_mode '{self.speed_mode}'. Expected one of: {', '.join(sorted(self.SPEED_MODES))}."
        if self.obstacle_policy not in self.OBSTACLE_POLICIES:
            return (
                f"Invalid obstacle_policy '{self.obstacle_policy}'. "
                f"Expected one of: {', '.join(sorted(self.OBSTACLE_POLICIES))}."
            )
        return None

    def _error_payload(self, context: RobotContext, message: str, *, error_code: str = "INVALID_INPUT",
                       target: Any = None, nav2_result_code: Any = "INVALID_INPUT",
                       duration_ms: int = 0) -> Dict[str, Any]:
        current_pose = context.get("current_pose", {"x": 0.0, "y": 0.0, "theta": 0.0})
        context.set("move_status", "FAILED")
        return {
            "status": "error",
            "type": "MOVE",
            "move_status": "FAILED",
            "message": message,
            "target": target,
            "final_pose": None,
            "nav2_result_code": nav2_result_code,
            "error_code": error_code,
            "duration_ms": duration_ms,
            "obstacle_info": None,
            "speed_mode": self.speed_mode,
            "obstacle_policy": self.obstacle_policy,
            "scan_while_moving": self.scan_while_moving,
            "timeout_sec": self.timeout_sec,
            "current_pose": current_pose,
            "observations": [],
            "actual_distance_m": 0.0,
        }

    def execute(self, context: RobotContext) -> Any:
        started_at = time.monotonic()
        if self.config.get("movement_mode") == "MOVE_ALONG_SHELF":
            return self._move_inventory_segment(context)
        current_pose = context.get("current_pose", {"x": 0.0, "y": 0.0, "theta": 0.0})
        validation_error = self._validate_navigation_options()
        if validation_error is not None:
            return self._error_payload(context, validation_error)

        if self.config.get("_inventory_shelf_scan"):
            try:
                from steps.inventory_navigation import resolve_shelf_endpoints
                start, end = resolve_shelf_endpoints(context, self.runtime_gateway)
                if end is None:
                    segments = 0
                    scan_complete = True
                else:
                    distance = math.hypot(end["x"] - start["x"], end["y"] - start["y"])
                    segments = math.ceil(distance / self.INVENTORY_TARGET_SEGMENT_M - 1e-9)
                    if not 1 <= segments <= 1000:
                        raise ValueError("Inventory shelf must require between 1 and 1000 scan segments.")
                    scan_complete = False
                context.set("inventory_scan_start", start)
                context.set("inventory_scan_end", end)
                context.set("_inventory_alignment_active", False)
                context.set("_inventory_shelf_reference", None)
                context.set("inventory_scan_segments", segments)
                context.set("inventory_scan_index", 0)
                context.set("inventory_scan_complete", scan_complete)
                context.set("inventory_scanned_items", [])
                context.set("scanned_items", [])
                resolved_goal, goal_error = {"target": start, "path_id": None}, None
            except (OSError, KeyError, TypeError, ValueError) as exc:
                return self._error_payload(context, str(exc))
        else:
            resolved_goal, goal_error = self._resolve_goal(context)
        if goal_error is not None or resolved_goal is None:
            return self._error_payload(context, goal_error or "Invalid navigation goal.")

        requested_target = resolved_goal.get("target") or {"path_id": resolved_goal.get("path_id")}
        if callable(self.zone_action_checker) and isinstance(requested_target, dict):
            try:
                blocking_zone = self.zone_action_checker("GOAL", requested_target)
                if blocking_zone:
                    return self._error_payload(
                        context,
                        f"Navigation target is inside a {blocking_zone} zone.",
                    )
            except (TypeError, ValueError):
                pass
        goal = {
            "target": resolved_goal.get("target"),
            "path_id": resolved_goal.get("path_id"),
            "speed_mode": self.speed_mode,
            "obstacle_policy": self.obstacle_policy,
            "scan_while_moving": self.scan_while_moving,
            "timeout_sec": self.timeout_sec,
            "current_pose": current_pose,
        }
        capture_started = False
        patrol_obstacle_monitor = None
        patrol_obstacle_monitor_factory = None
        patrol_obstacle_start_error = None
        patrol_obstacle_reporting_error = None
        incident_latch = {}
        patrol_deadline = started_at + float(self.timeout_sec or 60.0)
        camera_config = self.config.get("_patrol_camera")
        enable_obstacle_monitor = str(
            os.getenv("LIBOT_PATROL_OBSTACLE_MONITOR")
            or self.config.get("patrol_obstacle_monitor")
            or ""
        ).strip().lower() in {"1", "true", "yes", "on"}
        if enable_obstacle_monitor and (self.scan_while_moving or self.speed_mode == "PATROL") \
                and str(context.get("execution_mode", "real")).lower() == "real" \
                and self.runtime_gateway is not None \
                and callable(getattr(self.runtime_gateway, "get_patrol_obstacle_state", None)):
            try:
                from hardware.patrol_obstacle_monitor import PatrolObstacleMonitor
                begin_tracking = getattr(self.runtime_gateway, "start_patrol_obstacle_tracking", None)
                if callable(begin_tracking):
                    begin_tracking(requested_target)
                camera_config = camera_config if isinstance(camera_config, dict) else {}
                patrol_obstacle_monitor_factory = lambda: PatrolObstacleMonitor(
                    scanner_device=str(camera_config.get("device") or ""),
                    backend_base_url=str(
                        os.getenv("LIBOT_BACKEND_URL")
                        or self.config.get("backend_base_url")
                        or context.get("backend_base_url")
                        or ""
                    ).strip().rstrip("/"),
                    job_id=str(context.get("job_id") or ""),
                    execution_mode=str(context.get("execution_mode") or "real"),
                    path_id=str(resolved_goal.get("path_id") or ""),
                    waypoint=requested_target,
                    runtime_gateway=self.runtime_gateway,
                    on_blocked=self.navigation.stop,
                    incident_latch=incident_latch,
                    deadline=patrol_deadline,
                    media_token_provider=(self.config.get("_mqtt_transport").media_access_token
                                          if self.config.get("_mqtt_transport") is not None else None),
                )
                patrol_obstacle_monitor = patrol_obstacle_monitor_factory()
                self._patrol_obstacle_monitor = patrol_obstacle_monitor
                patrol_obstacle_monitor.start()
            except Exception as exc:
                patrol_obstacle_start_error = f"Could not start patrol obstacle reporting ({type(exc).__name__})."
        if self.scan_while_moving and self.runtime_gateway is not None:
            begin_capture = getattr(self.runtime_gateway, "begin_patrol_capture", None)
            if callable(begin_capture):
                begin_capture()
                capture_started = True
        try:
            patrol_retries = 0
            while True:
                if patrol_obstacle_monitor_factory is not None:
                    remaining = patrol_deadline - time.monotonic()
                    if remaining <= 0:
                        nav_result = {"move_status": "FAILED", "nav2_result_code": "TIMEOUT", "message": "Patrol MOVE deadline exceeded."}
                        break
                    goal["timeout_sec"] = remaining
                    goal["deadline_monotonic"] = patrol_deadline
                nav_result = self.navigation.navigate(goal)
                if patrol_obstacle_monitor is None:
                    break
                patrol_obstacle_monitor.stop()
                if patrol_obstacle_monitor.last_error:
                    patrol_obstacle_reporting_error = patrol_obstacle_monitor.last_error
                retry_navigation = (
                    patrol_obstacle_monitor.interrupted_event.is_set()
                    and not self._cancel_requested.is_set()
                    and nav_result.get("move_status") != "COMPLETED"
                    and patrol_obstacle_monitor_factory is not None
                )
                if not retry_navigation:
                    break
                patrol_retries += 1
                if patrol_retries > 3 or time.monotonic() >= patrol_deadline:
                    nav_result = {"move_status": "FAILED", "nav2_result_code": "PATROL_REPLAN_LIMIT",
                                  "message": "Patrol could not safely reach the endpoint after replanning."}
                    break
                try:
                    patrol_obstacle_monitor = patrol_obstacle_monitor_factory()
                    self._patrol_obstacle_monitor = patrol_obstacle_monitor
                    patrol_obstacle_monitor.start()
                except Exception as exc:
                    patrol_obstacle_reporting_error = (
                        f"Could not resume patrol obstacle reporting ({type(exc).__name__})."
                    )
                    patrol_obstacle_monitor = None
                    break
        finally:
            capture = {"observations": [], "actual_distance_m": 0.0}
            if patrol_obstacle_monitor is not None:
                patrol_obstacle_monitor.stop()
                if patrol_obstacle_monitor.last_error:
                    patrol_obstacle_reporting_error = patrol_obstacle_monitor.last_error
            self._patrol_obstacle_monitor = None
            if capture_started:
                finish_capture = getattr(self.runtime_gateway, "finish_patrol_capture", None)
                if callable(finish_capture):
                    capture = finish_capture()

        move_status = nav_result.get("move_status", "FAILED")
        scan_settings = self.config.get("_inventory_scan_settings") or {}
        require_lidar_align = bool(
            self.config.get("require_lidar_shelf_alignment")
            or scan_settings.get("require_lidar_shelf_alignment", False)
        )
        if move_status == "COMPLETED" and require_lidar_align and self.shelf_motion is not None:
            try:
                aligned = self.shelf_motion.align_to_shelf(context)
                aligned_pose = aligned.get("pose")
                if not aligned_pose:
                    raise RuntimeError("Robot pose unavailable after shelf alignment.")
                scan_start = context.get("inventory_scan_start")
                if isinstance(scan_start, dict):
                    from hardware.shelf_motion import shift_scan_path
                    shift_scan_path(context, float(aligned_pose["x"]) - float(scan_start["x"]),
                                    float(aligned_pose["y"]) - float(scan_start["y"]))
                context.set("_inventory_alignment_active", True)
                nav_result["final_pose"] = aligned_pose
                nav_result["shelf_clearance_m"] = aligned["clearance_m"]
            except (ValueError, TypeError, KeyError, RuntimeError, OSError, ImportError) as exc:
                self.stop()
                try:
                    current = self.runtime_gateway._lookup_map_pose()
                    if current:
                        context.set("current_pose", current)
                except Exception:
                    pass
                return self._error_payload(
                    context, str(exc), error_code="SHELF_ALIGNMENT_FAILED",
                    target=requested_target, nav2_result_code=nav_result.get("nav2_result_code"),
                    duration_ms=int((time.monotonic() - started_at) * 1000),
                )
        final_pose = nav_result.get("final_pose")
        if final_pose is None and self.runtime_gateway is not None:
            final_pose = dict(getattr(self.runtime_gateway, "pose", {}) or {}) or None
        nav2_result_code = nav_result.get("nav2_result_code")
        duration_ms = nav_result.get("duration_ms")
        obstacle_info = nav_result.get("obstacle_info")
        message = nav_result.get("message")

        context.set("last_move_target", requested_target)
        if isinstance(requested_target, dict) and requested_target.get("endpoint_id") is not None:
            context.set("target_endpoint_id", requested_target["endpoint_id"])
        context.set("move_status", move_status)
        if final_pose is not None:
            context.set("current_pose", final_pose)

        result = {
            "status": "ok" if move_status == "COMPLETED" or self.config.get("continue_on_failure") else "error",
            "type": "MOVE",
            "move_status": move_status,
            "shelf_clearance_m": nav_result.get("shelf_clearance_m"),
            "target": requested_target,
            "final_pose": final_pose,
            "nav2_result_code": nav2_result_code,
            "duration_ms": duration_ms,
            "obstacle_info": obstacle_info,
            "speed_mode": self.speed_mode,
            "obstacle_policy": self.obstacle_policy,
            "path_id": resolved_goal.get("path_id"),
            "scan_while_moving": self.scan_while_moving,
            "timeout_sec": self.timeout_sec,
            "current_pose": current_pose,
            "observations": capture.get("observations", []),
            "actual_distance_m": float(capture.get("actual_distance_m", 0.0) or 0.0),
        }
        obstacle_reporting_error = patrol_obstacle_start_error or patrol_obstacle_reporting_error
        if obstacle_reporting_error:
            result["patrol_obstacle_reporting_error"] = obstacle_reporting_error
        if message:
            result["message"] = message
        return result
