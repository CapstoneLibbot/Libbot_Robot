from __future__ import annotations

import math
import statistics
import threading
import time
import uuid
from collections import deque
from typing import Any, Dict

from hardware.shelf_face import FOOTPRINT, detect_shelf_face


def _uncertain_shelf_face(exc: RuntimeError) -> bool:
    return str(exc) in ("Shelf face is not visible with sufficient LiDAR points", "Multiple possible shelf faces")


def _consistent_shelf_window(samples: Any) -> list[dict]:
    """Accept a supported, conservative cluster despite occasional high outliers."""
    if len(samples) < 5:
        return []
    clusters = []
    for reference in samples:
        cluster = [item for item in samples
                   if 0 <= item["clearance_m"] - reference["clearance_m"] <= 0.04
                   and abs(item["normal_y"] - reference["normal_y"]) <= 0.1]
        if len(cluster) >= 5:
            median = statistics.median(item["clearance_m"] for item in cluster)
            clusters.append((median, cluster))
    if not clusters:
        return []
    median, cluster = min(clusters, key=lambda item: item[0])
    # A closer unexplained return could be a different surface or an obstacle.
    if any(item["clearance_m"] < median - 0.04 for item in samples):
        return []
    return cluster


def shift_scan_path(context: Any, dx: float, dy: float) -> tuple[float, float]:
    """Shift only perpendicular to a two-endpoint shelf's scan direction."""
    start, end = context.get("inventory_scan_start"), context.get("inventory_scan_end")
    if isinstance(start, dict) and isinstance(end, dict):
        tx, ty = float(end["x"]) - float(start["x"]), float(end["y"]) - float(start["y"])
        length = math.hypot(tx, ty)
        if length <= 1e-9:
            raise ValueError("Invalid shelf scan direction.")
        tx, ty = tx / length, ty / length
        along = dx * tx + dy * ty
        dx, dy = dx - along * tx, dy - along * ty
    for key in ("inventory_scan_start", "inventory_scan_end"):
        point = context.get(key)
        if isinstance(point, dict):
            context.set(key, {**point, "x": float(point["x"]) + dx, "y": float(point["y"]) + dy})
    return dx, dy


def _bounded_correction(error: float, tolerance: float, gain: float, minimum: float, maximum: float) -> float:
    """Apply a small bounded correction only while outside the stop tolerance."""
    if abs(error) <= tolerance:
        return 0.0
    return math.copysign(min(maximum, max(minimum, abs(error) * gain)), error)


def _shelf_velocity(lateral: float, heading: float, lateral_tolerance: float,
                    heading_tolerance: float, min_speed: float, max_speed: float,
                    min_angular_speed: float) -> tuple[float, float]:
    """Correct heading separately from translation to avoid wheel cancellation."""
    if abs(heading) > heading_tolerance:
        return 0.0, _bounded_correction(heading, heading_tolerance, 0.8, min_angular_speed, 0.15)
    return _bounded_correction(lateral, lateral_tolerance, 1.2, min_speed, max_speed), 0.0


def _scan_line_normal(shelf_heading: float, start: Any, end: Any) -> tuple[float, float]:
    if isinstance(start, dict) and isinstance(end, dict):
        tx, ty = float(end["x"]) - float(start["x"]), float(end["y"]) - float(start["y"])
        length = math.hypot(tx, ty)
        if length > 1e-9:
            return -ty / length, tx / length
    return math.cos(shelf_heading), math.sin(shelf_heading)


def _scan_line_deviation(dx: float, dy: float, shelf_heading: float, start: Any, end: Any) -> float:
    """Measure cross-track error against the configured line, not robot yaw."""
    nx, ny = _scan_line_normal(shelf_heading, start, end)
    return nx * dx + ny * dy


def _scan_forward_correction(deviation: float, nx: float, ny: float, yaw: float) -> float:
    """Gently steer towards the scan line after checking shelf clearance."""
    error = deviation * (nx * math.cos(yaw) + ny * math.sin(yaw))
    return _bounded_correction(error, 0.015, 0.8, 0.01, 0.05)


class ShelfMotionController:
    """Move between scan positions through Nav2's velocity safety pipeline."""

    def __init__(self, gateway: Any, settings: Dict[str, Any] | None = None):
        self.gateway = gateway
        self.settings = settings or {}
        self.cancelled = threading.Event()

    def stop(self) -> None:
        self.cancelled.set()
        if self.gateway is not None:
            self.gateway._publish_stop()

    def wait_stopped(self, context: Any) -> None:
        if self.gateway is None:
            raise RuntimeError("Robot odometry is unavailable.")
        deadline, stationary_since = time.monotonic() + 5.0, None
        while time.monotonic() < deadline:
            now = time.monotonic()
            if self.cancelled.is_set() or context.get("workflow_cancelled") or context.get("low_battery_preempt_requested"):
                raise RuntimeError("Shelf scan cancelled.")
            with self.gateway._lock:
                odom_age = now - (self.gateway._last_odom_monotonic or 0)
                velocity = dict(self.gateway.twist)
            if odom_age <= 1.0 and all(math.isfinite(float(velocity.get(key, float('nan')))) and abs(float(velocity[key])) < limit
                                       for key, limit in (("linearX", 0.01), ("linearY", 0.01), ("angularZ", 0.03))):
                stationary_since = stationary_since or now
                if now - stationary_since >= 0.3:
                    return
            else:
                stationary_since = None
            time.sleep(0.05)
        raise RuntimeError("Robot did not stop or odometry is stale.")

    def _shelf_settings(self) -> tuple[float, float, float, float, float]:
        target = float(self.settings.get("shelf_clearance_m", 0.40))
        tolerance = float(self.settings.get("shelf_clearance_tolerance_m", 0.03))
        speed = float(self.settings.get("shelf_adjust_speed_mps", 0.05))
        travel = float(self.settings.get("shelf_adjust_max_travel_m", 0.25))
        timeout = float(self.settings.get("shelf_adjust_timeout_sec", 20.0))
        if not all(math.isfinite(value) for value in (target, tolerance, speed, travel, timeout)) or not (
                0.20 <= target <= 0.65 and 0.005 <= tolerance <= 0.05
                and 0 < speed <= 0.05 and 0 < travel <= 0.80 and 0 < timeout <= 60):
            raise ValueError("Invalid shelf alignment settings")
        return target, tolerance, speed, travel, timeout

    def _read_shelf_face(self, context: Any = None) -> tuple[int, dict]:
        from rclpy.time import Time
        with self.gateway._lock:
            scan = self.gateway._patrol_scan
            sequence = self.gateway._patrol_scan_sequence
            scan_at = self.gateway._last_scan_monotonic
        if scan is None or scan_at is None or time.monotonic() - scan_at > 1.0:
            raise RuntimeError("LiDAR data is unavailable or stale during shelf alignment.")
        stamp = Time.from_msg(scan.header.stamp)
        now_ns = self.gateway._node.get_clock().now().nanoseconds
        if stamp.nanoseconds <= 0 or not -100_000_000 <= now_ns - stamp.nanoseconds <= 1_000_000_000:
            raise RuntimeError("LiDAR timestamp is stale during shelf alignment.")
        try:
            if self.gateway._tf_buffer is None or not scan.header.frame_id:
                raise ValueError("LiDAR transform is unavailable")
            transform = self.gateway._tf_buffer.lookup_transform("base_footprint", scan.header.frame_id, stamp).transform
        except Exception as exc:
            raise RuntimeError("LiDAR transform is unavailable during shelf alignment.") from exc
        q = transform.rotation
        pose = {"x": float(transform.translation.x), "y": float(transform.translation.y),
                "yaw": math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))}
        try:
            footprint = self.settings.get("shelf_robot_footprint_m", FOOTPRINT)
            if (not isinstance(footprint, (list, tuple)) or len(footprint) < 3
                    or any(not isinstance(point, (list, tuple)) or len(point) != 2
                           or not all(math.isfinite(float(value)) for value in point)
                           for point in footprint)):
                raise ValueError("Invalid robot footprint for shelf alignment")
            footprint = tuple((float(x), float(y)) for x, y in footprint)
            expected = self._expected_shelf_face(context) if context is not None else None
            face = detect_shelf_face(scan, pose, footprint, expected=expected)
        except ValueError as exc:
            raise RuntimeError(str(exc)) from exc
        return sequence, face

    def _fresh_map_pose(self) -> dict:
        from rclpy.time import Time
        try:
            stamped = self.gateway._tf_buffer.lookup_transform("map", "base_footprint", Time())
            stamp_ns = stamped.header.stamp.sec * 1_000_000_000 + stamped.header.stamp.nanosec
            age = (self.gateway._node.get_clock().now().nanoseconds - stamp_ns) / 1e9
            if stamp_ns <= 0 or not -0.2 <= age <= 1.0:
                raise ValueError("stale transform")
            transform, q = stamped.transform, stamped.transform.rotation
            pose = {"x": float(transform.translation.x), "y": float(transform.translation.y),
                    "yaw": math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))}
            if not all(math.isfinite(value) for value in pose.values()):
                raise ValueError("non-finite pose")
            return pose
        except Exception as exc:
            raise RuntimeError("Robot pose unavailable or stale during shelf alignment.") from exc

    def _remember_shelf_face(self, context: Any, face: dict, pose: dict) -> None:
        # Keep the initially verified front fixed in map coordinates for the
        # whole shelf; noisy later observations must not move the reference.
        if context.get("_inventory_alignment_active") and context.get("_inventory_shelf_reference") is not None:
            return
        yaw = pose["yaw"]
        nx = math.cos(yaw) * face["normal_x"] - math.sin(yaw) * face["normal_y"]
        ny = math.sin(yaw) * face["normal_x"] + math.cos(yaw) * face["normal_y"]
        context.set("_inventory_shelf_reference", {
            "normal_x": nx, "normal_y": ny,
            "distance": face["line_distance_m"] + nx * pose["x"] + ny * pose["y"],
        })

    def _expected_shelf_face(self, context: Any) -> dict | None:
        if not context.get("_inventory_alignment_active"):
            return None
        reference = context.get("_inventory_shelf_reference")
        if not isinstance(reference, dict):
            raise RuntimeError("Shelf reference is unavailable during inventory scan.")
        pose = self._fresh_map_pose()
        yaw = pose["yaw"]
        nx = math.cos(yaw) * reference["normal_x"] + math.sin(yaw) * reference["normal_y"]
        ny = -math.sin(yaw) * reference["normal_x"] + math.cos(yaw) * reference["normal_y"]
        distance = reference["distance"] - reference["normal_x"] * pose["x"] - reference["normal_y"] * pose["y"]
        return {"normal_x": nx, "normal_y": ny, "line_distance_m": distance}

    def _check_shelf_reference(self, context: Any, face: dict) -> None:
        expected = self._expected_shelf_face(context)
        if expected is None:
            return
        nx, ny, distance = expected["normal_x"], expected["normal_y"], expected["line_distance_m"]
        if (abs(face["line_distance_m"] - distance) > 0.06
                or nx * face["normal_x"] + ny * face["normal_y"] < math.cos(0.20)):
            raise RuntimeError("Multiple possible shelf faces")

    def align_to_shelf(self, context: Any) -> dict:
        """Stop, then slowly correct clearance using new LiDAR samples."""
        import rclpy
        from geometry_msgs.msg import Twist
        from lifecycle_msgs.srv import GetState

        target, tolerance, speed, max_travel, timeout = self._shelf_settings()
        heading_tolerance = float(self.settings.get("shelf_heading_tolerance_rad", 0.03))
        min_angular = float(self.settings.get("min_angular_speed_radps", 0.08))
        max_angular = float(self.settings.get("shelf_adjust_angular_speed_radps", 0.15))
        self.wait_stopped(context)
        start_pose = self._fresh_map_pose()
        node = rclpy.create_node(f"libot_shelf_align_{uuid.uuid4().hex[:8]}")
        publisher = node.create_publisher(Twist, "/cmd_vel_nav", 10)
        client = node.create_client(GetState, "/collision_monitor/get_state")
        deadline = time.monotonic() + timeout
        last_sequence = -1
        stable_since = None
        uncertain_since = None
        last_sample_at, last_linear_x, last_angular_z = None, 0.0, 0.0
        face_samples = deque(maxlen=9)
        last_pose = start_pose
        last_time = time.monotonic()
        distance_travelled = 0.0
        try:
            if not client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("Collision monitor is unavailable.")
            next_check, state_future = 0.0, None
            while time.monotonic() < deadline:
                now = time.monotonic()
                if self.cancelled.is_set() or context.get("workflow_cancelled") or context.get("low_battery_preempt_requested"):
                    raise RuntimeError("Shelf alignment cancelled.")
                if self.gateway.localization_state != "LOCALIZED":
                    raise RuntimeError("Localization was lost during shelf alignment.")
                with self.gateway._lock:
                    if now - (self.gateway._last_odom_monotonic or 0) > 1.0:
                        raise RuntimeError("Odometry is stale during shelf alignment.")
                    odom_speed = math.hypot(float(self.gateway.twist["linearX"]), float(self.gateway.twist["linearY"]))
                if not math.isfinite(odom_speed):
                    raise RuntimeError("Odometry is invalid during shelf alignment.")
                current = self._fresh_map_pose()
                delta = math.hypot(current["x"] - last_pose["x"], current["y"] - last_pose["y"])
                distance_travelled += max(delta, odom_speed * max(0.0, now - last_time))
                last_pose, last_time = current, now
                if distance_travelled > max_travel:
                    raise RuntimeError("Shelf alignment exceeded the travel limit.")
                if state_future is None and now >= next_check:
                    state_future = client.call_async(GetState.Request())
                    next_check = now + 0.5
                rclpy.spin_once(node, timeout_sec=0.05)
                if state_future is not None:
                    if state_future.done():
                        if state_future.result() is None or state_future.result().current_state.label != "active":
                            raise RuntimeError("Collision monitor is not active.")
                        state_future = None
                    elif now >= next_check:
                        raise RuntimeError("Collision monitor state timed out.")
                    else:
                        publisher.publish(Twist())
                        continue
                try:
                    sequence, face = self._read_shelf_face(context)
                    self._check_shelf_reference(context, face)
                except RuntimeError as exc:
                    if not _uncertain_shelf_face(exc):
                        raise
                    publisher.publish(Twist())
                    last_linear_x, last_angular_z = 0.0, 0.0
                    stable_since = None
                    face_samples.clear()
                    if uncertain_since is None:
                        self.wait_stopped(context)
                        uncertain_since = time.monotonic()
                    if now - uncertain_since >= 2.0:
                        raise
                    continue
                uncertain_since = None
                if sequence == last_sequence:
                    command = Twist()
                    if last_sample_at is not None and now - last_sample_at <= 0.25:
                        command.linear.x = last_linear_x
                        command.angular.z = last_angular_z
                    publisher.publish(command)
                    continue
                last_sequence = sequence
                last_sample_at = now
                face_samples.append(face)
                consistent = _consistent_shelf_window(face_samples)
                if not consistent:
                    last_linear_x, last_angular_z = 0.0, 0.0
                    stable_since = None
                    publisher.publish(Twist())
                    continue
                clearance_samples = [item["clearance_m"] for item in consistent]
                error = statistics.median(clearance_samples) - target
                median_nx = statistics.median(item.get("normal_x", 1.0) for item in consistent)
                median_ny = statistics.median(item["normal_y"] for item in consistent)
                heading_error = math.atan2(median_ny, median_nx)
                if abs(heading_error) <= heading_tolerance and abs(error) <= tolerance:
                    last_linear_x, last_angular_z = 0.0, 0.0
                    publisher.publish(Twist())
                    stable_since = stable_since or now
                    if now - stable_since >= 0.5:
                        self.wait_stopped(context)
                        try:
                            _, verified = self._read_shelf_face(context)
                            self._check_shelf_reference(context, verified)
                        except RuntimeError as exc:
                            if not _uncertain_shelf_face(exc):
                                raise
                            # Stay stopped and require a new stable window.
                            stable_since = None
                            face_samples.clear()
                            uncertain_since = time.monotonic()
                            continue
                        if (abs(verified["clearance_m"] - statistics.median(clearance_samples)) > 0.04
                                or abs(verified["normal_y"] - median_ny) > 0.1):
                            stable_since = None
                            face_samples.clear()
                            continue
                        clearance_samples.append(verified["clearance_m"])
                        verified_clearance = statistics.median(clearance_samples)
                        verified_heading = math.atan2(verified["normal_y"], verified.get("normal_x", 1.0))
                        if abs(verified_clearance - target) > tolerance or abs(verified_heading) > heading_tolerance:
                            stable_since = None
                            continue
                        context.set("inventory_shelf_clearance_m", verified_clearance)
                        final_pose = self._fresh_map_pose()
                        self._remember_shelf_face(context, verified, final_pose)
                        return {"clearance_m": verified_clearance, "pose": final_pose}
                    continue
                stable_since = None
                command = Twist()
                if abs(heading_error) > heading_tolerance:
                    command.angular.z = _bounded_correction(
                        heading_error, heading_tolerance, 0.8, min_angular, max_angular
                    )
                    last_linear_x, last_angular_z = 0.0, command.angular.z
                    publisher.publish(command)
                    continue
                if abs(error) / face["normal_x"] > max_travel - distance_travelled:
                    raise RuntimeError("Shelf alignment requires more than the travel limit.")
                direction = math.copysign(1.0, error)
                projected = {"x": current["x"] + direction * speed * math.cos(current["yaw"]),
                             "y": current["y"] + direction * speed * math.sin(current["yaw"])}
                if self.gateway.navigation_zone_blocking_action("GOAL", projected):
                    raise RuntimeError("Shelf alignment enters a restricted navigation zone.")
                command.linear.x = direction * min(speed, max(0.01, abs(error) * 0.5))
                last_linear_x, last_angular_z = command.linear.x, 0.0
                publisher.publish(command)
            raise RuntimeError("Shelf alignment timed out.")
        finally:
            for _ in range(3):
                publisher.publish(Twist())
                rclpy.spin_once(node, timeout_sec=0.05)
            node.destroy_node()

    def align_and_shift_path(self, context: Any) -> dict:
        before = self._fresh_map_pose()
        result = self.align_to_shelf(context)
        after = result.get("pose")
        if not after:
            raise RuntimeError("Robot pose unavailable after shelf alignment.")
        dx, dy = after["x"] - before["x"], after["y"] - before["y"]
        dx, dy = shift_scan_path(context, dx, dy)
        context.set("current_pose", after)
        return {**result, "shift_x": dx, "shift_y": dy}

    def _correct_scan_clearance(self, context: Any, target: dict, publish_stop: Any) -> bool:
        if not context.get("_inventory_alignment_active"):
            return False
        try:
            _, face = self._read_shelf_face(context)
            self._check_shelf_reference(context, face)
        except RuntimeError as exc:
            if not _uncertain_shelf_face(exc):
                raise
            publish_stop()
            self.wait_stopped(context)
            correction = self.align_and_shift_path(context)
            target["x"] += correction["shift_x"]
            target["y"] += correction["shift_y"]
            return True
        target_gap, tolerance, _, _, _ = self._shelf_settings()
        if abs(face["clearance_m"] - target_gap) <= tolerance:
            return False
        publish_stop()
        self.wait_stopped(context)
        correction = self.align_and_shift_path(context)
        target["x"] += correction["shift_x"]
        target["y"] += correction["shift_y"]
        return True

    def move_to(self, target: Dict[str, float], context: Any) -> None:
        if self.gateway is None or self.gateway.localization_state != "LOCALIZED":
            raise RuntimeError("Shelf scan requires a localized runtime gateway.")
        import rclpy
        from geometry_msgs.msg import Twist
        from lifecycle_msgs.srv import GetState
        from rclpy.time import Time

        speed = float(self.settings.get("speed_mps", 0.5))
        min_speed = float(self.settings.get("min_speed_mps", min(0.04, speed)))
        min_angular_speed = float(self.settings.get("min_angular_speed_radps", 0.08))
        lateral_tolerance = float(self.settings.get("lateral_tolerance_m", 0.04))
        if target.get("_final_scan_endpoint"):
            lateral_tolerance = float(self.settings.get("final_lateral_tolerance_m", 0.015))
        heading_tolerance = float(self.settings.get("heading_tolerance_rad", 0.15))
        if (not math.isfinite(speed) or not 0 < speed <= 0.5
                or not math.isfinite(min_speed) or not 0 <= min_speed <= speed
                or not math.isfinite(min_angular_speed) or not 0 <= min_angular_speed <= 0.15
                or not math.isfinite(lateral_tolerance) or not 0 < lateral_tolerance <= 0.05
                or not math.isfinite(heading_tolerance) or not 0 < heading_tolerance <= 0.45):
            raise ValueError("Invalid shelf scan speed or minimum correction speed.")
        deadline = time.monotonic() + float(self.settings.get("segment_timeout_sec", 20.0))
        node = rclpy.create_node(f"libot_shelf_motion_{uuid.uuid4().hex[:8]}")
        publisher = node.create_publisher(Twist, "/cmd_vel_nav", 10)
        client = node.create_client(GetState, "/collision_monitor/get_state")
        last_errors = None
        try:
            if not client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("Collision monitor is unavailable.")
            next_check = 0.0
            state_future = None
            while time.monotonic() < deadline:
                now = time.monotonic()
                if self.cancelled.is_set() or context.get("workflow_cancelled") or context.get("low_battery_preempt_requested"):
                    raise RuntimeError("Shelf scan cancelled.")
                if self.gateway.localization_state != "LOCALIZED":
                    raise RuntimeError("Localization was lost during shelf scan.")
                if now - (self.gateway._last_scan_monotonic or 0) > 1.0:
                    raise RuntimeError("LiDAR data is stale during shelf scan.")
                if state_future is None and now >= next_check:
                    state_future = client.call_async(GetState.Request())
                    next_check = now + 0.5
                rclpy.spin_once(node, timeout_sec=0.05)
                if state_future is not None:
                    if state_future.done():
                        if state_future.result() is None or state_future.result().current_state.label != "active":
                            raise RuntimeError("Collision monitor is not active.")
                        state_future = None
                    elif now >= next_check:
                        raise RuntimeError("Collision monitor state timed out.")
                    else:
                        publisher.publish(Twist())
                        continue
                try:
                    stamped = self.gateway._tf_buffer.lookup_transform("map", "base_footprint", Time())
                    stamp_ns = stamped.header.stamp.sec * 1_000_000_000 + stamped.header.stamp.nanosec
                    age = (self.gateway._node.get_clock().now().nanoseconds - stamp_ns) / 1e9
                    if stamp_ns <= 0 or age > 1.0 or age < -0.2:
                        raise ValueError("stale transform")
                    transform = stamped.transform
                    q = transform.rotation
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    dx, dy = target["x"] - transform.translation.x, target["y"] - transform.translation.y
                    heading_error = math.atan2(math.sin(target["theta"] - yaw), math.cos(target["theta"] - yaw))
                    if not all(math.isfinite(v) for v in (dx, dy, heading_error)):
                        raise ValueError("non-finite pose")
                except Exception as exc:
                    raise RuntimeError(f"Shelf scan pose unavailable: {exc}") from exc
                if abs(heading_error) > 0.45:
                    raise RuntimeError("Robot heading deviated from the shelf scan orientation.")
                if self._correct_scan_clearance(context, target, lambda: publisher.publish(Twist())):
                    continue
                for fraction in (0.0, 0.25, 0.5, 0.75, 1.0):
                    point = {"x": transform.translation.x + dx * fraction,
                             "y": transform.translation.y + dy * fraction}
                    if self.gateway.navigation_zone_blocking_action("GOAL", point):
                        raise RuntimeError("Shelf scan route enters a restricted navigation zone.")
                forward = math.cos(yaw) * dx + math.sin(yaw) * dy
                lateral = -math.sin(yaw) * dx + math.cos(yaw) * dy
                last_errors = (forward, lateral, heading_error)
                line_deviation = _scan_line_deviation(dx, dy, target["theta"],
                                                       context.get("inventory_scan_start"),
                                                       context.get("inventory_scan_end"))
                if abs(line_deviation) > 0.08:
                    raise RuntimeError(f"Robot deviated from the configured shelf scan line. "
                                       f"Cross-track error: {line_deviation:.4f} m (limit 0.0800 m).")
                if abs(lateral) <= lateral_tolerance and abs(heading_error) <= heading_tolerance:
                    return
                msg = Twist()
                msg.linear.y, msg.angular.z = _shelf_velocity(
                    lateral, heading_error, lateral_tolerance, heading_tolerance,
                    min_speed, speed, min_angular_speed,
                )
                if context.get("_inventory_alignment_active") and msg.angular.z == 0.0:
                    nx, ny = _scan_line_normal(target["theta"], context.get("inventory_scan_start"),
                                                context.get("inventory_scan_end"))
                    msg.linear.x = _scan_forward_correction(line_deviation, nx, ny, yaw)
                    if abs(line_deviation) > 0.03:
                        msg.linear.y = max(-0.10, min(0.10, msg.linear.y))
                publisher.publish(msg)
            details = ""
            if last_errors is not None:
                details = (f" Last errors: forward={last_errors[0]:.3f} m, "
                           f"lateral={last_errors[1]:.3f} m, heading={last_errors[2]:.3f} rad.")
            raise RuntimeError("Shelf scan movement timed out; check motion and safety pipeline." + details)
        finally:
            for _ in range(3):
                publisher.publish(Twist())
                rclpy.spin_once(node, timeout_sec=0.05)
            node.destroy_node()

    def sweep_along_shelf(
        self,
        start: Dict[str, float],
        end: Dict[str, float],
        context: Any,
        on_progress: Any = None,
        max_duration_sec: float | None = None,
    ) -> Dict[str, Any]:
        """Continuously sweep along start -> end while keeping heading and cross-track line."""
        if self.gateway is None or self.gateway.localization_state != "LOCALIZED":
            raise RuntimeError("Shelf scan requires a localized runtime gateway.")
        import rclpy
        from geometry_msgs.msg import Twist
        from lifecycle_msgs.srv import GetState
        from rclpy.time import Time

        sx, sy = float(start["x"]), float(start["y"])
        ex, ey = float(end["x"]), float(end["y"])
        stheta = float(start.get("theta", 0.0))
        dx_total, dy_total = ex - sx, ey - sy
        length = math.hypot(dx_total, dy_total)
        if length < 0.02:
            return {"status": "ok", "distance_m": length, "traveled_m": 0.0, "remaining_m": length}

        tx, ty = dx_total / length, dy_total / length
        nx, ny = -ty, tx
        if hasattr(context, "set"):
            context.set("inventory_scan_start", {"x": sx, "y": sy, "theta": stheta})
            context.set("inventory_scan_end", {"x": ex, "y": ey, "theta": float(end.get("theta", stheta))})

        sweep_speed = max(0.05, min(0.25, float(self.settings.get("sweep_speed_mps", 0.14))))
        min_speed = max(0.02, min(sweep_speed, float(self.settings.get("min_speed_mps", 0.04))))
        min_angular_speed = max(0.03, min(0.15, float(self.settings.get("min_angular_speed_radps", 0.08))))
        lateral_tolerance = max(0.01, min(0.08, float(self.settings.get("final_lateral_tolerance_m", self.settings.get("lateral_tolerance_m", 0.04)))))
        heading_tolerance = max(0.03, min(0.35, float(self.settings.get("heading_tolerance_rad", 0.15))))
        max_cross_track = max(0.15, float(self.settings.get("sweep_max_cross_track_m", 0.45)))
        timeout_sec = float(max_duration_sec) if max_duration_sec is not None else max(
            float(self.settings.get("sweep_timeout_sec", 90.0)),
            (length / sweep_speed) * 3.0 + 15.0,
        )

        deadline = time.monotonic() + timeout_sec
        node = rclpy.create_node(f"libot_shelf_sweep_{uuid.uuid4().hex[:8]}")
        publisher = node.create_publisher(Twist, "/cmd_vel_nav", 10)
        client = node.create_client(GetState, "/collision_monitor/get_state")
        last_errors = None
        traveled_along = 0.0
        remaining_along = length
        try:
            if not client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("Collision monitor is unavailable.")
            next_check = 0.0
            state_future = None
            while time.monotonic() < deadline:
                now = time.monotonic()
                if self.cancelled.is_set() or context.get("workflow_cancelled") or context.get("low_battery_preempt_requested"):
                    raise RuntimeError("Shelf scan cancelled.")
                if self.gateway.localization_state != "LOCALIZED":
                    raise RuntimeError("Localization was lost during shelf scan.")
                if now - (self.gateway._last_scan_monotonic or 0) > 1.0:
                    raise RuntimeError("LiDAR data is stale during shelf scan.")
                if state_future is None and now >= next_check:
                    state_future = client.call_async(GetState.Request())
                    next_check = now + 0.5
                rclpy.spin_once(node, timeout_sec=0.05)
                if state_future is not None:
                    if state_future.done():
                        if state_future.result() is None or state_future.result().current_state.label != "active":
                            raise RuntimeError("Collision monitor is not active.")
                        state_future = None
                    elif now >= next_check:
                        raise RuntimeError("Collision monitor state timed out.")
                    else:
                        publisher.publish(Twist())
                        continue

                try:
                    stamped = self.gateway._tf_buffer.lookup_transform("map", "base_footprint", Time())
                    stamp_ns = stamped.header.stamp.sec * 1_000_000_000 + stamped.header.stamp.nanosec
                    age = (self.gateway._node.get_clock().now().nanoseconds - stamp_ns) / 1e9
                    if stamp_ns <= 0 or age > 1.0 or age < -0.2:
                        raise ValueError("stale transform")
                    transform = stamped.transform
                    q = transform.rotation
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    rx, ry = float(transform.translation.x), float(transform.translation.y)
                    dx, dy = ex - rx, ey - ry
                    heading_error = math.atan2(math.sin(stheta - yaw), math.cos(stheta - yaw))
                    if not all(math.isfinite(v) for v in (dx, dy, heading_error)):
                        raise ValueError("non-finite pose")
                except Exception as exc:
                    raise RuntimeError(f"Shelf sweep pose unavailable: {exc}") from exc

                if abs(heading_error) > 0.65:
                    raise RuntimeError(f"Robot heading deviated from shelf orientation ({heading_error:.3f} rad).")

                remaining_along = dx * tx + dy * ty
                traveled_along = max(0.0, min(length, length - remaining_along))
                cross_track = nx * dx + ny * dy
                last_errors = (remaining_along, cross_track, heading_error)

                if abs(cross_track) > max_cross_track:
                    raise RuntimeError(
                        f"Robot deviated too far from shelf scan line: {cross_track:.4f} m (limit {max_cross_track:.2f} m)."
                    )

                if self.gateway.navigation_zone_blocking_action("GOAL", {"x": rx, "y": ry}):
                    raise RuntimeError("Shelf sweep route enters a restricted navigation zone.")

                if on_progress is not None:
                    on_progress(traveled_along, min(1.0, traveled_along / length))

                if remaining_along <= lateral_tolerance and abs(heading_error) <= heading_tolerance:
                    publisher.publish(Twist())
                    return {
                        "status": "ok",
                        "distance_m": length,
                        "traveled_m": length,
                        "remaining_m": max(0.0, remaining_along),
                    }

                msg = Twist()
                if abs(heading_error) > heading_tolerance:
                    msg.angular.z = _bounded_correction(heading_error, heading_tolerance, 0.8, min_angular_speed, 0.20)
                else:
                    v_along = _bounded_correction(remaining_along, lateral_tolerance, 1.0, min_speed, sweep_speed)
                    v_normal = _bounded_correction(cross_track, 0.015, 0.9, 0.01, 0.08)
                    vx_world = v_along * tx + v_normal * nx
                    vy_world = v_along * ty + v_normal * ny
                    msg.linear.x = math.cos(yaw) * vx_world + math.sin(yaw) * vy_world
                    msg.linear.y = -math.sin(yaw) * vx_world + math.cos(yaw) * vy_world
                publisher.publish(msg)

            details = ""
            if last_errors is not None:
                details = (
                    f" Last errors: remaining={last_errors[0]:.3f} m, "
                    f"cross_track={last_errors[1]:.3f} m, heading={last_errors[2]:.3f} rad."
                )
            raise RuntimeError("Shelf sweep timed out before reaching end_endpoint." + details)
        finally:
            for _ in range(3):
                publisher.publish(Twist())
                rclpy.spin_once(node, timeout_sec=0.05)
            node.destroy_node()
