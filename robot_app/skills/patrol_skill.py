from __future__ import annotations

from datetime import datetime, timezone
import math
import threading
import time
import uuid
from typing import Any, Callable, Dict, List, Optional

from hardware.patrol_evidence import build_patrol_evidence_payload
from hardware.patrol_vision import (
    AsyncEvidenceQueue,
    FrameRingBuffer,
    SpatialLatch,
    detect_fallen_books_onnx,
    estimate_object_pose,
    is_fallen_book_label,
)
from skills.base_skill import BaseSkill, SkillResult
from state.blackboard import Blackboard


class PatrolSkill(BaseSkill):
    """Patrols waypoints with zero-stop fallen-book detection and non-blocking evidence upload."""

    name = "patrol"

    def __init__(
        self,
        navigator: Any,
        obstacle_monitor: Any = None,
        *,
        media_client: Any = None,
        rpc_client: Any = None,
        pose_provider: Optional[Callable[[], Dict[str, Any]]] = None,
        twist_provider: Optional[Callable[[], Dict[str, Any]]] = None,
        battery_provider: Optional[Callable[[], Optional[float]]] = None,
        perception_provider: Optional[Callable[[], Optional[Dict[str, Any]]]] = None,
        temporary_wait_sec: float = 4.0,
        fallen_book_threshold: float = 0.55,
        fallen_book_consecutive_frames: int = 2,
        vision_poll_sec: float = 0.25,
        detect_obstacles: bool = True,
    ) -> None:
        self._navigator = navigator
        self._obstacle_monitor = obstacle_monitor
        self._media_client = media_client
        self._rpc_client = rpc_client
        self._pose_provider = pose_provider
        self._twist_provider = twist_provider
        self._battery_provider = battery_provider
        self._perception_provider = perception_provider
        self._temporary_wait_sec = max(0.5, float(temporary_wait_sec))
        self._fallen_book_threshold = min(max(float(fallen_book_threshold), 0.0), 1.0)
        self._fallen_book_consecutive_frames = max(1, int(fallen_book_consecutive_frames))
        self._vision_poll_sec = max(0.05, float(vision_poll_sec))
        self._detect_obstacles = bool(detect_obstacles)
        self._spatial_latch = SpatialLatch()

    def execute(
        self,
        blackboard: Blackboard,
        params: Optional[Dict[str, Any]] = None,
        *,
        cancel_event: Optional[threading.Event] = None,
        preempt_event: Optional[threading.Event] = None,
    ) -> SkillResult:
        p = params or {}
        waypoints = p.get("waypoints") or blackboard.get("patrol_waypoints")
        if not waypoints:
            if isinstance(p.get("target"), dict) or any(k in p for k in ("x", "y", "endpoint_id")):
                waypoints = [dict(p)]
        if not isinstance(waypoints, list) or not waypoints:
            return SkillResult("FAILED", error_code="INVALID_TARGET", error_message="Missing patrol target.")

        continue_on_failure = bool(p.get("continue_on_failure", False))
        job_id = str(p.get("job_id") or blackboard.get_internal("_job_id") or "")
        execution_id = str(p.get("execution_id") or blackboard.get_internal("_execution_id") or "default")
        runtime_id = str(p.get("runtime_id") or blackboard.get_internal("_runtime_id") or "real")
        path_id = p.get("path_id")

        started_at = time.monotonic()
        battery_start_pct = self._read_battery()

        ring_buffer = FrameRingBuffer(maxlen=6)
        observations: List[Dict[str, Any]] = []
        obs_lock = threading.Lock()

        def _on_upload_result(job: Dict[str, Any], status: str, error_msg: Optional[str]) -> None:
            eid = job.get("evidence_id")
            with obs_lock:
                for obs in observations:
                    if obs.get("evidence_id") == eid:
                        obs["upload_status"] = status
                        if error_msg:
                            obs["upload_error"] = error_msg

        evidence_queue = AsyncEvidenceQueue(
            lambda job: self._dispatch_evidence(job, blackboard),
            on_result=_on_upload_result,
        )

        incidents: List[Dict[str, Any]] = []
        visited: List[Dict[str, Any]] = []
        skipped: List[Dict[str, Any]] = []
        total_distance_m = 0.0
        total_avoided = 0

        try:
            for target in waypoints:
                interrupted = self.is_interrupted(cancel_event, preempt_event)
                if interrupted is not None:
                    return SkillResult(
                        interrupted,
                        data={
                            "visited": visited,
                            "skipped": skipped,
                            "incidents": incidents,
                            "observations": list(observations),
                            "actual_distance_m": round(total_distance_m, 3),
                            "duration_sec": round(time.monotonic() - started_at, 3),
                            "avoided_obstacles_count": total_avoided,
                        },
                    )

                outcome = self._patrol_single_waypoint(
                    target,
                    blackboard,
                    execution_id=execution_id,
                    job_id=job_id,
                    runtime_id=runtime_id,
                    path_id=path_id or (target.get("path_id") if isinstance(target, dict) else None),
                    ring_buffer=ring_buffer,
                    evidence_queue=evidence_queue,
                    observations=observations,
                    obs_lock=obs_lock,
                )
                total_distance_m += float(outcome.get("actual_distance_m", 0.0))
                total_avoided += int(outcome.get("avoided_obstacles_count", 0))

                if outcome["status"] == "CANCELLED":
                    return SkillResult(
                        "CANCELLED",
                        data={
                            "visited": visited,
                            "skipped": skipped,
                            "incidents": incidents,
                            "observations": list(observations),
                            "actual_distance_m": round(total_distance_m, 3),
                            "duration_sec": round(time.monotonic() - started_at, 3),
                            "avoided_obstacles_count": total_avoided,
                        },
                    )
                if outcome["status"] == "SUCCEEDED":
                    visited.append(target)
                else:
                    skipped.append(target)
                    if outcome.get("incident"):
                        incidents.append(outcome["incident"])
        finally:
            evidence_queue.flush(timeout_sec=1.5)
            evidence_queue.stop(timeout_sec=1.0)

        final_pose = self._safe_pose()
        battery_end_pct = self._read_battery()
        duration_sec = round(time.monotonic() - started_at, 3)
        move_status = "COMPLETED" if visited else ("BLOCKED" if skipped else "FAILED")
        with obs_lock:
            sanitized_observations = [{k: v for k, v in obs.items() if k != "image_bytes"} for obs in observations]

        result_data: Dict[str, Any] = {
            "visited": visited,
            "skipped": skipped,
            "incidents": incidents,
            "observations": sanitized_observations,
            "move_status": move_status,
            "actual_distance_m": round(total_distance_m, 3),
            "duration_sec": duration_sec,
            "avoided_obstacles_count": total_avoided,
            "battery_start_pct": battery_start_pct,
            "battery_end_pct": battery_end_pct,
            "failed_uploads_count": evidence_queue.failed_count,
            "final_pose": final_pose,
            "message": "Patrol move completed." if visited else "Patrol waypoint blocked; incident recorded.",
        }
        succeeded = bool(visited) or not skipped or continue_on_failure
        return SkillResult(
            "SUCCEEDED" if succeeded else "FAILED",
            data=result_data,
            error_code=None if succeeded else "PATROL_ALL_BLOCKED",
            error_message=None if succeeded else "All patrol waypoints were blocked.",
        )

    def _patrol_single_waypoint(
        self,
        target: Dict[str, Any],
        blackboard: Optional[Blackboard],
        *,
        execution_id: str,
        job_id: str,
        runtime_id: str,
        path_id: Optional[str],
        ring_buffer: FrameRingBuffer,
        evidence_queue: AsyncEvidenceQueue,
        observations: List[Dict[str, Any]],
        obs_lock: threading.Lock,
    ) -> Dict[str, Any]:
        if self._obstacle_monitor is not None and hasattr(self._obstacle_monitor, "start"):
            self._obstacle_monitor.start(target)

        stop_watch = threading.Event()
        watch_stats = {"distance_m": 0.0, "avoided_count": 0}
        watcher = threading.Thread(
            target=self._watch_during_move,
            args=(stop_watch, target, execution_id, job_id, runtime_id, path_id, ring_buffer, evidence_queue, observations, obs_lock, watch_stats),
            name="patrol-vision-watcher",
            daemon=True,
        )
        watcher.start()

        try:
            nav_result = self._navigator.navigate(target)
            status = str(nav_result.get("move_status", "")).upper()
            if status == "COMPLETED":
                stop_watch.set()
                watcher.join(timeout=1.0)
                return {
                    "status": "SUCCEEDED",
                    "actual_distance_m": watch_stats["distance_m"],
                    "avoided_obstacles_count": watch_stats["avoided_count"],
                }
            if status == "CANCELLED":
                stop_watch.set()
                watcher.join(timeout=1.0)
                return {
                    "status": "CANCELLED",
                    "actual_distance_m": watch_stats["distance_m"],
                    "avoided_obstacles_count": watch_stats["avoided_count"],
                }

            # Temporary obstacle check: wait briefly and retry once if cleared (only when obstacle detection is enabled).
            if self._detect_obstacles and self._obstacle_monitor is not None and hasattr(self._obstacle_monitor, "wait_for_clear"):
                if self._obstacle_monitor.wait_for_clear(timeout_sec=self._temporary_wait_sec):
                    retry_result = self._navigator.navigate(target)
                    if str(retry_result.get("move_status", "")).upper() == "COMPLETED":
                        stop_watch.set()
                        watcher.join(timeout=1.0)
                        return {
                            "status": "SUCCEEDED",
                            "actual_distance_m": watch_stats["distance_m"],
                            "avoided_obstacles_count": watch_stats["avoided_count"],
                        }

            stop_watch.set()
            watcher.join(timeout=1.0)

            if not self._detect_obstacles:
                return {
                    "status": "SKIPPED",
                    "actual_distance_m": watch_stats["distance_m"],
                    "avoided_obstacles_count": 0,
                }

            # Persistent blocking obstacle: capture evidence and classify (fallen book vs blocking obstacle).
            robot_pose = self._safe_pose()
            observed_at = datetime.now(timezone.utc).isoformat()
            evidence_id = str(uuid.uuid4())
            incident: Dict[str, Any] = {
                "evidence_id": evidence_id,
                "target": target,
                "category": "OBSTACLE_BLOCKING",
                "severity": "HIGH",
                "error_code": nav_result.get("error_code", "PATROL_BLOCKED"),
                "robot_pose": robot_pose,
                "sensor_sources": ["lidar"],
                "observed_at_utc": observed_at,
                "upload_status": "PENDING",
            }
            if self._obstacle_monitor is not None and hasattr(self._obstacle_monitor, "capture_incident"):
                captured = self._obstacle_monitor.capture_incident(target)
                if isinstance(captured, dict):
                    incident.update(captured)
                    if "pose" in captured and not incident.get("robot_pose"):
                        incident["robot_pose"] = captured["pose"]

            image_bytes = incident.pop("image_bytes", None)
            if image_bytes is None:
                sharp = ring_buffer.best_sharp_frame()
                if sharp is not None:
                    image_bytes = sharp.jpeg_bytes

            # Check if the blocking object in front of the robot is actually a fallen book.
            fallen_hits: List[Dict[str, Any]] = []
            perception = self._fetch_perception()
            if isinstance(perception, dict):
                fallen_hits = [
                    d for d in (perception.get("detections") or [])
                    if isinstance(d, dict)
                    and is_fallen_book_label(d.get("label"))
                    and float(d.get("confidence", 0.0)) >= 0.45
                ]
            if not fallen_hits and image_bytes:
                try:
                    fallen_hits = detect_fallen_books_onnx(image_bytes, conf_thresh=0.45)
                except Exception:
                    fallen_hits = []

            if fallen_hits:
                best_det = max(fallen_hits, key=lambda d: float(d.get("confidence", 0.0)))
                obj_pose = estimate_object_pose(robot_pose, best_det.get("box"))
                incident["category"] = "FALLEN_BOOK"
                incident["object_label"] = best_det.get("label") or "fallen_book"
                incident["confidence"] = round(float(best_det.get("confidence", 0.0)), 4)
                incident["object_pose"] = obj_pose
                incident["sensor_sources"] = ["camera"]
                incident["reason"] = "Phát hiện sách rớt trên lối đi."
                latch_pose = obj_pose or robot_pose
            else:
                latch_pose = incident.get("robot_pose")

            with obs_lock:
                observations.append(dict(incident))

            self._spatial_latch.try_latch(execution_id, incident["category"], latch_pose)
            evidence_queue.enqueue({
                "job_id": job_id,
                "runtime_id": runtime_id,
                "execution_id": execution_id,
                "path_id": path_id,
                "evidence_id": evidence_id,
                "evidence_type": "OBSERVATION",
                "endpoint_id": target.get("endpoint_id") if isinstance(target, dict) else None,
                "endpoint_name": target.get("endpoint_name") if isinstance(target, dict) else None,
                "category": incident["category"],
                "severity": "HIGH",
                "observed_at_utc": observed_at,
                "image": image_bytes,
                "message": incident.get("reason") or "Phát hiện vật cản chắn lối tuần tra.",
                "notify_librarian": True,
                "object_label": incident.get("object_label"),
                "confidence": incident.get("confidence"),
                "sensor_sources": incident.get("sensor_sources") or ["lidar"],
                "robot_pose": incident.get("robot_pose"),
                "object_pose": incident.get("object_pose"),
                "observation_payload": dict(incident),
            })
            return {
                "status": "SKIPPED",
                "incident": incident,
                "actual_distance_m": watch_stats["distance_m"],
                "avoided_obstacles_count": watch_stats["avoided_count"],
            }
        finally:
            stop_watch.set()
            watcher.join(timeout=1.0)
            if self._obstacle_monitor is not None and hasattr(self._obstacle_monitor, "stop"):
                try:
                    self._obstacle_monitor.stop()
                except Exception:
                    pass

    def _watch_during_move(
        self,
        stop_ev: threading.Event,
        target: Dict[str, Any],
        execution_id: str,
        job_id: str,
        runtime_id: str,
        path_id: Optional[str],
        ring_buffer: FrameRingBuffer,
        evidence_queue: AsyncEvidenceQueue,
        observations: List[Dict[str, Any]],
        obs_lock: threading.Lock,
        stats: Dict[str, Any],
    ) -> None:
        prev_pose = self._safe_pose()
        consecutive_fallen = 0
        last_sequence = -1

        while not stop_ev.is_set():
            pose = self._safe_pose()
            if prev_pose and pose and "x" in prev_pose and "x" in pose:
                try:
                    step_dist = math.hypot(float(pose["x"]) - float(prev_pose["x"]), float(pose["y"]) - float(prev_pose["y"]))
                    if 0.002 <= step_dist <= 2.0:
                        stats["distance_m"] += step_dist
                except (TypeError, ValueError):
                    pass
            if pose:
                prev_pose = pose

            twist = self._safe_twist()
            angular_z = float(twist.get("angularZ", 0.0)) if isinstance(twist, dict) else 0.0
            is_spinning = abs(angular_z) > 0.35

            perception = self._fetch_perception()
            if isinstance(perception, dict):
                seq = int(perception.get("sequence", last_sequence + 1))
                jpeg_bytes = perception.get("image_bytes")
                detections = perception.get("detections") or []
                width = int(perception.get("width") or 1280)
                height = int(perception.get("height") or 720)
                if jpeg_bytes and seq != last_sequence:
                    ring_buffer.push(
                        jpeg_bytes,
                        angular_z=angular_z,
                        sequence=seq,
                        detections=detections,
                        width=width,
                        height=height,
                    )
                    last_sequence = seq

                fallen_candidates = [] if is_spinning else [
                    d for d in detections
                    if isinstance(d, dict)
                    and is_fallen_book_label(d.get("label"))
                    and float(d.get("confidence", 0.0)) >= self._fallen_book_threshold
                ]
                if fallen_candidates:
                    consecutive_fallen += 1
                    if consecutive_fallen >= self._fallen_book_consecutive_frames:
                        best_det = max(fallen_candidates, key=lambda d: float(d.get("confidence", 0.0)))
                        sharp = ring_buffer.best_sharp_frame()
                        frame_jpeg = sharp.jpeg_bytes if sharp is not None else jpeg_bytes
                        bbox = best_det.get("box")
                        object_pose = estimate_object_pose(pose, bbox, frame_width=width, frame_height=height)
                        latch_pose = object_pose or pose
                        if (
                            self._spatial_latch.try_latch(execution_id, "FALLEN_BOOK", latch_pose, radius_m=0.8)
                            and self._spatial_latch.try_latch(execution_id, "FALLEN_BOOK_ROBOT_SPOT", pose, radius_m=1.0)
                        ):
                            evidence_id = str(uuid.uuid4())
                            observed_at = datetime.now(timezone.utc).isoformat()
                            obs = {
                                "evidence_id": evidence_id,
                                "category": "FALLEN_BOOK",
                                "severity": "HIGH",
                                "object_label": best_det.get("label"),
                                "confidence": round(float(best_det.get("confidence", 0.0)), 4),
                                "robot_pose": pose,
                                "object_pose": object_pose,
                                "sensor_sources": ["camera"],
                                "observed_at_utc": observed_at,
                                "upload_status": "PENDING",
                            }
                            with obs_lock:
                                observations.append(obs)
                            evidence_queue.enqueue({
                                "job_id": job_id,
                                "runtime_id": runtime_id,
                                "execution_id": execution_id,
                                "path_id": path_id,
                                "evidence_id": evidence_id,
                                "evidence_type": "OBSERVATION",
                                "endpoint_id": target.get("endpoint_id") if isinstance(target, dict) else None,
                                "endpoint_name": target.get("endpoint_name") if isinstance(target, dict) else None,
                                "category": "FALLEN_BOOK",
                                "severity": "HIGH",
                                "observed_at_utc": observed_at,
                                "image": frame_jpeg,
                                "message": "Phát hiện sách rớt trên lối đi.",
                                "notify_librarian": True,
                                "object_label": best_det.get("label"),
                                "confidence": obs["confidence"],
                                "sensor_sources": ["camera"],
                                "robot_pose": pose,
                                "object_pose": object_pose,
                                "observation_payload": dict(obs),
                            })
                        consecutive_fallen = 0
                else:
                    consecutive_fallen = 0

            # Check for non-blocking avoided obstacles (only when obstacle detection is enabled).
            if self._detect_obstacles and not is_spinning and self._obstacle_monitor is not None and hasattr(self._obstacle_monitor, "check_avoided_obstacle"):
                try:
                    avoided = self._obstacle_monitor.check_avoided_obstacle()
                except Exception:
                    avoided = None
                if isinstance(avoided, dict) and avoided.get("detected"):
                    obs_pose = avoided.get("object_pose") or avoided.get("pose") or pose
                    if self._spatial_latch.try_latch(execution_id, "OBSTACLE_AVOIDED", obs_pose):
                        stats["avoided_count"] += 1
                        sharp = ring_buffer.best_sharp_frame()
                        frame_jpeg = avoided.get("image_bytes") or (sharp.jpeg_bytes if sharp is not None else None)
                        evidence_id = str(uuid.uuid4())
                        observed_at = datetime.now(timezone.utc).isoformat()
                        sources = list(avoided.get("sensor_sources") or ["lidar"])
                        obs = {
                            "evidence_id": evidence_id,
                            "category": "OBSTACLE_AVOIDED",
                            "severity": "MEDIUM",
                            "robot_pose": pose,
                            "object_pose": avoided.get("object_pose"),
                            "sensor_sources": sources,
                            "observed_at_utc": observed_at,
                            "upload_status": "PENDING",
                        }
                        with obs_lock:
                            observations.append(obs)
                        evidence_queue.enqueue({
                            "job_id": job_id,
                            "runtime_id": runtime_id,
                            "execution_id": execution_id,
                            "path_id": path_id,
                            "evidence_id": evidence_id,
                            "evidence_type": "OBSERVATION",
                            "endpoint_id": target.get("endpoint_id") if isinstance(target, dict) else None,
                            "endpoint_name": target.get("endpoint_name") if isinstance(target, dict) else None,
                            "category": "OBSTACLE_AVOIDED",
                            "severity": "MEDIUM",
                            "observed_at_utc": observed_at,
                            "image": frame_jpeg,
                            "message": avoided.get("message") or "Phát hiện vật cản trên đường tuần tra (robot đã tự né).",
                            "notify_librarian": False,
                            "sensor_sources": sources,
                            "robot_pose": pose,
                            "object_pose": avoided.get("object_pose"),
                            "observation_payload": dict(obs),
                        })

            stop_ev.wait(self._vision_poll_sec)

    def _dispatch_evidence(self, job: Dict[str, Any], blackboard: Optional[Blackboard]) -> Dict[str, Any]:
        upload_res: Dict[str, Any] = {"upload_status": "SKIPPED"}
        if self._media_client is not None:
            payload = build_patrol_evidence_payload(
                job_id=str(job.get("job_id") or ""),
                runtime_id=str(job.get("runtime_id") or "real"),
                execution_id=str(job.get("execution_id") or ""),
                evidence_id=str(job.get("evidence_id") or str(uuid.uuid4())),
                evidence_type=str(job.get("evidence_type") or "OBSERVATION"),
                path_id=job.get("path_id"),
                image=job.get("image"),
                observed_at_utc=str(job.get("observed_at_utc") or datetime.now(timezone.utc).isoformat()),
                category=job.get("category"),
                severity=job.get("severity"),
                endpoint_id=job.get("endpoint_id"),
                endpoint_name=job.get("endpoint_name"),
                message=job.get("message"),
                notify_librarian=bool(job.get("notify_librarian", False)),
                object_label=job.get("object_label"),
                confidence=job.get("confidence"),
                sensor_sources=job.get("sensor_sources"),
                robot_pose=job.get("robot_pose"),
                object_pose=job.get("object_pose"),
                qr_code=job.get("qr_code"),
            )
            if hasattr(self._media_client, "post_json"):
                resp = self._media_client.post_json("/api/workflow-data/patrol/evidence", payload)
                upload_res = resp if isinstance(resp, dict) else {"upload_status": "UPLOADED"}
        if self._rpc_client is not None:
            try:
                rpc_payload = dict(job.get("observation_payload") or {})
                rpc_payload.pop("image_bytes", None)
                if blackboard is not None:
                    rpc_payload.setdefault("job_id", blackboard.get_internal("_job_id"))
                    rpc_payload.setdefault("execution_id", blackboard.get_internal("_execution_id"))
                self._rpc_client.request_operation("patrol.observation", rpc_payload, timeout=5.0)
            except Exception:
                pass
        return upload_res

    def _fetch_perception(self) -> Optional[Dict[str, Any]]:
        data: Optional[Dict[str, Any]] = None
        if self._perception_provider is not None:
            try:
                data = self._perception_provider()
            except Exception:
                data = None
        elif self._obstacle_monitor is not None and hasattr(self._obstacle_monitor, "get_latest_perception"):
            try:
                data = self._obstacle_monitor.get_latest_perception()
            except Exception:
                data = None
        if isinstance(data, dict) and data.get("image_bytes") and not data.get("detections"):
            try:
                fallen = detect_fallen_books_onnx(
                    data["image_bytes"],
                    conf_thresh=self._fallen_book_threshold,
                )
                if fallen:
                    data = dict(data)
                    data["detections"] = fallen
            except Exception:
                pass
        return data

    def _safe_pose(self) -> Optional[Dict[str, Any]]:
        if self._pose_provider is None:
            return None
        try:
            pose = self._pose_provider()
            return dict(pose) if isinstance(pose, dict) else None
        except Exception:
            return None

    def _safe_twist(self) -> Optional[Dict[str, Any]]:
        if self._twist_provider is None:
            return None
        try:
            twist = self._twist_provider()
            return dict(twist) if isinstance(twist, dict) else None
        except Exception:
            return None

    def _read_battery(self) -> Optional[float]:
        if self._battery_provider is None:
            return None
        try:
            val = self._battery_provider()
            return None if val is None else round(float(val), 2)
        except Exception:
            return None
