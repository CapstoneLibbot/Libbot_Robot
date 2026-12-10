from __future__ import annotations

import json
import os
from pathlib import Path
import threading
import time
from typing import Any, Dict, Optional
from urllib import request

from core.mqtt_transport import RobotMqttTransport
from hal.audio import AudioHAL
from hal.display import DisplayHAL
from hal.motion_safety import MotionSafetyHAL
from hardware.barcode_scanner import BarcodeScanner
from hardware.navigation import NavigationController
from hardware.shelf_motion import ShelfMotionController
from ros.camera_stream import CameraStreamService
from ros.localization_service import LocalizationService
from ros.map_publisher import MapPublisher
from ros.nav2_client import Nav2Client
from ros.process_manager import ProcessManager
from ros.ros_node import RosRuntimeNode
from ros.telemetry_publisher import TelemetryPublisher
from ros.zone_mask_builder import ZoneMaskBuilder
from skills.auto_charge_skill import AutoChargeSkill
from skills.navigate_skill import NavigateSkill
from skills.patrol_skill import PatrolSkill
from skills.shelf_sweep_skill import ShelfSweepInventorySkill
from state.robot_mode import RobotMode, RobotModeMachine
from transport.command_router import CommandRouter
from transport.media_client import BackendMediaClient
from workflow.runner import WorkflowRunner
from workflow.steps.adapters import make_display_adapter, make_notify_adapter, make_skill_step_adapter

ROOT = Path(__file__).resolve().parent
CONFIG_PATH = ROOT / "config" / "settings.json"


def load_settings() -> dict:
    with CONFIG_PATH.open("r", encoding="utf-8") as file:
        return json.load(file)


class _RosPatrolMonitorAdapter:
    """Bridges RosRuntimeNode live range/scan state + camera snapshot into PatrolSkill."""

    def __init__(self, ros_node: RosRuntimeNode, snapshot_fn: Any) -> None:
        self._ros_node = ros_node
        self._snapshot_fn = snapshot_fn

    def wait_for_clear(self, timeout_sec: float = 4.0) -> bool:
        deadline = time.monotonic() + max(0.2, float(timeout_sec))
        while time.monotonic() < deadline:
            state = self._ros_node.get_patrol_obstacle_state()
            if not state.get("blocked", False):
                return True
            time.sleep(0.1)
        return False

    def capture_incident(self, target: Dict[str, Any]) -> Dict[str, Any]:
        state = self._ros_node.get_patrol_obstacle_state()
        jpeg = self._snapshot_fn()
        return {
            "target": target,
            "blocked_directions": state.get("blocked_directions", []),
            "pose": state.get("pose", {}),
            "image_bytes": jpeg,
        }


class RobotApplication:
    """Composition root wiring transport, state machine, ROS 2 services, HAL, skills, and workflow."""

    def __init__(
        self,
        settings: Optional[Dict[str, Any]] = None,
        *,
        mqtt_transport: Any = None,
        ros_node: Optional[RosRuntimeNode] = None,
    ) -> None:
        self.settings = settings or load_settings()
        self.runtime_id = str(
            os.getenv("LIBOT_RUNTIME_ID") or self.settings.get("runtime", {}).get("id", "real")
        ).lower()
        self.use_sim_time = self.runtime_id == "sim"
        self.backend_url = str(
            os.getenv("LIBOT_BACKEND_URL") or self.settings.get("backend", {}).get("url", "http://127.0.0.1:5205")
        ).rstrip("/")
        self.maps_dir = Path(self.settings.get("maps_dir") or (ROOT.parent / "maps")).resolve()

        self.mqtt = mqtt_transport if mqtt_transport is not None else RobotMqttTransport(self.settings, self.runtime_id)
        self.mode_machine = RobotModeMachine()
        self.process_manager = ProcessManager()
        self.zone_builder = ZoneMaskBuilder(self.maps_dir)
        self.localization = LocalizationService()
        self.nav2_client = Nav2Client()
        self.camera_stream = CameraStreamService(self.mqtt)
        self.media_client = BackendMediaClient(self.mqtt, self.backend_url)
        self.map_publisher = MapPublisher(self.mqtt, backend_url=self.backend_url, runtime_id=self.runtime_id)

        self._active_zones: list[Dict[str, Any]] = []
        self._active_map_id: Optional[str] = None
        self._active_map_path: Optional[Path] = None
        self._wait_endpoint: Optional[Dict[str, Any]] = None
        self._navigation_state = "IDLE"
        self._simulation_speed = 1.0
        self._error: Optional[str] = None
        self._low_battery_threshold_pct = float(self.settings.get("low_battery_threshold_pct", 15.0))
        self._active_workflow_is_auto_charge = False
        self._last_pose_save_monotonic = 0.0
        self._nav_bootstrap_seq = 0

        self.ros_node = ros_node if ros_node is not None else RosRuntimeNode(
            use_sim_time=self.use_sim_time,
            on_amcl_pose=self._on_amcl_sample,
            on_map_grid=self.map_publisher.publish,
        )

        self.audio = AudioHAL(self.settings.get("speaker"))
        self.display = DisplayHAL(self.settings.get("ui"))
        self.motion_safety = MotionSafetyHAL(self.settings.get("motion_safety"))
        self.navigator = NavigationController(self.settings.get("navigation"))
        self.shelf_motion = ShelfMotionController(self.settings.get("shelf_motion"))
        self.scanner = BarcodeScanner(self.settings.get("barcode_scanner"))

        self.navigate_skill = NavigateSkill(
            self.navigator,
            localization_service=self.localization,
            zones_provider=lambda: self._active_zones,
        )
        self.shelf_sweep_skill = ShelfSweepInventorySkill(
            self.navigator,
            self.shelf_motion,
            self.scanner,
            media_client=self.media_client,
            rpc_client=self.mqtt,
        )
        self.patrol_skill = PatrolSkill(
            self.navigator,
            obstacle_monitor=_RosPatrolMonitorAdapter(self.ros_node, self._fetch_snapshot_bytes),
            media_client=self.media_client,
            rpc_client=self.mqtt,
        )
        self.auto_charge_skill = AutoChargeSkill(self.navigator, motion_safety=self.motion_safety)

        self.workflow_runner = WorkflowRunner(
            step_handlers={
                "MOVE": make_skill_step_adapter(self.navigate_skill),
                "SCAN": make_skill_step_adapter(self.shelf_sweep_skill),
                "DISPLAY": make_display_adapter(self.display),
                "NOTIFY": make_notify_adapter(self.audio),
                "WAIT": self._handle_wait_step,
                "PROCESS_DATA": self._handle_process_data_step,
                "EVALUATE": self._handle_evaluate_step,
                "OPEN_CAMERA": lambda step, bb, c, p: self.camera_stream.start(),
                "CAPTURE_IMAGE": self._handle_capture_image_step,
            },
            event_publisher=self._publish_workflow_event,
        )

        self.telemetry_publisher = TelemetryPublisher(
            self.mqtt,
            self._build_telemetry_payload,
            telemetry_hz=float(self.settings.get("telemetry_hz", 5.0)),
            backend_url=self.backend_url,
            runtime_id=self.runtime_id,
        )

        self.router = self._build_command_router()
        if self.mqtt is not None and hasattr(self.mqtt, "set_command_handler"):
            self.mqtt.set_command_handler(self.handle_command)

    def start(self) -> None:
        self.ros_node.start()
        self.motion_safety.bind_publisher(self.ros_node.stop_publisher)
        self.nav2_client.bind_action_client(self.ros_node.nav_action_client)
        self.localization.bind_global_localization_client(self.ros_node.global_loc_client)
        if self.mqtt is not None and hasattr(self.mqtt, "start"):
            self.mqtt.start()
        self.map_publisher.start()
        self.telemetry_publisher.start()

    def stop(self) -> None:
        self.camera_stream.stop()
        self.telemetry_publisher.stop()
        self.map_publisher.stop()
        self.process_manager.stop_all()
        self.ros_node.stop()
        if self.mqtt is not None and hasattr(self.mqtt, "stop"):
            self.mqtt.stop()

    def handle_command(self, payload: Any) -> Optional[Dict[str, Any]]:
        return self.router.dispatch(payload)

    def _build_command_router(self) -> CommandRouter:
        router = CommandRouter()
        router.register_many({
            "start_mapping": self._cmd_start_mapping,
            "stop_mapping": self._cmd_stop_mapping,
            "start_autonomous_mapping": self._cmd_start_mapping,
            "stop_autonomous_mapping": self._cmd_stop_mapping,
            "save_map": self._cmd_save_map,
            "start_navigation_mode": self._cmd_start_navigation_mode,
            "stop_navigation_mode": self._cmd_stop_navigation_mode,
            "update_navigation_zones": self._cmd_update_navigation_zones,
            "set_initial_pose": self._cmd_set_initial_pose,
            "start_navigation": self._cmd_start_navigation,
            "cancel_navigation": self._cmd_cancel_navigation,
            "manual_velocity": self._cmd_manual_velocity,
            "manual_stop": self._cmd_manual_stop,
            "start_camera_stream": lambda p: self.camera_stream.start(int(p.get("fps", 10))),
            "stop_camera_stream": lambda p: self.camera_stream.stop(),
            "inspect_shelf": self._cmd_inspect_shelf,
            "get_simulation_speed": self._cmd_get_sim_speed,
            "set_simulation_speed": self._cmd_set_sim_speed,
            "preflight_workflow": self._cmd_preflight_workflow,
            "start_workflow": self._cmd_start_workflow,
            "start_auto_charge": self._cmd_start_auto_charge,
            "cancel_workflow": lambda p: self.workflow_runner.cancel_workflow(str(p.get("execution_id", ""))),
            "submit_event": lambda p: self.workflow_runner.submit_event(
                str(p.get("event_type", "")),
                p.get("data", p.get("value")),
                str(p.get("execution_id", "")),
            ),
            "get_execution": lambda p: self.workflow_runner.get_execution(str(p.get("execution_id", ""))),
        })
        return router

    def _on_amcl_sample(self, sample: Dict[str, float]) -> None:
        self.localization.record_amcl_sample(**sample)
        if self.localization.is_window_stable():
            self.localization.set_state("LOCALIZED")
            if self.mode_machine.mode == RobotMode.IDLE:
                self.mode_machine.transition(RobotMode.READY, reason="amcl_localized", force=True)
            self._save_pose_state(sample["x"], sample["y"], sample["yaw"])
        elif self.localization.needs_global_recovery(
            cov_x=sample["cov_x"],
            cov_y=sample["cov_y"],
            cov_yaw=sample["cov_yaw"],
        ):
            self.localization.trigger_global_localization()

    def _pose_state_file(self) -> Path:
        return self.zone_builder.maps_dir / ".robot_pose_state.json"

    def _save_pose_state(self, x: float, y: float, theta: float) -> None:
        now = time.monotonic()
        if now - self._last_pose_save_monotonic < 5.0:
            return
        self._last_pose_save_monotonic = now
        try:
            self.zone_builder.maps_dir.mkdir(parents=True, exist_ok=True)
            self._pose_state_file().write_text(
                json.dumps({"map_id": self._active_map_id, "x": x, "y": y, "theta": theta}),
                encoding="utf-8",
            )
        except Exception:
            pass

    def _load_pose_state(self) -> Optional[Dict[str, Any]]:
        try:
            raw = self._pose_state_file().read_text(encoding="utf-8")
            data = json.loads(raw)
            if isinstance(data, dict) and data.get("map_id") == self._active_map_id:
                return {"x": float(data["x"]), "y": float(data["y"]), "theta": float(data["theta"])}
        except Exception:
            pass
        return None

    def _zone_counts_by_type(self) -> Dict[str, int]:
        counts: Dict[str, int] = {}
        for zone in self._active_zones:
            ztype = str(zone["zone_type"]).upper()
            counts[ztype] = counts.get(ztype, 0) + 1
        return counts

    def _sync_map_from_backend(self, map_id: str, yaml_filename: str) -> Optional[Path]:
        if self.mqtt is None or not hasattr(self.mqtt, "request_operation"):
            return None
        try:
            resp = self.mqtt.request_operation("maps.get", {"id": map_id}, timeout=8.0)
            if not isinstance(resp, dict):
                return None
            raw_data = resp.get("mapData") or resp.get("data")
            if isinstance(raw_data, str):
                raw_data = json.loads(raw_data)
            if not isinstance(raw_data, dict):
                return None
            width = int(raw_data.get("width") or resp.get("width") or 0)
            height = int(raw_data.get("height") or resp.get("height") or 0)
            resolution = float(raw_data.get("resolution") or 0.05)
            cells = raw_data.get("data") or raw_data.get("cells")
            if width <= 0 or height <= 0 or not isinstance(cells, list) or len(cells) < width * height:
                return None

            origin = raw_data.get("origin") or [0.0, 0.0, 0.0]
            if isinstance(origin, dict):
                ox, oy, oyaw = float(origin.get("x", 0.0)), float(origin.get("y", 0.0)), float(origin.get("theta", 0.0))
            else:
                ox = float(origin[0]) if len(origin) > 0 else 0.0
                oy = float(origin[1]) if len(origin) > 1 else 0.0
                oyaw = float(origin[2]) if len(origin) > 2 else 0.0

            self.zone_builder.maps_dir.mkdir(parents=True, exist_ok=True)
            stem = Path(yaml_filename).stem
            pgm_path = self.zone_builder.maps_dir / f"{stem}.pgm"
            yaml_path = self.zone_builder.maps_dir / f"{stem}.yaml"

            # Convert ROS occupancy (-1 unknown, 0 free, 100 occupied) to PGM (flipped Y).
            pixels = bytearray(width * height)
            for row in range(height):
                src_row = height - 1 - row
                src_off = src_row * width
                dst_off = row * width
                for col in range(width):
                    v = int(cells[src_off + col])
                    if v < 0:
                        pixels[dst_off + col] = 205
                    elif v >= 65:
                        pixels[dst_off + col] = 0
                    else:
                        pixels[dst_off + col] = 254

            header = f"P5\n{width} {height}\n255\n".encode("ascii")
            pgm_path.write_bytes(header + bytes(pixels))
            yaml_path.write_text(
                f"image: {pgm_path.name}\n"
                f"mode: trinary\n"
                f"resolution: {resolution}\n"
                f"origin: [{ox}, {oy}, {oyaw}]\n"
                f"negate: 0\n"
                f"occupied_thresh: 0.65\n"
                f"free_thresh: 0.25\n",
                encoding="utf-8",
            )
            return yaml_path
        except Exception:
            return None

    def _build_telemetry_payload(self, now: float) -> Dict[str, Any]:
        battery = self.ros_node.get_battery_for_telemetry(now)
        self._check_low_battery_auto_charge(battery)
        nav_ready = self.mode_machine.mode in {RobotMode.READY, RobotMode.NAVIGATING, RobotMode.EXECUTING_JOB}
        payload: Dict[str, Any] = {
            "pose": dict(self.ros_node.pose),
            "twist": dict(self.ros_node.twist),
            "batteryUpdated": battery is not None,
            "localizationState": self.localization.state,
            "navigationState": self._navigation_state,
            "activeGoalId": self.nav2_client.active_goal_id,
            "plannedPath": list(self.ros_node.planned_path),
            "error": self._error,
            "mappingActive": self.mode_machine.mode == RobotMode.MAPPING,
            "navigationActive": nav_ready,
            "autonomousMappingState": "IDLE",
            "autonomousMappingMessage": None,
            "navigationReady": nav_ready,
            "navigationModeState": "READY" if nav_ready else "STOPPED",
            "activeMapId": self._active_map_id,
        }
        if battery is not None:
            payload["battery"] = battery
        return payload

    def _publish_workflow_event(self, operation: str, payload: Dict[str, Any]) -> None:
        if self.mqtt is not None and hasattr(self.mqtt, "publish_event"):
            self.mqtt.publish_event(operation, payload)
        if operation == "job.execution.completed":
            status = str(payload.get("status", "")).upper()
            was_auto_charge = self._active_workflow_is_auto_charge
            self._active_workflow_is_auto_charge = False
            if not was_auto_charge and status in {"COMPLETED", "FAILED"}:
                self._return_to_wait_endpoint()
            if self.mode_machine.mode == RobotMode.EXECUTING_JOB:
                target = RobotMode.READY if self.localization.state == "LOCALIZED" else RobotMode.IDLE
                self.mode_machine.transition(target, reason="workflow_completed", force=True)

    def _resolve_wait_endpoint(self) -> Optional[Dict[str, Any]]:
        if self._wait_endpoint is not None:
            return self._wait_endpoint
        if self.mqtt is None or not self._active_map_id or not hasattr(self.mqtt, "request_operation"):
            return None
        try:
            endpoints = self.mqtt.request_operation("maps.endpoints", {"id": self._active_map_id}, timeout=5.0)
            if isinstance(endpoints, list):
                for preferred in ("WAIT", "WAIT POINT", "PARK"):
                    for ep in endpoints:
                        if isinstance(ep, dict) and str(ep.get("endpoint_type") or ep.get("type") or "").upper() == preferred:
                            self._wait_endpoint = ep
                            return ep
        except Exception:
            pass
        return None

    def _return_to_wait_endpoint(self) -> None:
        wait_ep = self._resolve_wait_endpoint()
        if wait_ep is None:
            return
        try:
            self.navigate_skill.execute(
                self.workflow_runner._blackboards.get("return") or __import__("state.blackboard", fromlist=["Blackboard"]).Blackboard(),
                wait_ep,
            )
        except Exception:
            pass

    def _check_low_battery_auto_charge(self, battery: Optional[float]) -> None:
        if battery is None or battery >= self._low_battery_threshold_pct:
            return
        if self.mode_machine.mode not in {RobotMode.IDLE, RobotMode.READY}:
            return
        dock = self._resolve_wait_endpoint()
        if dock is None:
            return
        self.mode_machine.transition(RobotMode.CHARGING, reason="low_battery_self_protection", force=True)
        try:
            from state.blackboard import Blackboard
            self.auto_charge_skill.execute(Blackboard(), {"dock_target": dock})
        except Exception:
            pass

    def _handle_wait_step(self, step: Dict[str, Any], bb: Any, cancel_ev: Any, preempt_ev: Any) -> Dict[str, Any]:
        params = step.get("params") if isinstance(step.get("params"), dict) else step
        expected_event = str(params.get("event_type") or "")
        timeout_sec = float(params.get("timeout_sec", 5.0))
        deadline = time.monotonic() + max(0.1, timeout_sec)
        while time.monotonic() < deadline:
            if cancel_ev.is_set():
                return {"status": "CANCELLED"}
            if preempt_ev.is_set():
                return {"status": "PREEMPTED"}
            if expected_event:
                data = bb.pop_event(expected_event)
                if data is not None:
                    return {"status": "EVENT", "event_type": expected_event, "data": data}
            time.sleep(0.05)
        return {"status": "TIMEOUT" if expected_event else "SUCCEEDED"}

    def _cmd_start_mapping(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        self.process_manager.stop("navigation")
        if payload.get("launch", False):
            self.process_manager.start(
                "mapping",
                ["ros2", "launch", "libot_bringup", "mapping.launch.py", f"use_sim_time:={'true' if self.use_sim_time else 'false'}"],
            )
        self.mode_machine.transition(RobotMode.MAPPING, reason="start_mapping", force=True)
        return {"status": "accepted", "mode": "MAPPING"}

    def _cmd_stop_mapping(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        self.process_manager.stop("mapping")
        self.motion_safety.stop(reason="stop_mapping")
        self.mode_machine.transition(RobotMode.IDLE, reason="stop_mapping", force=True)
        return {"status": "accepted", "mode": "IDLE"}

    def _cmd_save_map(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        stem = str(payload.get("file_stem") or f"map_{int(time.time())}")
        target_path = self.maps_dir / stem
        saved = self.ros_node.save_map(str(target_path))
        return {
            "status": "accepted" if saved else "error",
            "file_stem": stem,
            "map_path": f"{target_path}.yaml",
        }

    def _cmd_start_navigation_mode(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        self._active_map_id = payload.get("map_id")
        self._wait_endpoint = payload.get("wait_endpoint")
        zones = payload.get("zones") or []
        self._active_zones = self.zone_builder.normalize_zones(zones)
        zone_counts_by_type = self._zone_counts_by_type()

        map_path_raw = payload.get("map_path")
        launched_nav = False
        if map_path_raw:
            candidate = Path(str(map_path_raw))
            if not candidate.is_file():
                alt = self.zone_builder.maps_dir / candidate.name
                if alt.is_file():
                    candidate = alt
            if not candidate.is_file() and self._active_map_id:
                synced = self._sync_map_from_backend(self._active_map_id, candidate.name)
                if synced is not None and synced.is_file():
                    candidate = synced
            if candidate.is_file():
                self._active_map_path = candidate
                mask_paths, _, _ = self.zone_builder.write_masks(candidate, self._active_zones)
                if payload.get("launch", True):
                    cmd = [
                        "ros2", "launch", "libot_bringup", "navigation.launch.py",
                        f"map:={candidate}",
                        f"use_sim_time:={'true' if self.use_sim_time else 'false'}",
                    ]
                    if "keepout" in mask_paths:
                        cmd.append(f"keepout_mask:={mask_paths['keepout']}")
                    if "speed" in mask_paths:
                        cmd.append(f"speed_mask:={mask_paths['speed']}")
                    self.process_manager.start("navigation", cmd)
                    launched_nav = True

        self.mode_machine.transition(RobotMode.READY, reason="start_navigation_mode", force=True)
        if launched_nav and payload.get("auto_localize", True):
            self._nav_bootstrap_seq += 1
            seq = self._nav_bootstrap_seq
            threading.Thread(
                target=self._auto_localize_after_nav_start,
                args=(seq, payload.get("initial_pose")),
                daemon=True,
            ).start()

        return {
            "status": "accepted",
            "map_id": self._active_map_id,
            "zone_count": len(self._active_zones),
            "zone_counts_by_type": zone_counts_by_type,
            "zones_count": len(self._active_zones),
        }

    def _auto_localize_after_nav_start(self, seq: int, explicit_pose: Optional[Dict[str, Any]]) -> None:
        # Wait briefly for Nav2/AMCL to come up, then seed initial pose automatically.
        time.sleep(4.0)
        if seq != self._nav_bootstrap_seq or self.localization.state == "LOCALIZED":
            return
        pose = explicit_pose or self._load_pose_state() or self._resolve_wait_endpoint()
        if isinstance(pose, dict):
            x = float(pose.get("x", pose.get("positionX", 0.0)))
            y = float(pose.get("y", pose.get("positionY", 0.0)))
            theta = float(pose.get("theta", 0.0))
            self.localization.reset_samples()
            self.localization.set_state("LOCALIZING")
            self.ros_node.publish_initial_pose(x, y, theta)
        else:
            self.localization.trigger_global_localization()

        # If AMCL hasn't converged after 8s, trigger global localization + gentle in-place turn.
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            if seq != self._nav_bootstrap_seq or self.localization.state == "LOCALIZED":
                return
            time.sleep(0.5)
        if seq == self._nav_bootstrap_seq and self.localization.state != "LOCALIZED":
            self.localization.trigger_global_localization()
            self.ros_node.publish_manual_velocity(0.0, 0.0, 0.35)
            time.sleep(2.5)
            self.ros_node.publish_manual_velocity(0.0, 0.0, 0.0)

    def _cmd_stop_navigation_mode(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        self._nav_bootstrap_seq += 1
        self.nav2_client.cancel_active()
        self.process_manager.stop("navigation")
        self.localization.set_state("UNLOCALIZED")
        self.mode_machine.transition(RobotMode.IDLE, reason="stop_navigation_mode", force=True)
        return {"status": "accepted"}

    def _cmd_update_navigation_zones(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        self._active_zones = self.zone_builder.normalize_zones(payload.get("zones") or [])
        if self._active_map_path is not None and self._active_map_path.is_file():
            self.zone_builder.write_masks(self._active_map_path, self._active_zones)
        zone_counts_by_type = self._zone_counts_by_type()
        return {
            "status": "accepted",
            "zone_count": len(self._active_zones),
            "zone_counts_by_type": zone_counts_by_type,
            "zones_count": len(self._active_zones),
        }

    def _cmd_set_initial_pose(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        pose = payload.get("pose") or {}
        x, y, theta = float(pose.get("x", 0.0)), float(pose.get("y", 0.0)), float(pose.get("theta", 0.0))
        self.localization.reset_samples()
        self.localization.set_state("LOCALIZING")
        self.ros_node.publish_initial_pose(x, y, theta)
        return {"status": "accepted", "pose": {"x": x, "y": y, "theta": theta}}

    def _cmd_start_navigation(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        target = payload.get("target") or {}
        blocked = self.zone_builder.blocking_action(self._active_zones, "GOAL", target)
        if blocked:
            return {"status": "error", "error": f"Target is inside {blocked} zone."}
        goal_id = str(payload.get("goal_id") or f"goal-{int(time.time() * 1000)}")
        gen = self.nav2_client.start_goal_tracking(goal_id)
        self._navigation_state = "NAVIGATING"
        self.mode_machine.transition(RobotMode.NAVIGATING, reason="start_navigation", force=True)

        def _on_goal_response(future: Any) -> None:
            try:
                handle = future.result()
                if not handle or not getattr(handle, "accepted", False):
                    self._navigation_state = "FAILED"
                    return
                if self.nav2_client.set_goal_handle(handle, gen):
                    res_future = handle.get_result_async()
                    res_future.add_done_callback(lambda rf: self._on_nav_result(rf, goal_id))
            except Exception as exc:
                self._navigation_state = "FAILED"
                self._error = str(exc)

        self.ros_node.send_navigation_goal(
            float(target.get("x", 0.0)),
            float(target.get("y", 0.0)),
            float(target.get("theta", 0.0)),
            on_goal_response=_on_goal_response,
        )
        return {"status": "accepted", "goal_id": goal_id}

    def _on_nav_result(self, result_future: Any, goal_id: str) -> None:
        try:
            res = result_future.result()
            status = getattr(res, "status", None)
            # action_msgs/GoalStatus.STATUS_SUCCEEDED == 4
            self._navigation_state = "SUCCEEDED" if status == 4 else "FAILED"
        except Exception as exc:
            self._navigation_state = "FAILED"
            self._error = str(exc)
        if self.mode_machine.mode == RobotMode.NAVIGATING:
            target = RobotMode.READY if self.localization.state == "LOCALIZED" else RobotMode.IDLE
            self.mode_machine.transition(target, reason=f"nav_finished:{goal_id}", force=True)

    def _cmd_cancel_navigation(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        self.nav2_client.cancel_active()
        self._navigation_state = "CANCELLED"
        self.mode_machine.transition(RobotMode.READY, reason="cancel_navigation", force=True)
        return {"status": "accepted"}

    def _cmd_manual_velocity(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        vx = float(payload.get("vx", payload.get("linear_x", 0.0)))
        vy = float(payload.get("vy", payload.get("linear_y", 0.0)))
        wz = float(payload.get("wz", payload.get("angular_z", 0.0)))
        self.ros_node.publish_manual_velocity(vx, vy, wz)
        self.mode_machine.transition(RobotMode.MANUAL, reason="manual_velocity", force=True)
        return {"status": "accepted", "vx": vx, "vy": vy, "wz": wz}

    def _cmd_manual_stop(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        res = self.motion_safety.stop(reason="manual_stop")
        target_mode = RobotMode.READY if self.localization.state == "LOCALIZED" else RobotMode.IDLE
        self.mode_machine.transition(target_mode, reason="manual_stop", force=True)
        return {"status": "accepted", **res}

    def _fetch_snapshot_bytes(self) -> Optional[bytes]:
        port = int(os.getenv("LIBOT_CAMERA_STREAM_PORT", "9012"))
        token = os.getenv("LIBOT_CAMERA_STREAM_TOKEN", "").strip()
        req = request.Request(f"http://127.0.0.1:{port}/snapshot.jpg", method="GET")
        if token:
            req.add_header("Authorization", f"Bearer {token}")
        try:
            with request.urlopen(req, timeout=2.0) as resp:
                return resp.read()
        except Exception:
            return None

    def _handle_process_data_step(self, step: Dict[str, Any], bb: Any, cancel_ev: Any, preempt_ev: Any) -> Dict[str, Any]:
        params = step.get("params") if isinstance(step.get("params"), dict) else step
        operation = str(params.get("operation") or "").strip()
        if operation and self.mqtt is not None and hasattr(self.mqtt, "request_operation"):
            try:
                rpc_payload = dict(params.get("payload") or {})
                result = self.mqtt.request_operation(operation, rpc_payload, timeout=10.0)
                return {"status": "SUCCEEDED", "data": result}
            except Exception as exc:
                return {"status": "FAILED", "error": str(exc)}
        return {"status": "SUCCEEDED", "data": params}

    def _handle_evaluate_step(self, step: Dict[str, Any], bb: Any, cancel_ev: Any, preempt_ev: Any) -> Dict[str, Any]:
        params = step.get("params") if isinstance(step.get("params"), dict) else step
        variable = str(params.get("variable") or "")
        value = bb.get(variable) if variable else params.get("value")
        op = str(params.get("operator") or "truthy").lower()
        expected = params.get("expected")
        if op == "equals":
            passed = value == expected
        elif op == "not_empty":
            passed = bool(value)
        else:
            passed = bool(value)
        return {"status": "TRUE" if passed else "FALSE", "value": value}

    def _handle_capture_image_step(self, step: Dict[str, Any], bb: Any, cancel_ev: Any, preempt_ev: Any) -> Dict[str, Any]:
        jpeg = self._fetch_snapshot_bytes()
        if not jpeg:
            return {"status": "FAILED", "error": "Camera snapshot unavailable."}
        params = step.get("params") if isinstance(step.get("params"), dict) else step
        route = str(params.get("upload_route") or "")
        if route:
            try:
                self.media_client.post_bytes(route, jpeg, content_type="image/jpeg")
            except Exception as exc:
                return {"status": "FAILED", "error": str(exc)}
        return {"status": "SUCCEEDED", "bytes": len(jpeg)}

    def _cmd_inspect_shelf(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        with_overlay = bool(payload.get("with_overlay", True))
        jpeg = self._fetch_snapshot_bytes()
        if not jpeg:
            return {"status": "error", "error": "Camera snapshot unavailable."}
        try:
            import io
            from PIL import Image
            from perception import analyze_shelf_frame
            frame = Image.open(io.BytesIO(jpeg)).convert("RGB")
            analysis = analyze_shelf_frame(frame)
            return {"status": "ok", "with_overlay": with_overlay, "analysis": analysis}
        except Exception as exc:
            return {"status": "error", "error": str(exc)}

    def _cmd_get_sim_speed(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        if not self.use_sim_time:
            return {"status": "error", "error": "Simulation speed is available only for the SIM runtime."}
        return {"status": "ok", "multiplier": self._simulation_speed}

    def _cmd_set_sim_speed(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        if not self.use_sim_time:
            return {"status": "error", "error": "Simulation speed is available only for the SIM runtime."}
        self._simulation_speed = max(0.25, min(4.0, float(payload.get("multiplier", 1.0))))
        return {"status": "accepted", "multiplier": self._simulation_speed}

    def _cmd_preflight_workflow(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        return {
            "status": "ok",
            "ready": True,
            "mode": self.mode_machine.mode.value,
            "localizationState": self.localization.state,
        }

    def _cmd_start_workflow(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        self._active_workflow_is_auto_charge = False
        self.mode_machine.transition(RobotMode.EXECUTING_JOB, reason="start_workflow", force=True)
        return self.workflow_runner.start_workflow(payload)

    def _cmd_start_auto_charge(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        self._active_workflow_is_auto_charge = True
        self.workflow_runner.request_preempt()
        self.mode_machine.transition(RobotMode.CHARGING, reason="start_auto_charge", force=True)
        return self.workflow_runner.start_workflow(payload)


def main() -> None:
    app = RobotApplication()
    try:
        app.start()
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        app.stop()


if __name__ == "__main__":
    main()
