from __future__ import annotations

from pathlib import Path
import tempfile
import unittest
from unittest.mock import MagicMock

from ros.camera_stream import CameraStreamService
from ros.localization_service import LocalizationService
from ros.map_publisher import MapPublisher
from ros.nav2_client import Nav2Client
from ros.process_manager import ProcessManager
from ros.telemetry_publisher import TelemetryPublisher
from ros.zone_mask_builder import ZoneMaskBuilder
from state.blackboard import Blackboard
from state.robot_mode import RobotMode, RobotModeMachine
from transport.command_router import CommandRouter
from transport.media_client import BackendMediaClient


class StateTests(unittest.TestCase):
    def test_robot_mode_machine_transitions(self):
        sm = RobotModeMachine()
        self.assertEqual(sm.mode, RobotMode.IDLE)
        sm.transition(RobotMode.READY, reason="amcl_localized")
        self.assertEqual(sm.mode, RobotMode.READY)
        sm.transition(RobotMode.EXECUTING_JOB, reason="start_workflow")
        self.assertEqual(sm.previous_mode, RobotMode.READY)
        with self.assertRaises(ValueError):
            sm.transition(RobotMode.NAVIGATING)
        sm.transition(RobotMode.CHARGING, reason="low_battery")
        self.assertEqual(sm.mode, RobotMode.CHARGING)

    def test_blackboard_separates_public_and_internal_state(self):
        bb = Blackboard()
        bb.set("book_id", "B-101")
        bb.set("_inventory_shelf_scan", True)
        self.assertEqual(bb.public_vars, {"book_id": "B-101"})
        self.assertEqual(bb.internal_state, {"_inventory_shelf_scan": True})
        self.assertEqual(bb.get("_inventory_shelf_scan"), True)
        self.assertEqual(bb.get("book_id"), "B-101")


class ZoneMaskBuilderTests(unittest.TestCase):
    def test_normalize_and_write_keepout_and_speed_masks(self):
        with tempfile.TemporaryDirectory() as tmp:
            maps_dir = Path(tmp)
            pgm = maps_dir / "lib.pgm"
            pgm.write_text("P2\n10 10\n255\n" + ("255 " * 100), encoding="ascii")
            yaml_path = maps_dir / "lib.yaml"
            yaml_path.write_text(
                "image: lib.pgm\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\n",
                encoding="utf-8",
            )
            builder = ZoneMaskBuilder(maps_dir)
            zones = builder.normalize_zones([
                {"zone_type": "KEEP_OUT", "min_x": 0.1, "min_y": 0.1, "max_x": 0.3, "max_y": 0.3},
                {"zone_type": "SPEED_LIMIT", "min_x": 0.5, "min_y": 0.5, "max_x": 0.8, "max_y": 0.8, "max_speed": 0.2},
            ])
            self.assertEqual(builder.counts_by_type(zones), {"KEEP_OUT": 1, "SPEED_LIMIT": 1})
            self.assertEqual(builder.blocking_action(zones, "GOAL", {"x": 0.2, "y": 0.2}), "KEEP_OUT")
            self.assertIsNone(builder.blocking_action(zones, "GOAL", {"x": 0.9, "y": 0.9}))

            paths, multiplier, counts = builder.write_masks(yaml_path, zones)
            self.assertGreater(multiplier, 0.0)
            self.assertTrue(paths["keepout"].is_file())
            self.assertTrue(paths["speed"].is_file())
            self.assertGreater(counts["keepout"], 0)
            self.assertGreater(counts["speed"], 0)


class RosAndTransportTests(unittest.TestCase):
    def test_localization_stability_and_recovery(self):
        loc = LocalizationService()
        for idx in range(5):
            loc.record_amcl_sample(
                x=1.0 + idx * 0.005,
                y=2.0,
                yaw=0.1,
                cov_x=0.01,
                cov_y=0.01,
                cov_yaw=0.01,
            )
        self.assertTrue(loc.is_window_stable())
        self.assertTrue(loc.needs_global_recovery(cov_x=0.5, cov_y=0.01, cov_yaw=0.01))
        self.assertFalse(loc.needs_global_recovery(cov_x=0.01, cov_y=0.01, cov_yaw=0.01))

    def test_nav2_client_goal_tracking_and_cancel(self):
        action_client = MagicMock()
        action_client.server_is_ready.return_value = True
        handle = MagicMock()
        client = Nav2Client(action_client)
        self.assertTrue(client.server_is_ready())
        gen = client.start_goal_tracking("goal-1", submission_timeout_sec=0.0)
        self.assertTrue(client.set_goal_handle(handle, gen))
        self.assertEqual(client.active_goal_id, "goal-1")
        self.assertTrue(client.cancel_active())
        handle.cancel_goal_async.assert_called_once()
        self.assertIsNone(client.active_goal_id)

    def test_command_router_dispatch_and_fallback(self):
        router = CommandRouter()
        router.register("start_mapping", lambda p: {"status": "accepted", "mode": "mapping"})
        router.set_fallback(lambda p: {"status": "fallback", "cmd": p.get("command")})
        self.assertEqual(router.dispatch({"command": "start_mapping"}), {"status": "accepted", "mode": "mapping"})
        self.assertEqual(router.dispatch({"command": "start_workflow"}), {"status": "fallback", "cmd": "start_workflow"})
        self.assertIsNone(router.dispatch("not-a-dict"))

    def test_telemetry_map_media_and_camera_wrappers(self):
        mqtt = MagicMock()
        mqtt.media_access_token.return_value = "jwt-123"
        telem = TelemetryPublisher(mqtt, lambda now: {"pose": {"x": 1.0, "y": 2.0, "theta": 0.0}})
        telem.publish_once()
        mqtt.publish_telemetry.assert_called_once()

        map_pub = MapPublisher(mqtt)
        map_pub.publish({"width": 10, "height": 10})
        mqtt.publish_map.assert_called_once()

        media = BackendMediaClient(mqtt, "http://127.0.0.1:5205")
        self.assertEqual(media.get_bearer_token(), "jwt-123")

        cam = CameraStreamService(mqtt)
        self.assertFalse(cam.is_streaming())

        pm = ProcessManager()
        self.assertFalse(pm.is_running("navigation"))


if __name__ == "__main__":
    unittest.main()
