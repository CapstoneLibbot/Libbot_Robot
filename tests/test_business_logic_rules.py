from __future__ import annotations

import time
import unittest
from unittest.mock import MagicMock

from main import RobotApplication
from skills.patrol_skill import PatrolSkill
from skills.shelf_sweep_skill import ShelfSweepInventorySkill
from state.blackboard import Blackboard
from state.robot_mode import RobotMode


class BusinessLogicRulesTests(unittest.TestCase):
    def test_a1_inventory_reports_failed_shelf_and_continues_to_next(self):
        bb = Blackboard()
        navigator = MagicMock()
        navigator.navigate.side_effect = [
            {"move_status": "FAILED"},
            {"move_status": "COMPLETED"},
        ]
        shelf_motion = MagicMock()
        shelf_motion.align_to_shelf.return_value = {"clearance_m": 0.40}
        scanner = MagicMock()
        scanner.scan.return_value = {"qr": "BOOK-OK"}
        rpc = MagicMock()

        skill = ShelfSweepInventorySkill(navigator, shelf_motion, scanner, rpc_client=rpc)
        res = skill.execute(bb, {
            "shelves": [
                {"shelf_id": "S-FAIL", "start_endpoint": {"x": 1.0, "y": 0.0, "theta": 0.0}},
                {"shelf_id": "S-OK", "start_endpoint": {"x": 2.0, "y": 0.0, "theta": 0.0}},
            ]
        })
        self.assertEqual(res.status, "SUCCEEDED")
        self.assertEqual(len(res.data["failed_shelves"]), 1)
        self.assertEqual(len(res.data["completed_shelves"]), 1)
        rpc.request_operation.assert_called_once()
        self.assertEqual(rpc.request_operation.call_args[0][0], "inventory.report")

    def test_a2_patrol_captures_incident_skips_blocked_and_continues(self):
        bb = Blackboard()
        navigator = MagicMock()
        navigator.navigate.side_effect = [
            {"move_status": "FAILED", "error_code": "BLOCKED"},
            {"move_status": "COMPLETED"},
        ]
        monitor = MagicMock()
        monitor.wait_for_clear.return_value = False
        monitor.capture_incident.return_value = {"image_bytes": b"jpeg", "reason": "cart"}
        media = MagicMock()
        rpc = MagicMock()

        skill = PatrolSkill(navigator, obstacle_monitor=monitor, media_client=media, rpc_client=rpc, temporary_wait_sec=0.5)
        res = skill.execute(bb, {
            "waypoints": [
                {"x": 1.0, "y": 1.0, "theta": 0.0},
                {"x": 3.0, "y": 1.0, "theta": 0.0},
            ]
        })
        self.assertEqual(res.status, "SUCCEEDED")
        self.assertEqual(len(res.data["skipped"]), 1)
        self.assertEqual(len(res.data["visited"]), 1)
        media.post_json.assert_called_once()
        self.assertEqual(media.post_json.call_args[0][0], "/api/workflow-data/patrol/evidence")
        self.assertEqual(media.post_json.call_args[0][1]["category"], "OBSTACLE_BLOCKING")
        rpc.request_operation.assert_called_once()
        self.assertEqual(rpc.request_operation.call_args[0][0], "patrol.observation")

    def test_a3_post_job_returns_to_wait_point_in_both_real_and_sim(self):
        for runtime in ("real", "sim"):
            with self.subTest(runtime=runtime):
                mqtt = MagicMock()
                ros_node = MagicMock()
                ros_node.pose = {"x": 0.0, "y": 0.0, "theta": 0.0}
                ros_node.twist = {"linearX": 0.0, "linearY": 0.0, "angularZ": 0.0}
                ros_node.planned_path = []
                ros_node.get_battery_for_telemetry.return_value = 80.0
                app = RobotApplication({"runtime": {"id": runtime}}, mqtt_transport=mqtt, ros_node=ros_node)
                app.navigator.navigate = MagicMock(return_value={"move_status": "COMPLETED"})
                app.handle_command({
                    "command": "start_navigation_mode",
                    "map_id": "m1",
                    "wait_endpoint": {"x": 0.0, "y": 0.0, "theta": 0.0},
                    "zones": [],
                })
                app._publish_workflow_event("job.execution.completed", {"status": "COMPLETED"})
                app.navigator.navigate.assert_called_once_with({"x": 0.0, "y": 0.0, "theta": 0.0})

    def test_a4_low_battery_in_idle_triggers_auto_charge(self):
        mqtt = MagicMock()
        ros_node = MagicMock()
        ros_node.pose = {"x": 0.0, "y": 0.0, "theta": 0.0}
        ros_node.twist = {"linearX": 0.0, "linearY": 0.0, "angularZ": 0.0}
        ros_node.planned_path = []
        ros_node.get_battery_for_telemetry.return_value = 12.0
        app = RobotApplication({"runtime": {"id": "real"}}, mqtt_transport=mqtt, ros_node=ros_node)
        app._wait_endpoint = {"x": 0.0, "y": 0.0, "theta": 0.0}
        app.navigator.navigate = MagicMock(return_value={"move_status": "COMPLETED"})

        app._build_telemetry_payload(time.monotonic())
        self.assertEqual(app.mode_machine.mode, RobotMode.CHARGING)
        app.navigator.navigate.assert_called_once_with({"x": 0.0, "y": 0.0, "theta": 0.0})


if __name__ == "__main__":
    unittest.main()
