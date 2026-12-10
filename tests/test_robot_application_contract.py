from __future__ import annotations

import time
import unittest
from unittest.mock import MagicMock

from main import RobotApplication
from state.robot_mode import RobotMode


class RobotApplicationContractTests(unittest.TestCase):
    def _make_app(self, *, sim: bool = False):
        mqtt = MagicMock()
        ros_node = MagicMock()
        ros_node.pose = {"x": 1.0, "y": 2.0, "theta": 0.5}
        ros_node.twist = {"linearX": 0.0, "linearY": 0.0, "angularZ": 0.0}
        ros_node.planned_path = []
        ros_node.get_battery_for_telemetry.return_value = 88.0
        settings = {"runtime": {"id": "sim" if sim else "real"}}
        app = RobotApplication(settings, mqtt_transport=mqtt, ros_node=ros_node)
        return app, mqtt, ros_node

    def test_mode_and_navigation_command_contract(self):
        app, _, ros_node = self._make_app()
        self.assertEqual(app.mode_machine.mode, RobotMode.IDLE)

        res = app.handle_command({
            "command": "start_navigation_mode",
            "map_id": "map-1",
            "zones": [{"zone_type": "KEEP_OUT", "min_x": 0.0, "min_y": 0.0, "max_x": 1.0, "max_y": 1.0}],
        })
        self.assertEqual(res["status"], "accepted")
        self.assertEqual(app.mode_machine.mode, RobotMode.READY)

        blocked = app.handle_command({"command": "start_navigation", "target": {"x": 0.5, "y": 0.5, "theta": 0.0}})
        self.assertEqual(blocked["status"], "error")

        ok = app.handle_command({"command": "start_navigation", "goal_id": "g-1", "target": {"x": 2.0, "y": 2.0, "theta": 0.0}})
        self.assertEqual(ok["status"], "accepted")
        self.assertEqual(app.mode_machine.mode, RobotMode.NAVIGATING)

        app.handle_command({"command": "manual_velocity", "vx": 0.2, "vy": 0.1, "wz": 0.0})
        ros_node.publish_manual_velocity.assert_called_once_with(0.2, 0.1, 0.0)
        self.assertEqual(app.mode_machine.mode, RobotMode.MANUAL)

    def test_amcl_localization_and_telemetry_schema(self):
        app, _, _ = self._make_app()
        app.handle_command({"command": "set_initial_pose", "pose": {"x": 1.0, "y": 2.0, "theta": 0.0}})
        self.assertEqual(app.localization.state, "LOCALIZING")

        for _ in range(5):
            app._on_amcl_sample({"x": 1.0, "y": 2.0, "yaw": 0.0, "cov_x": 0.01, "cov_y": 0.01, "cov_yaw": 0.01})
        self.assertEqual(app.localization.state, "LOCALIZED")
        self.assertEqual(app.mode_machine.mode, RobotMode.READY)

        telemetry = app._build_telemetry_payload(time.monotonic())
        for key in (
            "pose",
            "twist",
            "batteryUpdated",
            "battery",
            "localizationState",
            "navigationState",
            "activeGoalId",
            "plannedPath",
            "mappingActive",
            "navigationActive",
            "navigationReady",
            "navigationModeState",
            "activeMapId",
        ):
            self.assertIn(key, telemetry)

    def test_workflow_execution_and_auto_charge_preempt(self):
        app, _, _ = self._make_app()
        ack = app.handle_command({
            "command": "start_workflow",
            "execution_id": "wf-1",
            "steps": [
                {"id": "W1", "type": "WAIT", "params": {"event_type": "USER_TOUCH", "timeout_sec": 2.0}},
                {"id": "E1", "type": "END", "result_status": "SUCCEEDED"},
            ],
        })
        self.assertEqual(ack["status"], "accepted")
        charge = app.handle_command({
            "command": "start_auto_charge",
            "execution_id": "wf-charge",
            "steps": [{"id": "C1", "type": "END", "result_status": "SUCCEEDED"}],
        })
        self.assertEqual(app.mode_machine.mode, RobotMode.CHARGING)
        self.assertIn(charge["status"], {"accepted", "rejected"})

    def test_sim_speed_only_allowed_in_sim(self):
        real_app, _, _ = self._make_app(sim=False)
        self.assertEqual(real_app.handle_command({"command": "get_simulation_speed"})["status"], "error")

        sim_app, _, _ = self._make_app(sim=True)
        self.assertEqual(sim_app.handle_command({"command": "set_simulation_speed", "multiplier": 2.0})["multiplier"], 2.0)

    def test_save_map_and_navigation_goal_call_ros_node(self):
        app, _, ros_node = self._make_app()
        ros_node.save_map.return_value = True
        save_res = app.handle_command({"command": "save_map", "file_stem": "lib_floor1"})
        self.assertEqual(save_res["status"], "accepted")
        ros_node.save_map.assert_called_once()

        nav_res = app.handle_command({"command": "start_navigation", "goal_id": "g2", "target": {"x": 1.5, "y": 2.5, "theta": 0.2}})
        self.assertEqual(nav_res["status"], "accepted")
        ros_node.send_navigation_goal.assert_called_once()

    def test_process_data_and_evaluate_and_patrol_adapter(self):
        app, mqtt, ros_node = self._make_app()
        mqtt.request_operation.return_value = {"items": ["book1"]}
        proc_res = app._handle_process_data_step(
            {"params": {"operation": "books.search", "payload": {"q": "ai"}}},
            MagicMock(),
            None,
            None,
        )
        self.assertEqual(proc_res["status"], "SUCCEEDED")
        mqtt.request_operation.assert_called_once_with("books.search", {"q": "ai"}, timeout=10.0)

        bb = MagicMock()
        bb.get.return_value = "ok"
        eval_res = app._handle_evaluate_step(
            {"params": {"variable": "scan_status", "operator": "equals", "expected": "ok"}},
            bb,
            None,
            None,
        )
        self.assertEqual(eval_res["status"], "TRUE")

        ros_node.get_patrol_obstacle_state.return_value = {"blocked": False, "blocked_directions": [], "pose": {"x": 1.0}}
        self.assertTrue(app.patrol_skill._obstacle_monitor.wait_for_clear(timeout_sec=0.3))


if __name__ == "__main__":
    unittest.main()
