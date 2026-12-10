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

    def test_flexible_patrol_workflow_contract_end_to_end(self):
        app, mqtt, ros_node = self._make_app()
        ros_node.get_patrol_obstacle_state.return_value = {"blocked": False, "blocked_directions": [], "pose": {"x": 1.0, "y": 2.0}}
        app.navigator.navigate = MagicMock(return_value={"move_status": "COMPLETED"})

        def fake_rpc(operation, payload, timeout=10.0):
            if operation != "patrol.action":
                return {}
            action = payload.get("action")
            if action == "PATROL_SCOPE":
                return {"action_status": "SUCCEEDED", "data": {"map_id": "m1", "target_endpoints": ["ep1"]}}
            if action == "BUILD_PATROL_COVERAGE_PLAN":
                return {
                    "action_status": "SUCCEEDED",
                    "data": {
                        "current_path": {
                            "path_id": "p1",
                            "from_endpoint": {"endpoint_id": "ep0", "name": "Start"},
                            "target": {"endpoint_id": "ep1", "name": "Zone A", "x": 2.0, "y": 3.0, "theta": 0.0},
                        },
                        "remaining_paths": [{"path_id": "p1"}],
                        "remaining_paths_count": 1,
                        "total_paths": 1,
                    },
                }
            if action == "UPDATE_PATH_COVERAGE":
                return {"action_status": "SUCCEEDED", "data": {"remaining_paths": [], "remaining_paths_count": 0, "coverage": {"done": 1}}}
            return {"action_status": "SUCCEEDED", "data": {"ok": True}}

        mqtt.request_operation.side_effect = fake_rpc

        ack = app.handle_command({
            "command": "start_workflow",
            "execution_id": "exec-patrol-1",
            "job_id": "job-1",
            "initial_context": {"job_id": "job-1", "runtime_id": "real", "execution_id": "exec-patrol-1", "map_id": "m1", "target_endpoints": ["ep1"]},
            "steps": [
                {
                    "id": "P10", "type": "PROCESS_DATA", "name": "PATROL_SCOPE",
                    "params": {"operation": "patrol.action", "action": "PATROL_SCOPE", "payload": {"map_id": "${map_id}"}},
                    "output_mapping": {"data.map_id": "map_id", "data.target_endpoints": "target_endpoints"},
                    "transitions": {"on_success": "P20"},
                },
                {
                    "id": "P20", "type": "PROCESS_DATA", "name": "BUILD_PLAN",
                    "params": {"action": "BUILD_PATROL_COVERAGE_PLAN", "payload": {"map_id": "${map_id}"}},
                    "output_mapping": {"data.current_path": "current_path", "data.remaining_paths_count": "remaining_paths_count"},
                    "transitions": {"on_success": "P30"},
                },
                {
                    "id": "P30", "type": "MOVE", "name": "MOVE_PATROL",
                    "params": {"target": "${current_path.target}", "path_id": "${current_path.path_id}", "speed_mode": "PATROL", "obstacle_policy": "DETECT_AND_WAIT", "continue_on_failure": True},
                    "output_mapping": {"observations": "observations", "move_status": "move_status", "final_pose": "current_pose"},
                    "transitions": {"on_success": "P50"},
                },
                {
                    "id": "P50", "type": "PROCESS_DATA", "name": "UPDATE_COVERAGE",
                    "params": {"operation": "patrol.action", "action": "UPDATE_PATH_COVERAGE", "payload": {"path_id": "${current_path.path_id}", "move_status": "${move_status}"}},
                    "output_mapping": {"data.remaining_paths_count": "remaining_paths_count"},
                    "transitions": {"on_success": "P60"},
                },
                {
                    "id": "P60", "type": "EVALUATE", "name": "CHECK_REMAINING",
                    "params": {"left": "${remaining_paths_count}", "operator": "GREATER_THAN", "right": 0},
                    "transitions": {"on_true": "P20", "on_false": "P90"},
                },
                {"id": "P90", "type": "END", "name": "DONE", "result_status": "SUCCEEDED"},
            ],
        })
        self.assertEqual(ack["status"], "accepted")

        deadline = time.monotonic() + 2.0
        snap = None
        while time.monotonic() < deadline:
            snap = app.workflow_runner.get_execution("exec-patrol-1")
            if snap["execution"]["status"] == "completed":
                break
            time.sleep(0.01)

        self.assertIsNotNone(snap)
        self.assertEqual(snap["execution"]["finalStatus"], "COMPLETED")
        app.navigator.navigate.assert_called_once()
        called_actions = [c.args[1]["action"] for c in mqtt.request_operation.call_args_list if c.args[0] == "patrol.action"]
        self.assertEqual(called_actions, ["PATROL_SCOPE", "BUILD_PATROL_COVERAGE_PLAN", "UPDATE_PATH_COVERAGE"])


if __name__ == "__main__":
    unittest.main()
