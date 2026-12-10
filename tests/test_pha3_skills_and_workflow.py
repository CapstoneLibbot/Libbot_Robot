from __future__ import annotations

import threading
import time
import unittest
from unittest.mock import MagicMock

from hal.motion_safety import MotionSafetyHAL
from ros.localization_service import LocalizationService
from skills.auto_charge_skill import AutoChargeSkill
from skills.navigate_skill import NavigateSkill
from skills.patrol_skill import PatrolSkill
from skills.shelf_sweep_skill import ShelfSweepInventorySkill
from state.blackboard import Blackboard
from workflow.runner import WorkflowRunner
from workflow.steps.adapters import make_skill_step_adapter


class SkillsTests(unittest.TestCase):
    def test_navigate_skill_blocks_keepout_and_recovers_localization(self):
        bb = Blackboard()
        navigator = MagicMock()
        navigator.navigate.side_effect = [
            {"move_status": "FAILED", "error_code": "LOCALIZATION_LOST"},
            {"move_status": "COMPLETED"},
        ]
        loc = LocalizationService()
        loc.trigger_global_localization = MagicMock(return_value=True)
        zones = [{"zone_type": "KEEP_OUT", "min_x": 0.0, "min_y": 0.0, "max_x": 1.0, "max_y": 1.0}]

        skill = NavigateSkill(navigator, localization_service=loc, zones_provider=lambda: zones)
        blocked = skill.execute(bb, {"x": 0.5, "y": 0.5, "theta": 0.0})
        self.assertEqual(blocked.status, "FAILED")
        self.assertEqual(blocked.error_code, "ZONE_BLOCKED")

        recovered = skill.execute(bb, {"x": 2.0, "y": 2.0, "theta": 0.0})
        self.assertEqual(recovered.status, "SUCCEEDED")
        loc.trigger_global_localization.assert_called_once()

    def test_shelf_sweep_builds_15cm_segments_and_scans_all(self):
        bb = Blackboard()
        bb.set("current_shelf", {
            "shelf_id": "S-1",
            "start_endpoint": {"x": 0.0, "y": 0.0, "theta": 0.0},
            "end_endpoint": {"x": 0.0, "y": 0.30, "theta": 0.0},
        })
        navigator = MagicMock()
        navigator.navigate.return_value = {"move_status": "COMPLETED"}
        shelf_motion = MagicMock()
        shelf_motion.align_to_shelf.return_value = {"clearance_m": 0.40}
        scanner = MagicMock()
        scanner.scan.return_value = {"qr": "BOOK-1"}

        skill = ShelfSweepInventorySkill(navigator, shelf_motion, scanner)
        res = skill.execute(bb)
        self.assertEqual(res.status, "SUCCEEDED")
        self.assertEqual(res.data["segments_scanned"], 3)
        self.assertEqual(scanner.scan.call_count, 3)

    def test_patrol_skill_waits_for_temporary_obstacle_then_resumes(self):
        bb = Blackboard()
        navigator = MagicMock()
        navigator.navigate.side_effect = [
            {"move_status": "FAILED", "error_code": "BLOCKED"},
            {"move_status": "COMPLETED"},
        ]
        monitor = MagicMock()
        monitor.wait_for_clear.return_value = True

        skill = PatrolSkill(navigator, obstacle_monitor=monitor, temporary_wait_sec=0.5)
        res = skill.execute(bb, {"x": 3.0, "y": 1.0, "theta": 0.0})
        self.assertEqual(res.status, "SUCCEEDED")
        monitor.wait_for_clear.assert_called_once()
        monitor.capture_incident.assert_not_called()

    def test_auto_charge_stops_motion_and_navigates_to_dock(self):
        bb = Blackboard()
        pub = MagicMock()
        safety = MotionSafetyHAL(stop_publisher=pub)
        navigator = MagicMock()
        navigator.navigate.return_value = {"move_status": "COMPLETED"}

        skill = AutoChargeSkill(navigator, motion_safety=safety)
        res = skill.execute(bb, {"dock_target": {"x": 0.0, "y": 0.0, "theta": 0.0}})
        self.assertEqual(res.status, "SUCCEEDED")
        navigator.navigate.assert_called_once()


class WorkflowRunnerTests(unittest.TestCase):
    def test_runner_executes_transitions_and_variable_resolution(self):
        events = []
        navigator = MagicMock()
        navigator.navigate.return_value = {"move_status": "COMPLETED"}
        nav_skill = NavigateSkill(navigator)

        runner = WorkflowRunner(
            step_handlers={"MOVE": make_skill_step_adapter(nav_skill)},
            event_publisher=lambda op, p: events.append((op, p)),
        )
        ack = runner.start_workflow({
            "execution_id": "exec-1",
            "task_id": "task-1",
            "initial_context": {"dest_x": 2.5},
            "steps": [
                {
                    "id": "S1",
                    "name": "GoToShelf",
                    "type": "MOVE",
                    "params": {"x": "${dest_x}", "y": 1.0, "theta": 0.0},
                    "transitions": {"on_success": "S2"},
                },
                {"id": "S2", "name": "Done", "type": "END", "result_status": "SUCCEEDED"},
            ],
        })
        self.assertEqual(ack["status"], "accepted")

        deadline = time.monotonic() + 2.0
        snapshot = None
        while time.monotonic() < deadline:
            snapshot = runner.get_execution("exec-1")
            if snapshot["execution"]["status"] == "completed":
                break
            time.sleep(0.01)

        self.assertIsNotNone(snapshot)
        self.assertEqual(snapshot["execution"]["finalStatus"], "COMPLETED")
        navigator.navigate.assert_called_once_with({"x": 2.5, "y": 1.0, "theta": 0.0})
        self.assertTrue(any(op == "job.execution.completed" for op, _ in events))


if __name__ == "__main__":
    unittest.main()
