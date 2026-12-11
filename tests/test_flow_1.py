import sys
import time
import unittest
from unittest.mock import patch
from pathlib import Path


ROBOT_APP = Path(__file__).resolve().parents[1] / "robot_app"
if str(ROBOT_APP) not in sys.path:
    sys.path.insert(0, str(ROBOT_APP))

from core.workflow_engine import WorkflowEngine


class FlowOneEngineTests(unittest.TestCase):
    def setUp(self):
        self.engine = WorkflowEngine(
            {"hardware": {"motion_safety": {"method": "disabled"}}},
        )

    def test_output_mapping_and_evaluate_transition(self):
        steps = [
            {
                "id": "S10",
                "name": "S10",
                "type": "PROCESS_DATA",
                "action": "IDENTITY",
                "payload": {"books": [{"bookId": "B1"}]},
                "output_mapping": {"data.books": "search_results"},
                "transitions": {"on_success": "S20"},
            },
            {
                "id": "S20",
                "name": "S20",
                "type": "EVALUATE",
                "left": "${choice}",
                "operator": "EQUAL",
                "right": "RATE",
                "transitions": {"on_true": "S40", "on_false": "S30"},
            },
            {"id": "S30", "name": "S30", "type": "DISPLAY", "ui_screen": "MAP_LOCATION"},
            {"id": "S40", "name": "S40", "type": "DISPLAY", "ui_screen": "RATING"},
        ]
        self.engine.context.set("choice", "RATE")

        result = self.engine.run_steps(steps)

        self.assertEqual("ok", result["status"])
        self.assertEqual([{"bookId": "B1"}], self.engine.context.get("search_results"))
        self.assertEqual(["S10", "S20", "S40"], [item["step"] for item in result["results"]])

    def test_wait_consumes_touch_event_and_writes_result_variable(self):
        self.engine.context.push_event("BOOK_SELECTED", {"selected_book_id": "book-123"})
        result = self.engine.execute_step({
            "name": "S30",
            "type": "WAIT",
            "wait_for": "USER_TOUCH",
            "event_type": "BOOK_SELECTED",
            "result_variable": "selected_book_id",
            "timeout_sec": 0.1,
            "stop_motion": False,
        })

        self.assertEqual("event", result["result"]["status"])
        self.assertEqual("book-123", self.engine.context.get("selected_book_id"))

    def test_start_workflow_is_asynchronous_and_queryable(self):
        response = self.engine.handle_request({
            "command": "start_workflow",
            "job_id": "flow-1",
            "initial_context": {"query": "robotics"},
            "steps": [
                {
                    "id": "S190",
                    "name": "S190",
                    "type": "DISPLAY",
                    "ui_screen": "HOME",
                    "transitions": {"on_success": "S200", "on_error": "S210"},
                },
                {"id": "S200", "name": "S200", "type": "END", "result_status": "SUCCEEDED"},
                {"id": "S210", "name": "S210", "type": "END", "result_status": "FAILED"},
            ],
        })
        self.assertEqual("accepted", response["status"])

        deadline = time.monotonic() + 1
        execution = None
        while time.monotonic() < deadline:
            execution = self.engine.handle_request({"command": "get_execution", "job_id": "flow-1"})
            if execution["execution"]["status"] == "completed":
                break
            time.sleep(0.01)

        self.assertIsNotNone(execution)
        self.assertEqual("completed", execution["execution"]["status"])
        self.assertEqual(
            "SUCCEEDED",
            execution["execution"]["result"]["results"][-1]["result"]["workflow_status"],
        )

    def test_book_selected_event_is_routed_to_execution_and_assigned_book(self):
        response = self.engine.handle_request({
            "command": "start_workflow",
            "job_id": "book-flow-1",
            "initial_context": {"book_id": "book-123"},
            "steps": [{
                "id": "S30",
                "name": "S30",
                "type": "WAIT",
                "wait_for": "USER_TOUCH",
                "event_type": "BOOK_SELECTED",
                "result_variable": "selected_book_id",
                "timeout_sec": 3,
            }],
        })
        self.assertEqual("accepted", response["status"])

        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            execution = self.engine.handle_request({"command": "get_execution", "job_id": "book-flow-1"})
            if execution["execution"].get("expectedEventType") == "BOOK_SELECTED":
                break
            time.sleep(0.01)

        wrong_execution = self.engine.handle_request({
            "command": "submit_event",
            "job_id": "another-flow",
            "event_type": "BOOK_SELECTED",
            "data": {"selected_book_id": "book-123"},
        })
        self.assertEqual("error", wrong_execution["status"])

        wrong_book = self.engine.handle_request({
            "command": "submit_event",
            "job_id": "book-flow-1",
            "event_type": "BOOK_SELECTED",
            "data": {"selected_book_id": "book-456"},
        })
        self.assertEqual("INVALID_EVENT_DATA", wrong_book["code"])

        selected = self.engine.handle_request({
            "command": "submit_event",
            "job_id": "book-flow-1",
            "event_type": "BOOK_SELECTED",
            "data": {"selected_book_id": "book-123"},
        })
        self.assertEqual("accepted", selected["status"])

    def test_end_step_is_supported(self):
        response = self.engine.handle_request({
            "command": "run_step",
            "step": {"type": "END", "name": "END", "result_status": "SUCCEEDED", "output": {"task": "${job_id}"}},
        })
        self.assertEqual("SUCCEEDED", response["result"]["workflow_status"])

    def test_error_transition_reaches_explicit_failed_end(self):
        result = self.engine.run_steps([
            {
                "id": "S10",
                "name": "S10",
                "type": "PROCESS_DATA",
                "action": "UNKNOWN",
                "transitions": {"on_error": "S210"},
            },
            {"id": "S200", "name": "S200", "type": "END", "result_status": "SUCCEEDED"},
            {"id": "S210", "name": "S210", "type": "END", "result_status": "FAILED"},
        ])

        self.assertEqual("error", result["status"])
        self.assertEqual(["S10", "S210"], [item["step"] for item in result["results"]])
        self.assertEqual("FAILED", result["results"][-1]["result"]["workflow_status"])

    def test_guidance_wire_document_sequence_only_steps(self):
        self.engine.context.set("execution_mode", "sim")
        steps = [
            {
                "sequence": "1",
                "type": "MOVE",
                "params": {"target": {"x": 1.5, "y": 2.0, "theta": 0}},
                "output_mapping": {"move_status": "move_status", "final_pose": "current_pose"},
                "transitions": {"on_success": "2", "on_error": "4"},
                "policy": {},
            },
            {
                "sequence": "2",
                "type": "NOTIFY",
                "params": {"channel": "SPEAKER_TTS", "content": "Đã đến vị trí sách cần tìm."},
                "output_mapping": {},
                "transitions": {"on_success": "3", "on_error": "4"},
                "policy": {},
            },
            {
                "sequence": "3",
                "type": "END",
                "params": {"result_status": "SUCCEEDED", "message": "Đã dẫn đến vị trí sách."},
                "output_mapping": {},
                "transitions": {},
                "policy": {},
            },
            {
                "sequence": "4",
                "type": "END",
                "params": {"result_status": "FAILED", "message": "Không hoàn thành dẫn đường đến sách."},
                "output_mapping": {},
                "transitions": {},
                "policy": {},
            },
        ]
        with patch(
            "steps.move.NavigationController.navigate",
            return_value={
                "move_status": "COMPLETED",
                "final_pose": {"x": 1.5, "y": 2.0, "theta": 0.0},
                "nav2_result_code": "SUCCEEDED",
                "duration_ms": 1,
            },
        ):
            result = self.engine.run_steps(steps)
        self.assertEqual("ok", result["status"])
        self.assertEqual(["1", "2", "3"], [item["step_id"] for item in result["results"]])
        self.assertEqual("SUCCEEDED", result["results"][-1]["result"]["workflow_status"])
        self.assertEqual("COMPLETED", self.engine.context.get("move_status"))
        self.assertEqual({"x": 1.5, "y": 2.0, "theta": 0.0}, self.engine.context.get("current_pose"))

        # Error branch should transition from sequence "1" to sequence "4".
        failing_steps = [dict(step) for step in steps]
        failing_steps[0] = {**steps[0], "params": {"target": {"x": "invalid"}}}
        failed = self.engine.run_steps(failing_steps)
        self.assertEqual("error", failed["status"])
        self.assertEqual(["1", "4"], [item["step_id"] for item in failed["results"]])
        self.assertEqual("FAILED", failed["results"][-1]["result"]["workflow_status"])


if __name__ == "__main__":
    unittest.main()
