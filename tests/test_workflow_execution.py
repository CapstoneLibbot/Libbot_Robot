import time
import json

from core.context import RobotContext
from core.workflow_engine import WorkflowEngine


def test_idle_wait_exposes_failed_result_without_claiming_success():
    engine = WorkflowEngine({"runtime": {"id": "real"}})
    engine.executions["job-1"] = {"status": "running", "execution_mode": "real"}
    result = {"status": "error", "error": "step failed"}

    assert engine._prepare_for_next_task_wait("job-1", result) is not None
    assert engine.executions["job-1"]["status"] == "failed"
    assert engine.executions["job-1"]["result"] == result
from hardware.barcode_scanner import BarcodeScanner
from steps.end import EndStep
from steps.scan import ScanStep
from steps.process_data import ProcessDataStep


def test_end_step_respects_failed_status():
    result = EndStep({"type": "END", "status": "FAILED"}).execute(RobotContext())

    assert result["workflow_status"] == "FAILED"
    assert result["status"] == "failed"


def test_job_id_protocol_accepts_sequence_steps_and_reports_job(monkeypatch):
    monkeypatch.delenv("LIBOT_BACKEND_URL", raising=False)
    engine = WorkflowEngine({"runtime": {"id": "sim"}})
    reported = []
    engine._report_completion = lambda job_id, result: reported.append((job_id, result)) or True
    response = engine.handle_request({
        "command": "start_workflow", "job_id": "job-new", "initial_context": {"execution_mode": "sim"},
        "steps": [
            {"sequence": "1", "type": "WAIT", "params": {"wait_for": "DURATION", "seconds": 0},
             "output_mapping": {}, "transitions": {"on_success": "2", "on_error": "4"}, "policy": {}},
            {"sequence": "2", "type": "END", "params": {"result_status": "SUCCEEDED"},
             "output_mapping": {}, "transitions": {}, "policy": {}},
            {"sequence": "4", "type": "END", "params": {"result_status": "FAILED"},
             "output_mapping": {}, "transitions": {}, "policy": {}},
        ],
    })
    assert response == {"status": "accepted", "job_id": "job-new"}
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline and not reported:
        time.sleep(0.01)
    assert reported and reported[0][0] == "job-new"
    assert reported[0][1]["status"] == "ok"
    assert engine.handle_request({"command": "get_execution", "job_id": "job-new"})["job_id"] == "job-new"


def test_guidance_rejects_legacy_id_steps():
    engine = WorkflowEngine({"runtime": {"id": "sim"}})
    legacy = [{"id": "S1", "type": "END", "params": {}, "output_mapping": {}, "transitions": {}, "policy": {}}]
    current_request = engine.handle_request({"command": "start_workflow", "job_id": "job", "initial_context": {"workflow_type": "SEARCH_AND_GUIDE_TO_BOOK"}, "steps": legacy})
    old_request = engine.handle_request({"command": "start_workflow", "execution_id": "run", "task_id": "job",
        "initial_context": {"workflow_type": "SEARCH_AND_GUIDE_TO_BOOK"}, "steps": legacy})
    assert current_request["status"] == "error"
    assert old_request["status"] == "error"
    assert "sequence" in current_request["message"]


def test_job_id_protocol_routes_step_failure_to_four(monkeypatch):
    monkeypatch.delenv("LIBOT_BACKEND_URL", raising=False)
    engine = WorkflowEngine({"runtime": {"id": "sim"}})
    visited = []
    reported = []

    def execute(step):
        visited.append(step["id"])
        failed = step["id"] in {"1", "4"}
        return {"step_id": step["id"], "step": step["name"], "step_type": step["type"],
                "status": "FAILED" if failed else "SUCCEEDED",
                "result": {"status": "failed" if failed else "ok", "workflow_status": "FAILED" if failed else "SUCCEEDED"}}

    engine.execute_step = execute
    engine._report_completion = lambda job_id, result: reported.append((job_id, result)) or True
    def step(sequence, step_type, transitions):
        return {"sequence": sequence, "type": step_type, "params": {}, "output_mapping": {},
                "transitions": transitions, "policy": {}}
    response = engine.handle_request({"command": "start_workflow", "job_id": "failed-job",
        "initial_context": {"execution_mode": "sim"}, "steps": [
            step("1", "MOVE", {"on_success": "2", "on_error": "4"}),
            step("2", "NOTIFY", {"on_success": "3", "on_error": "4"}),
            step("3", "END", {}), step("4", "END", {})]})
    assert response["status"] == "accepted"
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline and not reported:
        time.sleep(0.01)
    assert visited == ["1", "4"]
    assert reported[0][1]["status"] == "error"


def test_job_id_protocol_callbacks_do_not_send_execution_id(monkeypatch):
    monkeypatch.delenv("LIBOT_BACKEND_URL", raising=False)
    engine = WorkflowEngine({"runtime": {"id": "sim"}})
    engine.context.set("backend_base_url", "http://backend")
    engine.executions["job-id"] = {"job_id": "job-id", "execution_mode": "sim"}
    sent = []

    class Response:
        def __enter__(self): return self
        def __exit__(self, *_args): return None

    def urlopen(request, **_kwargs):
        sent.append((request.full_url, json.loads(request.data)))
        return Response()

    monkeypatch.setattr("core.workflow_engine.request.urlopen", urlopen)
    engine._publish_execution("job-id", "STEP_COMPLETED")
    assert engine._report_completion("job-id", {"status": "ok"})
    assert len(sent) == 2
    assert all("/api/jobs/job-id/" in url and "executionId" not in body for url, body in sent)


def test_sim_scan_uses_fixture_queue_and_never_opens_physical_scanner(monkeypatch):
    context = RobotContext()
    context.set("execution_mode", "sim")
    context.set("scan_queue", ["BOOK-123"])
    monkeypatch.setattr(BarcodeScanner, "scan", lambda *_args, **_kwargs: (_ for _ in ()).throw(AssertionError("physical camera used in sim")))

    step = ScanStep({"type": "SCAN", "device": "imx500-tcp://127.0.0.1:9011", "timeout_sec": 0.01})

    assert step.execute(context)["value"] == "BOOK-123"
    assert step.execute(context)["status"] == "timeout"


def test_real_scan_does_not_consume_simulated_fixture(monkeypatch):
    context = RobotContext()
    context.set("execution_mode", "real")
    context.set("scan_queue", ["BOOK-123"])
    monkeypatch.setattr(BarcodeScanner, "scan", lambda *_args, **_kwargs: {"status": "timeout", "value": None})

    result = ScanStep({"type": "SCAN", "timeout_sec": 0.01}).execute(context)

    assert result["status"] == "timeout"
    assert context.get("scan_queue") == ["BOOK-123"]


def test_scan_step_accepts_selected_book_barcode():
    context = RobotContext()
    context.set("book_detail", {"selectedBookItem": {"barcode": "B00001"}})

    result = ScanStep({
        "type": "SCAN",
        "mock_value": "B00001",
        "expected_value": "${book_detail.selectedBookItem.barcode}",
    }).execute(context)

    assert result["status"] == "scanned"
    assert context.get("scanned_code") == "B00001"


def test_scan_step_rejects_barcode_from_another_book():
    context = RobotContext()
    context.set("book_detail", {"selectedBookItem": {"barcode": "B00001"}})

    result = ScanStep({
        "type": "SCAN",
        "mock_value": "B00002",
        "expected_value": "${book_detail.selectedBookItem.barcode}",
    }).execute(context)

    assert result["status"] == "error"
    assert "does not match" in result["message"]
    assert context.get("scanned_code") is None


def test_scan_step_keeps_timeout_as_failure_for_selected_book():
    context = RobotContext()
    context.set("book_detail", {"selectedBookItem": {"barcode": "B00001"}})

    result = ScanStep({
        "type": "SCAN",
        "device": "camera",
        "timeout_sec": 0.01,
        "expected_value": "${book_detail.selectedBookItem.barcode}",
    }).execute(context)

    assert result["status"] == "timeout"
    assert context.get("scanned_code") is None


def test_sim_search_uses_the_separate_fixture_endpoint(monkeypatch):
    requested_urls = []

    class Response:
        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def read(self):
            return b'{"books": []}'

    def fake_urlopen(url, **_kwargs):
        requested_urls.append(getattr(url, "full_url", url))
        return Response()

    monkeypatch.setattr("steps.process_data.request.urlopen", fake_urlopen)
    step = ProcessDataStep({
        "type": "PROCESS_DATA",
        "action": "SEARCH_BOOK",
        "payload": {"query": "technology"},
        "backend_base_url": "http://backend.local",
    })

    context = RobotContext()
    context.set("execution_mode", "sim")
    result = step.execute(context)

    assert result["status"] == "processed"
    assert "/api/workflow-data/simulation/books/search?" in requested_urls[0]


def test_workflow_validation_rejects_unknown_transition_targets():
    engine = WorkflowEngine({"runtime": {"id": "sim"}})

    error = engine._validate_steps([
        {"id": "scan", "type": "SCAN", "transitions": {"on_success": "missing"}},
        {"id": "end", "type": "END"},
    ])

    assert error and "unknown step" in error


def test_execution_publishes_waiting_step_type_and_completes(monkeypatch):
    monkeypatch.delenv("LIBOT_BACKEND_URL", raising=False)
    engine = WorkflowEngine({"runtime": {"id": "sim"}})
    published = []
    engine._publish_execution = lambda execution_id, status, result=None, error=None: published.append({
        "executionId": execution_id,
        "status": status,
        "result": result,
        "error": error,
        "stepType": engine.executions.get(execution_id, {}).get("current_step_type"),
        "stepId": engine.executions.get(execution_id, {}).get("current_step"),
    })

    response = engine.handle_request({
        "command": "start_workflow",
        "job_id": "test-execution",
        "execution_mode": "sim",
        "initial_context": {"execution_mode": "sim"},
        "steps": [
            {
                "id": "human-check",
                "name": "Human confirmation",
                "type": "WAIT",
                "wait_for": "USER_TOUCH",
                "event_type": "CONFIRM",
                "allowed_values": ["CONTINUE"],
                "result_variable": "answer",
                "timeout_sec": 2,
                "stop_motion": False,
            },
            {"id": "done", "type": "END", "status": "SUCCEEDED"},
        ],
    })
    assert response["status"] == "accepted"

    deadline = time.monotonic() + 1
    while time.monotonic() < deadline:
        state = engine.executions.get("test-execution", {})
        if state.get("expected_event_type") == "CONFIRM":
            break
        time.sleep(0.01)
    assert engine.executions["test-execution"]["current_step_type"] == "WAIT"

    event_response = engine.handle_request({
        "command": "submit_event",
        "job_id": "test-execution",
        "event_type": "CONFIRM",
        "data": {"value": "CONTINUE"},
    })
    assert event_response["status"] == "accepted"

    deadline = time.monotonic() + 1
    while time.monotonic() < deadline and engine.executions["test-execution"].get("status") not in {"completed", "failed"}:
        time.sleep(0.01)

    assert engine.executions["test-execution"]["status"] == "completed"
    assert any(item["status"] == "WAITING" and item["stepType"] == "WAIT" for item in published)
    assert any(item["status"] == "RUNNING" and item["stepType"] == "END" for item in published)


def test_cancel_interrupts_wait_and_reports_cancelled(monkeypatch):
    monkeypatch.delenv("LIBOT_BACKEND_URL", raising=False)
    engine = WorkflowEngine({"runtime": {"id": "sim"}})
    engine._publish_execution = lambda *_args, **_kwargs: None
    response = engine.handle_request({
        "command": "start_workflow",
        "job_id": "cancel-execution",
        "execution_mode": "sim",
        "initial_context": {"execution_mode": "sim"},
        "steps": [{
            "id": "wait",
            "type": "WAIT",
            "wait_for": "USER_TOUCH",
            "event_type": "CONFIRM",
            "timeout_sec": 30,
            "stop_motion": False,
        }],
    })
    assert response["status"] == "accepted"

    deadline = time.monotonic() + 1
    while time.monotonic() < deadline and engine.executions["cancel-execution"].get("expected_event_type") != "CONFIRM":
        time.sleep(0.01)
    cancel_response = engine.handle_request({"command": "cancel_workflow", "job_id": "cancel-execution"})
    assert cancel_response["status"] == "accepted"

    deadline = time.monotonic() + 1
    while time.monotonic() < deadline and engine.executions["cancel-execution"].get("status") not in {"cancelled", "failed", "completed"}:
        time.sleep(0.01)

    assert engine.executions["cancel-execution"]["status"] == "cancelled"
