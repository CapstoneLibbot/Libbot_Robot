from core.context import RobotContext
from core.workflow_engine import WorkflowEngine
from steps.process_data import ProcessDataStep
from steps.scan import ScanStep


def shelf(start_id="a", end_id="a", end_y=0):
    return {"shelf_id": "s", "start_endpoint": {"endpoint_id": start_id, "x": 0, "y": 0},
            "end_endpoint": {"endpoint_id": end_id, "x": 0, "y": end_y}}


def test_select_shelves_without_exposing_index():
    context = RobotContext()
    step = ProcessDataStep({"action": "ADVANCE_INVENTORY_SCOPE", "payload": {"shelves": [shelf(), shelf("b", "b")]}})
    results = [step.execute(context)["data"] for _ in range(3)]
    assert [result["has_next"] for result in results] == [True, True, False]
    assert results[2]["selected_shelf"] is None
    assert all("current_shelf_index" not in result for result in results)


def test_legacy_selector_mapping_without_index_keeps_old_output():
    context = RobotContext()
    step = ProcessDataStep({"action": "ADVANCE_INVENTORY_SCOPE", "payload": {"shelves": [shelf()]},
                            "output_mapping": {"data.current_shelf": "current_shelf"}})
    result = step.execute(context)["data"]
    assert result["current_shelf"]["shelf_id"] == "s"
    assert result["current_shelf_index"] == 0


def test_completed_empty_shelf_and_camera_error(monkeypatch):
    context = RobotContext()
    context.set("selected_shelf", shelf())
    step = ScanStep({"settle_ms": 0})
    monkeypatch.setattr(step, "_inspect_live_frame", lambda **kwargs: {"status": "ok", "tiers": {"coverage_complete": True}, "books": []})
    assert step.execute(context)["scanned_items"] == []
    monkeypatch.setattr(step, "_inspect_live_frame", lambda **kwargs: {"status": "error"})
    assert step.execute(context)["scan_status"] == "FAILED"


def test_retry_of_same_selection_does_not_advance():
    context = RobotContext()
    context.update_metadata(step_visit_id="first")
    step = ProcessDataStep({"action": "ADVANCE_INVENTORY_SCOPE", "payload": {"shelves": [shelf(), shelf("b", "b")]}})
    first = step.execute(context)["data"]
    assert step.execute(context)["data"] == first
    context.update_metadata(step_visit_id="second")
    assert step.execute(context)["data"]["selected_shelf"] != first["selected_shelf"]


def test_distinct_nearby_endpoints_are_invalid():
    context = RobotContext()
    context.set("selected_shelf", shelf("a", "b", 0.049))
    assert ScanStep({"settle_ms": 0}).execute(context)["scan_status"] == "FAILED"


def test_inventory_scan_requires_selected_shelf():
    context = RobotContext()
    context.update_metadata(inventory_local_scope=True)
    assert ScanStep({}).execute(context)["scan_status"] == "FAILED"


def test_inventory_scan_without_parameters_uses_120_seconds(monkeypatch):
    engine = WorkflowEngine({"hardware": {"scanner": {"timeout_sec": 5}}})
    engine.context.set("selected_shelf", shelf())
    step = engine.create_step({"id": "scan", "type": "SCAN", "name": "Tên do người quản lý đặt", "params": {},
                               "output_mapping": {}, "transitions": {}, "policy": {}})
    assert step.timeout_sec == 120
    monkeypatch.setattr(step, "_inspect_live_frame", lambda **kwargs: {"status": "ok", "tiers": {"coverage_complete": True}, "books": []})
    assert step.execute(engine.context)["scan_status"] == "COMPLETED"


def test_completion_callback_retries_after_transient_failure(monkeypatch):
    engine = WorkflowEngine({})
    engine.context.set("backend_base_url", "http://backend")
    attempts = []
    def report(job_id, result):
        attempts.append((job_id, result))
        return len(attempts) == 3
    monkeypatch.setattr(engine, "_report_completion", report)
    monkeypatch.setattr("core.workflow_engine.time.sleep", lambda seconds: None)
    assert engine._report_completion_with_retries("job", {"status": "ok"})
    assert len(attempts) == 3


def test_failed_end_step_executes_successfully_but_workflow_fails():
    engine = WorkflowEngine({})
    result = engine.run_steps([{"id": "end", "type": "END", "name": "failed", "params": {"result_status": "FAILED"},
                                "output_mapping": {}, "transitions": {}, "policy": {}}])
    assert result["status"] == "error"
    assert result["results"][0]["status"] == "SUCCEEDED"
    assert result["results"][0]["result"]["workflow_status"] == "FAILED"


def test_exactly_five_centimeters_requires_motion():
    context = RobotContext()
    context.set("selected_shelf", shelf("a", "b", 0.05))
    result = ScanStep({"settle_ms": 0}).execute(context)
    assert result["scan_status"] == "FAILED"
    assert "motion controller" in result["message"]


def test_exactly_five_centimeters_can_complete_with_motion(monkeypatch):
    class Motion:
        def move_to(self, target, context): pass
        def wait_stopped(self, context): pass
    context = RobotContext()
    context.set("selected_shelf", shelf("a", "b", 0.05))
    step = ScanStep({"settle_ms": 0, "continuous": False, "_shelf_motion": Motion()})
    monkeypatch.setattr(step, "_inspect_live_frame", lambda **kwargs: {"status": "ok", "tiers": {"coverage_complete": True}, "books": []})
    result = step.execute(context)
    assert result["scan_status"] == "COMPLETED"
    assert result["reached_end"] and result["segments_completed"] == 2


def test_continuous_sweep_fails_if_intermediate_captures_are_missing(monkeypatch):
    class Motion:
        def sweep_along_shelf(self, **kwargs):
            return {"status": "ok"}
    context = RobotContext()
    context.set("selected_shelf", shelf("a", "b", 1.0))
    step = ScanStep({"settle_ms": 0, "_shelf_motion": Motion()})
    monkeypatch.setattr(step, "_inspect_live_frame", lambda **kwargs: {"status": "ok", "tiers": {"coverage_complete": True}, "books": []})
    result = step.execute(context)
    assert result["scan_status"] == "FAILED"
    assert "every required segment" in result["message"]
    assert context.get("scanned_items") is None


def test_discrete_sweep_stops_moving_after_camera_failure():
    class Motion:
        def __init__(self): self.targets = []
        def move_to(self, target, context): self.targets.append(target)
        def wait_stopped(self, context): pass
    motion = Motion()
    context = RobotContext()
    context.update_variables({"execution_mode": "sim", "selected_shelf": shelf("a", "b", 1.0),
                              "scan_queue": [[], {"status": "error", "message": "camera failed"}, []]})
    result = ScanStep({"settle_ms": 0, "continuous": False, "_shelf_motion": motion}).execute(context)
    assert result["scan_status"] == "FAILED"
    assert result["message"] == "camera failed"
    assert result["segments_completed"] == 1
    assert len(motion.targets) == 1
    assert context.get("scanned_items") is None


def test_continuous_sweep_aborts_after_intermediate_camera_failure():
    import time
    from threading import Event
    failed = Event()
    class Motion:
        def __init__(self): self.finished = False
        def sweep_along_shelf(self, **kwargs):
            kwargs["on_progress"](0.35, 0.35)
            assert failed.wait(1)
            deadline = time.monotonic() + 1
            while time.monotonic() < deadline:
                kwargs["on_progress"](0.4, 0.4)
                time.sleep(0.001)
            self.finished = True
    motion = Motion()
    context = RobotContext()
    context.update_variables({"execution_mode": "sim", "selected_shelf": shelf("a", "b", 1.0),
                              "scan_queue": [[], {"status": "error", "message": "camera failed"}]})
    step = ScanStep({"settle_ms": 0, "_shelf_motion": motion})
    original = context.pop_next
    def pop_next(key):
        value = original(key)
        if isinstance(value, dict) and value.get("status") == "error": failed.set()
        return value
    context.pop_next = pop_next
    result = step.execute(context)
    assert result["scan_status"] == "FAILED"
    assert "camera failed" in result["message"]
    assert not motion.finished
    assert context.get("scanned_items") is None


def test_continuous_one_meter_sweep_collects_all_frames(monkeypatch):
    import time
    captured = []
    class Motion:
        def sweep_along_shelf(self, **kwargs):
            for distance, expected in [(0.35, 2), (0.70, 3)]:
                kwargs["on_progress"](distance, distance)
                deadline = time.monotonic() + 1
                while len(captured) < expected and time.monotonic() < deadline:
                    time.sleep(0.001)
                time.sleep(0.01)
    context = RobotContext()
    context.update_variables({"execution_mode": "real", "selected_shelf": shelf("a", "b", 1.0)})
    step = ScanStep({"settle_ms": 0, "_shelf_motion": Motion()})
    def inspect(**kwargs):
        captured.append(1)
        return {"status": "ok", "tiers": {"coverage_complete": True},
                "books": [{"qr_code": "A", "level_number": 1, "is_tilted": len(captured) == 2}]}
    monkeypatch.setattr(step, "_inspect_live_frame", inspect)
    result = step.execute(context)
    assert result["scan_status"] == "COMPLETED"
    assert result["segments_completed"] == 4 and result["reached_end"]
    assert result["scanned_items"] == [{"qr_code": "A", "level_number": 1, "is_tilted": True}]


def test_repeated_qr_preserves_tilt_detected_in_later_frame(monkeypatch):
    class Motion:
        def move_to(self, target, context): pass
        def wait_stopped(self, context): pass
    context = RobotContext()
    context.set("selected_shelf", shelf("a", "b", 0.05))
    frames = iter([{"status": "ok", "tiers": {"coverage_complete": True}, "books": [{"qr_code": "A", "level_number": 1, "is_tilted": False}]},
                   {"status": "ok", "tiers": {"coverage_complete": True}, "books": [{"qr_code": "A", "level_number": 1, "is_tilted": True}]}])
    step = ScanStep({"settle_ms": 0, "continuous": False, "_shelf_motion": Motion()})
    monkeypatch.setattr(step, "_inspect_live_frame", lambda **kwargs: next(frames))
    assert step.execute(context)["scanned_items"] == [{"qr_code": "A", "level_number": 1, "is_tilted": True}]


def test_simulation_consumes_fixture_without_using_physical_camera(monkeypatch):
    context = RobotContext()
    context.update_variables({"execution_mode": "sim", "selected_shelf": shelf(),
                              "scan_queue": [[{"qr_code": "A", "level_number": 1, "is_tilted": True}]]})
    step = ScanStep({"settle_ms": 0})
    monkeypatch.setattr(step, "_inspect_live_frame", lambda **kwargs: (_ for _ in ()).throw(AssertionError("physical camera")))
    assert step.execute(context)["scanned_items"] == [{"qr_code": "A", "level_number": 1, "is_tilted": True}]
    assert step.execute(context)["scan_status"] == "FAILED"


def test_real_scan_requires_confirmed_visibility_of_both_levels(monkeypatch):
    context = RobotContext()
    context.update_variables({"execution_mode": "real", "selected_shelf": shelf()})
    step = ScanStep({"settle_ms": 0})
    monkeypatch.setattr(step, "_inspect_live_frame", lambda **kwargs: {"status": "ok", "tiers": {"coverage_complete": False}, "books": []})
    assert step.execute(context)["scan_status"] == "FAILED"
    monkeypatch.setattr(step, "_inspect_live_frame", lambda **kwargs: {"status": "ok", "tiers": {"coverage_complete": True}, "books": []})
    assert step.execute(context)["scanned_items"] == []


def test_default_real_scan_cannot_accept_unconfirmed_coverage(monkeypatch):
    monkeypatch.delenv("LIBOT_EXECUTION_MODE", raising=False)
    context = RobotContext()
    context.set("selected_shelf", shelf())
    step = ScanStep({"settle_ms": 0})
    monkeypatch.setattr(step, "_inspect_live_frame", lambda **kwargs: {"status": "ok", "books": []})
    assert step.execute(context)["scan_status"] == "FAILED"


def test_sim_execution_mode_never_uses_physical_camera(monkeypatch):
    context = RobotContext()
    context.update_variables({"execution_mode": "sim", "selected_shelf": shelf(), "scan_queue": [[]]})
    step = ScanStep({"settle_ms": 0})
    monkeypatch.setattr(step, "_inspect_live_frame", lambda **kwargs: (_ for _ in ()).throw(AssertionError("physical camera")))
    assert step.execute(context)["scanned_items"] == []


def test_sim_execution_mode_passes_through_engine(monkeypatch):
    monkeypatch.delenv("LIBOT_EXECUTION_MODE", raising=False)
    engine = WorkflowEngine({"runtime": {"id": "sim"}})
    engine.context.update_variables({"execution_mode": "sim", "selected_shelf": shelf(), "scan_queue": [[]]})
    step = engine.create_step({"id": "scan", "type": "SCAN", "params": {"settle_ms": 0}})
    monkeypatch.setattr(step, "_inspect_live_frame", lambda **kwargs: (_ for _ in ()).throw(AssertionError("physical camera")))
    assert step.execute(engine.context)["scanned_items"] == []


def test_verify_uses_execution_mode_from_context(monkeypatch):
    monkeypatch.delenv("LIBOT_EXECUTION_MODE", raising=False)
    engine = WorkflowEngine({"runtime": {"id": "sim"}})
    engine.context.update_variables({"execution_mode": "sim", "job_id": "job", "backend_base_url": "http://backend"})
    step = engine.create_step({"id": "verify", "type": "PROCESS_DATA", "params": {
        "action": "VERIFY_BOOK", "payload": {"shelf_id": "s", "scanned_items": []}}})
    requests = []
    monkeypatch.setattr(step, "_json_request", lambda url, method, body: requests.append(body) or {"action_status": "SUCCEEDED", "data": {}})
    assert step.execute(engine.context)["status"] == "processed"
    assert requests[0]["execution_mode"] == "sim"


def test_malformed_camera_response_is_not_treated_as_an_empty_shelf(monkeypatch):
    context = RobotContext()
    context.set("selected_shelf", shelf())
    step = ScanStep({"settle_ms": 0})
    monkeypatch.setattr(step, "_inspect_live_frame", lambda **kwargs: {"status": "ok"})
    assert step.execute(context)["scan_status"] == "FAILED"


def test_simulation_can_use_per_shelf_fixture_across_multiple_frames():
    class Motion:
        def move_to(self, target, context): pass
        def wait_stopped(self, context): pass
    context = RobotContext()
    context.update_variables({"execution_mode": "sim", "selected_shelf": shelf("a", "b", 0.05),
                              "simulation_shelf_items": {"s": [{"qr_code": "A", "level_number": 2, "is_tilted": True}]}})
    result = ScanStep({"settle_ms": 0, "continuous": False, "_shelf_motion": Motion()}).execute(context)
    assert result["scanned_items"] == [{"qr_code": "A", "level_number": 2, "is_tilted": True}]


def test_verify_sends_current_shelf_and_tilted_items_to_backend(monkeypatch):
    context = RobotContext()
    context.update_variables({"job_id": "job", "execution_mode": "sim", "backend_base_url": "http://backend",
                              "selected_shelf": shelf(),
                              "scanned_items": [{"qr_code": "A", "level_number": 1, "is_tilted": True}]})
    step = ProcessDataStep({"action": "VERIFY_BOOK", "payload": {
        "shelf_id": "${selected_shelf.shelf_id}", "scanned_items": "${scanned_items}"}})
    calls = []
    def request(url, method, body):
        calls.append(body)
        return {"action_status": "SUCCEEDED", "data": {}}
    monkeypatch.setattr(step, "_json_request", request)
    assert step.execute(context)["status"] == "processed"
    assert calls[0]["payload"] == {"shelf_id": "s", "scanned_items": [
        {"qr_code": "A", "level_number": 1, "is_tilted": True}]}
    assert calls[0]["idempotencyKey"]


def inventory_steps(shelves):
    steps = [
        {"id": "1", "type": "PROCESS_DATA", "name": "select", "params": {"action": "ADVANCE_INVENTORY_SCOPE", "payload": {"shelves": shelves}}, "output_mapping": {"data.selected_shelf": "selected_shelf", "data.has_next": "has_next"}, "transitions": {"on_success": "2", "on_error": "7"}},
        {"id": "2", "type": "EVALUATE", "name": "check", "params": {"left": "${has_next}", "operator": "EQUAL", "right": True}, "transitions": {"on_true": "3", "on_false": "6", "on_error": "7"}},
        {"id": "3", "type": "MOVE", "name": "move", "params": {"target": "${selected_shelf.start_endpoint}"}, "transitions": {"on_success": "4", "on_error": "7"}},
        {"id": "4", "type": "SCAN", "name": "any name", "params": {"settle_ms": 0}, "output_mapping": {"scanned_items": "scanned_items"}, "transitions": {"on_success": "5", "on_error": "7"}},
        {"id": "5", "type": "PROCESS_DATA", "name": "verify", "params": {"action": "VERIFY_BOOK", "payload": {"shelf_id": "${selected_shelf.shelf_id}", "scanned_items": "${scanned_items}"}}, "transitions": {"on_success": "1", "on_error": "7"}},
        {"id": "6", "type": "END", "name": "done", "params": {"result_status": "SUCCEEDED"}, "transitions": {}},
        {"id": "7", "type": "END", "name": "failed", "params": {"result_status": "FAILED"}, "transitions": {}},
    ]
    for step in steps:
        step.setdefault("policy", {})
        step.setdefault("output_mapping", {})
    return steps


def test_workflow_loops_over_all_selected_shelves(monkeypatch):
    shelves = [dict(shelf(), shelf_id=str(i)) for i in range(8)]
    seen = []
    original = ProcessDataStep.execute
    def process(self, context):
        if self.operation == "VERIFY_BOOK":
            seen.append(self.resolve(context, self.payload)["shelf_id"])
            return {"status": "processed"}
        return original(self, context)
    monkeypatch.setattr(ProcessDataStep, "execute", process)
    monkeypatch.setattr("steps.move.MoveStep.execute", lambda self, context: {"status": "ok", "move_status": "COMPLETED"})
    monkeypatch.setattr(ScanStep, "_inspect_live_frame", lambda self, **kwargs: {"status": "ok", "tiers": {"coverage_complete": True}, "books": []})
    engine = WorkflowEngine({})
    result = engine.run_steps(inventory_steps(shelves))
    assert result["status"] == "ok", result
    assert seen == [str(i) for i in range(8)]
    assert engine.context.get("selected_shelf") is None


def test_inventory_workflow_uses_sim_execution_mode_across_scan_and_verify(monkeypatch):
    monkeypatch.delenv("LIBOT_EXECUTION_MODE", raising=False)
    monkeypatch.setattr("steps.move.MoveStep.execute", lambda self, context: {"status": "ok", "move_status": "COMPLETED"})
    monkeypatch.setattr(ScanStep, "_inspect_live_frame", lambda self, **kwargs: (_ for _ in ()).throw(AssertionError("physical camera")))
    requests = []
    monkeypatch.setattr(ProcessDataStep, "_json_request", lambda self, url, method, body: requests.append(body) or {"action_status": "SUCCEEDED", "data": {}})
    engine = WorkflowEngine({"runtime": {"id": "sim"}})
    engine.context.update_variables({"execution_mode": "sim", "job_id": "job", "backend_base_url": "http://backend",
                                     "simulation_shelf_items": {"A": [{"qr_code": "A", "level_number": 1}], "B": []}})
    result = engine.run_steps(inventory_steps([dict(shelf(), shelf_id="A"), dict(shelf(), shelf_id="B")]))
    assert result["status"] == "ok", result
    assert [request["execution_mode"] for request in requests] == ["sim", "sim"]
    assert [request["payload"]["shelf_id"] for request in requests] == ["A", "B"]
    assert requests[0]["payload"]["scanned_items"][0]["qr_code"] == "A"
    assert requests[1]["payload"]["scanned_items"] == []


def test_two_shelves_reach_backend_over_http_and_do_not_reuse_scan_data(monkeypatch):
    import json
    import threading
    from http.server import BaseHTTPRequestHandler, HTTPServer

    requests = []
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            requests.append(json.loads(self.rfile.read(int(self.headers["Content-Length"]))))
            response = json.dumps({"action_status": "SUCCEEDED", "data": {}}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(response)))
            self.end_headers()
            self.wfile.write(response)
        def log_message(self, *args): pass

    server = HTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        monkeypatch.setattr("steps.move.MoveStep.execute", lambda self, context: {"status": "ok", "move_status": "COMPLETED"})
        engine = WorkflowEngine({})
        engine.context.update_variables({"execution_mode": "sim", "job_id": "job",
            "backend_base_url": f"http://127.0.0.1:{server.server_port}",
            "simulation_shelf_items": {"A": [{"qr_code": "A", "level_number": 1, "is_tilted": True}], "B": []}})
        result = engine.run_steps(inventory_steps([dict(shelf(), shelf_id="A"), dict(shelf(), shelf_id="B")]))
        assert result["status"] == "ok", result
        assert [request["action"] for request in requests] == ["VERIFY_BOOK", "VERIFY_BOOK"]
        assert requests[0]["payload"] == {"shelf_id": "A", "scanned_items": [{"qr_code": "A", "level_number": 1, "is_tilted": True}]}
        assert requests[1]["payload"] == {"shelf_id": "B", "scanned_items": []}
    finally:
        server.shutdown()
        thread.join(timeout=2)
        server.server_close()


def test_backend_verification_error_ends_workflow_without_advancing(monkeypatch):
    import json
    import threading
    from http.server import BaseHTTPRequestHandler, HTTPServer
    requests = []
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            requests.append(json.loads(self.rfile.read(int(self.headers["Content-Length"]))))
            self.send_response(503)
            self.end_headers()
        def log_message(self, *args): pass
    server = HTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        monkeypatch.setattr("steps.move.MoveStep.execute", lambda self, context: {"status": "ok", "move_status": "COMPLETED"})
        engine = WorkflowEngine({})
        engine.context.update_variables({"execution_mode": "sim", "job_id": "job",
            "backend_base_url": f"http://127.0.0.1:{server.server_port}", "scan_queue": [[], []]})
        result = engine.run_steps(inventory_steps([dict(shelf(), shelf_id="A"), dict(shelf(), shelf_id="B")]))
        assert result["status"] == "error"
        assert len(requests) == 1
        assert requests[0]["payload"]["shelf_id"] == "A"
        assert result["results"][-1]["result"]["workflow_status"] == "FAILED"
    finally:
        server.shutdown()
        thread.join(timeout=2)
        server.server_close()


def test_failed_second_shelf_never_sends_partial_scan(monkeypatch):
    calls = []
    monkeypatch.setattr("steps.move.MoveStep.execute", lambda self, context: {"status": "ok", "move_status": "COMPLETED"})
    monkeypatch.setattr(ProcessDataStep, "_json_request", lambda self, url, method, body: calls.append(body) or {"action_status": "SUCCEEDED", "data": {}})
    engine = WorkflowEngine({})
    engine.context.update_variables({"execution_mode": "sim", "job_id": "job", "backend_base_url": "http://test",
        "simulation_shelf_items": {"A": [], "B": "invalid fixture"}})
    result = engine.run_steps(inventory_steps([dict(shelf(), shelf_id="A"), dict(shelf(), shelf_id="B")]))
    assert result["status"] == "error"
    assert [call["payload"]["shelf_id"] for call in calls] == ["A"]
    assert result["results"][-1]["result"]["workflow_status"] == "FAILED"


def test_remote_vision_mode_captures_and_posts_to_backend(monkeypatch):
    import json
    import socketserver
    import threading
    from http.server import BaseHTTPRequestHandler, HTTPServer

    captured_commands = []
    backend_requests = []

    class ScannerHandler(socketserver.StreamRequestHandler):
        def handle(self):
            req = json.loads(self.rfile.readline().decode("utf-8"))
            captured_commands.append(req["command"])
            self.wfile.write((json.dumps({"status": "captured", "sequence": 7, "image_base64": "AQID"}) + "\n").encode("utf-8"))

    class BackendHandler(BaseHTTPRequestHandler):
        def do_POST(self):
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length).decode("utf-8"))
            backend_requests.append((self.path, self.headers.get("Authorization"), body))
            payload = json.dumps({
                "status": "ok",
                "tiers": {"coverage_complete": True},
                "books": [{"qr_code": "QR-101", "level_number": 1, "is_tilted": True, "tilt_angle_deg": 15.0}],
            }).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def log_message(self, format, *args):
            pass

    class FakeTransport:
        def media_access_token(self):
            return "jwt-robot-token"

    scanner_server = socketserver.TCPServer(("127.0.0.1", 0), ScannerHandler)
    backend_server = HTTPServer(("127.0.0.1", 0), BackendHandler)
    t1 = threading.Thread(target=scanner_server.serve_forever, daemon=True)
    t2 = threading.Thread(target=backend_server.serve_forever, daemon=True)
    t1.start()
    t2.start()
    try:
        monkeypatch.delenv("LIBOT_VISION_MODE", raising=False)
        monkeypatch.delenv("LIBOT_BACKEND_URL", raising=False)
        context = RobotContext()
        context.set("selected_shelf", shelf())
        context.set("backend_base_url", f"http://127.0.0.1:{backend_server.server_port}")
        step = ScanStep({
            "device": f"imx500-tcp://127.0.0.1:{scanner_server.server_address[1]}",
            "vision_mode": "remote",
            "settle_ms": 0,
            "_mqtt_transport": FakeTransport(),
        })
        result = step.execute(context)
        assert result["scan_status"] == "COMPLETED"
        assert captured_commands == ["capture"]
        assert len(backend_requests) == 1
        assert backend_requests[0][0] == "/api/workflow-data/inventory/inspect-frame"
        assert backend_requests[0][1] == "Bearer jwt-robot-token"
        assert backend_requests[0][2]["image_base64"] == "AQID"
        assert result["scanned_items"] == [{"qr_code": "QR-101", "level_number": 1, "is_tilted": True}]
    finally:
        scanner_server.shutdown()
        backend_server.shutdown()
        t1.join(timeout=2)
        t2.join(timeout=2)
        scanner_server.server_close()
        backend_server.server_close()
