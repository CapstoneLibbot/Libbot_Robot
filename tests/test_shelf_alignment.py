import math
import sys
import threading
import types

import pytest

from core.context import RobotContext
from hardware.shelf_motion import ShelfMotionController, shift_scan_path
from steps.move import MoveStep


def test_shifted_path_preserves_endpoint_metadata_and_database_values():
    start = {"endpoint_id": "a", "x": 0.0, "y": 1.0, "theta": 0.0}
    end = {"endpoint_id": "b", "x": 0.0, "y": 2.0, "theta": 0.0}
    context = RobotContext()
    context.set("inventory_scan_start", start)
    context.set("inventory_scan_end", end)
    shift_scan_path(context, 0.1, -0.02)
    assert context.get("inventory_scan_start") == {**start, "x": 0.1, "y": 0.98}
    assert context.get("inventory_scan_end") == {**end, "x": 0.1, "y": 1.98}
    assert start["x"] == end["x"] == 0.0


class VirtualClock:
    def __init__(self):
        self.now = 100.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class World:
    def __init__(self, gap):
        self.gap = gap
        self.x = 0.0
        self.sequence = 0
        self.velocity = 0.0
        self.max_command = 0.0
        self.stopped = False
        self._lock = threading.RLock()
        self._last_odom_monotonic = 100.0
        self.twist = {"linearX": 0.0, "linearY": 0.0, "angularZ": 0.0}
        self.localization_state = "LOCALIZED"

    def navigation_zone_blocking_action(self, *_):
        return None

    def _publish_stop(self):
        self.velocity = 0.0
        self.stopped = True


def setup_virtual_ros(monkeypatch, gap):
    import hardware.shelf_motion as module
    clock, world = VirtualClock(), World(gap)
    monkeypatch.setattr(module, "time", clock)

    class Twist:
        def __init__(self):
            self.linear = types.SimpleNamespace(x=0.0, y=0.0)
            self.angular = types.SimpleNamespace(z=0.0)

    class Publisher:
        def publish(self, message):
            world.velocity = message.linear.x
            world.max_command = max(world.max_command, abs(world.velocity))
            if not world.velocity:
                world.stopped = True

    class Future:
        def done(self): return True
        def result(self): return types.SimpleNamespace(current_state=types.SimpleNamespace(label="active"))

    class Client:
        def wait_for_service(self, timeout_sec): return True
        def call_async(self, request): return Future()

    class Node:
        def create_publisher(self, *args): return Publisher()
        def create_client(self, *args): return Client()
        def destroy_node(self): pass

    def spin_once(node, timeout_sec):
        clock.now += timeout_sec
        world.x += world.velocity * timeout_sec
        world.gap -= world.velocity * timeout_sec
        world.twist["linearX"] = world.velocity
        world._last_odom_monotonic = clock.now
        world.sequence += 1

    rclpy = types.ModuleType("rclpy")
    rclpy.create_node = lambda *_: Node()
    rclpy.spin_once = spin_once
    geometry = types.ModuleType("geometry_msgs")
    geometry_msg = types.ModuleType("geometry_msgs.msg")
    geometry_msg.Twist = Twist
    lifecycle = types.ModuleType("lifecycle_msgs")
    lifecycle_srv = types.ModuleType("lifecycle_msgs.srv")
    lifecycle_srv.GetState = type("GetState", (), {"Request": type("Request", (), {})})
    for name, value in (("rclpy", rclpy), ("geometry_msgs", geometry), ("geometry_msgs.msg", geometry_msg),
                        ("lifecycle_msgs", lifecycle), ("lifecycle_msgs.srv", lifecycle_srv)):
        monkeypatch.setitem(sys.modules, name, value)
    controller = ShelfMotionController(world)
    monkeypatch.setattr(controller, "wait_stopped", lambda _: None)
    monkeypatch.setattr(controller, "_fresh_map_pose", lambda: {"x": world.x, "y": 0.0, "yaw": 0.0})
    monkeypatch.setattr(controller, "_read_shelf_face", lambda: (world.sequence, {"clearance_m": world.gap,
                                                                                "normal_x": 1.0, "normal_y": 0.0}))
    return controller, world


@pytest.mark.parametrize("initial", [0.30, 0.40, 0.60])
def test_alignment_reaches_target_and_respects_speed(monkeypatch, initial):
    controller, world = setup_virtual_ros(monkeypatch, initial)
    result = controller.align_to_shelf(RobotContext())
    assert abs(result["clearance_m"] - 0.40) <= 0.03
    assert world.max_command <= 0.05
    assert world.velocity == 0 and world.stopped


def test_alignment_rejects_excessive_travel_and_missing_face(monkeypatch):
    controller, world = setup_virtual_ros(monkeypatch, 0.75)
    with pytest.raises(RuntimeError, match="travel limit"):
        controller.align_to_shelf(RobotContext())
    assert world.velocity == 0
    controller, world = setup_virtual_ros(monkeypatch, 0.60)
    monkeypatch.setattr(controller, "_read_shelf_face", lambda: (_ for _ in ()).throw(RuntimeError("missing face")))
    with pytest.raises(RuntimeError, match="missing face"):
        controller.align_to_shelf(RobotContext())
    assert world.velocity == 0


def test_segment_completion_uses_corrected_temporary_route(monkeypatch):
    context = RobotContext()
    context.update_variables({"inventory_scan_start": {"x": 0.0, "y": 0.0, "theta": 0.0, "endpoint_id": "a"},
                              "inventory_scan_end": {"x": 0.0, "y": 0.3, "theta": 0.0, "endpoint_id": "b"},
                              "inventory_scan_segments": 2, "inventory_scan_index": 0})
    class Gateway:
        def _lookup_map_pose(self): return {"x": 0.1, "y": 0.15, "yaw": 0.0}
    class Motion:
        def move_to(self, target, ctx): assert target["y"] == pytest.approx(0.15)
        def wait_stopped(self, ctx): pass
        def align_and_shift_path(self, ctx):
            shift_scan_path(ctx, 0.1, 0.0)
            return {"clearance_m": 0.4, "shift_x": 0.1, "shift_y": 0.0}
    step = MoveStep({"movement_mode": "SHELF_SCAN"})
    step.runtime_gateway = Gateway()
    step.shelf_motion = Motion()
    result = step._move_inventory_segment(context)
    assert result["move_status"] == "COMPLETED" and result["target"]["x"] == pytest.approx(0.1)
    assert context.get("inventory_scan_start")["endpoint_id"] == "a"
    assert context.get("inventory_scan_end")["endpoint_id"] == "b"
    assert context.get("inventory_scan_index") == 1


def test_deviation_stops_then_realigns_and_updates_target(monkeypatch):
    controller = ShelfMotionController(None)
    context = RobotContext()
    context.set("_inventory_alignment_active", True)
    target = {"x": 1.0, "y": 2.0}
    actions = []
    monkeypatch.setattr(controller, "_read_shelf_face", lambda: (1, {"clearance_m": 0.50}))
    monkeypatch.setattr(controller, "wait_stopped", lambda _: actions.append("stationary"))
    monkeypatch.setattr(controller, "align_and_shift_path", lambda _: (actions.append("align") or
                                                                       {"shift_x": 0.08, "shift_y": -0.01}))
    assert controller._correct_scan_clearance(context, target, lambda: actions.append("stop"))
    assert actions == ["stop", "stationary", "align"]
    assert target == {"x": 1.08, "y": 1.99}
