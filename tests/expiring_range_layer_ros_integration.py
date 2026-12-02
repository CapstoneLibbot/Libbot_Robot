"""Run in an isolated ROS_DOMAIN_ID with libot_range_layer built and sourced."""
import math
import os
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Range
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


PARAMETERS = """\
expiry_test:
  ros__parameters:
    global_frame: map
    robot_base_frame: base_link
    update_frequency: 10.0
    publish_frequency: 5.0
    resolution: 0.05
    width: 4
    height: 4
    origin_x: -2.0
    origin_y: -2.0
    robot_radius: 0.10
    always_send_full_costmap: true
    plugins: [range_layer]
    range_layer:
      plugin: libot_range_layer::ExpiringRangeLayer
      enabled: true
      topics: [/test_sonar]
      input_sensor_type: VARIABLE
      observation_timeout: 5.0
      clear_on_max_reading: true
      clear_threshold: 0.2
      mark_threshold: 0.8
      no_readings_timeout: 0.0
"""


def main():
    assert os.environ.get("ROS_DOMAIN_ID"), "Set an isolated ROS_DOMAIN_ID first"
    with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml") as params:
        params.write(PARAMETERS)
        params.flush()
        proc = subprocess.Popen([
            "/opt/ros/jazzy/lib/nav2_costmap_2d/nav2_costmap_2d", "--ros-args",
            "-r", "__node:=expiry_test", "--params-file", params.name,
        ])
        rclpy.init()
        node = rclpy.create_node("expiry_test_driver")
        static = StaticTransformBroadcaster(node)
        dynamic = TransformBroadcaster(node)
        transform = TransformStamped()
        transform.header.frame_id = "map"
        transform.child_frame_id = "base_link"
        transform.transform.rotation.w = 1.0
        static.sendTransform(transform)
        publisher = node.create_publisher(Range, "/test_sonar", 10)
        state = {"grid": None}
        node.create_subscription(OccupancyGrid, "/costmap", lambda m: state.update(grid=m), 10)
        try:
            client = node.create_client(ChangeState, "/expiry_test/change_state")
            assert client.wait_for_service(timeout_sec=8)
            for action in (1, 3):
                request = ChangeState.Request()
                request.transition.id = action
                future = client.call_async(request)
                rclpy.spin_until_future_complete(node, future, timeout_sec=12)
                assert future.done() and future.result().success

            def run(angle, distance, seconds, publish=True, max_range=4.0):
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    stamp = node.get_clock().now().to_msg()
                    frame = TransformStamped()
                    frame.header.stamp = stamp
                    frame.header.frame_id = "base_link"
                    frame.child_frame_id = "sonar_test"
                    frame.transform.rotation.z = math.sin(angle / 2)
                    frame.transform.rotation.w = math.cos(angle / 2)
                    dynamic.sendTransform(frame)
                    if publish:
                        msg = Range()
                        msg.header.stamp = stamp
                        msg.header.frame_id = "sonar_test"
                        msg.radiation_type = Range.ULTRASOUND
                        msg.field_of_view, msg.min_range, msg.max_range = 0.52, 0.02, max_range
                        msg.range = distance
                        publisher.publish(msg)
                    rclpy.spin_once(node, timeout_sec=0.05)
                    time.sleep(0.05)

            def cost(x, y):
                grid = state["grid"]
                assert grid is not None
                ix = int((x - grid.info.origin.position.x) / grid.info.resolution)
                iy = int((y - grid.info.origin.position.y) / grid.info.resolution)
                return max(grid.data[j * grid.info.width + i]
                           for i in range(ix - 1, ix + 2) for j in range(iy - 1, iy + 2))

            run(0, 0.7, 7)
            assert cost(0.7, 0) >= 80
            run(math.pi / 2, 1.3, 1)
            assert cost(0.7, 0) >= 80 and cost(0, 1.3) >= 80
            run(math.pi / 2, 1.3, 7)
            assert cost(0.7, 0) >= 80 and cost(0, 1.3) >= 80, "out-of-view obstacle must remain"
            run(math.pi / 2, 1.3, 7, publish=False)
            assert cost(0, 1.3) >= 80, "missing stream should pause expiry"
            run(math.pi / 2, float("nan"), 7)
            assert cost(0, 1.3) >= 80, "invalid readings should pause expiry"
            run(0, 1.3, 3)
            assert cost(0.7, 0) < 80, "valid observation through old obstacle should clear it"
            run(0, 0.3, 2, max_range=0.5)
            assert cost(0.3, 0) >= 80, "obstacle inside 50 cm must be marked"
            run(math.pi / 2, 0.35, 7, max_range=0.5)
            assert cost(0.3, 0) >= 80, "turning away must not erase the nearby obstacle"
            run(0, 0.5, 2, max_range=0.5)
            assert cost(0.3, 0) < 80, "valid reading past 50 cm should clear the near cone"
            print("PASS: obstacle retained outside view and cleared only by valid observations")
        finally:
            node.destroy_node()
            rclpy.shutdown()
            proc.terminate()
            try:
                proc.wait(timeout=6)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


if __name__ == "__main__":
    main()
