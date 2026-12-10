from __future__ import annotations

import math
import threading
import time
from typing import Any, Callable, Dict, Optional


class RosRuntimeNode:
    """Single rclpy node + MultiThreadedExecutor managing ROS 2 topics, TF, and Nav2 action client."""

    def __init__(
        self,
        *,
        use_sim_time: bool = False,
        on_amcl_pose: Optional[Callable[[Dict[str, float]], None]] = None,
        on_map_grid: Optional[Callable[[Dict[str, Any]], None]] = None,
    ) -> None:
        self.use_sim_time = use_sim_time
        self._on_amcl_pose = on_amcl_pose
        self._on_map_grid = on_map_grid

        self._lock = threading.RLock()
        self._running = False
        self._node: Any = None
        self._executor: Any = None
        self._initialized_rclpy = False

        self.pose: Dict[str, float] = {"x": 0.0, "y": 0.0, "theta": 0.0}
        self.twist: Dict[str, float] = {"linearX": 0.0, "linearY": 0.0, "angularZ": 0.0}
        self.battery_percentage: Optional[float] = None
        self.battery_stamp_monotonic: Optional[float] = None
        self.planned_path: list[Dict[str, float]] = []
        self.latest_scan: Any = None
        self.latest_ranges: Dict[str, float] = {}

        self._manual_pub: Any = None
        self._stop_pub: Any = None
        self._initialpose_pub: Any = None
        self._nav_action_client: Any = None
        self._global_loc_client: Any = None
        self._amcl_state_client: Any = None
        self._nomotion_update_client: Any = None
        self._save_map_client: Any = None

    @property
    def stop_publisher(self) -> Any:
        return self._stop_pub

    @property
    def nav_action_client(self) -> Any:
        return self._nav_action_client

    @property
    def global_loc_client(self) -> Any:
        return self._global_loc_client

    def start(self) -> bool:
        try:
            import rclpy
            from rclpy.callback_groups import ReentrantCallbackGroup
            from rclpy.executors import MultiThreadedExecutor
            from rclpy.parameter import Parameter
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
            from nav2_msgs.action import NavigateToPose
            from nav_msgs.msg import OccupancyGrid, Odometry, Path
            from rclpy.action import ActionClient
            from sensor_msgs.msg import BatteryState, LaserScan, Range
            from std_srvs.srv import Empty
        except ImportError:
            return False

        if not rclpy.ok():
            rclpy.init(args=None)
            self._initialized_rclpy = True

        params = [Parameter("use_sim_time", Parameter.Type.BOOL, self.use_sim_time)]
        self._node = rclpy.create_node("libot_robot_app", parameter_overrides=params)
        cb_group = ReentrantCallbackGroup()

        self._manual_pub = self._node.create_publisher(Twist, "/cmd_vel_manual", 10)
        self._stop_pub = self._node.create_publisher(Twist, "/cmd_vel_stop", 10)
        self._initialpose_pub = self._node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self._nav_action_client = ActionClient(self._node, NavigateToPose, "navigate_to_pose", callback_group=cb_group)
        self._global_loc_client = self._node.create_client(Empty, "/reinitialize_global_localization", callback_group=cb_group)
        self._nomotion_update_client = self._node.create_client(Empty, "/request_nomotion_update", callback_group=cb_group)
        try:
            from lifecycle_msgs.srv import GetState
            self._amcl_state_client = self._node.create_client(GetState, "/amcl/get_state", callback_group=cb_group)
        except ImportError:
            self._amcl_state_client = None
        try:
            from slam_toolbox.srv import SaveMap
            self._save_map_client = self._node.create_client(SaveMap, "/slam_toolbox/save_map", callback_group=cb_group)
        except ImportError:
            self._save_map_client = None

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._node.create_subscription(Odometry, "/odom", self._handle_odom, 20, callback_group=cb_group)
        self._node.create_subscription(BatteryState, "/battery_state", self._handle_battery, 10, callback_group=cb_group)
        self._node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._handle_amcl_pose, map_qos, callback_group=cb_group)
        self._node.create_subscription(Path, "/plan", self._handle_plan, 10, callback_group=cb_group)
        self._node.create_subscription(OccupancyGrid, "/map", self._handle_map, map_qos, callback_group=cb_group)
        self._node.create_subscription(LaserScan, "/scan", self._handle_scan, sensor_qos, callback_group=cb_group)
        for direction in ("front", "left", "right", "rear"):
            self._node.create_subscription(
                Range,
                f"/range_limited/{direction}",
                lambda msg, d=direction: self._handle_range(d, msg),
                sensor_qos,
                callback_group=cb_group,
            )

        self._executor = MultiThreadedExecutor(num_threads=4)
        self._executor.add_node(self._node)
        self._running = True
        threading.Thread(target=self._spin_loop, name="libot-ros-executor", daemon=True).start()
        return True

    def stop(self) -> None:
        self._running = False
        if self._executor is not None:
            try:
                self._executor.shutdown()
            except Exception:
                pass
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
        if self._initialized_rclpy:
            try:
                import rclpy
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:
                pass

    def publish_manual_velocity(self, vx: float, vy: float, wz: float) -> bool:
        if self._manual_pub is None:
            return False
        from geometry_msgs.msg import Twist
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self._manual_pub.publish(msg)
        return True

    def publish_stop(self) -> bool:
        if self._stop_pub is None:
            return False
        from geometry_msgs.msg import Twist
        self._stop_pub.publish(Twist())
        return True

    def publish_initial_pose(self, x: float, y: float, theta: float) -> bool:
        if self._initialpose_pub is None:
            return False
        from geometry_msgs.msg import PoseWithCovarianceStamped
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        if self._node is not None:
            msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(float(theta) / 2.0)
        msg.pose.pose.orientation.w = math.cos(float(theta) / 2.0)
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        self._initialpose_pub.publish(msg)
        return True

    def wait_for_amcl_active(self, timeout_sec: float = 20.0) -> bool:
        """Wait until AMCL lifecycle node reaches PRIMARY_STATE_ACTIVE (id=3)."""
        if self._amcl_state_client is None:
            time.sleep(min(4.0, max(0.5, float(timeout_sec))))
            return False
        deadline = time.monotonic() + max(1.0, float(timeout_sec))
        try:
            from lifecycle_msgs.srv import GetState
        except ImportError:
            return False
        while time.monotonic() < deadline and self._running:
            if self._amcl_state_client.wait_for_service(timeout_sec=0.5):
                try:
                    future = self._amcl_state_client.call_async(GetState.Request())
                    done_at = time.monotonic() + 1.0
                    while not future.done() and time.monotonic() < done_at:
                        time.sleep(0.05)
                    if future.done():
                        res = future.result()
                        if res is not None and getattr(res.current_state, "id", 0) == 3:
                            return True
                except Exception:
                    pass
            time.sleep(0.3)
        return False

    def request_nomotion_update(
        self,
        count: int = 10,
        interval_sec: float = 0.3,
        stop_when: Optional[Callable[[], bool]] = None,
    ) -> int:
        """Trigger AMCL particle filter updates while the robot is stationary."""
        if self._nomotion_update_client is None:
            return 0
        if not self._nomotion_update_client.wait_for_service(timeout_sec=2.0):
            return 0
        from std_srvs.srv import Empty
        sent = 0
        for _ in range(max(1, int(count))):
            if stop_when is not None and stop_when():
                break
            try:
                future = self._nomotion_update_client.call_async(Empty.Request())
                done_at = time.monotonic() + 1.0
                while not future.done() and time.monotonic() < done_at:
                    time.sleep(0.05)
                sent += 1
            except Exception:
                break
            time.sleep(max(0.05, float(interval_sec)))
        return sent

    def save_map(self, file_path: str, *, timeout_sec: float = 10.0) -> bool:
        if self._save_map_client is None:
            return False
        if not self._save_map_client.wait_for_service(timeout_sec=2.0):
            return False
        from slam_toolbox.srv import SaveMap
        req = SaveMap.Request()
        req.name.data = str(file_path)
        future = self._save_map_client.call_async(req)
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline and not future.done():
            time.sleep(0.05)
        return bool(future.done() and future.result() is not None)

    def send_navigation_goal(
        self,
        x: float,
        y: float,
        theta: float,
        *,
        on_goal_response: Optional[Callable[[Any], None]] = None,
        on_feedback: Optional[Callable[[Any], None]] = None,
    ) -> Any:
        if self._nav_action_client is None:
            return None
        from nav2_msgs.action import NavigateToPose
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        if self._node is not None:
            goal.pose.header.stamp = self._node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(float(theta) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(theta) / 2.0)
        future = self._nav_action_client.send_goal_async(goal, feedback_callback=on_feedback)
        if on_goal_response is not None:
            future.add_done_callback(on_goal_response)
        return future

    def get_patrol_obstacle_state(self, threshold_m: float = 0.45) -> Dict[str, Any]:
        with self._lock:
            ranges = dict(self.latest_ranges)
        blocked_dirs = [d for d, dist in ranges.items() if 0.0 < dist < threshold_m]
        return {
            "blocked": bool(blocked_dirs),
            "blocked_directions": blocked_dirs,
            "ranges": ranges,
            "pose": dict(self.pose),
        }

    def get_battery_for_telemetry(self, now: float, *, timeout_sec: float = 3.0) -> Optional[float]:
        with self._lock:
            if self.battery_percentage is None or self.battery_stamp_monotonic is None:
                return None
            if now - self.battery_stamp_monotonic > timeout_sec:
                return None
            return self.battery_percentage

    def _spin_loop(self) -> None:
        while self._running and self._executor is not None:
            try:
                self._executor.spin_once(timeout_sec=0.1)
            except Exception:
                time.sleep(0.05)

    def _handle_odom(self, msg: Any) -> None:
        with self._lock:
            self.twist = {
                "linearX": float(msg.twist.twist.linear.x),
                "linearY": float(msg.twist.twist.linear.y),
                "angularZ": float(msg.twist.twist.angular.z),
            }
            if not self._on_amcl_pose:
                q = msg.pose.pose.orientation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self.pose = {
                    "x": float(msg.pose.pose.position.x),
                    "y": float(msg.pose.pose.position.y),
                    "theta": yaw,
                }

    def _handle_battery(self, msg: Any) -> None:
        pct = float(msg.percentage)
        if not math.isfinite(pct):
            return
        with self._lock:
            self.battery_percentage = max(0.0, min(100.0, pct * 100.0 if pct <= 1.0 else pct))
            self.battery_stamp_monotonic = time.monotonic()

    def _handle_amcl_pose(self, msg: Any) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        cov = msg.pose.covariance
        sample = {
            "x": float(p.x),
            "y": float(p.y),
            "yaw": yaw,
            "cov_x": float(cov[0]),
            "cov_y": float(cov[7]),
            "cov_yaw": float(cov[35]),
        }
        with self._lock:
            self.pose = {"x": sample["x"], "y": sample["y"], "theta": yaw}
        if self._on_amcl_pose is not None:
            self._on_amcl_pose(sample)

    def _handle_plan(self, msg: Any) -> None:
        points = [
            {"x": float(ps.pose.position.x), "y": float(ps.pose.position.y)}
            for ps in msg.poses[:200]
        ]
        with self._lock:
            self.planned_path = points

    def _handle_scan(self, msg: Any) -> None:
        with self._lock:
            self.latest_scan = msg

    def _handle_range(self, direction: str, msg: Any) -> None:
        with self._lock:
            self.latest_ranges[direction] = float(msg.range)

    def _handle_map(self, msg: Any) -> None:
        if self._on_map_grid is None:
            return
        q = msg.info.origin.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._on_map_grid({
            "width": int(msg.info.width),
            "height": int(msg.info.height),
            "resolution": float(msg.info.resolution),
            "origin": {
                "x": float(msg.info.origin.position.x),
                "y": float(msg.info.origin.position.y),
                "theta": yaw,
            },
            "data": list(msg.data),
        })
