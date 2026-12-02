#!/usr/bin/env python3
"""Navigate to unexplored frontiers while SLAM builds the live map."""

import json
import math
import time
from collections import deque
from typing import Optional

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class FrontierExplorer(Node):
    """Select nearby free cells at the edge of the explored map."""

    def __init__(self):
        super().__init__("frontier_explorer")
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("free_threshold", 25)
        self.declare_parameter("minimum_frontier_cells", 5)
        self.declare_parameter("no_frontier_confirmations", 3)
        self.declare_parameter("failed_goal_cooldown_sec", 45.0)

        self._map: Optional[OccupancyGrid] = None
        self._map_generation = 0
        self._last_no_frontier_generation = -1
        self._no_frontier_count = 0
        self._goal_active = False
        self._goal_pending = False
        self._finished = False
        self._recent_goals: list[tuple[float, float, float, bool]] = []
        self._last_status = ""

        self._action_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._state_publisher = self.create_publisher(
            String, "/libot/autonomous_mapping/state", 10
        )

        map_qos = QoSProfile(depth=1)
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(
            OccupancyGrid,
            str(self.get_parameter("map_topic").value),
            self._on_map,
            map_qos,
        )
        self.create_timer(1.0, self._tick)
        self._publish_state("WAITING_FOR_MAP", "Waiting for the live SLAM map.")

    def _publish_state(self, state: str, message: str) -> None:
        if state == self._last_status:
            return
        self._last_status = state
        status = String()
        status.data = json.dumps({"state": state, "message": message})
        self._state_publisher.publish(status)
        self.get_logger().info(f"{state}: {message}")

    def _on_map(self, message: OccupancyGrid) -> None:
        if (
            message.info.width < 3
            or message.info.height < 3
            or message.info.resolution <= 0.0
            or len(message.data) != message.info.width * message.info.height
        ):
            return
        self._map = message
        self._map_generation += 1

    def _robot_pose(self) -> Optional[tuple[float, float]]:
        try:
            translation = self._tf_buffer.lookup_transform(
                "map",
                str(self.get_parameter("base_frame").value),
                Time(),
            ).transform.translation
            return float(translation.x), float(translation.y)
        except TransformException:
            return None

    @staticmethod
    def _origin_yaw(grid: OccupancyGrid) -> float:
        q = grid.info.origin.orientation
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    @classmethod
    def _world_point(cls, grid: OccupancyGrid, x: float, y: float) -> tuple[float, float]:
        origin = grid.info.origin
        yaw = cls._origin_yaw(grid)
        local_x = (x + 0.5) * grid.info.resolution
        local_y = (y + 0.5) * grid.info.resolution
        return (
            origin.position.x + math.cos(yaw) * local_x - math.sin(yaw) * local_y,
            origin.position.y + math.sin(yaw) * local_x + math.cos(yaw) * local_y,
        )

    def _frontier_goals(self, grid: OccupancyGrid) -> list[tuple[float, float, float, float]]:
        width = int(grid.info.width)
        height = int(grid.info.height)
        cells = np.asarray(grid.data, dtype=np.int16).reshape((height, width))
        unknown = cells < 0
        free = (cells >= 0) & (
            cells <= int(self.get_parameter("free_threshold").value)
        )

        adjacent_unknown = np.zeros((height, width), dtype=bool)
        adjacent_unknown[1:, :] |= unknown[:-1, :]
        adjacent_unknown[:-1, :] |= unknown[1:, :]
        adjacent_unknown[:, 1:] |= unknown[:, :-1]
        adjacent_unknown[:, :-1] |= unknown[:, 1:]
        frontier = free & adjacent_unknown
        frontier[[0, -1], :] = False
        frontier[:, [0, -1]] = False

        rows, columns = np.nonzero(frontier)
        if len(columns) == 0:
            return []

        remaining = set(int(index) for index in rows * width + columns)
        minimum_size = int(self.get_parameter("minimum_frontier_cells").value)
        resolution = float(grid.info.resolution)
        goals: list[tuple[float, float, float, float]] = []

        while remaining:
            seed = remaining.pop()
            component = [seed]
            queue = deque([seed])
            while queue:
                index = queue.popleft()
                row, column = divmod(index, width)
                for dy in (-1, 0, 1):
                    next_row = row + dy
                    if next_row <= 0 or next_row >= height - 1:
                        continue
                    for dx in (-1, 0, 1):
                        if dx == 0 and dy == 0:
                            continue
                        next_column = column + dx
                        if next_column <= 0 or next_column >= width - 1:
                            continue
                        neighbor = next_row * width + next_column
                        if neighbor in remaining:
                            remaining.remove(neighbor)
                            component.append(neighbor)
                            queue.append(neighbor)

            if len(component) < minimum_size:
                continue

            component_rows = np.fromiter(
                (index // width for index in component), dtype=np.int32
            )
            component_columns = np.fromiter(
                (index % width for index in component), dtype=np.int32
            )
            center_row = float(component_rows.mean())
            center_column = float(component_columns.mean())
            center_index = int(np.argmin(
                (component_rows - center_row) ** 2
                + (component_columns - center_column) ** 2
            ))
            goal_x, goal_y = self._world_point(
                grid,
                float(component_columns[center_index]),
                float(component_rows[center_index]),
            )

            unknown_rows = []
            unknown_columns = []
            for row, column in zip(component_rows, component_columns):
                for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    if unknown[row + dy, column + dx]:
                        unknown_rows.append(row + dy)
                        unknown_columns.append(column + dx)

            direction_x = float(np.mean(unknown_columns) - center_column)
            direction_y = float(np.mean(unknown_rows) - center_row)
            map_yaw = self._origin_yaw(grid)
            world_direction_x = math.cos(map_yaw) * direction_x - math.sin(map_yaw) * direction_y
            world_direction_y = math.sin(map_yaw) * direction_x + math.cos(map_yaw) * direction_y
            goal_yaw = math.atan2(world_direction_y, world_direction_x)
            goals.append((goal_x, goal_y, goal_yaw, len(component) * resolution))

        return goals

    def _send_goal(self, x: float, y: float, yaw: float) -> None:
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self._goal_pending = True
        self._publish_state("NAVIGATING", "Moving to an unexplored area.")
        future = self._action_client.send_goal_async(goal)
        future.add_done_callback(lambda result: self._on_goal_response(result, x, y))

    def _on_goal_response(self, future, x: float, y: float) -> None:
        self._goal_pending = False
        try:
            goal_handle = future.result()
        except Exception as exc:
            self._remember_goal(x, y, failed=True)
            self._publish_state("NEEDS_ATTENTION", f"Could not send a frontier goal: {exc}")
            return
        if not goal_handle.accepted:
            self._remember_goal(x, y, failed=True)
            self._publish_state("NEEDS_ATTENTION", "Nav2 rejected a frontier goal.")
            return
        self._goal_active = True
        goal_handle.get_result_async().add_done_callback(
            lambda result: self._on_goal_result(result, x, y)
        )

    def _on_goal_result(self, future, x: float, y: float) -> None:
        self._goal_active = False
        try:
            result = future.result()
            if result.status == GoalStatus.STATUS_SUCCEEDED:
                self._remember_goal(x, y)
                self._publish_state("EXPLORING", "Frontier reached; checking for the next area.")
                return
        except Exception as exc:
            self.get_logger().warning(f"Frontier navigation failed: {exc}")
        self._remember_goal(x, y, failed=True)
        self._publish_state("NEEDS_ATTENTION", "A frontier route failed; trying another area.")

    def _remember_goal(self, x: float, y: float, failed: bool = False) -> None:
        now = time.monotonic()
        self._recent_goals = [
            (old_x, old_y, stamp, was_failed)
            for old_x, old_y, stamp, was_failed in self._recent_goals
            if now - stamp < (
                float(self.get_parameter("failed_goal_cooldown_sec").value)
                if was_failed else 8.0
            )
        ]
        self._recent_goals.append((x, y, now, failed))

    def _tick(self) -> None:
        if self._finished or self._goal_active or self._goal_pending:
            return
        grid = self._map
        if grid is None:
            self._publish_state("WAITING_FOR_MAP", "Waiting for the live SLAM map.")
            return
        if not self._action_client.server_is_ready():
            self._publish_state("WAITING_FOR_NAV2", "Waiting for Nav2 to become ready.")
            return

        robot = self._robot_pose()
        if robot is None:
            self._publish_state("WAITING_FOR_POSE", "Waiting for the SLAM map-to-robot transform.")
            return

        cells = np.asarray(grid.data, dtype=np.int16)
        free_cells = int(np.count_nonzero(
            (cells >= 0)
            & (cells <= int(self.get_parameter("free_threshold").value))
        ))
        minimum_known_free_cells = max(
            10,
            int(0.2 / (float(grid.info.resolution) ** 2)),
        )
        if free_cells < minimum_known_free_cells:
            self._no_frontier_count = 0
            self._publish_state("WAITING_FOR_MAP", "SLAM is still initializing the mapped area.")
            return

        goals = self._frontier_goals(grid)
        if not goals:
            if self._map_generation != self._last_no_frontier_generation:
                self._last_no_frontier_generation = self._map_generation
                self._no_frontier_count += 1
            confirmations = int(self.get_parameter("no_frontier_confirmations").value)
            if self._no_frontier_count >= confirmations:
                self._finished = True
                self._publish_state("COVERAGE_COMPLETE", "No unexplored frontier remains on the map.")
            else:
                self._publish_state("EXPLORING", "Checking the map for unexplored areas.")
            return

        self._no_frontier_count = 0
        now = time.monotonic()
        self._recent_goals = [
            (x, y, stamp, failed)
            for x, y, stamp, failed in self._recent_goals
            if now - stamp < (
                float(self.get_parameter("failed_goal_cooldown_sec").value)
                if failed else 8.0
            )
        ]
        available = [
            goal for goal in goals
            if all(
                math.hypot(goal[0] - x, goal[1] - y) > 0.45
                for x, y, _, _ in self._recent_goals
            )
        ]
        if not available:
            if any(failed for _, _, _, failed in self._recent_goals):
                self._publish_state("NEEDS_ATTENTION", "A frontier route failed; trying other areas.")
            else:
                self._publish_state("EXPLORING", "Updating the map around the latest frontier.")
            return

        target = min(
            available,
            key=lambda goal: math.hypot(goal[0] - robot[0], goal[1] - robot[1])
            - min(1.0, goal[3] * 0.05),
        )
        self._send_goal(target[0], target[1], target[2])


def main(args=None):
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
