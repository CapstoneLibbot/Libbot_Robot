"""Conservative, report-only LiDAR comparison against a static map and route."""
from __future__ import annotations

import math
from typing import Any


def _distance_to_segment(x: float, y: float, a: dict, b: dict) -> float:
    dx, dy = b["x"] - a["x"], b["y"] - a["y"]
    length2 = dx * dx + dy * dy
    t = max(0.0, min(1.0, ((x - a["x"]) * dx + (y - a["y"]) * dy) / length2)) if length2 else 0.0
    return math.hypot(x - a["x"] - t * dx, y - a["y"] - t * dy)


def find_new_obstacle(scan: Any, grid: dict, route: list[dict], sensor_pose: dict,
                      robot_pose: dict, *, margin_m: float = 0.15,
                      corridor_m: float = 0.32, max_range_m: float = 2.0) -> dict | None:
    """Return a supported cluster on the remaining route, or None.

    Unknown or out-of-map cells are not considered evidence of a new object.
    The separate collision protection must continue to consume raw sensors.
    """
    resolution = float(grid["resolution"])
    width, height = int(grid["width"]), int(grid["height"])
    cells = grid["data"]
    if resolution <= 0 or width <= 0 or height <= 0 or len(cells) != width * height or len(route) < 2:
        raise ValueError("Invalid static map or route")
    closest = min(range(len(route)), key=lambda i: math.hypot(route[i]["x"] - robot_pose["x"], route[i]["y"] - robot_pose["y"]))
    if math.hypot(route[closest]["x"] - robot_pose["x"], route[closest]["y"] - robot_pose["y"]) > 0.75:
        raise ValueError("Robot is not near the current route")
    route = [{"x": robot_pose["x"], "y": robot_pose["y"]}] + route[closest:]
    # Compare only the upcoming section that can intersect the scan horizon.
    route_horizon = [route[0]]
    travelled = 0.0
    for point in route[1:]:
        previous = route_horizon[-1]
        travelled += math.hypot(point["x"] - previous["x"], point["y"] - previous["y"])
        route_horizon.append(point)
        if travelled >= max_range_m + corridor_m + 0.5:
            break
    route = route_horizon
    origin_yaw = float(grid.get("origin_yaw", 0.0))
    co, so = math.cos(origin_yaw), math.sin(origin_yaw)
    radius = math.ceil(margin_m / resolution)
    candidates = []
    for index, raw in enumerate(scan.ranges):
        distance = float(raw)
        if not math.isfinite(distance) or not scan.range_min <= distance <= min(scan.range_max, max_range_m):
            continue
        angle = sensor_pose["yaw"] + float(scan.angle_min) + index * float(scan.angle_increment)
        x = sensor_pose["x"] + distance * math.cos(angle)
        y = sensor_pose["y"] + distance * math.sin(angle)
        if min(_distance_to_segment(x, y, a, b) for a, b in zip(route, route[1:])) > corridor_m:
            continue
        dx, dy = x - grid["origin_x"], y - grid["origin_y"]
        mx, my = math.floor((co * dx + so * dy) / resolution), math.floor((-so * dx + co * dy) / resolution)
        if not (0 <= mx < width and 0 <= my < height) or not 0 <= cells[my * width + mx] <= 20:
            continue
        uncertain = False
        for iy in range(my - radius, my + radius + 1):
            for ix in range(mx - radius, mx + radius + 1):
                if math.hypot(ix - mx, iy - my) * resolution > margin_m + 1e-9:
                    continue
                if not (0 <= ix < width and 0 <= iy < height) or not 0 <= cells[iy * width + ix] <= 20:
                    uncertain = True
                    break
            if uncertain:
                break
        if not uncertain:
            candidates.append((index, x, y))
    # Neighboring beams prevent a single noisy return from starting a report.
    for a, b in zip(candidates, candidates[1:]):
        if b[0] == a[0] + 1 and math.hypot(b[1] - a[1], b[2] - a[2]) <= 0.20:
            return {"x": (a[1] + b[1]) / 2, "y": (a[2] + b[2]) / 2}
    return None
