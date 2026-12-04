"""Estimate a forward-facing shelf line from timestamped LiDAR points."""
from __future__ import annotations

import math
from typing import Any


FOOTPRINT = ((0.165, 0.1825), (0.165, -0.1825), (-0.165, -0.1825), (-0.165, 0.1825))


def detect_shelf_face(scan: Any, sensor_pose: dict, footprint=FOOTPRINT) -> dict:
    """Return clearance to the robot polygon; reject weak/ambiguous lines."""
    x0, y0, yaw = (float(sensor_pose[key]) for key in ("x", "y", "yaw"))
    if not all(math.isfinite(value) for value in (x0, y0, yaw)):
        raise ValueError("Invalid LiDAR transform")
    groups: list[list[tuple[float, float]]] = []
    group: list[tuple[float, float]] = []
    previous_index = -2
    for index, value in enumerate(scan.ranges):
        distance = float(value)
        angle = float(scan.angle_min) + index * float(scan.angle_increment) + yaw
        if not math.isfinite(distance) or not scan.range_min <= distance <= min(scan.range_max, 1.5):
            continue
        x, y = x0 + distance * math.cos(angle), y0 + distance * math.sin(angle)
        if x <= 0 or abs(math.atan2(y, x)) > math.radians(55):
            continue
        if group and (index != previous_index + 1 or math.dist((x, y), group[-1]) > 0.12):
            groups.append(group)
            group = []
        group.append((x, y))
        previous_index = index
    if group:
        groups.append(group)

    candidates = []
    for points in groups:
        if len(points) < 5:
            continue
        cx = sum(p[0] for p in points) / len(points)
        cy = sum(p[1] for p in points) / len(points)
        xx = sum((p[0] - cx) ** 2 for p in points)
        yy = sum((p[1] - cy) ** 2 for p in points)
        xy = sum((p[0] - cx) * (p[1] - cy) for p in points)
        tangent = 0.5 * math.atan2(2 * xy, xx - yy)
        tx, ty = math.cos(tangent), math.sin(tangent)
        nx, ny = ty, -tx
        if nx < 0:
            nx, ny = -nx, -ny
        if nx < math.cos(math.radians(25)):
            continue
        projections = [(x - cx) * tx + (y - cy) * ty for x, y in points]
        length = max(projections) - min(projections)
        residual = math.sqrt(sum(((x - cx) * nx + (y - cy) * ny) ** 2 for x, y in points) / len(points))
        distance = nx * cx + ny * cy
        clearance = distance - max(nx * x + ny * y for x, y in footprint)
        # Real shelves can be fragmented by uprights and books at scan height.
        # Alignment still requires consistent measurements across multiple scans.
        if length >= 0.08 and residual <= 0.025 and 0.10 <= clearance <= 0.75:
            candidates.append({"clearance_m": clearance, "normal_x": nx, "normal_y": ny,
                               "line_distance_m": distance, "length_m": length})
    if not candidates:
        raise ValueError("Shelf face is not visible with sufficient LiDAR points")
    # Separate parallel surfaces cannot safely be identified as this shelf.
    candidates.sort(key=lambda item: item["clearance_m"])
    if any(abs(item["line_distance_m"] - candidates[0]["line_distance_m"]) > 0.06 for item in candidates[1:]):
        raise ValueError("Multiple possible shelf faces")
    return max(candidates, key=lambda item: item["length_m"])
