"""Estimate a forward-facing shelf line from timestamped LiDAR points."""
from __future__ import annotations

import math
import statistics
from typing import Any


FOOTPRINT = ((0.165, 0.1825), (0.165, -0.1825), (-0.165, -0.1825), (-0.165, 0.1825))


def _fragmented_front(groups, footprint):
    """Find a near, well-supported line spanning both sides of the robot."""
    limit = max(abs(y) for _, y in footprint) + 0.12
    points = [(x, y, index) for index, group in enumerate(groups) for x, y in group if abs(y) <= limit]
    hypotheses = []
    for degrees in range(-12, 13, 3):
        angle = math.radians(degrees)
        nx, ny = math.cos(angle), math.sin(angle)
        projected = [(nx * x + ny * y, -ny * x + nx * y, index) for x, y, index in points]
        for step in range(25, 91):
            center = step * 0.01
            matched = [(d, y, index) for d, y, index in projected if abs(d - center) <= 0.015]
            if len(matched) < 30 or len({p[2] for p in matched}) < 3:
                continue
            left = {p[2] for p in matched if p[1] < -0.12}
            right = {p[2] for p in matched if p[1] > 0.12}
            if not left or not right or not any(a != b for a in left for b in right):
                continue
            span = max(p[1] for p in matched) - min(p[1] for p in matched)
            if span < 0.25:
                continue
            distance = statistics.median(p[0] for p in matched)
            clearance = distance - max(nx * x + ny * y for x, y in footprint)
            if 0.10 <= clearance <= 0.75:
                hypotheses.append((len(matched), {"normal_x": nx, "normal_y": ny,
                                                   "line_distance_m": distance, "clearance_m": clearance,
                                                   "length_m": span}))
    if not hypotheses:
        return None
    nearest = min(face["line_distance_m"] for _, face in hypotheses)
    front = [(score, face) for score, face in hypotheses if face["line_distance_m"] <= nearest + 0.04]
    score, chosen = max(front, key=lambda item: item[0])
    if any(count >= score * 0.8 and 0.06 < face["line_distance_m"] - chosen["line_distance_m"] < 0.12
           for count, face in hypotheses):
        raise ValueError("Multiple possible shelf faces")
    return chosen


def _front_post_face(groups, backing, footprint):
    """Fit the shelf front from short post returns bracketing its backing."""
    pieces = []
    for points in groups:
        if len(points) < 5:
            continue
        ys = [p[1] for p in points]
        xs = [p[0] for p in points]
        span = max(ys) - min(ys)
        if 0.018 <= span <= 0.075 and max(xs) - min(xs) <= 0.05:
            pieces.append((sum(xs) / len(xs), sum(ys) / len(ys), points))
        elif span <= 0.08 and max(xs) - min(xs) >= 0.08:
            # At a shelf edge a post can merge with the side surface. Keep
            # its near end, not the points extending back towards the panel.
            edge = [point for point in points if point[0] <= min(xs) + 0.04]
            if len(edge) >= 5:
                pieces.append((sum(x for x, _ in edge) / len(edge),
                               sum(y for _, y in edge) / len(edge), edge))
    possible = []
    for i, (x1, y1, p1) in enumerate(pieces):
        for x2, y2, p2 in pieces[i + 1:]:
            separation = abs(y1 - y2)
            if separation < 0.15 or abs(x1 - x2) > min(0.12, separation * math.tan(math.radians(15)) + 0.02):
                continue
            mid = (backing["min_y"] + backing["max_y"]) / 2
            if not min(y1, y2) < mid < max(y1, y2):
                continue
            if (abs(min(y1, y2) - backing["min_y"]) > 0.12
                    or abs(max(y1, y2) - backing["max_y"]) > 0.12):
                continue
            points = p1 + p2
            cx = sum(x for x, _ in points) / len(points)
            cy = sum(y for _, y in points) / len(points)
            xx = sum((x - cx) ** 2 for x, _ in points)
            yy = sum((y - cy) ** 2 for _, y in points)
            xy = sum((x - cx) * (y - cy) for x, y in points)
            tangent = 0.5 * math.atan2(2 * xy, xx - yy)
            tx, ty = math.cos(tangent), math.sin(tangent)
            nx, ny = ty, -tx
            if nx < 0:
                nx, ny = -nx, -ny
            residual = math.sqrt(sum(((x - cx) * nx + (y - cy) * ny) ** 2 for x, y in points) / len(points))
            distance = nx * cx + ny * cy
            clearance = distance - max(nx * x + ny * y for x, y in footprint)
            if (nx >= math.cos(math.radians(15)) and residual <= 0.015
                    and abs(ny - backing["normal_y"]) <= 0.15
                    and 0.10 <= clearance <= 0.75
                    and backing["line_distance_m"] - distance >= 0.08):
                possible.append({"clearance_m": clearance, "normal_x": nx, "normal_y": ny,
                                 "line_distance_m": distance, "length_m": abs(y1 - y2)})
    if not possible:
        return None
    reference = possible[0]
    if any(abs(item["line_distance_m"] - reference["line_distance_m"]) > 0.02
           or abs(item["normal_y"] - reference["normal_y"]) > 0.1 for item in possible[1:]):
        raise ValueError("Multiple possible shelf faces")
    # Different pairs can describe the same physical front. Use the more
    # conservative clearance when their lines agree.
    return min(possible, key=lambda item: item["clearance_m"])


def detect_shelf_face(scan: Any, sensor_pose: dict, footprint=FOOTPRINT, expected=None) -> dict:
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

    if expected is not None:
        nx, ny, expected_distance = (float(expected[k]) for k in ("normal_x", "normal_y", "line_distance_m"))
        matched = [(x, y) for points in groups for x, y in points
                   if abs(nx * x + ny * y - expected_distance) <= 0.055]
        along = [-ny * x + nx * y for x, y in matched]
        if len(matched) < 8 or max(along) - min(along) < 0.08:
            raise ValueError("Shelf face is not visible with sufficient LiDAR points")
        distance = statistics.median(nx * x + ny * y for x, y in matched)
        clearance = distance - max(nx * x + ny * y for x, y in footprint)
        if not 0.10 <= clearance <= 0.75:
            raise ValueError("Shelf face is not visible with sufficient LiDAR points")
        return {"clearance_m": clearance, "normal_x": nx, "normal_y": ny,
                "line_distance_m": distance, "length_m": max(along) - min(along)}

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
        min_y, max_y = min(y for _, y in points), max(y for _, y in points)
        # A separate surface well outside the robot's front is not a face
        # across the path of the robot at this scan position.
        if min_y > max(y for _, y in footprint) + 0.08 or max_y < min(y for _, y in footprint) - 0.08:
            continue
        # Real shelves can be fragmented by uprights and books at scan height.
        # Alignment still requires consistent measurements across multiple scans.
        if length >= 0.08 and residual <= 0.025 and 0.10 <= clearance <= 0.75:
            candidates.append({"clearance_m": clearance, "normal_x": nx, "normal_y": ny,
                               "line_distance_m": distance, "length_m": length,
                               "min_y": min_y, "max_y": max_y})
    if not candidates:
        fragmented = _fragmented_front(groups, footprint)
        if fragmented is not None:
            return fragmented
        raise ValueError("Shelf face is not visible with sufficient LiDAR points")
    # Separate parallel surfaces cannot safely be identified as this shelf.
    candidates.sort(key=lambda item: item["clearance_m"])
    if any(abs(item["line_distance_m"] - candidates[0]["line_distance_m"]) > 0.06 for item in candidates[1:]):
        centered = [item for item in candidates if item["min_y"] <= 0.025 and item["max_y"] >= -0.025]
        # A unique closest face directly in front of the robot can be
        # distinguished from a separate, recessed surface off to the side.
        if len(centered) != 1 or centered[0] is not candidates[0]:
            fragmented = _fragmented_front(groups, footprint)
            if (fragmented is not None
                    and fragmented["line_distance_m"] <= candidates[0]["line_distance_m"] + 0.04):
                return fragmented
            raise ValueError("Multiple possible shelf faces")
        candidates = centered
    selected = max(candidates, key=lambda item: item["length_m"])
    front = _front_post_face(groups, selected, footprint)
    if front is None:
        # Do not drive toward a rear panel while a closer, narrow return could
        # be a shelf post or an obstacle whose front cannot yet be confirmed.
        for points in groups:
            if len(points) < 5:
                continue
            ys = [y for _, y in points]
            xs = [x for x, _ in points]
            if (0.018 <= max(ys) - min(ys) <= 0.075
                    and max(xs) - min(xs) <= 0.05
                    and min(ys) <= 0.22 and max(ys) >= -0.22
                    and sum(x for x in xs) / len(xs) < selected["line_distance_m"] - 0.08):
                fragmented = _fragmented_front(groups, footprint)
                if (fragmented is not None
                        and fragmented["line_distance_m"] < selected["line_distance_m"] - 0.06):
                    return fragmented
                raise ValueError("Multiple possible shelf faces")
    return front or selected
