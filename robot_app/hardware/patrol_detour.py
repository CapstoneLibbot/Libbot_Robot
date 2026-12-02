"""Conservative footprint checks for a proposed patrol path."""

import math


def is_detour_safe(points, grid, obstacle_arcs, margin=0.01):
    """Check the padded rectangular footprint throughout translation and rotation.

    Points contain x, y and optionally yaw. Occupied or unknown grid squares
    and measured sonar arcs must not intersect the footprint. Extra margin
    covers map discretization and limited measurement uncertainty.
    """
    if len(points) < 2 or not obstacle_arcs or margin < 0:
        return False
    try:
        resolution = float(grid.info.resolution)
        width, height = int(grid.info.width), int(grid.info.height)
        ox, oy = grid.info.origin.position.x, grid.info.origin.position.y
        if resolution <= 0 or width <= 0 or height <= 0 or len(grid.data) != width * height:
            return False
        orientation = grid.info.origin.orientation
        if abs(orientation.z) > 1e-6 or abs(abs(orientation.w) - 1.0) > 1e-6:
            return False
        arcs = []
        for sx, sy, yaw, distance, half_fov in obstacle_arcs:
            if not all(math.isfinite(v) for v in (sx, sy, yaw, distance, half_fov)) or distance <= 0:
                return False
            for i in range(25):
                angle = yaw - half_fov + 2 * half_fov * i / 24
                arcs.append((sx + distance * math.cos(angle), sy + distance * math.sin(angle)))
        hx, hy = 0.18 + margin, 0.1975 + margin
        half_cell = resolution / 2
        cells = math.ceil((math.hypot(hx, hy) + half_cell * math.sqrt(2)) / resolution)
        previous = None
        for point in points:
            px, py = point[:2]
            yaw = point[2] if len(point) > 2 else 0.0
            if not all(math.isfinite(v) for v in (px, py, yaw)):
                return False
            delta_yaw = math.atan2(math.sin(yaw - previous[2]), math.cos(yaw - previous[2])) if previous else 0.0
            distance = math.hypot(px - previous[0], py - previous[1]) if previous else 0.0
            count = max(1, math.ceil(distance / (resolution / 2)), math.ceil(abs(delta_yaw) / math.radians(5)))
            for step in range(1, count + 1):
                x = previous[0] + (px - previous[0]) * step / count if previous else px
                y = previous[1] + (py - previous[1]) * step / count if previous else py
                a = previous[2] + delta_yaw * step / count if previous else yaw
                c, s = math.cos(a), math.sin(a)
                for ax, ay in arcs:
                    dx, dy = ax - x, ay - y
                    lx, ly = c * dx + s * dy, -s * dx + c * dy
                    if math.hypot(max(abs(lx) - hx, 0), max(abs(ly) - hy, 0)) <= 0.05:
                        return False
                ix, iy = math.floor((x - ox) / resolution), math.floor((y - oy) / resolution)
                if ix - cells < 0 or iy - cells < 0 or ix + cells >= width or iy + cells >= height:
                    return False
                if grid.data[iy * width + ix] < 0 or grid.data[iy * width + ix] >= 99:
                    return False
                for gy in range(iy - cells, iy + cells + 1):
                    for gx in range(ix - cells, ix + cells + 1):
                        value = grid.data[gy * width + gx]
                        if 0 <= value < 100:
                            continue
                        dx = ox + (gx + 0.5) * resolution - x
                        dy = oy + (gy + 0.5) * resolution - y
                        lx, ly = c * dx + s * dy, -s * dx + c * dy
                        # Separating-axis test: rotated footprint vs grid square.
                        if (abs(lx) <= hx + half_cell * (abs(c) + abs(s))
                                and abs(ly) <= hy + half_cell * (abs(c) + abs(s))
                                and abs(dx) <= hx * abs(c) + hy * abs(s) + half_cell
                                and abs(dy) <= hx * abs(s) + hy * abs(c) + half_cell):
                            return False
            previous = (px, py, yaw)
        return True
    except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
        return False
