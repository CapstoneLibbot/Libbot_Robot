"""Conservative checks for a proposed patrol path before it is executed."""

import math


def is_detour_safe(points, grid, obstacle_arcs, radius=0.28):
    """Reject paths near the sonar arcs, lethal cells, unknown cells or map edge.

    The circular envelope is deliberately conservative for LiBot's rectangular
    36 x 39.5 cm padded footprint. A valid check is not a guarantee of safety.
    """
    if len(points) < 2 or not obstacle_arcs or radius <= 0:
        return False
    try:
        resolution = float(grid.info.resolution)
        width, height = int(grid.info.width), int(grid.info.height)
        ox, oy = grid.info.origin.position.x, grid.info.origin.position.y
        if resolution <= 0 or width <= 0 or height <= 0 or len(grid.data) != width * height:
            return False
        if abs(grid.info.origin.orientation.z) > 1e-6 or abs(grid.info.origin.orientation.w - 1.0) > 1e-6:
            return False
        arcs = []
        for sx, sy, yaw, distance, half_fov in obstacle_arcs:
            if not all(math.isfinite(v) for v in (sx, sy, yaw, distance, half_fov)) or distance <= 0:
                return False
            for i in range(13):
                angle = yaw - half_fov + 2 * half_fov * i / 12
                arcs.append((sx + distance * math.cos(angle), sy + distance * math.sin(angle)))
        cells = int(math.ceil(radius / resolution))
        expanded_radius = radius + resolution * math.sqrt(2) / 2
        previous = None
        for px, py in points:
            if not math.isfinite(px) or not math.isfinite(py):
                return False
            count = max(1, math.ceil(math.hypot(px - previous[0], py - previous[1]) / (resolution / 2))) if previous else 1
            for step in range(1, count + 1):
                x = previous[0] + (px - previous[0]) * step / count if previous else px
                y = previous[1] + (py - previous[1]) * step / count if previous else py
                if any(math.hypot(x - ax, y - ay) <= expanded_radius for ax, ay in arcs):
                    return False
                ix, iy = math.floor((x - ox) / resolution), math.floor((y - oy) / resolution)
                if ix - cells < 0 or iy - cells < 0 or ix + cells >= width or iy + cells >= height:
                    return False
                if grid.data[iy * width + ix] < 0 or grid.data[iy * width + ix] >= 99:
                    return False
                for gy in range(iy - cells, iy + cells + 1):
                    for gx in range(ix - cells, ix + cells + 1):
                        wx, wy = ox + (gx + 0.5) * resolution, oy + (gy + 0.5) * resolution
                        if math.hypot(wx - x, wy - y) <= expanded_radius:
                            value = grid.data[gy * width + gx]
                            if value < 0 or value >= 100:
                                return False
            previous = (px, py)
        return True
    except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
        return False
