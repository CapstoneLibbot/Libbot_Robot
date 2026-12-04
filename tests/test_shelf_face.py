import math
from types import SimpleNamespace

import pytest

from hardware.shelf_face import detect_shelf_face


def shelf_scan(distance=0.565, slope=0.0, count=121):
    start, increment = -0.6, 1.2 / (count - 1)
    ranges = []
    for i in range(count):
        angle = start + i * increment
        # The scanner is 10 cm behind base_footprint; x = distance + slope*y.
        denominator = math.cos(angle) - slope * math.sin(angle)
        ranges.append((distance + 0.1) / denominator if denominator > 0 else math.inf)
    return SimpleNamespace(ranges=ranges, angle_min=start, angle_increment=increment,
                           range_min=0.12, range_max=10.0)


def test_front_clearance_uses_footprint_and_lidar_offset():
    result = detect_shelf_face(shelf_scan(), {"x": -0.1, "y": 0.0, "yaw": 0.0})
    assert result["clearance_m"] == pytest.approx(0.4, abs=0.001)


def test_tilted_face_uses_nearest_corner():
    result = detect_shelf_face(shelf_scan(slope=0.1), {"x": -0.1, "y": 0.0, "yaw": 0.0})
    expected = 0.565 / math.sqrt(1.01) - (0.165 + 0.1 * 0.1825) / math.sqrt(1.01)
    assert result["clearance_m"] == pytest.approx(expected, abs=0.002)


def test_missing_returns_and_two_distinct_parallel_faces_are_rejected():
    scan = shelf_scan()
    scan.ranges = [math.inf] * len(scan.ranges)
    with pytest.raises(ValueError, match="not visible"):
        detect_shelf_face(scan, {"x": -0.1, "y": 0.0, "yaw": 0.0})
    a, b = shelf_scan(0.50), shelf_scan(0.70)
    a.ranges = [value if i < 48 else (math.inf if i < 73 else b.ranges[i]) for i, value in enumerate(a.ranges)]
    with pytest.raises(ValueError, match="Multiple"):
        detect_shelf_face(a, {"x": -0.1, "y": 0.0, "yaw": 0.0})


def test_short_flat_shelf_fragment_is_detected_but_tiny_fragment_is_rejected():
    scan = shelf_scan(count=1081)
    # Around 10 cm of the flat face is visible, as measured at the real shelf.
    scan.ranges = [value if abs(i - 540) <= 68 else math.inf for i, value in enumerate(scan.ranges)]
    face = detect_shelf_face(scan, {"x": -0.1, "y": 0.0, "yaw": 0.0})
    assert 0.08 <= face["length_m"] < 0.12
    assert face["clearance_m"] == pytest.approx(0.4, abs=0.001)
    scan.ranges = [value if abs(i - 540) <= 20 else math.inf for i, value in enumerate(scan.ranges)]
    with pytest.raises(ValueError, match="not visible"):
        detect_shelf_face(scan, {"x": -0.1, "y": 0.0, "yaw": 0.0})
