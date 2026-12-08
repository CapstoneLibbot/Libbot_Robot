import json
import math
from pathlib import Path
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


def test_recorded_politics_shelf_scans_find_short_face():
    samples = json.loads((Path(__file__).parent / "fixtures" / "politics_shelf_lidar.json").read_text())
    assert len(samples) >= 3
    for sample in samples:
        sample["ranges"] = [value if value is not None else math.inf for value in sample["ranges"]]
        face = detect_shelf_face(SimpleNamespace(**sample), {"x": -0.1, "y": 0.0, "yaw": 0.0})
        assert 0.08 <= face["length_m"] < 0.12
        assert 0.37 <= face["clearance_m"] <= 0.43


@pytest.mark.parametrize("filename,minimum,maximum,max_errors", [
    ("technology_shelf_lidar.json", 0.50, 0.56, 1),
    ("technology_shelf_retry_lidar.json", 0.43, 0.48, 1),
    ("technology_shelf_retry2_lidar.json", 0.45, 0.50, 1),
    ("technology_shelf_endpoint_a_lidar.json", 0.39, 0.45, 1),
    ("technology_shelf_segment_lidar.json", 0.39, 0.43, 1),
    ("technology_shelf_segment2_lidar.json", 0.37, 0.42, 2),
    ("technology_shelf_segment3_lidar.json", 0.39, 0.43, 1),
    ("technology_shelf_segment4_lidar.json", 0.37, 0.43, 2),
])
def test_recorded_technology_shelf_uses_front_posts_instead_of_back_panel(filename, minimum, maximum, max_errors):
    samples = json.loads((Path(__file__).parent / "fixtures" / filename).read_text())
    assert len(samples) >= 3
    detected = 0
    for sample in samples:
        sample["ranges"] = [value if value is not None else math.inf for value in sample["ranges"]]
        try:
            face = detect_shelf_face(SimpleNamespace(**sample), {"x": -0.1, "y": 0.0, "yaw": 0.0})
        except ValueError as exc:
            assert str(exc) == "Multiple possible shelf faces"
            continue
        detected += 1
        assert minimum <= face["clearance_m"] <= maximum
    assert detected >= len(samples) - max_errors


def test_missing_second_post_does_not_select_the_rear_panel():
    sample = json.loads((Path(__file__).parent / "fixtures" / "technology_shelf_lidar.json").read_text())[1]
    ranges = []
    for i, value in enumerate(sample["ranges"]):
        if value is None:
            ranges.append(math.inf)
            continue
        angle = sample["angle_min"] + i * sample["angle_increment"]
        x, y = -0.1 + value * math.cos(angle), value * math.sin(angle)
        # Remove the right post while leaving the backing and left post.
        ranges.append(math.inf if 0.27 < y < 0.43 and x < 0.76 else value)
    sample["ranges"] = ranges
    with pytest.raises(ValueError, match="Multiple possible shelf faces"):
        detect_shelf_face(SimpleNamespace(**sample), {"x": -0.1, "y": 0.0, "yaw": 0.0})


@pytest.mark.parametrize("posts", [(-0.26, 0.0, 0.26), (-0.30, -0.10, 0.10, 0.30)])
def test_multiple_collinear_posts_form_one_shelf_front(posts):
    scan = SimpleNamespace(angle_min=-0.7, angle_increment=1.4 / 1080,
                           range_min=0.12, range_max=10.0, ranges=[])
    for i in range(1081):
        angle = scan.angle_min + i * scan.angle_increment
        post_y = 0.70 * math.tan(angle)
        distance = 0.70 if any(abs(post_y - position) < 0.025 for position in posts) else 0.875
        scan.ranges.append(distance / math.cos(angle))
    face = detect_shelf_face(scan, {"x": -0.1, "y": 0.0, "yaw": 0.0})
    assert face["clearance_m"] == pytest.approx(0.435, abs=0.005)


def test_locked_front_uses_matching_points_and_rejects_only_backing():
    scan = shelf_scan(distance=0.775, count=1081)
    for i, value in enumerate(scan.ranges):
        angle = scan.angle_min + i * scan.angle_increment
        if any(abs(0.70 * math.tan(angle) - p) < 0.025 for p in (-0.20, 0.20)):
            scan.ranges[i] = 0.70 / math.cos(angle)
    pose = {"x": -0.1, "y": 0.0, "yaw": 0.0}
    expected = {"normal_x": 1.0, "normal_y": 0.0, "line_distance_m": 0.60}
    assert detect_shelf_face(scan, pose, expected=expected)["clearance_m"] == pytest.approx(0.435, abs=0.005)
    with pytest.raises(ValueError, match="not visible"):
        detect_shelf_face(shelf_scan(distance=0.775, count=1081), pose, expected=expected)


def test_recorded_history_shelf_uses_fragmented_front_not_recessed_surface():
    samples = json.loads((Path(__file__).parent / "fixtures" / "history_shelf_lidar.json").read_text())
    for sample in samples:
        sample["ranges"] = [value if value is not None else math.inf for value in sample["ranges"]]
        face = detect_shelf_face(SimpleNamespace(**sample), {"x": -0.1, "y": 0.0, "yaw": 0.0})
        assert 0.28 <= face["clearance_m"] <= 0.36


def test_recorded_multishelf_history_front_beats_recessed_candidates():
    samples = json.loads((Path(__file__).parent / "fixtures" / "history_shelf_multishelf_failure.json").read_text())
    for sample in samples:
        sample["ranges"] = [value if value is not None else math.inf for value in sample["ranges"]]
        face = detect_shelf_face(SimpleNamespace(**sample), {"x": -0.1, "y": 0.0, "yaw": 0.0})
        assert 0.37 <= face["clearance_m"] <= 0.41
        assert abs(face["normal_y"]) < 0.12


def test_history_front_at_changed_robot_pose():
    sample = json.loads((Path(__file__).parent / "fixtures" / "history_shelf_lidar.json").read_text())[0]
    old = (-1.520441, 0.913107, 1.622579)
    new = (-1.564857, 0.873696, 1.444196)
    values = [math.inf] * len(sample["ranges"])
    amin, increment = sample["angle_min"], sample["angle_increment"]
    for i, distance in enumerate(sample["ranges"]):
        if distance is None or not math.isfinite(distance):
            continue
        angle = amin + i * increment
        x, y = -0.1 + distance * math.cos(angle), distance * math.sin(angle)
        wx = old[0] + math.cos(old[2]) * x - math.sin(old[2]) * y
        wy = old[1] + math.sin(old[2]) * x + math.cos(old[2]) * y
        dx, dy = wx - new[0], wy - new[1]
        x = math.cos(new[2]) * dx + math.sin(new[2]) * dy + 0.1
        y = -math.sin(new[2]) * dx + math.cos(new[2]) * dy
        index = round((math.atan2(y, x) - amin) / increment)
        if 0 <= index < len(values):
            values[index] = min(values[index], math.hypot(x, y))
    for i in range(1, len(values) - 1):
        if (not math.isfinite(values[i]) and math.isfinite(values[i - 1]) and math.isfinite(values[i + 1])
                and abs(values[i - 1] - values[i + 1]) < 0.04):
            values[i] = (values[i - 1] + values[i + 1]) / 2
    sample["ranges"] = values
    face = detect_shelf_face(SimpleNamespace(**sample), {"x": -0.1, "y": 0.0, "yaw": 0.0})
    assert 0.32 <= face["clearance_m"] <= 0.37
