import math

from hardware.patrol_obstacle_geometry import sonar_intersects_motion


def test_front_obstacle_in_swept_path_triggers():
    assert sonar_intersects_motion((0.15, 0, 0), 0.30, (0.15, 0, 0))


def test_rear_wall_does_not_block_forward_motion_with_small_turn():
    assert not sonar_intersects_motion((-0.15, 0, math.pi), 0.18, (0.15, 0, 0.15))


def test_side_wall_parallel_to_forward_motion_does_not_trigger():
    assert not sonar_intersects_motion((0, 0.15, math.pi / 2), 0.20, (0.15, 0, 0))


def test_rotation_toward_near_obstacle_triggers():
    assert sonar_intersects_motion((-0.15, 0, math.pi), 0.07, (0, 0, 0.5))


def test_invalid_geometry_is_conservatively_blocking():
    assert sonar_intersects_motion((0, 0, 0), math.nan, (0.15, 0, 0))
