"""Conservative sonar-versus-motion checks in the robot's base frame."""

import math


def sonar_intersects_motion(sensor_pose, distance, command, horizon=2.0):
    """Predict whether a sonar arc intersects the swept padded footprint.

    The ultrasonic return can originate anywhere on the configured 30-degree
    arc; this is a collision heuristic, not a replacement for Nav2 safety.
    """
    try:
        sx, sy, sensor_yaw = sensor_pose
        vx, vy, wz = command
        if not all(math.isfinite(v) for v in (sx, sy, sensor_yaw, distance, vx, vy, wz, horizon)):
            return True
        if distance <= 0 or horizon <= 0:
            return True
        arcs = [
            (sx + distance * math.cos(sensor_yaw + math.radians(-15 + 30 * i / 24)),
             sy + distance * math.sin(sensor_yaw + math.radians(-15 + 30 * i / 24)))
            for i in range(25)
        ]
        # Nav2 padded footprint plus 5 cm sonar/pose uncertainty.
        hx, hy, margin = 0.18, 0.1975, 0.05
        for index in range(21):
            t = horizon * index / 20
            angle = wz * t
            if abs(wz) < 1e-4:
                x, y = vx * t, vy * t
            else:
                x = (vx * math.sin(angle) + vy * (math.cos(angle) - 1)) / wz
                y = (vx * (1 - math.cos(angle)) + vy * math.sin(angle)) / wz
            c, s = math.cos(angle), math.sin(angle)
            for ax, ay in arcs:
                dx, dy = ax - x, ay - y
                lx, ly = c * dx + s * dy, -s * dx + c * dy
                if math.hypot(max(abs(lx) - hx, 0), max(abs(ly) - hy, 0)) <= margin:
                    return True
        return False
    except (TypeError, ValueError, OverflowError):
        return True
