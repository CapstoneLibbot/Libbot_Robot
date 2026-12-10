from __future__ import annotations

import math
import threading
import time
from typing import Any, Dict, Optional


class LocalizationService:
    """Manages AMCL localization state, stability checks, and global localization recovery."""

    MIN_STABLE_SAMPLES = 3
    MAX_XY_VARIANCE = 0.08
    MAX_YAW_VARIANCE = 0.08
    MAX_SAMPLE_POSITION_SPREAD_M = 0.10
    MAX_SAMPLE_YAW_SPREAD_RAD = 0.15
    GLOBAL_RECOVERY_REQUIRED_SAMPLES = 5

    def __init__(
        self,
        *,
        min_stable_samples: int = MIN_STABLE_SAMPLES,
        max_xy_variance: float = MAX_XY_VARIANCE,
        max_yaw_variance: float = MAX_YAW_VARIANCE,
        max_position_spread_m: float = MAX_SAMPLE_POSITION_SPREAD_M,
        max_yaw_spread_rad: float = MAX_SAMPLE_YAW_SPREAD_RAD,
    ) -> None:
        self._min_stable_samples = min_stable_samples
        self._max_xy_variance = max_xy_variance
        self._max_yaw_variance = max_yaw_variance
        self._max_position_spread_m = max_position_spread_m
        self._max_yaw_spread_rad = max_yaw_spread_rad

        self._lock = threading.Lock()
        self._state = "UNLOCALIZED"
        self._samples: list[Dict[str, float]] = []
        self._last_recovery_monotonic = 0.0
        self._global_loc_client: Any = None
        self._global_recovery_candidate_samples = 0

    @property
    def state(self) -> str:
        with self._lock:
            return self._state

    def set_state(self, state: str) -> None:
        with self._lock:
            self._state = state

    def bind_global_localization_client(self, client: Any) -> None:
        with self._lock:
            self._global_loc_client = client

    def reset_samples(self) -> None:
        with self._lock:
            self._samples.clear()
            self._global_recovery_candidate_samples = 0

    def record_amcl_sample(
        self,
        *,
        x: float,
        y: float,
        yaw: float,
        cov_x: float,
        cov_y: float,
        cov_yaw: float,
    ) -> None:
        with self._lock:
            self._samples.append({
                "x": float(x),
                "y": float(y),
                "yaw": float(yaw),
                "cov_x": float(cov_x),
                "cov_y": float(cov_y),
                "cov_yaw": float(cov_yaw),
            })
            if len(self._samples) > max(self._min_stable_samples * 4, 20):
                self._samples = self._samples[-self._min_stable_samples * 2:]

    def is_window_stable(self, samples: Optional[list[Dict[str, float]]] = None) -> bool:
        with self._lock:
            source = list(self._samples if samples is None else samples)
        if len(source) < self._min_stable_samples:
            return False
        window = source[-self._min_stable_samples:]
        for sample in window:
            if not all(
                math.isfinite(float(sample[key]))
                for key in ("x", "y", "yaw", "cov_x", "cov_y", "cov_yaw")
            ):
                return False
            if (
                sample["cov_x"] < 0.0
                or sample["cov_y"] < 0.0
                or sample["cov_yaw"] < 0.0
                or sample["cov_x"] > self._max_xy_variance
                or sample["cov_y"] > self._max_xy_variance
                or sample["cov_yaw"] > self._max_yaw_variance
            ):
                return False

        max_position_spread = max(
            math.hypot(first["x"] - second["x"], first["y"] - second["y"])
            for idx, first in enumerate(window)
            for second in window[idx + 1:]
        )
        max_yaw_spread = max(
            abs(math.atan2(
                math.sin(first["yaw"] - second["yaw"]),
                math.cos(first["yaw"] - second["yaw"]),
            ))
            for idx, first in enumerate(window)
            for second in window[idx + 1:]
        )
        return (
            max_position_spread <= self._max_position_spread_m
            and max_yaw_spread <= self._max_yaw_spread_rad
        )

    def needs_global_recovery(self, *, cov_x: float, cov_y: float, cov_yaw: float) -> bool:
        return (
            cov_x > self._max_xy_variance * 4.0
            or cov_y > self._max_xy_variance * 4.0
            or cov_yaw > self._max_yaw_variance * 4.0
        )

    def should_trigger_global_recovery(
        self,
        *,
        cov_x: float,
        cov_y: float,
        cov_yaw: float,
    ) -> bool:
        """Require persistent AMCL uncertainty before randomizing its particles."""
        if not self.needs_global_recovery(cov_x=cov_x, cov_y=cov_y, cov_yaw=cov_yaw):
            with self._lock:
                self._global_recovery_candidate_samples = 0
            return False

        with self._lock:
            self._global_recovery_candidate_samples += 1
            return self._global_recovery_candidate_samples >= self.GLOBAL_RECOVERY_REQUIRED_SAMPLES

    def trigger_global_localization(self, *, cooldown_sec: float = 10.0) -> bool:
        now = time.monotonic()
        with self._lock:
            if self._global_loc_client is None:
                return False
            if now - self._last_recovery_monotonic < cooldown_sec:
                return False
            self._last_recovery_monotonic = now
            client = self._global_loc_client
        try:
            if hasattr(client, "wait_for_service") and not client.wait_for_service(timeout_sec=1.0):
                return False
            from std_srvs.srv import Empty
            client.call_async(Empty.Request())
            self.reset_samples()
            self.set_state("LOCALIZING")
            return True
        except Exception:
            return False
