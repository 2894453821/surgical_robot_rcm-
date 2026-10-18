#!/usr/bin/env python3
"""Pure pose-comparison logic used by the ROS hardware preflight gate."""

from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np


def wrapped_joint_error(actual: Sequence[float], reference: Sequence[float]) -> np.ndarray:
    """Return the signed shortest angular distance actual-reference."""
    actual_array = np.asarray(actual, dtype=float)
    reference_array = np.asarray(reference, dtype=float)
    if actual_array.shape != reference_array.shape:
        raise ValueError("actual and reference joint arrays must have the same shape")
    if not np.isfinite(actual_array).all() or not np.isfinite(reference_array).all():
        raise ValueError("joint arrays must contain only finite values")
    return (actual_array - reference_array + np.pi) % (2.0 * np.pi) - np.pi


@dataclass(frozen=True)
class GateResult:
    ready: bool
    within_tolerance: bool
    joint_error: np.ndarray
    maximum_error_rad: float
    stable_elapsed_s: float


class PoseGate:
    """Require all joints to remain within tolerance for a continuous interval."""

    def __init__(self, reference: Sequence[float], tolerance: Sequence[float],
                 stable_duration_s: float) -> None:
        self.reference = np.asarray(reference, dtype=float)
        tolerance_array = np.asarray(tolerance, dtype=float)
        if tolerance_array.ndim == 0:
            tolerance_array = np.full(self.reference.shape, float(tolerance_array))
        if tolerance_array.shape != self.reference.shape:
            raise ValueError("joint tolerance must be a scalar or match the reference shape")
        if (not np.isfinite(self.reference).all()
                or not np.isfinite(tolerance_array).all()
                or np.any(tolerance_array <= 0.0)):
            raise ValueError("reference and positive tolerances must be finite")
        if not np.isfinite(stable_duration_s) or stable_duration_s < 0.0:
            raise ValueError("stable duration must be finite and nonnegative")
        self.tolerance = tolerance_array
        self.stable_duration_s = float(stable_duration_s)
        self._stable_since: Optional[float] = None

    def reset(self) -> None:
        self._stable_since = None

    def update(self, actual: Sequence[float], now_s: float,
               extra_condition: bool = True) -> GateResult:
        error = wrapped_joint_error(actual, self.reference)
        within = bool(np.all(np.abs(error) <= self.tolerance) and extra_condition)
        if within:
            if self._stable_since is None:
                self._stable_since = float(now_s)
            elapsed = max(0.0, float(now_s) - self._stable_since)
        else:
            self._stable_since = None
            elapsed = 0.0
        return GateResult(
            ready=within and elapsed >= self.stable_duration_s,
            within_tolerance=within,
            joint_error=error,
            maximum_error_rad=float(np.max(np.abs(error))),
            stable_elapsed_s=elapsed,
        )

