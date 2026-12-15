"""Multi-frame target tracker fusing world ENU observations into locked target positions."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from .square_detector import DetectedTargetKind


@dataclass(frozen=True)
class LockedTarget:
    kind: DetectedTargetKind
    east: float
    north: float
    confidence: float
    observations: int
    locked: bool


class TargetTracker:
    """Requires N consistent world-frame sightings before locking a competition target."""

    def __init__(
        self,
        min_confirmations: int = 4,
        max_cluster_radius_m: float = 3.0,
        window_size: int = 15,
    ) -> None:
        self._min_confirmations = min_confirmations
        self._max_radius = max_cluster_radius_m
        self._samples: dict[DetectedTargetKind, deque[tuple[float, float, float]]] = {
            DetectedTargetKind.BLUE_SQUARE_2X2: deque(maxlen=window_size),
            DetectedTargetKind.RED_SQUARE_1X1: deque(maxlen=window_size),
        }
        self._locked: dict[DetectedTargetKind, LockedTarget] = {}

    def update(
        self,
        kind: DetectedTargetKind,
        east: float,
        north: float,
        confidence: float,
    ) -> LockedTarget:
        buf = self._samples[kind]
        if buf:
            med_e = float(np.median([s[0] for s in buf]))
            med_n = float(np.median([s[1] for s in buf]))
            if math.hypot(east - med_e, north - med_n) > self._max_radius:
                if kind in self._locked:
                    return self._locked[kind]
                buf.clear()

        buf.append((east, north, confidence))
        med_e = float(np.median([s[0] for s in buf]))
        med_n = float(np.median([s[1] for s in buf]))
        avg_conf = float(np.mean([s[2] for s in buf]))
        is_locked = (kind in self._locked) or (len(buf) >= self._min_confirmations)

        state = LockedTarget(
            kind=kind,
            east=round(med_e, 3),
            north=round(med_n, 3),
            confidence=round(avg_conf, 3),
            observations=len(buf),
            locked=is_locked,
        )
        if is_locked:
            self._locked[kind] = state
        return state

    def get(self, kind: DetectedTargetKind) -> LockedTarget | None:
        return self._locked.get(kind)

    def reset(self) -> None:
        for buf in self._samples.values():
            buf.clear()
        self._locked.clear()
