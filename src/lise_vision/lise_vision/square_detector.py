"""Pure OpenCV detector for 2x2 m blue squares and 1x1 m red squares, rejecting circular distractors."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import IntEnum

import cv2
import numpy as np


class DetectedTargetKind(IntEnum):
    BLUE_SQUARE_2X2 = 1
    RED_SQUARE_1X1 = 2


@dataclass(frozen=True)
class SquareCandidate:
    kind: DetectedTargetKind
    center_u: float
    center_v: float
    bbox_xywh: tuple[int, int, int, int]
    area_px: float
    estimated_side_m: float
    confidence: float
    circularity: float
    extent: float
    vertices: int


@dataclass(frozen=True)
class DetectorConfig:
    # HSV ranges (OpenCV H in [0, 179], S,V in [0, 255])
    blue_hsv_low: tuple[int, int, int] = (95, 90, 50)
    blue_hsv_high: tuple[int, int, int] = (135, 255, 255)
    red_hsv_low1: tuple[int, int, int] = (0, 95, 50)
    red_hsv_high1: tuple[int, int, int] = (10, 255, 255)
    red_hsv_low2: tuple[int, int, int] = (170, 95, 50)
    red_hsv_high2: tuple[int, int, int] = (179, 255, 255)

    # Geometric filters: squares have circularity ~0.785, circles have ~1.0
    min_area_px: float = 180.0
    min_extent: float = 0.72
    max_circularity: float = 0.89
    min_circularity: float = 0.58
    min_aspect_ratio: float = 0.72
    max_aspect_ratio: float = 1.38
    approx_eps_ratio: float = 0.045

    # Metric side bounds when altitude + focal length are known
    blue_side_range_m: tuple[float, float] = (1.20, 2.90)
    red_side_range_m: tuple[float, float] = (0.55, 1.65)


def _color_mask(hsv: np.ndarray, kind: DetectedTargetKind, cfg: DetectorConfig) -> np.ndarray:
    if kind == DetectedTargetKind.BLUE_SQUARE_2X2:
        mask = cv2.inRange(hsv, np.array(cfg.blue_hsv_low), np.array(cfg.blue_hsv_high))
    else:
        m1 = cv2.inRange(hsv, np.array(cfg.red_hsv_low1), np.array(cfg.red_hsv_high1))
        m2 = cv2.inRange(hsv, np.array(cfg.red_hsv_low2), np.array(cfg.red_hsv_high2))
        mask = cv2.bitwise_or(m1, m2)
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def detect_squares_bgr(
    bgr_image: np.ndarray,
    altitude_m: float,
    focal_length_px: float,
    cfg: DetectorConfig | None = None,
) -> list[SquareCandidate]:
    """Detect competition blue (2x2 m) and red (1x1 m) squares in a BGR frame."""
    if bgr_image is None or bgr_image.size == 0:
        return []
    config = cfg or DetectorConfig()
    hsv = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2HSV)
    use_metric = altitude_m > 1.5 and focal_length_px > 10.0

    results: list[SquareCandidate] = []
    for kind in (DetectedTargetKind.BLUE_SQUARE_2X2, DetectedTargetKind.RED_SQUARE_1X1):
        mask = _color_mask(hsv, kind, config)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best: SquareCandidate | None = None

        for cnt in contours:
            area = float(cv2.contourArea(cnt))
            if area < config.min_area_px:
                continue
            perim = float(cv2.arcLength(cnt, True))
            if perim <= 1e-6:
                continue

            circularity = (4.0 * math.pi * area) / (perim * perim)
            if not (config.min_circularity <= circularity <= config.max_circularity):
                continue

            approx = cv2.approxPolyDP(cnt, config.approx_eps_ratio * perim, True)
            vertices = len(approx)
            if vertices != 4 or not cv2.isContourConvex(approx):
                continue

            rect = cv2.minAreaRect(cnt)
            (_, _), (rw, rh), _ = rect
            if rw < 1e-3 or rh < 1e-3:
                continue
            aspect = max(rw, rh) / min(rw, rh)
            if not (config.min_aspect_ratio <= aspect <= config.max_aspect_ratio):
                continue

            rect_area = float(rw * rh)
            extent = area / rect_area
            if extent < config.min_extent:
                continue

            side_px = math.sqrt(area)
            estimated_side_m = (side_px * altitude_m / focal_length_px) if use_metric else 0.0
            if use_metric:
                lo, hi = (
                    config.blue_side_range_m
                    if kind == DetectedTargetKind.BLUE_SQUARE_2X2
                    else config.red_side_range_m
                )
                if not (lo <= estimated_side_m <= hi):
                    continue
                nominal = 2.0 if kind == DetectedTargetKind.BLUE_SQUARE_2X2 else 1.0
                size_score = max(0.0, 1.0 - abs(estimated_side_m - nominal) / nominal)
            else:
                size_score = 0.8

            m = cv2.moments(cnt)
            if m["m00"] <= 1e-6:
                continue
            cu = float(m["m10"] / m["m00"])
            cv_val = float(m["m01"] / m["m00"])
            bx, by, bw, bh = cv2.boundingRect(cnt)

            shape_score = min(1.0, extent) * max(0.0, 1.0 - abs(circularity - 0.785) / 0.25)
            confidence = round(min(1.0, 0.55 * shape_score + 0.45 * size_score), 3)

            cand = SquareCandidate(
                kind=kind,
                center_u=cu,
                center_v=cv_val,
                bbox_xywh=(int(bx), int(by), int(bw), int(bh)),
                area_px=area,
                estimated_side_m=round(estimated_side_m, 3),
                confidence=confidence,
                circularity=round(circularity, 3),
                extent=round(extent, 3),
                vertices=vertices,
            )
            if best is None or cand.confidence > best.confidence:
                best = cand

        if best is not None:
            results.append(best)

    return results
