from __future__ import annotations

import math

import numpy as np


def _rotate(vector: np.ndarray, degrees: float) -> np.ndarray:
    angle = math.radians(degrees)
    c, s = math.cos(angle), math.sin(angle)
    return np.asarray((c * vector[0] - s * vector[1], s * vector[0] + c * vector[1], vector[2]), dtype=float)


def synthetic_right_hand(curls: dict[str, tuple[float, float, float]] | None = None, thumb_curl: float = 0.0) -> np.ndarray:
    curls = curls or {}
    points = np.zeros((21, 3), dtype=float)
    points[0] = (0.0, 0.0, 0.0)
    mcp_positions = {
        "index": (0.034, 0.050, 0.0),
        "middle": (0.010, 0.056, 0.0),
        "ring": (-0.015, 0.053, 0.0),
        "little": (-0.039, 0.042, 0.0),
    }
    indices = {"index": (5, 6, 7, 8), "middle": (9, 10, 11, 12), "ring": (13, 14, 15, 16), "little": (17, 18, 19, 20)}
    for name, (mcp, pip, dip, tip) in indices.items():
        points[mcp] = mcp_positions[name]
        base = np.asarray(mcp_positions[name], dtype=float) - points[0]
        base /= np.linalg.norm(base)
        c0, c1, c2 = curls.get(name, (0.0, 0.0, 0.0))
        points[pip] = points[mcp] + 0.033 * _rotate(base, c0)
        points[dip] = points[pip] + 0.023 * _rotate(base, c0 + c1)
        points[tip] = points[dip] + 0.017 * _rotate(base, c0 + c1 + c2)

    points[1] = (0.030, 0.006, 0.0)
    points[2] = (0.052, 0.021, 0.0)
    thumb_base = points[2] - points[1]
    thumb_base /= np.linalg.norm(thumb_base)
    points[3] = points[2] + 0.026 * _rotate(thumb_base, thumb_curl)
    points[4] = points[3] + 0.022 * _rotate(thumb_base, thumb_curl * 1.8)
    return points
