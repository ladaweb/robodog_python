"""Shared helpers for the radiation tools.

Standard library only and Python 3.8 compatible, so the same files run on
the Jetson (Ubuntu 20.04, Python 3.8) and on a laptop.
"""
from __future__ import annotations

import csv
import glob
import math
import os
from typing import Dict, Iterable, List, Optional

# ---------------------------------------------------------------------------
# File formats
# ---------------------------------------------------------------------------

# radiation.csv, written by radiation_logger.py (real or fake detector) and by
# fake_session.py. One row per counting interval. timestamp_ns is the END of
# the interval and interval_start_ns its start, both on the same clock as
# keyDemo: std::chrono::system_clock in C++ is time.time_ns() in Python, as
# long as both run on the Jetson.
RADIATION_HEADER = [
    "timestamp_ns", "interval_start_ns", "live_time_s", "counts", "cps",
    "dose_rate_usv_h", "detector", "status",
]

# The columns below mirror keydemo.cpp (POSE_CSV_HEADER, NAV_CSV_HEADER,
# VISIT_CSV_HEADER, SESSION_CSV_HEADER). Keep them in sync with that file.
PATROL_COLS = ["timestamp_ns", "patrol_id", "loop_id", "visit_in_loop",
               "visits_per_loop", "goal_seq"]
POSE_HEADER = PATROL_COLS + ["waypoint_idx", "at_stop", "measuring",
                             "x", "y", "z", "q_x", "q_y", "q_z", "q_w"]
NAV_HEADER = PATROL_COLS + ["waypoint_idx", "event", "goal_x", "goal_y",
                            "robot_x", "robot_y", "robot_z", "dist_to_goal_m",
                            "elapsed_s", "detail"]
VISIT_HEADER = PATROL_COLS + [
    "waypoint_idx", "qr_text", "outcome", "frames", "measuring_frames",
    "first_frame_ns", "last_frame_ns",
    "median_x", "median_y", "median_z", "half_range_x", "half_range_y", "half_range_z",
    "last_x", "last_y", "last_z", "last_q_x", "last_q_y", "last_q_z", "last_q_w",
    "median_station_dist_m"]
SESSION_HEADER = PATROL_COLS + ["event", "detail"]


def read_csv(path: str) -> List[Dict[str, str]]:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def write_csv(path: str, header: List[str], rows: Iterable[Dict]) -> None:
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=header, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow(r)


def as_int(value, default: Optional[int] = None) -> Optional[int]:
    """Parse an integer without going through float (timestamps exceed 2^53)."""
    try:
        return int(str(value).strip())
    except (TypeError, ValueError):
        return default


def as_float(value, default: Optional[float] = None) -> Optional[float]:
    try:
        s = str(value).strip()
        return float(s) if s else default
    except (TypeError, ValueError):
        return default


def parse_detail(detail: str) -> Dict[str, str]:
    """Parse keyDemo's 'key=value key2=value2' detail strings."""
    out = {}
    for part in (detail or "").split():
        if "=" in part:
            k, v = part.split("=", 1)
            out[k] = v
    return out


def newest_session(metrics_root: str) -> Optional[str]:
    """Newest keyDemo session folder (names are session_YYYYmmdd_HHMMSS)."""
    dirs = [d for d in glob.glob(os.path.join(metrics_root, "session_*")) if os.path.isdir(d)]
    return max(dirs) if dirs else None


# ---------------------------------------------------------------------------
# Random numbers and statistics
# ---------------------------------------------------------------------------

def poisson(lam: float, rng) -> int:
    """Exact Poisson sample. Knuth for small means, PTRS (Hoermann 1993, the
    algorithm numpy uses) for lam >= 10. `rng` is a random.Random."""
    if lam <= 0:
        return 0
    if lam < 10:
        limit = math.exp(-lam)
        k, prod = 0, rng.random()
        while prod > limit:
            k += 1
            prod *= rng.random()
        return k
    slam = math.sqrt(lam)
    loglam = math.log(lam)
    b = 0.931 + 2.53 * slam
    a = -0.059 + 0.02483 * b
    invalpha = 1.1239 + 1.1328 / (b - 3.4)
    vr = 0.9277 - 3.6224 / (b - 2)
    while True:
        u = rng.random() - 0.5
        v = rng.random()
        us = 0.5 - abs(u)
        if us <= 0.0 or v <= 0.0:
            continue
        k = int(math.floor((2 * a / us + b) * u + lam + 0.43))
        if us >= 0.07 and v <= vr:
            return k
        if k < 0 or (us < 0.013 and v > us):
            continue
        if (math.log(v) + math.log(invalpha) - math.log(a / (us * us) + b)
                <= -lam + k * loglam - math.lgamma(k + 1)):
            return k


def _gamma_p_series(a: float, x: float) -> float:
    term = total = 1.0 / a
    ap = a
    for _ in range(10000):
        ap += 1.0
        term *= x / ap
        total += term
        if abs(term) < abs(total) * 1e-15:
            break
    return total * math.exp(-x + a * math.log(x) - math.lgamma(a))


def _gamma_q_contfrac(a: float, x: float) -> float:
    tiny = 1e-300
    b = x + 1.0 - a
    c = 1.0 / tiny
    d = 1.0 / b
    h = d
    for i in range(1, 10000):
        an = -i * (i - a)
        b += 2.0
        d = an * d + b
        if abs(d) < tiny:
            d = tiny
        c = b + an / c
        if abs(c) < tiny:
            c = tiny
        d = 1.0 / d
        delta = d * c
        h *= delta
        if abs(delta - 1.0) < 1e-15:
            break
    return math.exp(-x + a * math.log(x) - math.lgamma(a)) * h


def gamma_q(a: float, x: float) -> float:
    """Regularized upper incomplete gamma function Q(a, x)."""
    if x <= 0:
        return 1.0
    if x < a + 1.0:
        return max(0.0, 1.0 - _gamma_p_series(a, x))
    return _gamma_q_contfrac(a, x)


def chi2_sf(x: float, df: int) -> float:
    """P(X >= x) for a chi-square variable with df degrees of freedom."""
    return gamma_q(df / 2.0, x / 2.0)


def norm_sf(z: float) -> float:
    """P(Z >= z) for a standard normal variable."""
    return 0.5 * math.erfc(z / math.sqrt(2.0))
