#!/usr/bin/env python3
"""Fake data generator: realistic radiation counts for a patrol.

Counts follow Poisson statistics with a rate of

    rate = background + sum over sources of  S / (d^2 + h^2)

where d is the robot's horizontal distance to the source, h the detector's
height above it (keeps the rate finite right on top of the source) and S the
source strength in cps*m^2. A source can be active only for some loops, so a
source that "moves" from one station to another is two sources with
different loop ranges.

Two modes:

  1. A whole fake session (pose_trace, nav_events, station_visits,
     session_summary and radiation.csv), in keyDemo's file formats. Useful
     because the paper's logs have no measure_start / measure_end yet.

       python fake_session.py --out fake_run --loops 4 --dwell 60 \
           --source 4.2,1.7,50,1,2 --source 4.7,1.0,50,3,0

  2. Only radiation.csv for an existing session, from its pose_trace.csv:

       python fake_session.py --from-session /path/to/session_... --source 4.2,1.7,50

Stations default to the THL patrol in the paper (Fig. 3).
"""
from __future__ import annotations

import argparse
import bisect
import math
import os
import random
import sys
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from radlib import (NAV_HEADER, POSE_HEADER, RADIATION_HEADER, SESSION_HEADER,  # noqa: E402
                    VISIT_HEADER, as_float, as_int, poisson, read_csv, write_csv)

DEFAULT_STATIONS = [("Marker 1", 1.94, 0.10), ("Marker 2", 3.71, 1.73), ("Marker 3", 4.24, 1.03)]


@dataclass
class Station:
    name: str
    x: float
    y: float


@dataclass
class Source:
    x: float
    y: float
    strength: float          # cps * m^2
    from_loop: int = 1
    to_loop: int = 0         # 0 = until the end

    def active(self, loop: int) -> bool:
        return loop >= self.from_loop and (self.to_loop == 0 or loop <= self.to_loop)


def parse_source(text: str) -> Source:
    parts = [p.strip() for p in text.split(",")]
    if len(parts) < 3:
        raise argparse.ArgumentTypeError("source must be x,y,strength[,from_loop[,to_loop]]")
    s = Source(float(parts[0]), float(parts[1]), float(parts[2]))
    if len(parts) > 3:
        s.from_loop = int(parts[3])
    if len(parts) > 4:
        s.to_loop = int(parts[4])
    return s


def true_rate(x: float, y: float, loop: int, sources: Sequence[Source],
              background: float, height: float) -> float:
    r = background
    for s in sources:
        if s.active(loop):
            r += s.strength / ((x - s.x) ** 2 + (y - s.y) ** 2 + height ** 2)
    return r


def patrol_order(n: int) -> List[int]:
    """Same order as keyDemo: A, B, C, B for three stations; A, B for two."""
    return list(range(n)) + list(range(n - 2, 0, -1))


def simulate_patrol(stations: Sequence[Station], loops: int, dwell_s: float,
                    rng: random.Random, speed: float = 0.5, arrival_s: float = 3.0,
                    pose_hz: float = 10.0, start_ns: Optional[int] = None,
                    visit_sigma_m: float = 0.015, frame_sigma_m: float = 0.004) -> Dict[str, list]:
    """Simulate keyDemo's logs for one patrol. Returns rows for each file plus
    a `track` list of (t_ns, x, y, loop_id) used to make radiation counts."""
    t = start_ns if start_ns is not None else time.time_ns()
    dt = int(round(1e9 / pose_hz))
    order = patrol_order(len(stations))
    vpl = len(order)
    pos = (stations[0].x, stations[0].y)
    out = {"pose": [], "nav": [], "visits": [], "session": [], "track": []}
    seq = 0

    def cols(t_ns, loop, visit, gseq):
        return {"timestamp_ns": t_ns, "patrol_id": 1, "loop_id": loop, "visit_in_loop": visit,
                "visits_per_loop": vpl, "goal_seq": gseq}

    def pose(t_ns, loop, visit, gseq, idx, x, y, at_stop, measuring):
        row = cols(t_ns, loop, visit, gseq)
        row.update(waypoint_idx=idx, at_stop=int(at_stop), measuring=int(measuring),
                   x="%.4f" % x, y="%.4f" % y, z="0.0000", q_x="0.0000", q_y="0.0000",
                   q_z="0.0000", q_w="1.0000")
        out["pose"].append(row)
        out["track"].append((t_ns, x, y, loop))

    def nav(t_ns, loop, visit, gseq, idx, event, st, rx, ry, elapsed, detail=""):
        row = cols(t_ns, loop, visit, gseq)
        row.update(waypoint_idx=idx, event=event, goal_x="%.4f" % st.x, goal_y="%.4f" % st.y,
                   robot_x="%.4f" % rx, robot_y="%.4f" % ry, robot_z="0.0000",
                   dist_to_goal_m="%.4f" % math.hypot(rx - st.x, ry - st.y),
                   elapsed_s="%.2f" % elapsed, detail=detail)
        out["nav"].append(row)

    s0 = cols(t, 0, 0, 0)
    s0.update(event="session_start", detail="fake session from fake_session.py")
    out["session"].append(s0)
    s1 = cols(t, 0, 0, 0)
    s1.update(event="patrol_start", detail="task_list_size=%d visits_per_loop=%d measure_s=%g"
              % (len(stations), vpl, dwell_s))
    out["session"].append(s1)

    for loop in range(1, loops + 1):
        for visit, idx in enumerate(order, 1):
            seq += 1
            st = stations[idx]
            t_dispatch = t
            nav(t, loop, visit, seq, idx, "dispatch", st, pos[0], pos[1], 0.0)

            # Travel in a straight line.
            dist = math.hypot(st.x - pos[0], st.y - pos[1])
            steps = max(1, int(round(dist / speed * pose_hz)))
            for k in range(1, steps + 1):
                f = k / steps
                t += dt
                pose(t, loop, visit, seq, idx, pos[0] + f * (st.x - pos[0]),
                     pos[1] + f * (st.y - pos[1]), False, False)

            # Where the robot settles this visit (visit-to-visit repeatability).
            ox, oy = rng.gauss(0, visit_sigma_m), rng.gauss(0, visit_sigma_m)
            cx, cy = st.x + ox, st.y + oy
            nav(t, loop, visit, seq, idx, "dwell_start", st, cx, cy, (t - t_dispatch) / 1e9)

            frames = []
            for _ in range(int(round(arrival_s * pose_hz))):
                t += dt
                fx, fy = cx + rng.gauss(0, frame_sigma_m), cy + rng.gauss(0, frame_sigma_m)
                pose(t, loop, visit, seq, idx, fx, fy, True, False)
                frames.append((t, fx, fy, False))
            nav(t, loop, visit, seq, idx, "arrived", st, cx, cy, (t - t_dispatch) / 1e9,
                "distance_dwell")

            if dwell_s > 0:
                t_ms = t
                nav(t, loop, visit, seq, idx, "measure_start", st, cx, cy, 0.0,
                    "planned_s=%d" % int(dwell_s))
                drift = 0.0
                for _ in range(int(round(dwell_s * pose_hz))):
                    t += dt
                    fx, fy = cx + rng.gauss(0, frame_sigma_m), cy + rng.gauss(0, frame_sigma_m)
                    pose(t, loop, visit, seq, idx, fx, fy, True, True)
                    frames.append((t, fx, fy, True))
                    drift = max(drift, math.hypot(fx - cx, fy - cy))
                actual = (t - t_ms) / 1e9
                nav(t, loop, visit, seq, idx, "measure_end", st, cx, cy, actual,
                    "planned_s=%d actual_s=%.3f max_drift_m=%.3f stationary=%d"
                    % (int(dwell_s), actual, drift, 1 if drift <= 0.10 else 0))

            xs = sorted(f[1] for f in frames)
            ys = sorted(f[2] for f in frames)
            last = frames[-1]
            v = cols(t, loop, visit, seq)
            v.update(waypoint_idx=idx, qr_text=st.name, outcome="arrived", frames=len(frames),
                     measuring_frames=sum(1 for f in frames if f[3]),
                     first_frame_ns=frames[0][0], last_frame_ns=last[0],
                     median_x="%.4f" % xs[len(xs) // 2], median_y="%.4f" % ys[len(ys) // 2],
                     median_z="0.0000", half_range_x="%.4f" % ((xs[-1] - xs[0]) / 2),
                     half_range_y="%.4f" % ((ys[-1] - ys[0]) / 2), half_range_z="0.0000",
                     last_x="%.4f" % last[1], last_y="%.4f" % last[2], last_z="0.0000",
                     last_q_x="0.0000", last_q_y="0.0000", last_q_z="0.0000", last_q_w="1.0000",
                     median_station_dist_m="%.4f" % math.hypot(ox, oy))
            out["visits"].append(v)

            if visit == vpl:
                nav(t, loop, visit, seq, idx, "loop_complete", st, cx, cy, 0.0)
            pos = (cx, cy)

    s2 = cols(t, 0, 0, 0)
    s2.update(event="patrol_end", detail="loops_completed=%d reason=fake_end" % loops)
    out["session"].append(s2)
    return out


def radiation_rows(track, sources: Sequence[Source], background: float, height: float,
                   interval_s: float, rng: random.Random, detector: str = "fake-sim") -> List[Dict]:
    """One radiation.csv row per interval along the track. The rate in each
    interval is taken at the robot's position at the interval's midpoint."""
    if len(track) < 2:
        return []
    times = [p[0] for p in track]
    step = int(round(interval_s * 1e9))
    rows = []
    t0 = times[0]
    while t0 + step <= times[-1]:
        mid = t0 + step // 2
        i = min(bisect.bisect_left(times, mid), len(track) - 1)
        _, x, y, loop = track[i]
        n = poisson(true_rate(x, y, loop, sources, background, height) * interval_s, rng)
        rows.append({"timestamp_ns": t0 + step, "interval_start_ns": t0,
                     "live_time_s": "%.4f" % interval_s, "counts": n,
                     "cps": "%.4f" % (n / interval_s), "dose_rate_usv_h": "",
                     "detector": detector, "status": "ok"})
        t0 += step
    return rows


def track_from_pose_trace(path: str):
    track = []
    for r in read_csv(path):
        t, x, y = as_int(r.get("timestamp_ns")), as_float(r.get("x")), as_float(r.get("y"))
        if t is None or x is None or y is None:
            continue
        track.append((t, x, y, as_int(r.get("loop_id"), 0) or 0))
    track.sort(key=lambda p: p[0])
    return track


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", help="folder for a whole fake session (mode 1)")
    ap.add_argument("--from-session", help="existing session folder (mode 2)")
    ap.add_argument("--station", nargs=3, action="append", metavar=("NAME", "X", "Y"),
                    help="station name and position, repeat per station (default: THL)")
    ap.add_argument("--source", type=parse_source, action="append", default=[],
                    help="x,y,strength_cps_m2[,from_loop[,to_loop]] (repeatable)")
    ap.add_argument("--background", type=float, default=5.0, help="background cps")
    ap.add_argument("--height", type=float, default=0.3, help="detector height above source, m")
    ap.add_argument("--loops", type=int, default=3)
    ap.add_argument("--dwell", type=float, default=60.0, help="measurement dwell, s")
    ap.add_argument("--speed", type=float, default=0.5, help="walking speed, m/s")
    ap.add_argument("--interval", type=float, default=1.0, help="counting interval, s")
    ap.add_argument("--pose-hz", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--force", action="store_true", help="overwrite existing files")
    args = ap.parse_args()

    if bool(args.out) == bool(args.from_session):
        ap.error("give exactly one of --out or --from-session")
    rng = random.Random(args.seed)

    if args.from_session:
        pose_path = os.path.join(args.from_session, "pose_trace.csv")
        out_path = os.path.join(args.from_session, "radiation.csv")
        if not os.path.exists(pose_path):
            print("No pose_trace.csv in " + args.from_session, file=sys.stderr)
            return 1
        if os.path.exists(out_path) and not args.force:
            print(out_path + " exists; use --force to overwrite", file=sys.stderr)
            return 1
        rows = radiation_rows(track_from_pose_trace(pose_path), args.source, args.background,
                              args.height, args.interval, rng)
        write_csv(out_path, RADIATION_HEADER, rows)
        print("Wrote %d intervals to %s" % (len(rows), out_path))
        return 0

    stations = [Station(n, float(x), float(y)) for n, x, y in (args.station or DEFAULT_STATIONS)]
    if len(stations) < 1:
        ap.error("need at least one station")
    os.makedirs(args.out, exist_ok=True)
    if os.path.exists(os.path.join(args.out, "nav_events.csv")) and not args.force:
        print(args.out + " already has a session; use --force to overwrite", file=sys.stderr)
        return 1

    sim = simulate_patrol(stations, args.loops, args.dwell, rng, speed=args.speed,
                          pose_hz=args.pose_hz)
    rad = radiation_rows(sim["track"], args.source, args.background, args.height,
                         args.interval, rng)
    write_csv(os.path.join(args.out, "pose_trace.csv"), POSE_HEADER, sim["pose"])
    write_csv(os.path.join(args.out, "nav_events.csv"), NAV_HEADER, sim["nav"])
    write_csv(os.path.join(args.out, "station_visits.csv"), VISIT_HEADER, sim["visits"])
    write_csv(os.path.join(args.out, "session_summary.csv"), SESSION_HEADER, sim["session"])
    write_csv(os.path.join(args.out, "radiation.csv"), RADIATION_HEADER, rad)
    print("Wrote a fake session to %s: %d loops, %d visits, %d radiation intervals"
          % (args.out, args.loops, len(sim["visits"]), len(rad)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
