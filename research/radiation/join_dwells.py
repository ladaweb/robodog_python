#!/usr/bin/env python3
"""Join script: radiation counts per measurement dwell.

Uses the measure_start / measure_end rows in nav_events.csv to find each
dwell, sums the radiation.csv intervals that fall completely inside it, and
adds the marker and pose columns from station_visits.csv. Writes
station_radiation.csv in the session folder: one row per station per visit.

    python join_dwells.py /home/unitree/metrics/session_20261129_101500

Only intervals entirely inside the dwell are counted, so every count is from
the robot standing at the station and the counts stay whole numbers (needed
for Poisson statistics). live_time_s is the summed live time of those
intervals; coverage = live_time_s / dwell length.
"""
from __future__ import annotations

import argparse
import bisect
import math
import os
import sys
from typing import Dict, List, Optional

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from radlib import as_float, as_int, parse_detail, read_csv, write_csv  # noqa: E402

OUT_HEADER = [
    "session", "patrol_id", "loop_id", "visit_in_loop", "visits_per_loop", "goal_seq",
    "waypoint_idx", "station_key", "qr_text", "visit_outcome", "measure_outcome",
    "measure_start_ns", "measure_end_ns", "dwell_s", "n_intervals", "counts",
    "live_time_s", "coverage", "rate_cps", "rate_unc_cps",
    "max_drift_m", "stationary", "median_x", "median_y",
]


def join(nav_rows: List[Dict], visit_rows: List[Dict], rad_rows: List[Dict],
         session: str = "") -> List[Dict]:
    # Measurement windows, keyed by (patrol_id, goal_seq).
    starts: Dict[tuple, Dict] = {}
    windows = []
    for r in nav_rows:
        key = (r.get("patrol_id"), r.get("goal_seq"))
        ev = r.get("event")
        if ev == "measure_start":
            starts[key] = r
        elif ev in ("measure_end", "measure_aborted") and key in starts:
            windows.append((starts.pop(key), r))

    # Good radiation intervals, sorted by start time.
    intervals = []
    for r in rad_rows:
        if r.get("status") != "ok":
            continue
        s, e = as_int(r.get("interval_start_ns")), as_int(r.get("timestamp_ns"))
        n, live = as_int(r.get("counts")), as_float(r.get("live_time_s"))
        if None in (s, e, n, live):
            continue
        intervals.append((s, e, n, live))
    intervals.sort()
    starts_only = [iv[0] for iv in intervals]

    visits: Dict[tuple, List[Dict]] = {}
    for v in visit_rows:
        visits.setdefault((v.get("patrol_id"), v.get("goal_seq")), []).append(v)

    out = []
    for ms, me in windows:
        ws, we = as_int(ms.get("timestamp_ns")), as_int(me.get("timestamp_ns"))
        if ws is None or we is None or we <= ws:
            continue
        counts, live, n_iv = 0, 0.0, 0
        i = bisect.bisect_left(starts_only, ws)
        while i < len(intervals) and intervals[i][0] < we:
            s, e, n, lt = intervals[i]
            if e <= we:
                counts += n
                live += lt
                n_iv += 1
            i += 1

        key = (ms.get("patrol_id"), ms.get("goal_seq"))
        vrows = visits.get(key, [])
        qr = sorted({v.get("qr_text", "") for v in vrows if v.get("qr_text")})
        station_key = " + ".join(qr) if qr else "waypoint %s" % ms.get("waypoint_idx")
        first = vrows[0] if vrows else {}
        det = parse_detail(me.get("detail", ""))
        dwell_s = (we - ws) / 1e9

        row = {
            "session": session, "patrol_id": ms.get("patrol_id"), "loop_id": ms.get("loop_id"),
            "visit_in_loop": ms.get("visit_in_loop"), "visits_per_loop": ms.get("visits_per_loop"),
            "goal_seq": ms.get("goal_seq"), "waypoint_idx": ms.get("waypoint_idx"),
            "station_key": station_key, "qr_text": "; ".join(qr),
            "visit_outcome": first.get("outcome", ""), "measure_outcome": me.get("event"),
            "measure_start_ns": ws, "measure_end_ns": we, "dwell_s": "%.3f" % dwell_s,
            "n_intervals": n_iv, "counts": counts, "live_time_s": "%.4f" % live,
            "coverage": "%.3f" % (live / dwell_s if dwell_s > 0 else 0.0),
            "rate_cps": "%.5f" % (counts / live) if live > 0 else "",
            "rate_unc_cps": "%.5f" % (math.sqrt(counts) / live) if live > 0 else "",
            "max_drift_m": det.get("max_drift_m", ""), "stationary": det.get("stationary", ""),
            "median_x": first.get("median_x", ""), "median_y": first.get("median_y", ""),
        }
        out.append(row)
    return out


def load_and_join(session_dir: str) -> List[Dict]:
    nav = read_csv(os.path.join(session_dir, "nav_events.csv"))
    vpath = os.path.join(session_dir, "station_visits.csv")
    visits = read_csv(vpath) if os.path.exists(vpath) else []
    rad = read_csv(os.path.join(session_dir, "radiation.csv"))
    return join(nav, visits, rad, os.path.basename(os.path.normpath(session_dir)))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session_dir")
    ap.add_argument("--out", help="output CSV (default: <session>/station_radiation.csv)")
    args = ap.parse_args()

    for name in ("nav_events.csv", "radiation.csv"):
        if not os.path.exists(os.path.join(args.session_dir, name)):
            print("Missing %s in %s" % (name, args.session_dir), file=sys.stderr)
            return 1
    rows = load_and_join(args.session_dir)
    out = args.out or os.path.join(args.session_dir, "station_radiation.csv")
    write_csv(out, OUT_HEADER, rows)
    low = [r for r in rows if as_float(r["coverage"], 0) < 0.9]
    print("Wrote %d station visits to %s" % (len(rows), out))
    if not rows:
        print("No measure_start/measure_end pairs found. Was keyDemo run with a dwell "
              "time (./keyDemo eth0 60)?")
    if low:
        print("Warning: %d visits have under 90%% radiation coverage (detector gaps?)" % len(low))
    return 0


if __name__ == "__main__":
    sys.exit(main())
