#!/usr/bin/env python3
"""Check the change test on fake data where the answer is known.

1. Moved source: a source sits next to station B for loops 1-2, then next to
   station C for loops 3-4. B and C must be flagged; A must not, because the
   layout puts A at the same distance from both source positions, so A's true
   rate never changes.
2. No change, robot stops at exactly the same spot: only counting noise is
   left, so the false-alarm rate must match alpha. This checks the statistics.
3. No change, robot stops 1.5 cm differently each visit (like the paper's
   station repeatability), source 0.5 m from station B. The counting-only test
   flags B often, because the position change really changes B's rate. With
   --systematic 0.05 the false-alarm rate drops back to alpha or below.
4. End to end: one fake session is written to disk and run through
   join_dwells.py and change_test.py the same way as real data.

    python validate.py              # default: 300 + 1000 + 300 trials, alpha 0.01
    python validate.py --trials-change 100 --trials-null 300   # quicker

Exit code 0 if every check passes.
"""
from __future__ import annotations

import argparse
import math
import os
import random
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import change_test                                    # noqa: E402
import join_dwells                                    # noqa: E402
from fake_session import (Source, Station, radiation_rows,  # noqa: E402
                          simulate_patrol)
from radlib import (NAV_HEADER, RADIATION_HEADER, VISIT_HEADER,  # noqa: E402
                    write_csv)

# Symmetric layout: A is equally far from (3.5, +1) and (3.5, -1).
STATIONS = [Station("A", 0.0, 0.0), Station("B", 3.0, 1.0), Station("C", 3.0, -1.0)]
MOVED = [Source(3.5, 1.0, 50.0, 1, 2), Source(3.5, -1.0, 50.0, 3, 0)]
STILL = [Source(3.5, 1.0, 50.0, 1, 0)]
REPEAT_SIGMA_M = 0.015


def one_trial(sources, seed, args, visit_sigma, systematic=0.0):
    rng = random.Random(seed)
    sim = simulate_patrol(STATIONS, args.loops, args.dwell, rng, pose_hz=1.0, start_ns=10 ** 18,
                          visit_sigma_m=visit_sigma, frame_sigma_m=visit_sigma / 4)
    rad = radiation_rows(sim["track"], sources, args.background, 0.3, 1.0, rng)
    rows = join_dwells.join(sim["nav"], sim["visits"], rad, "trial")
    stations, _ = change_test.test_stations(rows, args.alpha, systematic=systematic)
    return {s["station_key"]: s["changed"] == "yes" for s in stations}


def band(p, n, k=3.0):
    """p +- k standard errors of a binomial proportion."""
    se = math.sqrt(p * (1 - p) / n)
    return max(0.0, p - k * se), p + k * se


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trials-change", type=int, default=300)
    ap.add_argument("--trials-null", type=int, default=1000)
    ap.add_argument("--trials-position", type=int, default=300)
    ap.add_argument("--alpha", type=float, default=0.01)
    ap.add_argument("--loops", type=int, default=4)
    ap.add_argument("--dwell", type=float, default=60.0)
    ap.add_argument("--background", type=float, default=5.0)
    ap.add_argument("--systematic", type=float, default=0.05)
    ap.add_argument("--seed", type=int, default=12345)
    args = ap.parse_args()
    ok = True

    # 1. Moved source, realistic positioning.
    hits = {"A": 0, "B": 0, "C": 0}
    n = args.trials_change
    for t in range(n):
        res = one_trial(MOVED, args.seed + t, args, REPEAT_SIGMA_M, args.systematic)
        for k in hits:
            hits[k] += res.get(k, False)
    _, hi = band(args.alpha, n)
    print("1. Source moves from B to C after loop 2 (%d trials, alpha %g, systematic %g)"
          % (n, args.alpha, args.systematic))
    for k in ("A", "B", "C"):
        rate = hits[k] / n
        if k == "A":
            passed, want = rate <= hi, "should be about alpha (at most %.3f)" % hi
        else:
            passed, want = rate >= 0.95, "should be flagged (at least 0.95)"
        ok &= passed
        print("   station %s flagged in %5.1f%% of trials  %s  %s"
              % (k, 100 * rate, want, "PASS" if passed else "FAIL"))

    # 2. No change, counting noise only.
    flags, tests = 0, 0
    for t in range(args.trials_null):
        res = one_trial(STILL, args.seed + 100000 + t, args, 0.0)
        flags += sum(res.values())
        tests += len(res)
    rate = flags / tests if tests else 0.0
    lo, hi = band(args.alpha, tests)
    passed = lo <= rate <= hi
    ok &= passed
    print("2. No change, same stopping spot every visit (%d trials x 3 stations = %d tests)"
          % (args.trials_null, tests))
    print("   false-alarm rate %.4f, expected %.4f (allowed %.4f to %.4f)  %s"
          % (rate, args.alpha, lo, hi, "PASS" if passed else "FAIL"))

    # 3. No change, realistic positioning: counting-only vs with systematic.
    n = args.trials_position
    b_plain = b_sys = flags_sys = tests_sys = 0
    for t in range(n):
        seed = args.seed + 200000 + t
        b_plain += one_trial(STILL, seed, args, REPEAT_SIGMA_M).get("B", False)
        res = one_trial(STILL, seed, args, REPEAT_SIGMA_M, args.systematic)
        b_sys += res.get("B", False)
        flags_sys += sum(res.values())
        tests_sys += len(res)
    rate_sys = flags_sys / tests_sys if tests_sys else 0.0
    _, hi = band(args.alpha, tests_sys)
    passed = rate_sys <= hi
    ok &= passed
    print("3. No change, robot stops %.1f cm differently each visit, source 0.5 m from B (%d trials)"
          % (100 * REPEAT_SIGMA_M, n))
    print("   counting noise only: B falsely flagged in %5.1f%% of trials (position alone changes B's rate)"
          % (100.0 * b_plain / n))
    print("   with systematic %g: B flagged in %5.1f%%, all stations %.4f (at most %.4f)  %s"
          % (args.systematic, 100.0 * b_sys / n, rate_sys, hi, "PASS" if passed else "FAIL"))

    # 4. End to end through the files.
    with tempfile.TemporaryDirectory() as d:
        rng = random.Random(args.seed)
        sim = simulate_patrol(STATIONS, args.loops, args.dwell, rng, pose_hz=10.0)
        rad = radiation_rows(sim["track"], MOVED, args.background, 0.3, 1.0, rng)
        write_csv(os.path.join(d, "nav_events.csv"), NAV_HEADER, sim["nav"])
        write_csv(os.path.join(d, "station_visits.csv"), VISIT_HEADER, sim["visits"])
        write_csv(os.path.join(d, "radiation.csv"), RADIATION_HEADER, rad)
        rows = join_dwells.load_and_join(d)
        expected_rows = args.loops * 4
        stations, _ = change_test.test_stations(rows, args.alpha, systematic=args.systematic)
        changed = {s["station_key"]: s["changed"] for s in stations}
        min_cov = min(float(r["coverage"]) for r in rows) if rows else 0.0
        passed = (len(rows) == expected_rows and min_cov >= 0.95 and changed.get("A") == "no"
                  and changed.get("B") == "yes" and changed.get("C") == "yes")
        ok &= passed
        print("4. End to end through CSV files: %d station visits (expected %d), lowest dwell "
              "coverage %.3f, flagged: %s  %s"
              % (len(rows), expected_rows, min_cov,
                 ", ".join(k for k, v in sorted(changed.items()) if v == "yes") or "none",
                 "PASS" if passed else "FAIL"))

    print("ALL CHECKS PASSED" if ok else "SOME CHECKS FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
