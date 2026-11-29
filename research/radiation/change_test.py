#!/usr/bin/env python3
"""Change test: did the radiation at a station change between visits by more
than counting noise explains?

For each station, the visits (counts N_i in live time T_i) are tested
against "the rate never changed" with a Poisson homogeneity test:

    chi2 = sum_i (N_i - E_i)^2 / E_i,   E_i = T_i * sum(N) / sum(T),   df = visits - 1

A station is flagged as changed when p < alpha. With no real change, about
alpha of all stations are flagged by chance (the false-alarm rate);
validate.py checks this. For each visit it also reports z: how far that
visit is from the other visits of the same station, in standard deviations,
to show when the change happened.

Counting noise is not the only noise. Near a source the rate falls off
steeply with distance, so the robot stopping a centimetre or two away from
last time changes the true rate too (the paper's station repeatability is
1 to 4 cm). --systematic F adds a relative uncertainty F (e.g. 0.05 = 5 %)
to every visit, var_i = E_i + (F * E_i)^2, so differences that small are not
reported as a change. Default 0: counting noise only.

    python change_test.py session_A/station_radiation.csv [session_B/station_radiation.csv ...]

Several files can be given, for change detection over repeated sessions.
Stations are matched by station_key (the QR text), which stays the same
between sessions even when waypoint numbers do not.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
from typing import Dict, List

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from radlib import as_float, as_int, chi2_sf, read_csv, write_csv  # noqa: E402

REPORT_HEADER = ["station_key", "n_visits", "total_counts", "total_live_time_s",
                 "pooled_rate_cps", "chi2", "df", "p_value", "alpha", "changed",
                 "min_expected_counts", "most_different_visit", "most_different_z", "note"]
VISIT_HEADER = ["station_key", "session", "patrol_id", "loop_id", "visit_in_loop",
                "goal_seq", "counts", "live_time_s", "rate_cps", "rate_unc_cps", "z_vs_others"]


def usable(row: Dict, include_aborted: bool) -> bool:
    if not include_aborted and row.get("measure_outcome") != "measure_end":
        return False
    return (as_float(row.get("live_time_s"), 0.0) or 0.0) > 0 and as_int(row.get("counts")) is not None


def test_stations(rows: List[Dict], alpha: float = 0.01, include_aborted: bool = False,
                  bonferroni: bool = False, systematic: float = 0.0):
    """Returns (station_results, visit_results). `systematic` is the extra
    relative uncertainty per visit (0 = counting noise only)."""
    groups: Dict[str, List[Dict]] = {}
    for r in rows:
        if usable(r, include_aborted):
            groups.setdefault(r.get("station_key", ""), []).append(r)

    n_tested = sum(1 for g in groups.values() if len(g) >= 2)
    a_eff = alpha / n_tested if (bonferroni and n_tested) else alpha

    stations, visits_out = [], []
    for key in sorted(groups):
        g = sorted(groups[key], key=lambda r: (r.get("session", ""), as_int(r.get("measure_start_ns"), 0)))
        N = [as_int(r["counts"]) for r in g]
        T = [as_float(r["live_time_s"]) for r in g]
        n_tot, t_tot = sum(N), sum(T)
        pooled = n_tot / t_tot if t_tot > 0 else 0.0
        res = {"station_key": key, "n_visits": len(g), "total_counts": n_tot,
               "total_live_time_s": "%.2f" % t_tot, "pooled_rate_cps": "%.4f" % pooled,
               "alpha": "%g" % a_eff, "note": ""}

        z_list = []
        for i, r in enumerate(g):
            n_rest, t_rest = n_tot - N[i], t_tot - T[i]
            z = ""
            if t_rest > 0 and pooled > 0:
                r_rest = n_rest / t_rest
                e_i = T[i] * pooled
                var = e_i * (1.0 + T[i] / t_rest)
                if systematic > 0:
                    var += (systematic * e_i) ** 2 * (1.0 + 1.0 / max(1, len(g) - 1))
                z = (N[i] - T[i] * r_rest) / math.sqrt(var)
            z_list.append(z)
            visits_out.append({
                "station_key": key, "session": r.get("session", ""), "patrol_id": r.get("patrol_id"),
                "loop_id": r.get("loop_id"), "visit_in_loop": r.get("visit_in_loop"),
                "goal_seq": r.get("goal_seq"), "counts": N[i], "live_time_s": "%.3f" % T[i],
                "rate_cps": "%.4f" % (N[i] / T[i]), "rate_unc_cps": "%.4f" % (math.sqrt(N[i]) / T[i]),
                "z_vs_others": "%.2f" % z if z != "" else ""})

        if len(g) < 2:
            res.update(chi2="", df=0, p_value="", changed="no", min_expected_counts="",
                       most_different_visit="", most_different_z="",
                       note="only one visit: nothing to compare")
            stations.append(res)
            continue
        if n_tot == 0:
            res.update(chi2="0", df=len(g) - 1, p_value="1", changed="no", min_expected_counts="0",
                       most_different_visit="", most_different_z="", note="no counts at all")
            stations.append(res)
            continue

        E = [t * pooled for t in T]
        chi2 = sum((n - e) ** 2 / (e + (systematic * e) ** 2) for n, e in zip(N, E))
        df = len(g) - 1
        p = chi2_sf(chi2, df)
        changed = p < a_eff
        j = max(range(len(g)), key=lambda k: abs(z_list[k]) if z_list[k] != "" else -1)
        rj = g[j]
        res.update(chi2="%.3f" % chi2, df=df, p_value="%.3g" % p, changed="yes" if changed else "no",
                   min_expected_counts="%.1f" % min(E),
                   most_different_visit="%sloop %s visit %s" % (
                       (rj.get("session") + " ") if rj.get("session") else "",
                       rj.get("loop_id"), rj.get("visit_in_loop")),
                   most_different_z="%.2f" % z_list[j] if z_list[j] != "" else "")
        if min(E) < 5:
            res["note"] = "few counts per visit: chi-square p-value is approximate"
        stations.append(res)
    return stations, visits_out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+", help="station_radiation.csv files from join_dwells.py")
    ap.add_argument("--alpha", type=float, default=0.01,
                    help="false-alarm rate per station (default 0.01)")
    ap.add_argument("--bonferroni", action="store_true",
                    help="divide alpha by the number of stations tested")
    ap.add_argument("--include-aborted", action="store_true",
                    help="also use dwells that were cut short")
    ap.add_argument("--systematic", type=float, default=0.0,
                    help="extra relative uncertainty per visit, e.g. 0.05 for 5%% "
                         "(positioning); default 0 = counting noise only")
    ap.add_argument("--out", default=None, help="report CSV (default: change_report.csv next to the first file)")
    args = ap.parse_args()

    rows = []
    for f in args.files:
        rows.extend(read_csv(f))
    stations, visits = test_stations(rows, args.alpha, args.include_aborted, args.bonferroni,
                                     args.systematic)

    out = args.out or os.path.join(os.path.dirname(os.path.abspath(args.files[0])), "change_report.csv")
    write_csv(out, REPORT_HEADER, stations)
    write_csv(os.path.splitext(out)[0] + "_visits.csv", VISIT_HEADER, visits)

    print("%-24s %7s %10s %10s %8s  %s" % ("station", "visits", "rate_cps", "p_value", "changed", "most different visit"))
    for s in stations:
        print("%-24s %7s %10s %10s %8s  %s %s" % (
            s["station_key"][:24], s["n_visits"], s["pooled_rate_cps"], s["p_value"], s["changed"],
            s["most_different_visit"], ("(z=%s)" % s["most_different_z"]) if s["most_different_z"] else ""))
        if s["note"]:
            print("    note: " + s["note"])
    print("Report: " + out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
