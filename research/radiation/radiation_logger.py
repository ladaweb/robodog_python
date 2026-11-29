#!/usr/bin/env python3
"""Detector logger: writes radiation.csv (and optionally spectra.csv) into a
keyDemo session folder.

Runs as its own process next to keyDemo on the Jetson, so a detector crash
can never stop the patrol. Every reading is timestamped with time.time_ns(),
the same clock keyDemo uses (std::chrono::system_clock).

    # start keyDemo first, then (uses the newest session folder):
    python3 radiation_logger.py --detector fake
    # or name the folder:
    python3 radiation_logger.py --session-dir /home/unitree/metrics/session_20261129_101500

If the detector disconnects or a read fails, a status row is written and the
logger reconnects with a growing wait (1, 2, 5, 10 s). It never exits on a
detector error; stop it with Ctrl+C.
"""
from __future__ import annotations

import argparse
import csv
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from detectors import make_detector           # noqa: E402
from radlib import RADIATION_HEADER, newest_session  # noqa: E402

BACKOFF_S = [1, 2, 5, 10]


class CsvAppender:
    """Append rows to a CSV, writing the header only for a new file. Every
    row is flushed so the file is complete after Ctrl+C or a crash."""

    def __init__(self, path: str, header):
        new = not os.path.exists(path) or os.path.getsize(path) == 0
        self.f = open(path, "a", newline="")
        self.w = csv.writer(self.f)
        if new:
            self.w.writerow(header)
            self.f.flush()

    def row(self, values) -> None:
        self.w.writerow(values)
        self.f.flush()

    def close(self) -> None:
        self.f.close()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--session-dir", help="keyDemo session folder (default: newest)")
    ap.add_argument("--metrics-root", default="/home/unitree/metrics")
    ap.add_argument("--wait", type=float, default=30.0,
                    help="seconds to wait for a session folder to appear")
    ap.add_argument("--detector", default="fake", choices=["fake", "radiacode"])
    ap.add_argument("--interval", type=float, default=1.0, help="counting interval, s")
    ap.add_argument("--spectrum-every", type=int, default=0,
                    help="write one summed spectrum every N readings (0 = off)")
    ap.add_argument("--fake-background", type=float, default=5.0, help="fake detector cps")
    ap.add_argument("--fake-channels", type=int, default=0,
                    help="fake detector spectrum channels (0 = no spectrum)")
    ap.add_argument("--fake-fail-every", type=float, default=0.0,
                    help="fake detector: simulate a disconnect after N s (testing)")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="stop after N seconds (0 = run until Ctrl+C)")
    args = ap.parse_args()

    session = args.session_dir
    deadline = time.monotonic() + args.wait
    while session is None:
        session = newest_session(args.metrics_root)
        if session is None:
            if time.monotonic() > deadline:
                print("[RAD] No session folder in " + args.metrics_root +
                      ". Start keyDemo first or pass --session-dir.", file=sys.stderr)
                return 1
            time.sleep(1.0)
    if not os.path.isdir(session):
        print("[RAD] Not a folder: " + session, file=sys.stderr)
        return 1

    kwargs = {}
    if args.detector == "fake":
        kwargs = dict(background_cps=args.fake_background, n_channels=args.fake_channels,
                      fail_every_s=args.fake_fail_every)
    det = make_detector(args.detector, **kwargs)

    rad = CsvAppender(os.path.join(session, "radiation.csv"), RADIATION_HEADER)
    spec = None            # opened when the first spectrum arrives
    spec_sum, spec_n, spec_live, spec_start = None, 0, 0.0, 0

    stop = {"now": False}

    def on_signal(_sig, _frm):
        stop["now"] = True
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    def say(msg: str) -> None:
        # The console is optional: a closed terminal or pipe must never stop logging.
        try:
            print("[RAD] " + msg, flush=True)
        except (OSError, ValueError):
            sys.stdout = open(os.devnull, "w")   # console gone: stop trying

    def status(msg: str, start_ns: int = 0) -> None:
        now = time.time_ns()
        rad.row([now, start_ns or now, "", "", "", "", det.name, msg])
        say(msg)

    say("Logging " + det.name + " to " + os.path.join(session, "radiation.csv"))
    status("started interval_s=%g" % args.interval)

    connected = False
    failures = 0
    last_end_ns = 0
    end_at = time.monotonic() + args.duration if args.duration > 0 else None
    try:
        while not stop["now"] and (end_at is None or time.monotonic() < end_at):
            if not connected:
                try:
                    det.connect()
                    connected = True
                    failures = 0
                    last_end_ns = time.time_ns()
                    status("connected")
                except Exception as e:  # noqa: BLE001 - never let the device stop the logger
                    wait = BACKOFF_S[min(failures, len(BACKOFF_S) - 1)]
                    failures += 1
                    status("connect_failed: %s (retry in %d s)" % (str(e).replace(",", ";"), wait))
                    time.sleep(wait)
                    continue

            try:
                r = det.read(args.interval)
            except Exception as e:  # noqa: BLE001
                status("read_failed: %s" % str(e).replace(",", ";"), last_end_ns)
                try:
                    det.close()
                except Exception:  # noqa: BLE001
                    pass
                connected = False
                continue

            end_ns = time.time_ns()
            start_ns = last_end_ns or end_ns
            last_end_ns = end_ns
            cps = r.counts / r.live_time_s if r.live_time_s > 0 else ""
            rad.row([end_ns, start_ns, "%.4f" % r.live_time_s, r.counts,
                     ("%.4f" % cps) if cps != "" else "",
                     "" if r.dose_rate_usv_h is None else "%.5f" % r.dose_rate_usv_h,
                     det.name, "ok"])

            if args.spectrum_every > 0 and r.spectrum:
                if spec is None:
                    header = ["timestamp_ns", "interval_start_ns", "live_time_s", "n_channels"] + \
                             ["c%d" % i for i in range(len(r.spectrum))]
                    spec = CsvAppender(os.path.join(session, "spectra.csv"), header)
                if spec_sum is None:
                    spec_sum, spec_start = [0] * len(r.spectrum), start_ns
                for i, c in enumerate(r.spectrum[:len(spec_sum)]):
                    spec_sum[i] += c
                spec_n += 1
                spec_live += r.live_time_s
                if spec_n >= args.spectrum_every:
                    spec.row([end_ns, spec_start, "%.4f" % spec_live, len(spec_sum)] + spec_sum)
                    spec_sum, spec_n, spec_live = None, 0, 0.0
    finally:
        try:
            det.close()
        except Exception:  # noqa: BLE001
            pass
        status("stopped")
        rad.close()
        if spec is not None:
            spec.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
