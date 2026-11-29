"""Detector drivers used by radiation_logger.py.

The logger only talks to the small Detector interface below. Today it runs
with FakeDetector. When the Radiacode arrives, fill in RadiacodeDetector
(connect / read / close) and start the logger with --detector radiacode.
Nothing else changes.
"""
from __future__ import annotations

import math
import random
import time
from dataclasses import dataclass
from typing import List, Optional

from radlib import poisson


@dataclass
class Reading:
    """Counts collected since the previous read."""
    counts: int
    live_time_s: float
    dose_rate_usv_h: Optional[float] = None
    spectrum: Optional[List[int]] = None   # counts per channel, if the device gives one


class Detector:
    name = "base"

    def connect(self) -> None:
        """Open the device. Raise on failure; the logger retries."""

    def read(self, interval_s: float) -> Reading:
        """Block for about interval_s and return the counts collected since
        the previous read. Raise on failure; the logger reconnects."""
        raise NotImplementedError

    def close(self) -> None:
        """Release the device. Must not raise."""


class FakeDetector(Detector):
    """Random counts at a constant background rate, for running the logger
    before the real detector exists. For realistic counts that depend on the
    robot's position, use fake_session.py instead."""

    name = "fake"

    def __init__(self, background_cps: float = 5.0, n_channels: int = 0,
                 fail_every_s: float = 0.0, seed: Optional[int] = None):
        self.background_cps = background_cps
        self.n_channels = n_channels
        self.fail_every_s = fail_every_s       # >0: simulate a disconnect now and then
        self.rng = random.Random(seed)
        self._connected = False
        self._connected_at = 0.0
        self._weights = None
        if n_channels > 0:
            # Falling continuum plus a photopeak around channel 0.65 * n.
            peak, width = 0.65 * n_channels, 0.02 * n_channels
            w = [math.exp(-i / (0.25 * n_channels)) +
                 0.6 * math.exp(-0.5 * ((i - peak) / width) ** 2)
                 for i in range(n_channels)]
            total = sum(w)
            acc, self._weights = 0.0, []
            for x in w:
                acc += x / total
                self._weights.append(acc)

    def connect(self) -> None:
        self._connected = True
        self._connected_at = time.monotonic()

    def read(self, interval_s: float) -> Reading:
        if not self._connected:
            raise ConnectionError("fake detector not connected")
        t0 = time.monotonic()
        time.sleep(interval_s)
        live = time.monotonic() - t0
        if self.fail_every_s > 0 and time.monotonic() - self._connected_at > self.fail_every_s:
            self._connected = False
            raise ConnectionError("simulated disconnect")
        n = poisson(self.background_cps * live, self.rng)
        spectrum = None
        if self._weights:
            spectrum = [0] * self.n_channels
            for ch in self.rng.choices(range(self.n_channels), cum_weights=self._weights, k=n):
                spectrum[ch] += 1
        return Reading(counts=n, live_time_s=live, spectrum=spectrum)

    def close(self) -> None:
        self._connected = False


class RadiacodeDetector(Detector):
    """Placeholder for the real Radiacode driver.

    This is the only part that has to wait for the device. When it arrives:
      * connect(): open the device over USB or Bluetooth.
      * read(interval_s): wait interval_s, then return the counts (and the
        spectrum and dose rate if available) accumulated since the last read,
        with the live time the device reports.
      * close(): release the device.
    The open-source `radiacode` Python package is one option for the device
    protocol; check its current API against the actual device first.
    """

    name = "radiacode"

    def connect(self) -> None:
        raise NotImplementedError(
            "Radiacode driver not written yet: run the logger with --detector fake")

    def read(self, interval_s: float) -> Reading:
        raise NotImplementedError

    def close(self) -> None:
        pass


def make_detector(name: str, **kwargs) -> Detector:
    if name == "fake":
        return FakeDetector(**kwargs)
    if name == "radiacode":
        return RadiacodeDetector()
    raise ValueError("unknown detector: " + name)
