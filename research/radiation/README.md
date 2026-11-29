# Radiation tools

Radiation logging and analysis for keyDemo patrols, built before the detector arrives. Everything here is standard-library Python (3.8 or newer), so the same files run on the Jetson and on a laptop.

| File | What it does | Needs the detector? |
|---|---|---|
| `radiation_logger.py` | Writes `radiation.csv` (and optionally `spectra.csv`) into a keyDemo session folder | Only its driver |
| `detectors.py` | The detector drivers: `FakeDetector` now, `RadiacodeDetector` to fill in later | Only `RadiacodeDetector` |
| `fake_session.py` | Realistic fake counts: Poisson noise plus sources that fall off with distance | No |
| `join_dwells.py` | Sums the counts in each measurement dwell → `station_radiation.csv` | No |
| `change_test.py` | For each station: did the rate change between visits by more than the noise explains? | No |
| `validate.py` | Runs the change test on fake data where the answer is known | No |
| `radlib.py` | Shared file formats, Poisson sampler and statistics | No |

## On the robot

The logger is a separate process from keyDemo, so a detector crash or disconnect can never stop the patrol.

```bash
# Terminal 2: keyDemo with a measurement dwell, so there are windows to join
./keyDemo eth0 60

# Terminal 3: the logger (uses the newest session folder under /home/unitree/metrics)
cd robodog_python/research/radiation
python3 radiation_logger.py --detector fake        # until the detector arrives
python3 radiation_logger.py --detector radiacode   # once the driver is written
```

- Start keyDemo first: it creates the session folder the logger writes into. `--session-dir` picks a folder by hand.
- Every row is timestamped with `time.time_ns()`, the same clock keyDemo uses (`std::chrono::system_clock`), as long as both run on the Jetson.
- A failed read or connect writes a status row and the logger reconnects after 1, 2, 5, then every 10 s. It never exits on a detector error; stop it with Ctrl+C or `--duration N`.
- Rows are flushed one by one, so the file is complete after a crash or Ctrl+C. Restarting adds to the same file.

### When the detector arrives

Only `RadiacodeDetector` in `detectors.py` needs code: `connect()`, `read(interval_s)` (counts, live time and, if available, spectrum and dose rate since the last read) and `close()`. Nothing else changes.

## After a run (laptop or Jetson)

```bash
python join_dwells.py /path/to/session_20261129_101500
python change_test.py /path/to/session_20261129_101500/station_radiation.csv --systematic 0.05
```

`change_test.py` takes several `station_radiation.csv` files at once to compare sessions. Stations are matched by QR text, which stays the same between sessions even when waypoint numbers don't.

## Without the robot: fake data

```bash
# A whole fake patrol in keyDemo's formats (THL stations from the paper by default).
# Source near Marker 2 for loops 1-2, then near Marker 3 from loop 3 on:
python fake_session.py --out fake_run --loops 4 --dwell 60 \
    --source 4.2,1.9,50,1,2 --source 4.6,1.0,50,3,0

# Or fake counts for a real session's pose_trace.csv:
python fake_session.py --from-session /path/to/session_... --source 4.2,1.9,50
```

A source is `x,y,strength[,from_loop[,to_loop]]`, with strength in cps·m². The rate is `background + strength / (d² + h²)`, where `d` is the robot's distance to the source and `h` the detector height (0.3 m by default). The paper's old logs have no `measure_start`/`measure_end`, so use a whole fake session, or a new keyDemo run with a dwell, to try the join.

## File formats

**`radiation.csv`**: one row per counting interval.

| Column | Meaning |
|---|---|
| `timestamp_ns` | End of the interval (same clock as keyDemo) |
| `interval_start_ns` | Start of the interval |
| `live_time_s` | Counting time the detector reports |
| `counts`, `cps` | Counts in the interval and the rate |
| `dose_rate_usv_h` | Dose rate, if the detector gives one |
| `detector`, `status` | Driver name; `ok` for a reading, otherwise a status such as `connected` or `read_failed: …` |

**`station_radiation.csv`** (from `join_dwells.py`): one row per station per visit, with `counts`, `live_time_s`, `rate_cps`, `rate_unc_cps` (√N / T), the dwell window, `coverage` (live time / dwell length), drift and the station's median pose. Only intervals entirely inside a dwell are counted, so counts stay whole numbers. A coverage well under 1 means the detector had gaps.

**`change_report.csv`** (from `change_test.py`): one row per station with the test result, plus `change_report_visits.csv` with each visit's `z_vs_others`, which shows when a change happened.

## How the change test works

For each station, the visits are tested against "the rate never changed" with a Poisson homogeneity test (chi-square, one degree of freedom per visit after the first). A station is flagged when p < alpha (default 0.01), so with no real change about 1 % of stations are flagged by chance. `--bonferroni` divides alpha by the number of stations.

**Positioning matters near a source.** The robot stops 1 to 4 cm differently each visit (the paper's station repeatability). Next to a source the rate falls off steeply with distance, so that alone changes the true rate. In `validate.py`, 1.5 cm of repeatability changed the rate at a station 0.5 m from a source by about 4 %, more than counting noise, and the counting-only test flagged it in 99 % of trials. `--systematic 0.05` adds a 5 % allowance per visit for this. Choose it from the measured station repeatability and how close stations are to sources.

## Validation

`python validate.py` (about 2 minutes; `--trials-change 100 --trials-null 300 --trials-position 100` is quicker). Results with the defaults (alpha 0.01, 4 loops, 60 s dwells, 5 cps background, 50 cps·m² source):

| Check | Result |
|---|---|
| Source moves from B to C after loop 2 | B and C flagged in 100 % of trials, A in 0 % (A is the same distance from both source positions) |
| No change, robot stops at exactly the same spot | False-alarm rate 0.0100 over 3,000 tests (expected 0.0100) |
| No change, 1.5 cm repeatability, source 0.5 m from B | Counting-only: B falsely flagged in 99 %. With `--systematic 0.05`: 0 % |
| End to end through the CSV files | 16 of 16 visits joined, lowest dwell coverage 0.983, B and C flagged |
