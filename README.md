# Autonomous Robotic Inspection with a Quadruped Robot

**A quadruped robot that patrols nuclear engineering labs on its own, returning to QR-marked inspection points within centimeters, built as the foundation for repeatable robotic radiation surveys.**

![C++](https://img.shields.io/badge/C++-00599C?logo=cplusplus&logoColor=white)
![Python](https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?logo=opencv&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-Foxy-22314E?logo=ros&logoColor=white)
![CMake](https://img.shields.io/badge/CMake-064F8C?logo=cmake&logoColor=white)
![Platform](https://img.shields.io/badge/platform-Jetson%20Orin%20Nano-76B900?logo=nvidia&logoColor=white)

▶️ **Demo recording:** [`research/demos/demo_2026-01-19.webm`](research/demos/demo_2026-01-19.webm)

## Highlights

- **Field-tested autonomy:** deployed in two University of Michigan nuclear engineering laboratories; **47 of 47** navigation goals reached on reused LiDAR SLAM maps with zero remapping.
- **Measured precision, not just completion:** waypoint return repeatability of **±1.2 to 4.3 cm**; found robot standoff geometry to be the main error source and turned it into a station-gating rule.
- **Robust under planner failure:** every goal stayed alive while 47% of the motion planner's quadratic programming problems were infeasible.
- **Transfers without tuning:** moved to a structurally different facility with no parameter changes, holding patrol loop period within 0.9%.
- **Real-time C++ on the robot:** multithreaded operation layer decodes QR markers from a live H.264 camera stream, anchors each one to a SLAM pose, and runs locked waypoint patrols, all onboard an embedded GPU computer over DDS middleware.
- **Safety built in:** relocalization check before any motion, plus a watcher on battery, motor temperature and tilt that refuses or stops a patrol.
- **Reproducible data:** every run writes structured CSV logs (poses, QR events, navigation events, station visits) that the paper's numbers are traced back to, across 23,000+ processed camera frames.

## Tech stack

C++17 · Python · OpenCV · GStreamer (H.264 over UDP multicast) · CycloneDDS · ROS 2 Foxy · CMake · LiDAR SLAM (A* global planning, QP local planning) · Gazebo · Linux networking · NVIDIA Jetson Orin Nano · Unitree Go2 EDU · Hesai XT16 LiDAR

---

Code, logs, and setup notes for autonomous inspection with a **Unitree Go2 EDU** quadruped robot in GPS-denied, cluttered indoor environments. The robot navigates on a saved LiDAR SLAM map and uses QR codes as named inspection waypoints. Each QR detection is paired with the robot's SLAM pose, so the same targets can be revisited and the consistency of the logged pose can be measured.

This repository supports the paper:

> L. Protcheva, M. I. Radaideh, *Autonomous Inspection on a Quadruped Robot with QR-Anchored Waypoints and SLAM Map Reuse*, Robotics and Autonomous Systems (in preparation).

---

## Contents

- [Paper data](#paper-data)
- [Repository structure](#repository-structure)
- [Hardware](#hardware)
- [System overview](#system-overview)
- [Building keyDemo](#building-keydemo)
- [Running the system](#running-the-system)
- [Key bindings](#key-bindings)
- [Troubleshooting](#troubleshooting)
- [Connecting to the dock Jetson over Wi-Fi](#connecting-to-the-dock-jetson-over-wi-fi)
- [Planned work](#planned-work)
- [License](#license)
- [Acknowledgments](#acknowledgments)

---

## Paper data

The experiments in the paper were run at two University of Michigan laboratories: the Irradiated Materials Testing Laboratory (IMTL) and the Thermal Hydraulics Laboratory (THL). Each run produced two logs from the same physical run:

- **Operation layer** (`keyDemo` console output): relocalization check, QR detections and poses, goal dispatch, and arrivals.
- **Navigation layer** (`unitree_slam` console output): A* planning, QP motion planning, and obstacle constraint boxes.

| Campaign | Operation-layer log | Navigation-layer log |
|---|---|---|
| IMTL Trial 1 | `research/logs/imtl_trial1_operation.log` *(to be added)* | `research/logs/imtl_trials_navigation_firstrun.log` |
| IMTL Trial 2 | `research/logs/imtl_trial2_operation.log` *(to be added)* | covered by the Trials 1–2 capture *(to be added)* |
| IMTL Trial 3 | `research/logs/imtl_trial3_operation.log` | `research/logs/imtl_trial3_navigation.log` *(to be added)* |
| IMTL patrol | `research/logs/imtl_patrol_operation.log` *(to be added)* | `research/logs/imtl_patrol_navigation.log` *(to be added)* |
| THL patrol | `research/logs/thl_patrol_operation.log` | `research/logs/thl_patrol_navigation.log` |

Notes on the logs:

- The SLAM service ran continuously through IMTL Trials 1 and 2, so their navigation-layer figures come from splitting one capture at the boundary between the two waypoint sets. The Trial 3 navigation capture starts partway through the run, so its planner counts are lower bounds.
- Every run ended while one goal was still in progress. These goals are excluded from all counts in the paper.
- All reported values in the paper are taken directly from these logs.

Other paper materials:

| Item | Location |
|---|---|
| Final `keyDemo.cpp` used in all experiments | `research/actualDog/src/keyDemo.cpp` *(to be added)* |
| Saved maps | `research/maps/imtl_map.pcd`, `research/maps/thl_map.pcd` *(to be added)* |
| Log-parsing and plotting scripts | `research/scripts/` *(to be added)* |
| Provenance sheets (each reported value traced to a log line) | `research/provenance/` *(to be added)* |

---

## Repository structure

```
.
├── README.md
└── research/
    ├── actualDog/
    │   ├── src/          # C++ operation-layer code (keyDemo and earlier versions)
    │   └── resources/    # CMakeLists for keyDemo, example QR pose file, example map
    ├── logs/             # Operation-layer and navigation-layer logs for the paper
    ├── demos/            # Demo recording
    ├── reports/          # Progress reports
    ├── detect_qr.py, qr_detection_standing.py   # Standalone QR detection tests
    └── get_position.cpp, move_test.cpp           # Small robot test programs
```

The files in `research/actualDog/src/` other than `keyDemo.cpp` are earlier development versions and were not used for the experiments in the paper.

---

## Hardware

| Component | Specification |
|---|---|
| Unitree Go2 EDU | Quadruped mobility platform |
| Jetson Orin Nano dock | IP `192.168.123.18` (ethernet) or `10.42.0.1` (Wi-Fi hotspot), Ubuntu 20.04, kernel `5.10.104-tegra` |
| Hesai XT16 LiDAR | IP `192.168.123.20`, 16-channel rotating LiDAR for SLAM |
| Front RGB camera | H.264 UDP multicast stream, used for QR detection |
| ALFA AWUS036ACM Wi-Fi adapter | MediaTek MT7612U chipset, configured in AP/hotspot mode |

---

## System overview

The software has two layers that run at the same time:

- **Navigation layer:** the robot's onboard SLAM and navigation service (`unitree_slam`). It handles mapping, relocalization, A* global planning, and QP-based local motion planning. We modified it to change how maps are saved and to check that a map is detailed enough before it is used.
- **Operation layer:** our modified `keyDemo` program. It:
  - checks relocalization before anything else starts: after relocalization succeeds, it waits 2 s and requires the reported pose to lie within 0.5 m of the map origin, or QR scanning and navigation stay disabled
  - decodes QR codes from the live H.264 camera stream with OpenCV
  - records the SLAM pose for each marker, keeping the pose from the last frame in which the marker was visible
  - builds and locks the waypoint list after a teaching pass
  - dispatches goals in a repeating circuit and confirms arrival when the robot stays within 0.2 m of a waypoint for 3 s
  - keeps detecting QR codes during patrol in observation-only mode, so new sightings are logged but never change the locked list
  - logs every detection, pose, and arrival

```
Camera → QR detection → SLAM pose snapshot → waypoint list → goal dispatch → arrival check
                              ↑
                    unitree_slam (localization, A*, QP planning)
```

Before lab experiments, obstacle avoidance, robot movement, and object recognition were tested in the Gazebo simulator.

---

## Building keyDemo

`keyDemo` is built inside the Unitree SLAM module on the Jetson:

```bash
cp research/actualDog/src/keydemo.cpp /unitree/module/unitree_slam/example/src/keyDemo.cpp
cp research/actualDog/resources/CMakeLists.txt /unitree/module/unitree_slam/example/CMakeLists.txt

cd /unitree/module/unitree_slam/example
rm -rf build
mkdir build && cd build
cmake ..
make -j4
```

Do not run `apt upgrade` or `apt full-upgrade` on the Jetson. Many packages are pending upgrade but should not be touched.

---

## Running the system

The system needs two terminals: the SLAM service and `keyDemo`. `unitree_slam` handles the LiDAR internally, so a separate `xt16_driver` process is not needed.

### Prerequisites

- Jetson connected to the robot through the dock
- LiDAR connected to the Jetson via RJ45 (never touch the LiDAR connector while the battery is inserted)
- Network interface name confirmed (usually `eth0`)

### Stop old processes

```bash
pkill unitree_slam
pkill keyDemo
```

### Terminal 1: SLAM service

```bash
cd /unitree/module/unitree_slam/bin
export LD_LIBRARY_PATH=/unitree/module/unitree_slam/third_party_lib:/unitree/module/unitree_slam/lib:$LD_LIBRARY_PATH
./unitree_slam
```

Expected output:

```
xt16 lidar ysn check success!
...
server start ...
server started. name:slam_operate, enable proirity queue:1
```

Keep this terminal running for the whole session.

### Terminal 2: keyDemo

```bash
unset ROS_DOMAIN_ID
export CYCLONEDDS_URI=file:///unitree/module/unitree_slam/config/slam_interfaces_server_config/cyclonedds.xml
source /opt/ros/foxy/setup.bash
export LD_LIBRARY_PATH=/usr/local/lib/dds_backup:/usr/local/lib:/unitree/module/unitree_slam/lib:$LD_LIBRARY_PATH
cd /unitree/module/unitree_slam/bin
./keyDemo eth0
```

Replace `eth0` with your interface name if it is different.

To hold still for a measurement at every waypoint arrival, pass the dwell time in seconds as a second argument:

```bash
./keyDemo eth0 60     # 60 s measurement dwell at every arrival
```

Without the second argument (or with `0`) there is no measurement dwell, which matches the runs in the paper.

### Running a patrol (as in the paper)

1. Map the area once: press `q`, drive the robot through the area, then press `w` to save the map.
2. Place the robot on the starting mark at the map origin and press `a` to relocalize. Wait for `Relocation verified`.
3. Drive the robot past each QR marker. Each new marker is added as a waypoint.
4. Press `d` to lock the list and start autonomous patrol. A pre-patrol safety check runs first (see below).
5. Stop the run when finished. The goal in progress at that moment is excluded from analysis.

### Metrics CSVs

Each `keyDemo` start writes five CSV files to `/home/unitree/metrics/session_YYYYmmdd_HHMMSS/`:

| File | One row per | Contents |
|---|---|---|
| `pose_trace.csv` | SLAM pose message (~10 Hz) | Full pose, target waypoint, `at_stop` and `measuring` flags |
| `qr_events.csv` | Decoded QR frame | Pose, `phase` (`teaching`, `patrol`, `locked_idle`), `event_type` (`first_added`, `first_locked`, `repeat`, `repeat_no_station`), station gating columns |
| `nav_events.csv` | Navigation event | `dispatch`, `dwell_start`, `dwell_reset`, `pending`, `arrived`, `timeout`, `nav_call_failed`, `stopped`, `measure_start`, `measure_end`, `measure_aborted`, `loop_complete`, with goal, robot pose, distance and elapsed time |
| `session_summary.csv` | Session event | `session_start`, `key_press`, `relocation`, `waypoint_added`, `waypoint_rejected`, `preflight_*`, `patrol_start`, `patrol_end`, `health` (every 30 s), `safety_warn`, `safety_stop`, `session_end` |
| `station_visits.csv` | Marker per station visit | The clean repeatability record (see below) |

Every file starts with the same patrol columns:

| Column | Meaning |
|---|---|
| `timestamp_ns` | Wall-clock time in nanoseconds since the epoch |
| `patrol_id` | Increments each time `d` is pressed (0 = no patrol started yet) |
| `loop_id` | Pass through the circuit, starting at 1 (0 = not patrolling) |
| `visit_in_loop` | Position in the circuit order, e.g. A, B, C, B gives 1 to 4 (0 = not patrolling) |
| `visits_per_loop` | Length of the circuit order (4 for three waypoints, 2 for two) |
| `goal_seq` | Goal sequence number, matching the `[NAV]` console lines |

The number of waypoints does not need to be known in advance: the circuit is built from the waypoint list when `d` is pressed. A QR row is tagged with the goal being executed when the frame was decoded. `pose_trace.csv` is flushed every 20 rows (about 2 s); the other files are flushed on every row, so they are complete after Ctrl+C. Console `[NAV]` and `[QR DETECTED]` lines also end with a tag such as `[patrol 1 loop 2 visit 3/4]`.

### First-sighting photos

The first time each QR code is seen (`first_added` during teaching, `first_locked` during a patrol), the raw camera frame is saved as a JPEG in the session's `photos/` folder, for example `photos/qr_Marker_2_1764361234567890123.jpg`. Only the first sighting is saved, never every frame. The path, relative to the session folder, is stored as `photo` in `qr_poses.json` and in the `photo` column of `qr_events.csv`. Pressing `f` clears the QR records, so markers seen again afterwards get a new photo.

### Station gating

During a patrol, a QR sighting only counts as a station record when the robot is within 0.5 m of that marker's registered waypoint (`STATION_GATE_RADIUS_M`). Every sighting is still written to `qr_events.csv`, with `station_dist_m`, `at_station`, `nearest_station_idx` and `nearest_station_dist_m`, so en route sightings can still be analysed. Only station sightings update the marker's `lastPose` in `qr_poses.json`, which also records `stationHits` and `offStationHits`. During the teaching pass there is no gating: the waypoint follows the marker as before.

### Station visits (repeatability record)

`station_visits.csv` has one row for each marker at each visit to its own station, so every return to a station gives exactly one reading. Stations visited twice per loop (such as B in A, B, C, B) give two rows per loop, told apart by `visit_in_loop`.

- **Which frames count:** only frames of that marker taken during a patrol while the robot is stopped at the marker's own waypoint, meaning inside the 0.2 m arrival zone or during a measurement dwell, and within the 0.5 m station gate. Glimpses of other markers from a different station are not counted; they stay in `qr_events.csv` only.
- **Columns:** `frames`, `measuring_frames`, the first and last frame times, the median position (`median_x/y/z`), the spread within the visit (`half_range_x/y/z`), the last-frame pose (`last_*`, the same rule as Eq. 2) and `median_station_dist_m`.
- **Missed readings:** a marker that was not seen during the visit still gets a row with `frames = 0`.
- **`outcome`:** `arrived`, `timeout`, `stopped` (operator or safety stop during the goal) or `stopped_during_measurement`. As in the paper, analyse only `arrived` rows; the goal in progress at the stop is excluded.

Computing Eq. 3 over the `arrived` rows of one marker gives the station-grouped repeatability directly, one record per return.

### Measurement dwell

With a second argument, the robot holds still for that many seconds after every arrival (stations visited twice per loop, such as B in A, B, C, B, are measured twice). The dwell is marked by `measure_start` and `measure_end` rows in `nav_events.csv` and `[MEASURE] START` / `[MEASURE] END` console lines. `measure_end` records the actual duration, the largest drift from the starting position, and `stationary=0` if the robot drifted more than 0.1 m (`MEASURE_MAX_DRIFT_M`). A stop during the dwell is logged as `measure_aborted`. The 3 s arrival dwell is separate and unchanged.

### Safety watcher

`keyDemo` subscribes to `rt/lowstate` and checks battery charge, leg motor temperature and IMU tilt:

| Check | Warning | Stop |
|---|---|---|
| Battery charge | 30 % or less | 20 % or less (a reading of 0 % is treated as unknown) |
| Hottest leg motor | 65 °C or more | 75 °C or more |
| Roll or pitch | 0.35 rad (~20°) or more | 0.60 rad (~34°) or more, or a non-finite IMU reading |
| Low-state data | older than 2 s | (warning only) |

- **Before a patrol (`d`):** the patrol is refused if any stop limit is already crossed. Warnings are printed but the patrol starts. If no low-state data is arriving, the patrol starts with a warning that it is not monitored.
- **During a patrol:** a stop limit pauses navigation and ends the patrol (`safety_stop`). Warnings are logged at most every 30 s per reason.
- **Always:** a `health` row with battery, voltage, current, hottest motor and tilt is written every 30 s.

The limits are constants at the top of `keydemo.cpp`; check them against the robot manual. If the Unitree `LowState_` header is not found at build time, the program still builds and runs but prints that nothing is monitored. Build with `-DKEYDEMO_NO_LOWSTATE` to turn the watcher off.

---

## Key bindings

| Key | Action |
|---|---|
| `q` | Start mapping |
| `w` | End mapping and save the map |
| `a` | Relocalize, run the relocalization check, and start QR scanning (unlocks the waypoint list) |
| `s` | Manually add the current pose to the task list (refused if within 0.3 m of an existing waypoint) |
| `d` | Run the pre-patrol safety check, lock the waypoint list and start autonomous execution |
| `f` | Clear the task list and QR records (unlocks the list) |
| `z` | Pause navigation |
| `x` | Resume navigation |
| `Ctrl+C` | Exit |

---

## Troubleshooting

### LiDAR clock source error

**Symptom:** the LiDAR pipeline crashes or logs "Abnormal time information, delta time = 0.017..."

**Cause:** the LiDAR clock source is set to GPS but has no GPS signal.

**Fix:**
1. Open the Pandar web UI at `http://192.168.123.20` (`curl` from the Jetson is faster than a laptop browser)
2. Go to Settings → Clock Source
3. Change from GPS to PTP or Free Run
4. Save and restart the SLAM service

### LiDAR serial number mismatch

**Symptom:** `unitree_slam` reports "xt16 lidar ysn check fail!"

**Cause:** `param.yaml` contains the wrong LiDAR serial number.

**Fix:**
1. Edit `/unitree/module/unitree_slam/param.yaml`
2. Set the `lidar_ysn` field to the serial printed on your LiDAR
3. Check: `grep lidar_ysn /unitree/module/unitree_slam/param.yaml`

### keyDemo binary missing

**Symptom:** `./keyDemo` is not found.

**Fix:** build it as described in [Building keyDemo](#building-keydemo), then check `ls -la /unitree/module/unitree_slam/bin/keyDemo`.

### Symbol lookup error: `iceoryx_header_from_chunk`

**Symptom:** `./keyDemo: symbol lookup error: ./keyDemo: undefined symbol: iceoryx_header_from_chunk`

**Cause:** DDS library version conflict.

**Fix:** put the DDS backup libraries first in the library path:

```bash
export LD_LIBRARY_PATH=/usr/local/lib/dds_backup:/usr/local/lib:/unitree/module/unitree_slam/lib:$LD_LIBRARY_PATH
./keyDemo eth0
```

### Relocalization rejected

**Symptom:** `[WARN] Relocalization suspect: pose is ... m from expected dock origin`

**Cause:** the relocalized pose is more than 0.5 m from the map origin.

**Fix:** return the robot to the starting mark and press `a` again.

### LiDAR protection circuit tripped

**Symptom:** the LiDAR does not power on and the web UI is unreachable.

**Cause:** the LiDAR connector was touched while the battery was inserted.

**Fix:**
1. Power off the robot completely
2. Remove the battery and wait 5–10 minutes
3. Reinsert the battery and power on

Never touch the LiDAR connector with the battery inserted, even if the robot is off.

### Jetson network issues

**Symptom:** `eth0` stops working, or Wi-Fi fails.

**Cause:** switching the Jetson to client-mode Wi-Fi (`nmcli connection up` to an external network) disrupts ethernet.

**Fix:** keep the Jetson in AP/hotspot mode. If eth0 is already stuck, reboot the robot.

### SSH into the Jetson

```bash
ssh unitree@192.168.123.18   # ethernet
ssh unitree@10.42.0.1        # Wi-Fi hotspot
```

The default password is the one in the Unitree documentation. Change it if the robot is used outside a controlled lab.

The Jetson has no internet access by design. Do not add external routing.

---

## Connecting to the dock Jetson over Wi-Fi

The dock Jetson broadcasts a hotspot (default SSID `DroneBlocks-Go2-001`), so you can SSH in without an ethernet cable.

### One-time setup (already done on our robot)

- ALFA AWUS036ACM Wi-Fi adapter (MediaTek MT7612U chipset)
- In-kernel `mt76x2u` driver (no install needed). Check the chipset with `lsusb` before any driver work.
- NetworkManager configured with `managed=true` in `/etc/NetworkManager/NetworkManager.conf`
- Hotspot profile `Go2-Hotspot` saved in NetworkManager with autoconnect enabled

### Each time

1. Plug the Wi-Fi adapter into the dock Jetson's USB port.
2. Wait about 10 seconds. The hotspot should come up automatically.
3. From your laptop, connect to the hotspot SSID with the password from the DroneBlocks guide.
4. SSH in: `ssh unitree@10.42.0.1`

### If the hotspot is not up

Connect by ethernet (`ssh unitree@192.168.123.18`) and check:

```bash
nmcli device status          # wlan0 should show 'connected' to Go2-Hotspot
ip addr show wlan0           # should have 10.42.0.1/24
sudo nmcli connection up Go2-Hotspot   # bring it up manually if needed
lsusb | grep -i mediatek     # should show '0e8d:7612 MediaTek Inc. Wireless'
```

### Notes

- The hotspot is local only. Your laptop loses internet while connected to it.
- Ethernet (`192.168.123.18`) and Wi-Fi (`10.42.0.1`) can both be used at the same time.
- Do not replace the hotspot profile with a client-mode connection to an external router. It disrupts eth0 and requires a reboot.

### Changing the hotspot credentials

The default credentials are public. To change them:

```bash
sudo nmcli connection modify Go2-Hotspot 802-11-wireless.ssid "your_new_ssid"
sudo nmcli connection modify Go2-Hotspot wifi-sec.psk "your_new_password"
sudo nmcli connection down Go2-Hotspot
sudo nmcli connection up Go2-Hotspot
```

---

## Planned work

- **Radiation sensing:** mount a compact gamma spectrometer and record counts at each QR-anchored station, so each measurement is tied to a named location in SLAM coordinates
- **Change detection:** compare radiation measurements across repeated patrols at the same stations, using the station-grouped pose repeatability as the positioning noise floor
- **Longer patrols:** fifty goals or more per session
- **Testing at an operating nuclear facility**

---

## License

[Add a license before release. Check with the AIMS Lab which license to use.]

---

## Related publications and presentations

- L. Protcheva, M. I. Radaideh, *Autonomous Inspection on a Quadruped Robot with QR-Anchored Waypoints and SLAM Map Reuse*, Robotics and Autonomous Systems (in preparation)
- ANS Winter Conference 2026: accepted summary
- STARFIRE Workshop presentations: 2025 and 2026

---

## Acknowledgments

This work was supported by the University of Michigan Department of Nuclear Engineering and Radiological Sciences and the Fastest Path to Zero Initiative. We thank the staff of the Irradiated Materials Testing Laboratory and the Thermal Hydraulics Laboratory for access to their facilities.

Contact: Lada Protcheva (lprotche@umich.edu), AIMS Lab, University of Michigan. Advisor: Prof. Majdi I. Radaideh.
