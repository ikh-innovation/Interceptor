# Interceptor: project status (branch `seeker`, 2026-12-08)

The `seeker` branch, cut from `virgin` at `d1cc3f7`. WASP, ASTERIX, the RFD
link, the SEEK flight, the hover tracker and SafeDown are gone. The M1–M7
phone missions, the phone UI and the GCP upload were removed after that. What
remains is:

* **Wi-Fi target follower** (`wifi_target.py`): GUIDED, armed from the laptop.
* **Laptop ground planner** (`ground_planner.py`): map, camera, GO / ABORT.
* **Detection / camera** (YOLO / TensorRT, sky mask, follower, preview stabilization).
* **Geofence** (RTL inside 15 m of the edge, or outside).
* **ABORT** (land on the spot).
* **Pilot takeover** (mode switch off GUIDED).
* **Local control CSV** while armed. No Firestore, no cloud relay.

The operating procedures:

| File | What it covers |
| --- | --- |
| [overview.md](overview.md) | What the drone does |
| [install.md](install.md) | Moving the app to a new Jetson |
| [jetson.md](jetson.md) | Jetson setup from scratch |
| [controller.md](controller.md) | Every FC parameter the app relies on |
| [fly.md](fly.md) | Pull on the drone, same Wi-Fi, planner on the laptop |
| [lte.md](lte.md) | LTE USB stick |
| [video.md](video.md) | Preview stabilization |

---

## 1. What the system is

A Jetson Orin Nano Super on an ArduCopter quad (TBS Lucid H7) watches a CSI
camera (IMX219) fixed **15° above the horizon** and flies the FC in GUIDED
over MAVLink. The operator uses the laptop ground planner on the same Wi-Fi.
A pilot takes the aircraft back by moving the mode switch off GUIDED.

```
 Laptop ground planner ──HTTP :8080 (same Wi-Fi)──► Jetson ◄── MAVLink (USB) ──► FC (ArduCopter)
                                                        │
                                                        └── CSI camera (15° up) → YOLO / TensorRT
```

The flight has three GUIDED phases:

1. **Search.** The planner sends a point, a line, or a circle at 5 Hz. A point
   holds the heading aimed on the map. A line or a circle follows the marker,
   nose along the track.
2. **Look.** A bounding box yaws the nose onto the box and climbs or descends
   to put it on the crosshair. Auto-engage off holds position and yaws.
   Auto-engage on spends the lock time only on centering, including a target
   above the camera.
3. **Engage.** Auto-engage on, and the box held for the lock time (default
   2 s): fly toward the target and keep the box on the crosshair, no faster
   than the hit-speed ceiling (default 35 m/s, from 5 to 35). It uses less of
   that ceiling while the box is well off the crosshair. The nose only pitches
   as far as the box can stay in the frame. From the start of that look, the
   Jetson raises the FC speed and acceleration ceilings and restores them
   afterwards.

While it is still looking, the box and its prediction gone for 2 s: back to
the search. Auto RTL is ticked unless you clear it: once the chase has
started, the box gone for 3 s is RTL. Clear the tick and that loss returns
to the search.
The planner gone for 5 s: hover. Gone for 15 s: RTL.

## 2. Hardware and software baseline

| Item | Value |
| --- | --- |
| Companion | Jetson Orin Nano Super, Jetson Linux R36.5.2, Ubuntu 22.04, Python 3.10 |
| GPU stack | CUDA 12.6, TensorRT 10.3, PyTorch 2.8.0, Torchvision 0.23.0, Ultralytics 8.4.67, OpenCV 4.5.4 with GStreamer |
| Flight controller | TBS Lucid H7, ArduCopter (parameters in `deploy/fc/TBS_LUCID_H7_2026-10-28.param`) |
| GPS / compass | DroneCAN module on CAN1 (`GPS1_TYPE 9`) |
| Camera | IMX219 CSI, fixed 15° above the horizon. Modes: 1280×960@30, 1280×720@60, 3280×2464@21 |
| Detector | `runs/detect/v0/weights/best.pt`, with `best.engine` (640 px) and `best_960.engine` (960 px). One class, `0` (drone) |
| RC | Pilot transmitter: CH5 arm switch, CH6 flight mode (low ACRO / middle STABILIZE / high ALT_HOLD), CH8 takeover button |

## 3. Runtime on the Jetson

`wasp-tracker.service` (systemd user unit) → `src/start-wasp.sh` → `src/run.py`
→ `src/tracker.py`.

Logs: `~/wasp-logs/wasp-tracker.log` (console) and, while armed, a local
`control_*.csv`. Saved settings: `~/.config/wasp/detection.json` and
`geofence.json`.

### 3.1 Source map (`src/`)

| Module | Lines | Role |
| --- | ---: | --- |
| `tracker.py` | Camera capture, sky mask, YOLO/TensorRT, Kalman, template follower, recording. Mission keys go to `mission.command` |
| `fc_control.py` | FC link (`ArduPilotAcro`, MSP, offline). 50 Hz TX loop. Local `control_*.csv` while armed |
| `mission.py` | Phases PILOT / FOLLOWING. Commands `abort`, `fence`, `target`, `go`, `clear` |
| `wifi_target.py` | GUIDED follower: search pattern, center the box, then chase up to a speed ceiling |
| `ground_planner.py` | Laptop UI: subnet discovery, Leaflet draw tools, proxied camera, GO / ABORT |
| `geofence.py` | Polygon: inside/outside and distance to the edge |
| `follower.py` | Template (NCC) follower that bridges detection gaps |
| `video_stabilization.py` | Optical-flow / gyro preview stabilization (preview only) |
| `hw_capture.py` | NVMM capture, VIC-scaled preview and detection crops |
| `mjpeg_stream.py` | Drone HTTP API: `/hello`, `/state`, `/stream`, `/snapshot`, `/cmd` |
| `flight_config.py` | Mode table (`sky`), camera tilt, target width, model |
| `run.py`, `start-wasp.sh`, `start-wasp-sky.sh`, `wasp-tracker.service` | Launch chain |

## 4. Flight

The laptop sends `target=lat,lon,alt` at about 5 Hz. GO arms in GUIDED (GPS
fix and EKF position required), climbs to 10 m, and flies at the target
altitude. A point holds the heading aimed on the map. A line ping-pongs. A
circle orbits. A camera box yaws the nose onto it and climbs or descends to
center it, still in GUIDED. Auto-engage off holds there. Auto-engage on, off
unless ticked, spends the lock centering and then chases, up to the hit-speed
ceiling, pitching only as far as the box stays in the frame. While looking,
the box gone for 2 s returns to the pattern. Auto RTL is ticked unless you
clear it: once the chase has started, the box gone for 3 s returns home.
Clear the tick and that loss returns to the search. No update for 5 s
hovers; no update for 15 s returns home. The geofence margin (15 m) and the
120 m cap also return home. ABORT lands on the spot. The pilot takes over
by leaving GUIDED with the mode switch.

## 5. Drone API and laptop

`mjpeg_stream.py` on port 8080: `/hello`, `/state`, `/stream`, `/snapshot`,
`/cmd?<key>=<value>&c=<client>`. One client at a time holds the control lease.
The laptop planner binds http://127.0.0.1:9002 and proxies the camera. It
scans the local /24 (never wider) for `service: seeker-drone`. Map tiles and
Leaflet are cached in `~/.cache/wasp-planner`.

## 6. Configuration

| Where | What |
| --- | --- |
| `src/flight_config.py` | Mode `sky`: 15° tilt, target width, lean / PN gains, model |
| Environment (`runtime.conf` drop-in) | `FC_DEV`, `FC_BAUD`, `CAM_*`, `WASP_MODEL`, `WASP_APP`, `CONTROL_LAW`, `CONTROL_AXES`, `FC_STEER_MODES`, `STREAM_*`, `CV_THREADS` |
| `~/.config/wasp/` | `detection.json`, `geofence.json` |
| `deploy/wasp-config/` | Reference copy of `detection.json` |
| `deploy/fc/` | FC parameter file and udev rule |
| `models.sha256` | Checksums of the shipped weights and engines |

## 7. Logs

No cloud upload. `AcroCommander` writes `control_*.csv` from arm to disarm
(control sticks plus the mission columns). The Firestore flight log, battery
log and report were removed.

## 8. Tests

Standalone scripts in `src/tests/` (`python3 <file>`). The follower and the
planner: `test_wifi_target.py`, `test_ground_planner.py`. The look and engage
desk check, Auto-engage off and on: `sim_seeker_engage.py`. Hardware checks:
`fc_check.py`, `fc_param_check.py`, `check_modes.py`, `cameraTest.py`.

## 9. Branches

| Branch | State |
| --- | --- |
| `seeker` | **This branch**: Wi-Fi target follower and the laptop ground planner |
| `virgin` | The snapshot before the split: WASP + Seeker (SEEK / ASTERIX / RFD) + ground planner |
| `main`, others | Older lines of work |

## 10. What was removed (compared to `virgin`)

* `wasp.py`, `safedown.py`, `seek_attack.py`, `idle.py`, `desk_sim.py`
* `asterix_cue.py`, `asterix062_bridge.py`, `fake_asterix.py`, `rfd_ground.py`
* `minigame/`, `dynamic-sim-preview/`
* Tests: `test_wasp*.py`, `test_safedown.py`, `sitl_safedown.py`, `sitl_proxy.py`, `test_asterix_eketa.py`, `test_rfd_link.py`, `test_seek_attack.py`, `test_seek_transition.py`, `test_test_mode.py`, `test_idle.py`, `test_lock.py`, `sim_lock_wind.py`, `sim_sky_wind.py`, `sim_wasp_guidance.py`, `test_mission.py`, `test_mission_mavlink.py`, `test_hold_wifi.py`, `test_wifi_autonomy.py`, `make_example_flight.py`, `sim_fake_flight.py`
* Docs: `HOW-TO-FLY-el-wasp.md`, `ELKAK.md`, `pilot-instructions-el.md`
* Config: `deploy/wasp-config/{wasp,auto,levels,idle,flight}.json` (only `detection.json` remains)
* From `mission.py`: the entire phase state machine (HOVER, CLIMB, DESCEND, AUTO_*, PUSH, AI, STOP, WASP_READY/FLIGHT/DONE, IDLE, SAFEDOWN); the saved settings for WASP, hover, Auto, levels
* From `seeker_missions.py`: the SEEK flight (ASTERIX cue, RFD downlink, attack, handover)
* From `fc_control.py`: WASP guidance, ADS-B, SafeDown wrappers, the launch/catch/idle steering
* From `mission_ui.html`: WASP panel, SEEK/ENGAGE, ASTERIX tile, hover controls, test mode, mode switching
* Infra names kept (env vars, paths, service name): `WASP_*`, `wasp-tracker`, `~/.config/wasp/`, etc.
* `seeker_missions.py`, `mission_ui.html`, `flight_logging.py`, `log_uploader.py`, `console_log_uploader.py`, `flight_report.py`
* `deploy/gcp/` (relay, Firestore, dashboard)
* Tests: `test_seeker_missions.py`, `test_flight_logging.py`, `test_logs_only.py`, `test_ui_browser.py`, `sitl_seeker_missions.py`
