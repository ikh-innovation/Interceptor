# Interceptor: project status (branch `seeker`, 2026-12-08)

The `seeker` branch, cut from `virgin` at `d1cc3f7`. Everything WASP-related,
ASTERIX, the RFD link, the ground planner, the SEEK flight, the hover tracker
(IDLE, PUSH, AI, ENGAGE) and SafeDown have been removed. What remains is:

* **Seeker test missions M1–M7** (GUIDED, started from the phone).
* **Detection / camera** (YOLO / TensorRT, sky mask, follower, preview stabilization).
* **Geofence** (M6 only).
* **ABORT** (RTL at any time).
* **Pilot takeover** (switch moved, or ACRO + throttle ≥ 70 % / CH8).
* **Cloud** (Firestore flight logs, dashboard, Greek reports — shared with WASP Jetsons).

The operating procedures:

| File | What it covers |
| --- | --- |
| `instructions.md` | Moving the app to a new Jetson |
| `JETSON_SETUP.md` | Jetson setup from scratch |
| `LTE-STICK-SETUP.md` | LTE stick for the cloud link |
| `controller-settings.md` | Every FC parameter the app relies on |
| `HOW-TO-FLY-el-seeker.md` | M1–M7 flight procedure (Greek) |
| `deploy/gcp/README.md`, `deploy/gcp/NEW_JETSON.md` | Cloud relay and dashboard |
| `src/VIDEO_STABILIZATION.md` | Preview stabilization |

---

## 1. What the system is

An interceptor drone in Seeker mode: a Jetson Orin Nano Super on an ArduCopter
quad (TBS Lucid H7 FC) runs a YOLO detector on a CSI camera (IMX219) fixed at
**90°, looking straight up**, and drives the FC over MAVLink (RC overrides and
GUIDED commands). The operator uses a phone web app served by the Jetson; a pilot
with an RC transmitter can always take the drone back.

```
 Phone ──HTTP :8080 (Wi-Fi, or HTTPS via GCP relay)──► Jetson ◄── MAVLink (USB) ──► FC (ArduCopter)
                                                        │
                                                        └── CSI camera (90°, up) → YOLO / TensorRT
```

## 2. Hardware and software baseline

| Item | Value |
| --- | --- |
| Companion | Jetson Orin Nano Super, Jetson Linux R36.5.2, Ubuntu 22.04, Python 3.10 |
| GPU stack | CUDA 12.6, TensorRT 10.3, PyTorch 2.8.0, Torchvision 0.23.0, Ultralytics 8.4.67, OpenCV 4.5.4 with GStreamer |
| Flight controller | TBS Lucid H7, ArduCopter (parameters in `deploy/fc/TBS_LUCID_H7_2026-10-28.param`) |
| GPS / compass | DroneCAN module on CAN1 (`GPS1_TYPE 9`) |
| Camera | IMX219 CSI, fixed 90° up. Modes: 1280×960@30, 1280×720@60, 3280×2464@21 |
| Detector | `runs/detect/v0/weights/best.pt`, with `best.engine` (640 px) and `best_960.engine` (960 px). One class, `0` (drone) |
| RC | Pilot transmitter: CH5 arm switch, CH6 flight mode (low ACRO / middle STABILIZE / high ALT_HOLD), CH8 takeover button |

## 3. Runtime on the Jetson

`wasp-tracker.service` (systemd user unit) → `src/start-wasp.sh` → `src/run.py`
→ `src/tracker.py`.

Logs: `~/wasp-logs/wasp-tracker.log` (console), `src/data/` (flight CSVs,
events, metadata, battery). Saved settings: `~/.config/wasp/*.json`.

### 3.1 Source map (`src/`)

| Module | Lines | Role |
| --- | ---: | --- |
| `tracker.py` | 2299 | Main loop: camera capture (CPU or NVMM/VIC via `hw_capture.py`), sky mask, YOLO/TensorRT detection, Kalman tracking, template follower, HUD, recording, phone command dispatch |
| `fc_control.py` | 3621 | FC link: `ArduPilotAcro` (MAVLink), `BetaflightAcro` (MSP), `OfflineBackend`; control laws; `AcroCommander` (50 Hz TX loop, mission gate, CSV/Firestore log rows) |
| `mission.py` | 176 | `Mission`: two phases (PILOT, MISSION), phone commands (`msn`, `abort`, `fence`), saved detection defaults |
| `seeker_missions.py` | 1826 | Seeker test missions M1–M7: GUIDED scripts, pre-flight checks, geofence (M6), altitude limit, RTL abort, pilot takeover, per-run CSV, M7 app restart/resume |
| `geofence.py` | 88 | Polygon fence: inside/outside and distance to the edge |
| `follower.py` | 257 | Template (NCC) follower that bridges detection gaps |
| `video_stabilization.py` | 248 | Optical-flow / gyro preview stabilization (preview only) |
| `hw_capture.py` | 218 | NVMM capture, VIC-scaled preview and detection crops |
| `mjpeg_stream.py` | 552 | HTTP server: phone UI, MJPEG, `/state`, `/cmd`, flight log list and download, control lease |
| `mission_ui.html` | 1678 | The phone app (single page): Detection, MISSIONS, Geofence, ABORT |
| `flight_config.py` | 175 | Mode table (`sky`), camera tilt, target width, model; `--shell` for the launcher |
| `flight_logging.py` | 270 | Per-flight CSV + events + metadata, battery log |
| `log_uploader.py`, `console_log_uploader.py` | 307 | Firestore upload |
| `flight_report.py` | 156 | Flight summary |
| `run.py`, `start-wasp.sh`, `start-wasp-sky.sh`, `wasp-tracker.service` | | Launch chain |

## 4. Flight: test missions M1–M7

Scripted GUIDED flights for the client's safety demonstration, started from
MISSIONS on the phone. Each has a description, a side-view profile, READY /
NOT READY with reasons, saved settings, a live view, ABORT · RTL, and a
PASS / FAIL result written to `src/data/seeker_missions/*.csv`.

| | Mission | What it does |
| --- | --- | --- |
| M1 | Start-up & shut-down | Ground: arm by itself, props spin X s, disarm; a failed check blocks ARM |
| M2 | GCS & link | Ground: telemetry, commands, RC, video timing |
| M3 | Altitude ladder | Up to height 1, hold, height 2, hold, RTL |
| M4 | Automatic route | Up, a straight line at an angle and heading to a slant distance, RTL |
| M5 | Abort test | Climb toward 200 m, automatic ABORT at 100 m (BRAKE), hover, RTL |
| M6 | Geofence test | Up, a line at the fence: stop before it, alarm, RTL (only M6 uses the fence) |
| M7 | Link-loss test | Up, a line, RESTART APP: the FC must RTL by itself; the app comes back and shows the result |

Lines and climbs are velocity targets along a straight line with GPS
cross-track correction (never more than 3 m off). Limits that no screen can
switch off: the altitude limit (NOTAM, default 120 m), the geofence for M6,
and the pre-flight checks (GPS, battery, FC link, RC, fence, route, FC settings).

## 5. Phone app

Served by `mjpeg_stream.py` on port 8080: `/` the UI, `/stream` MJPEG,
`/snapshot`, `/state` JSON, `/cmd?<key>=<value>&c=<client>` commands, `/console`,
`/logs` (list, convert, delete). One client at a time holds the control lease.

* Top tiles: FC mode, GPS / compass, detector; battery.
* Tools: Detection, MISSIONS, Geofence; ABORT.
* Mission HUD: live step, altitude bar, ABORT · RTL, PASS / FAIL result.
* ☰ menu: logo, Detection entry, camera angle (90° · fixed).
* Geofence editor: map, draw / circle / points, save.

## 6. Configuration

| Where | What |
| --- | --- |
| `src/flight_config.py` | Mode `sky`: 90° tilt, target width, lean / PN gains, model |
| Environment (`runtime.conf` drop-in) | `FC_DEV`, `FC_BAUD`, `CAM_*`, `WASP_MODEL`, `WASP_APP`, `CONTROL_LAW`, `CONTROL_AXES`, `FC_STEER_MODES`, `STREAM_*`, `CV_THREADS`, `GCP_PROJECT`, `JETSON_ID` |
| `~/.config/wasp/` | `detection.json`, `geofence.json`, `seeker_missions.json` |
| `deploy/wasp-config/` | Reference copy of `detection.json` |
| `deploy/fc/` | FC parameter file and udev rule |
| `models.sha256` | Checksums of the shipped weights and engines |

## 7. Cloud

`deploy/gcp/`: Terraform for a GCP VM running Caddy + frps. An `frpc` sidecar
on each Jetson tunnels the UI out. Flight rows, events and the console log go to
Firestore. The cloud setup is shared with WASP Jetsons and was not changed on
this branch.

## 8. Tests

All tests are standalone scripts in `src/tests/` (run with `python3 <file>`).
Simulators: `fake_fc.py`, `sitl_physics.py`; ArduCopter SITL driver:
`sitl_seeker_missions.py` (needs `~/ardupilot` built; see `instructions.md`).
Hardware checks: `fc_check.py`, `fc_param_check.py`, `check_modes.py`,
`cameraTest.py`.

## 9. Branches

| Branch | State |
| --- | --- |
| `seeker` | **This branch**: Seeker only, M1–M7 test missions |
| `virgin` | The snapshot before the split: WASP + Seeker (SEEK / ASTERIX / RFD) + ground planner |
| `main`, others | Older lines of work |

## 10. What was removed (compared to `virgin`)

* `wasp.py`, `safedown.py`, `seek_attack.py`, `idle.py`, `desk_sim.py`
* `asterix_cue.py`, `asterix062_bridge.py`, `fake_asterix.py`, `rfd_ground.py`, `ground_planner.py`
* `minigame/`, `dynamic-sim-preview/`
* Tests: `test_wasp*.py`, `test_safedown.py`, `sitl_safedown.py`, `sitl_proxy.py`, `test_asterix_eketa.py`, `test_rfd_link.py`, `test_seek_attack.py`, `test_seek_transition.py`, `test_test_mode.py`, `test_idle.py`, `test_lock.py`, `sim_lock_wind.py`, `sim_sky_wind.py`, `sim_wasp_guidance.py`, `test_mission.py`, `test_mission_mavlink.py`, `test_hold_wifi.py`, `test_wifi_autonomy.py`, `make_example_flight.py`, `sim_fake_flight.py`
* Docs: `HOW-TO-FLY-el-wasp.md`, `ELKAK.md`, `pilot-instructions-el.md`
* Config: `deploy/wasp-config/{wasp,auto,levels,idle,flight}.json` (only `detection.json` remains)
* From `mission.py`: the entire phase state machine (HOVER, CLIMB, DESCEND, AUTO_*, PUSH, AI, STOP, WASP_READY/FLIGHT/DONE, IDLE, SAFEDOWN); the saved settings for WASP, hover, Auto, levels
* From `seeker_missions.py`: the SEEK flight (ASTERIX cue, RFD downlink, attack, handover)
* From `fc_control.py`: WASP guidance, ADS-B, SafeDown wrappers, the launch/catch/idle steering
* From `mission_ui.html`: WASP panel, SEEK/ENGAGE, ASTERIX tile, hover controls, test mode, mode switching
* Infra names kept (env vars, paths, service name): `WASP_*`, `wasp-tracker`, `~/.config/wasp/`, etc.
* `deploy/gcp/` left unchanged (shared with WASP Jetsons)
