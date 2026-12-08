# Interceptor: project status (branch `virgin`, 2026-12-08)

A snapshot of the project as it stands on `virgin` at commit `d1cc3f7`, before
the `seeker` branch was cut from it. The `seeker` branch removes WASP, ASTERIX,
the RFD link and the ground planner, so this page is the record of everything
that exists here, how the pieces fit, and what state each one is in.

The operating procedures are in separate files and are not repeated here:

| File | What it covers |
| --- | --- |
| `instructions.md` | Moving the app to a new Jetson: environment, TensorRT, tuning, service, verification |
| `JETSON_SETUP.md` | Jetson setup from scratch |
| `LTE-STICK-SETUP.md` | LTE stick for the cloud link |
| `controller-settings.md` | Every flight controller parameter the app relies on, and why |
| `HOW-TO-FLY-el-wasp.md` | WASP flight procedure (Greek) |
| `HOW-TO-FLY-el-seeker.md` | Seeker flight procedure: SEEK and test missions M1–M7 (Greek) |
| `pilot-instructions-el.md` | Pilot's quick card: mode switch, SafeDown, catch (Greek) |
| `ELKAK.md` | Ground planner on the field: TEST and ELKAK (EKETA) setups (Greek) |
| `deploy/gcp/README.md`, `deploy/gcp/NEW_JETSON.md` | Cloud relay and dashboard |
| `src/VIDEO_STABILIZATION.md` | Preview stabilization |
| `src/minigame/README.md` | WASP guidance browser minigame |

---

## 1. What the system is

An interceptor drone. A Jetson Orin Nano Super on an ArduCopter quad (TBS Lucid
H7 FC) runs a YOLO detector on a CSI camera (IMX219) fixed at **90°, looking
straight up**, and drives the FC over MAVLink (RC overrides and GUIDED
commands). The operator uses a phone web app served by the Jetson; a pilot with
an RC transmitter can always take the drone back.

There are two flight modes, chosen in the app (☰ → PARAMETERS → flight mode):

* **WASP**: launch from a tilted stand at full throttle in ACRO and steer at
  the target from the camera by body rates. SafeDown, catch and geofence bring
  it home.
* **Seeker**: take off in GUIDED and fly to a target position from an ASTERIX
  CAT062 radar feed (over the RFD radio or UDP), then attack in ALT_HOLD once
  the camera locks on. The same mode runs the M1–M7 safety test missions.

```
 Radar (EKETA) ──CAT062/UDP──► Laptop: ground_planner.py ──RFD radio──► Jetson
                                  (map, targets, SEEK/ABORT/RTL)        │
                                                                        │ MAVLink (USB)
 Phone ──HTTP :8080 (Wi-Fi, or HTTPS via GCP relay)──► Jetson ◄────────► FC (ArduCopter)
                                                        │
                                                        └── CSI camera (90°, up) → YOLO / TensorRT
```

## 2. Hardware and software baseline

| Item | Value |
| --- | --- |
| Companion | Jetson Orin Nano Super, Jetson Linux R36.5.2, Ubuntu 22.04, Python 3.10 |
| GPU stack | CUDA 12.6, TensorRT 10.3, PyTorch 2.8.0, Torchvision 0.23.0, Ultralytics 8.4.67, OpenCV 4.5.4 with GStreamer |
| Flight controller | TBS Lucid H7, ArduCopter (parameters in `deploy/fc/TBS_LUCID_H7_2026-10-28.param`, 1271 values) |
| GPS / compass | DroneCAN module on CAN1 (`GPS1_TYPE 9`) |
| Camera | IMX219 CSI, fixed 90° up. Modes: 1280×960@30, 1280×720@60, 3280×2464@21 |
| Detector | `runs/detect/v0/weights/best.pt`, with `best.engine` (640 px) and `best_960.engine` (960 px) built for TensorRT 10.3. One class, `0` (drone). Root-level `*.engine` / `yolo*.pt` / `yolo26s.onnx` are older alternatives |
| Radio | RFD900-class pair: one on the laptop, one on the Jetson's USB |
| RC | Pilot transmitter: CH5 arm switch, CH6 flight mode (low ACRO / middle STABILIZE / high ALT_HOLD), CH8 takeover button |

## 3. Runtime on the Jetson

`wasp-tracker.service` (systemd user unit, `src/wasp-tracker.service`) →
`src/start-wasp.sh` → `src/run.py` → `src/tracker.py`.

* `start-wasp.sh` exports `flight_config.py --shell`, the GCP variables and
  waits for `/dev/video0`.
* `run.py` re-executes in the YOLO venv, waits for the FC on
  `/dev/serial/by-id`, identifies ArduPilot (MAVLink) or Betaflight (MSP),
  optionally checks that RC overrides are accepted, sets the INTERCEPT preset
  (`CONTROL_LAW=intercept`, `CAM_TILT_DEG=90`) and runs `tracker.py`.
  `--router` puts MAVProxy in the path; the default is direct serial.
* `src/start-wasp-sky.sh` is an interactive launcher for a bench run with a
  display.

Logs: `~/wasp-logs/wasp-tracker.log` (console), `src/data/` (flight CSVs,
events, metadata, battery). Saved settings: `~/.config/wasp/*.json`.

### 3.1 Source map (`src/`)

| Module | Lines | Role |
| --- | ---: | --- |
| `tracker.py` | 2368 | Main loop: camera capture (CPU or NVMM/VIC via `hw_capture.py`), sky mask, YOLO/TensorRT detection with adaptive zoom, Kalman tracking, template follower, HUD drawing, recording, phone command dispatch, console log |
| `fc_control.py` | 4215 | FC link: `ArduPilotAcro` (MAVLink: RC overrides, modes, arm, GUIDED goto / velocity, params, telemetry, ADS-B in), `BetaflightAcro` (MSP), `OfflineBackend`; control laws `ControlLaw` (servo) and `InterceptLaw` (PN); `AcroCommander` (50 Hz TX loop, mission gate, CSV/Firestore log rows) |
| `mission.py` | 1951 | `Mission`: the phase state machine (PILOT, HOVER, CLIMB, DESCEND, SCOUT, AUTO_*, PUSH, AI, STOP, WASP_READY/FLIGHT/DONE, IDLE, SAFEDOWN), phone commands, saved settings |
| `seeker_missions.py` | 2311 | Seeker test missions M1–M7 and the SEEK flight (GUIDED follow of the ASTERIX cue, camera lock, ALT_HOLD attack, RTL); pre-flight checks; per-run CSV; RFD telemetry downlink |
| `seek_attack.py` | 113 | SEEK's ALT_HOLD attack after the camera lock: lean toward the target ray, climb into it |
| `wasp.py` | 591 | WASP guidance: camera ray → world bearing (`WaspGuidance`), steering profiles (smooth, standard, responsive, extra, dynamic), launch, blend, ACRO body-rate output |
| `safedown.py` | 932 | WASP recovery: LEVEL → STOP → RTL/LAND, and the STABILIZE "catch" that brakes to a hover and measures `MOT_THST_HOVER` |
| `idle.py` | 89 | IDLE: ALT_HOLD, level, yaw hold, height hold, after ABORT or the run's time limit in hover tracking |
| `geofence.py` | 88 | Polygon fence: inside/outside and distance to the edge |
| `follower.py` | 257 | Template (NCC) follower that bridges detection gaps |
| `video_stabilization.py` | 248 | Optical-flow / gyro preview stabilization (preview only) |
| `hw_capture.py` | 218 | NVMM capture, VIC-scaled preview and detection crops |
| `mjpeg_stream.py` | 554 | HTTP server: phone UI, MJPEG, `/state`, `/cmd`, flight log list and download, control lease |
| `mission_ui.html` | 3240 | The phone app (single page) |
| `flight_config.py` | 175 | Mode table (`sky`), camera tilt, target width, model; `--shell` for the launcher |
| `flight_logging.py` | 281 | Per-flight CSV + events + metadata, battery log |
| `log_uploader.py`, `console_log_uploader.py` | 307 | Firestore upload of flight rows and the console log |
| `flight_report.py` | 156 | Flight summary |
| `asterix_cue.py` | 647 | Jetson side of the cue: CAT062 over UDP, `$RFD…` lines from the RFD serial, ADS-B from the FC, track list and selection, RFD commands/telemetry |
| `asterix062_bridge.py` | 537 | Laptop bridge: CAT062 → SBS-1 (Mission Planner), ADSB_VEHICLE, or `$RFD` serial lines |
| `fake_asterix.py` | 186 | EKETA-format CAT062 emitter for field tests |
| `ground_planner.py` | 1773 | Laptop ground station (browser map): TEST tab (draw fake targets) and ELKAK tab (real EKETA tracks), SEEK / SWAP / ABORT / RTL over RFD |
| `rfd_ground.py` | 557 | Laptop RFD link (acked commands), EKETA-EAB gateway (UDP 18200 in, WebSocket ACK + telemetry out), map tile cache |
| `desk_sim.py` | 341 | Hover-only desk simulator for `Mission` |
| `minigame/` | | Browser minigame of WASP guidance |
| `run.py`, `start-wasp.sh`, `start-wasp-sky.sh`, `wasp-tracker.service` | | Launch chain |

## 4. Flight modes in detail

### 4.1 WASP

Phone: **ARM** (the app arms the FC over MAVLink; 2.5 s amber countdown while
the motors spool) → blue **LAUNCH WASP** within 10 s → full throttle in ACRO.
`Wasp` steers by body rates from the camera ray rotated by the FC attitude;
without a fresh target it holds zero rates at launch throttle. Settings are in
PARAMETERS → WASP: steering profile (smooth, standard, responsive, extra,
dynamic; dynamic brakes from the gyro and is fixed), launch timer, centre timer,
throttle, gain, lead, rate, camera roll. They are saved in
`~/.config/wasp/wasp.json` (`deploy/wasp-config/wasp.json` is the reference set).
A **test mode** places a virtual target on the image that drifts to the centre.

The flight ends in one of these ways:

1. **Pilot takeover**: throttle stick crosses the takeover threshold (latched);
   every channel returns at once, in any phase, SafeDown included.
2. **SAFEDOWN button**: land in place (no GPS needed).
3. **Switch up (ALT_HOLD)**: SafeDown with RTL to the GO point, then land and disarm.
4. **Switch middle (STABILIZE)**: catch: level, brake to a hover, measure and
   save `MOT_THST_HOVER`, then the pilot flies.
5. **Geofence breach**: SafeDown and RTL.
6. **Jetson failure**: FC GCS failsafe (`FS_GCS_ENABLE=1`, 2 s) → RTL.

### 4.2 Seeker: SEEK (ASTERIX-cued)

1. A target arrives on the Jetson as ASTERIX CAT062: over UDP (unicast or
   multicast, `ASTERIX_UDP_PORT`, default 8600), as `$RFD` lines from the
   laptop over the RFD radio, or as ADS-B through the FC.
2. SEEK (phone, or the laptop's GO over RFD): pre-flight checks, ARM in GUIDED,
   takeoff, climb, yaw toward the target, follow it in GUIDED (up to the FC's
   `WPNAV_SPEED`, default 20 m/s), 10 m below it, with an optional stand-off.
3. A new track: "switch?" offer. Cue lost: hold 10 s in GUIDED, then ALT_HOLD.
4. The camera holds a confident detection for `det_s` (0.5 s) within
   `det_range`: switch to ALT_HOLD and `SeekAttack` climbs into the target
   (lean toward its ray, climb while it is near overhead). It ends when the
   target has passed, is lost for 1.5 s, or after 15 s; then a 2 s hover and RTL.
5. ABORT is RTL in every phase. A geofence approach is BRAKE, alarm, then RTL.
   The pilot's switch takes over at any moment.

The laptop end is `ground_planner.py` (see `ELKAK.md`): TEST draws a circle,
line or freehand target and sends it as fake ASTERIX; ELKAK receives real
CAT062 from the EKETA-EAB server, ACKs every datagram and reports the drone's
position every second over WebSocket so it is not taken for a hostile.

RFD protocol (NMEA-style lines, `*HH` = XOR checksum):

| Direction | Line | Use |
| --- | --- | --- |
| laptop → drone | `$RFD,<tid>,<lat>,<lon>,<alt>,<REL\|MSL>` | targets, 5 Hz |
| laptop → drone | `$RFDSYNC,<tid>,…` | which targets are alive |
| laptop → drone | `$RFDCMD,#<seq>,<command>` | SEEK / ABORT / RTL / SWAP / FOLLOW, resent until acked |
| drone → laptop | `$RFDACK,<seq>,<1\|0>,<message>` | one per command |
| drone → laptop | `$RFDTEL,<json>` | status for the map, 2 Hz |
| drone → laptop | `$RFDPAR,<json>` | SEEK settings, every 10 s |

### 4.3 Seeker: test missions M1–M7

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
| M6 | Geofence test | Up, a line at the fence: stop before it, alarm, RTL (the only mission that uses the fence) |
| M7 | Link-loss test | Up, a line, RESTART APP in flight: the FC must RTL by itself; the app comes back and shows the result |

Lines and climbs are velocity targets along a straight line with GPS
cross-track correction (never more than 3 m off). Limits that no screen can
switch off: the altitude limit (NOTAM, default 120 m), the geofence for M6 and
SEEK, and the pre-flight checks (GPS, battery, FC link, RC, fence, route inside
fence, FC settings).

### 4.4 Seeker: hover tracking (disabled)

`mission.py` still holds the original 30° hover tracker: phone CLIMB / DESCEND /
yaw holds and steps, LOCK heading, AUTO (climb, align, go), ENGAGE → PUSH → AI
(the `InterceptLaw` PN steering in ALT_HOLD) → STOP, and IDLE after ABORT or
the run's time limit. Since the camera became fixed at 90°, `AcroCommander`'s
mission gate refuses it ("built for a 30 degree camera … use SEEK or WASP"), so
none of it flies today.

## 5. Phone app

Served by `mjpeg_stream.py` on port 8080: `/` the UI, `/stream` MJPEG,
`/snapshot`, `/state` JSON, `/cmd?<key>=<value>&c=<client>` commands, `/console`,
`/logs` (list, convert, delete). One client at a time holds the control lease.

* Top tiles: FC mode, GPS / compass, ASTERIX (Seeker), detector; Jetson power
  and drone battery.
* WASP screen: Detection, Flight, Test, Geofence tools; SAFEDOWN and ARM /
  LAUNCH WASP.
* Seeker screen: Detection, Flight, MISSIONS, Geofence tools; ABORT and SEEK /
  ENGAGE; mission HUD; ASTERIX target list with SEEK settings and UDP input.
* ☰ menu: flight mode (Seeker / WASP), camera angle confirmation (90°),
  PARAMETERS (detection: sky gate, follower, camera mode, stabilization, engine;
  Manual / Auto hover settings; WASP settings and camera alignment; test mode),
  log.
* Geofence editor: map, draw / circle / points, save.

## 6. Configuration

| Where | What |
| --- | --- |
| `src/flight_config.py` | Mode `sky`: 90° tilt, target width, lean / PN gains, model |
| Environment (`runtime.conf` drop-in) | `FC_DEV`, `FC_BAUD`, `CAM_*`, `WASP_MODEL`, `WASP_APP`, `CONTROL_LAW`, `CONTROL_AXES`, `FC_STEER_MODES`, `STREAM_*`, `CV_THREADS`, `ASTERIX_UDP_PORT`, `ASTERIX_MCAST`, `ASTERIX_IFACE`, `RFD_DEV`, `GCP_PROJECT`, `JETSON_ID` |
| `~/.config/wasp/` | `wasp.json`, `auto.json`, `levels.json`, `detection.json`, `flight.json`, `idle.json`, `geofence.json`, `seeker_missions.json` |
| `deploy/wasp-config/` | Reference copies of the above for identical hardware |
| `deploy/fc/` | FC parameter file and udev rule |
| `models.sha256` | Checksums of the shipped weights and engines |

## 7. Cloud

`deploy/gcp/`: Terraform for a GCP VM running Caddy + frps, reached as
`<ip>.sslip.io` over HTTPS with basic auth; an `frpc` sidecar on each Jetson
tunnels the UI out. The VM serves a "Drones Online" dashboard
(`vm/dashboard.html`, `vm/drone_api.py`). Flight rows, events and the console
log go to Firestore (`log_uploader.py`, `console_log_uploader.py`,
`cloud_function/`) when `GOOGLE_APPLICATION_CREDENTIALS` is set.

## 8. Tests

All tests are standalone scripts in `src/tests/` (run with `python3 <file>`).
Simulators: `fake_fc.py`, `sitl_physics.py`, `sim_*.py`; ArduCopter SITL
drivers: `sitl_launch.py`, `sitl_safedown.py`, `sitl_seeker_missions.py`
(need `~/ardupilot` built; see `instructions.md`). Hardware checks: `fc_check.py`,
`fc_param_check.py`, `check_modes.py`, `cameraTest.py`.

Baseline results for this commit are recorded in section 11.

## 9. Branches

| Branch | State |
| --- | --- |
| `virgin` | This snapshot: WASP + Seeker (SEEK / ASTERIX / RFD) + ground planner |
| `seeker` | Cut from here: Seeker only, without WASP, ASTERIX, RFD or the ground planner, for the new Seeker design |
| `main`, `rfd_branch`, `backup/laptop-planner-fixes*` | Older lines of work |
| `origin/WASP-*`, `origin/IN-*`, others | Ticket branches on the remote |

## 10. Recent work (newest first)

* `d1cc3f7` Asterix fix and changes for height
* `d101931` Dynamic box centred on the first sample
* `0efb22f`, `7976de0` Dynamic WASP profile (brakes from the gyro) and its camera-view previews (`dynamic-sim-preview/`)
* `9f1fb8c` New TensorRT engines; GCP variables in the service
* `4921cc5`, `d76fe76` SEEK attacks in ALT_HOLD after the camera lock (no WASP handover)
* `894eaa0` RFD back on the Jetson's USB (MAVLink TUNNEL transport reverted)
* `2d73b9a` Camera fixed at 90° everywhere
* `0ea5700` RFD-only ground link: telemetry, acked commands, FOLLOW, EKETA gateway

## 11. Test baseline

Pending: filled in by the next commit on `virgin`.
