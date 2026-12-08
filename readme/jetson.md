# Jetson Setup: Complete Guide (for Claude or a human)

**Purpose:** Set up a brand-new Jetson Orin Nano Super to fly the Interceptor
drone in Seeker mode: the Jetson serves port 8080 and the laptop ground planner
sends the target. This is the `seeker` branch: WASP, ASTERIX, the RFD radio,
the phone UI and the GCP upload are not part of it. Every step is here. Follow
in order.

**Reference hardware:**
- Jetson Orin Nano Super (JetPack 6 / Jetson Linux R36.5.2)
- TBS LUCID H7 flight controller (ArduCopter) on USB → `/dev/ttyACM0`
- IMX219 CSI camera (ribbon cable, sensor-id 0)
- CAN GPS+compass module on FC CAN port

**Network:**
- Jetson WiFi IP: `192.168.205.160` (field network)
- Laptop IP: `192.168.205.172`
- Both must be on that Wi-Fi. The planner discovers the Jetson on port 8080.

---

## Phase 1: Flash and base OS

1. Flash **JetPack 6** (R36.5.2) using NVIDIA SDK Manager on a host PC.
2. Create user `iknowhow` during OOBE.
3. Connect to WiFi / Ethernet for internet access.
4. After first boot:

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y nvidia-jetpack python3-venv python3-pip python3-opencv \
  python3-libnvinfer python3-scipy python3-matplotlib python3-yaml \
  python3-requests python3-pil python3-lxml python3-future libopenblas-dev \
  git v4l-utils gstreamer1.0-tools gstreamer1.0-plugins-base \
  gstreamer1.0-plugins-good
sudo usermod -aG dialout,video,render "$USER"
```

5. **Log out and log back in** (group changes need a new session).

---

## Phase 2: Clone the repository

```bash
mkdir -p "$HOME/Documents"
git clone --branch virgin https://github.com/ikh-innovation/Interceptor.git \
  "$HOME/Documents/Interceptor"
cd "$HOME/Documents/Interceptor"
```

**Create the compatibility symlink** — the systemd service template references
`~/Documents/wasp`; the repo is now named `Interceptor`:

```bash
ln -sfn "$HOME/Documents/Interceptor" "$HOME/Documents/wasp"
```

Set shorthand variables used throughout:

```bash
export PROJECT_ROOT="$HOME/Documents/Interceptor"
export WASP_PY="$PROJECT_ROOT/.env/yolo/bin/python"
```

---

## Phase 3: Python environment

```bash
cd "$PROJECT_ROOT"
python3 -m venv --system-site-packages .env/yolo
"$WASP_PY" -m pip install --upgrade pip
"$WASP_PY" -m pip install --no-deps -r requirements-jetson.txt
"$WASP_PY" -m pip install --no-deps torch==2.8.0 torchvision==0.23.0 \
  --index-url https://pypi.jetson-ai-lab.io/jp6/cu126
```

**Verify everything is installed:**

```bash
"$WASP_PY" - <<'PY'
import re, cv2, torch, torchvision, tensorrt, ultralytics, pymavlink
assert torch.cuda.is_available(), 'CUDA unavailable'
assert re.search(r'GStreamer:\s+YES', cv2.getBuildInformation()), 'GStreamer unavailable'
print(torch.cuda.get_device_name(0), torch.__version__, torchvision.__version__)
print('TensorRT', tensorrt.__version__, 'OpenCV', cv2.__version__, 'YOLO', ultralytics.__version__)
PY
```

Expected: prints GPU name, versions, no errors.

---

## Phase 4: Model integrity and TensorRT engine

Verify the shipped model weights are intact:

```bash
cd "$PROJECT_ROOT"
sha256sum -c models.sha256
```

All lines must say OK. If any fail, the repo is corrupt — re-clone.

The repo ships pre-built engines. Verify they match this Jetson:

```bash
"$WASP_PY" scripts/export-engine.py --verify-only
```

If it fails (different GPU/TensorRT), rebuild:

```bash
"$WASP_PY" -m pip install --no-deps -r requirements-export.txt
"$WASP_PY" scripts/export-engine.py
"$WASP_PY" scripts/export-engine.py --imgsz 960
```

---

## Phase 5: Flight controller check

**0. Install the udev rule** — ModemManager will probe and lock the ArduPilot
USB port. This rule excludes it and disables USB autosuspend:

```bash
sudo cp "$PROJECT_ROOT/deploy/fc/99-ardupilot.rules" /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Then unplug and replug the FC USB cable (or reboot) so the rule takes effect.

1. Plug the FC into a Jetson USB port. Verify it appears:

```bash
ls /dev/ttyACM* /dev/serial/by-id/usb-ArduPilot*
```

Expected: `/dev/ttyACM0` (or similar).

2. Load the reference parameters (props OFF, outdoors):

```bash
"$WASP_PY" src/tests/fc_param_check.py \
  --conn /dev/serial/by-id/usb-ArduPilot_*-if00 --apply
```

This compares against `deploy/fc/TBS_LUCID_H7_2026-10-28.param` and writes
accepted values. **Never copy sensor calibration IDs.**

3. After loading params, **recalibrate on the new board:**
   - Accelerometer calibration (level)
   - Compass calibration (outdoors, rotate in all axes)
   - RC calibration (all sticks full range)
   - ESC calibration
   - Motor test (props OFF! check order + direction)

4. Verify critical params:

```bash
"$WASP_PY" src/tests/fc_param_check.py \
  --conn /dev/serial/by-id/usb-ArduPilot_*-if00
```

Every line under "App, GPS and ARM checks" must read **OK**:
- `ACRO_TRAINER=0`
- `RC_OVERRIDE_TIME=1`
- `FLTMODE_CH=6` (switch: low=ACRO, middle=STABILIZE, high=ALT_HOLD)
- `SYSID_MYGCS=255`
- `RC5_OPTION=154`
- GPS in EKF, compass on and detected

See [controller.md](controller.md) for full details on every critical parameter.

---

## Phase 6: Camera check

The IMX219 CSI camera needs `nvargus-daemon`:

```bash
sudo systemctl enable --now nvargus-daemon.service
```

Quick test (stop any running tracker first):

```bash
systemctl --user stop wasp-tracker 2>/dev/null || true
CAM_SENSOR_MODE=3 CAM_WIDTH=1280 CAM_HEIGHT=960 CAM_FPS=30 \
  "$WASP_PY" src/tests/cameraTest.py --headless --seconds 15
```

Expected: prints frame stats, no errors. If it fails:
- Check ribbon cable is seated properly
- `sudo systemctl restart nvargus-daemon`
- `ls /dev/video*` should show at least `video0`

---

## Phase 7: App settings (optional, saves time)

If hardware is identical to the reference drone, copy saved configs:

```bash
mkdir -p ~/.config/wasp
cp deploy/wasp-config/*.json ~/.config/wasp/
```

Otherwise, skip this. The tracker uses its built-in detection defaults.

---

## Phase 8: Manual test run (before service install)

Start the app once manually to confirm camera + FC work together:

```bash
cd "$PROJECT_ROOT/src"
WASP_YOLO_PY="$WASP_PY" ./start-wasp.sh
```

On the laptop, same Wi-Fi: `python3 src/ground_planner.py` and open
http://127.0.0.1:9002. You should see **connected** and the camera. Port 8080
on the Jetson is the API (`/hello`, `/state`), not a page to fly from. Press
Ctrl-C to stop.

If manual start fails, fix the issue before proceeding — the service will have
the same problem but with less-visible error output.

---

## Phase 9: Install the wasp-tracker service

```bash
cd "$PROJECT_ROOT"
mkdir -p "$HOME/.config/systemd/user/wasp-tracker.service.d" "$HOME/wasp-logs"

# Copy the service file (template uses ~/Documents/wasp via the symlink from Phase 2)
cp src/wasp-tracker.service "$HOME/.config/systemd/user/wasp-tracker.service"
```

**Create the runtime config override:**

```bash
cat > "$HOME/.config/systemd/user/wasp-tracker.service.d/runtime.conf" <<CONF
[Service]
Environment="WASP_YOLO_PY=$WASP_PY"
Environment="WASP_APP=mission"
Environment="CONTROL_LAW=intercept"
Environment="CONTROL_AXES=roll,pitch,yaw,throttle"
Environment="FC_STEER_MODES=ALT_HOLD,ACRO"
Environment="TRACKER_HEADLESS=1"
Environment="WASP_MODEL=$PROJECT_ROOT/runs/detect/v0/weights/best.engine"
Environment="CV_THREADS=4"
Environment="STREAM_FPS=15"
CONF
```

**Optional env vars** (add to `runtime.conf` only if non-default):

| Variable | Default | When to set |
|----------|---------|-------------|
| `FC_DEV` | auto-detect USB | Non-standard FC port |
| `FC_BAUD` | `115200` | Different baud rate |
| `CAM_SENSOR_ID` | `0` | Multiple CSI cameras |
| `CAM_HFOV_DEG` / `CAM_VFOV_DEG` | IMX219 defaults | Different lens/sensor |
| `MOUNT_TILT_DEG` | `15` | The camera is fixed at 15° above the horizon |
| `TARGET_CLASS` | `0` | Different YOLO class |
| `TARGET_WIDTH_M` | configured in UI | Different target size |
| `STREAM_QUALITY` | `70` | Trade bandwidth for quality |

**Set Jetson power mode** (do once, persists across reboots):

```bash
sudo nvpmodel -m 0          # max performance
sudo jetson_clocks           # lock clocks (optional, run after each boot or add to rc.local)
```

**Enable linger (so user services start at boot, not just at login):**

```bash
sudo loginctl enable-linger "$USER"
```

**Start the service:**

```bash
systemctl --user daemon-reload
systemctl --user enable --now wasp-tracker.service
systemctl --user status wasp-tracker.service --no-pager
```

**Verify the HTTP server is up:**

```bash
curl --fail http://127.0.0.1:8080/state | python3 -m json.tool
```

Expected: JSON with `linked`, `fc_mode`, `cam_frame`, etc.

---

## Phase 10: No cloud relay on this branch

The phone UI, Firestore upload and `deploy/gcp/` are not on `seeker`. The
laptop ground planner talks to port 8080 on the same Wi-Fi. While the drone is
armed the Jetson keeps a local `control_*.csv` only.

---

## Phase 11: Reboot test

This is the most important step. **Reboot the Jetson:**

```bash
sudo reboot
```

After reboot, verify **without logging in** (services must auto-start):

1. **From the laptop** (same WiFi network):

```bash
# HTTP server up?
curl --fail http://192.168.205.160:8080/state | python3 -m json.tool

# Camera delivering frames?
curl -s http://192.168.205.160:8080/state | python3 -c "
import json,sys; j=json.load(sys.stdin)
print('Camera:', 'OK' if j.get('cam_frame') and not j.get('cam_error') else j.get('cam_error','no frames'))
print('FC:', 'linked' if j.get('linked') else 'NOT linked')
print('Mode:', j.get('fc_mode','--'))
"
```

2. **From the laptop** (same Wi-Fi): `python3 src/ground_planner.py` and open
   http://127.0.0.1:9002 — status **connected**, camera picture live. See
   [fly.md](fly.md).

---

## Phase 12: Run the test suite

```bash
cd "$PROJECT_ROOT"
"$WASP_PY" -m unittest discover -s src/tests -v
```

Or individually:

```bash
"$WASP_PY" src/tests/test_wifi_target.py
"$WASP_PY" src/tests/test_ground_planner.py
"$WASP_PY" src/tests/test_camera_modes.py
```

All must pass.

---

## Phase 13: Bench check (props OFF)

**Outdoors, props OFF.** Do not press GO.

1. Power up flat. On the laptop planner, GPS shows satellites and the FC mode
   is ALT_HOLD. The camera picture is live.
2. Mode switch **UP** (ALT_HOLD). Throttle stick **DOWN**. Arm switch down.
3. Draw a point on the map. The planner must show a target and the status
   stays connected. Clear it. Do not press GO with props on.

If the planner stays on **lost** or **no drone**, do not fly. Debug with:

```bash
journalctl --user -u wasp-tracker -f
```

---

## Quick reference: services on this Jetson

| Service | Purpose | Check |
|---------|---------|-------|
| `nvargus-daemon` (system) | CSI camera driver | `sudo systemctl status nvargus-daemon` |
| `wasp-tracker` (user) | Interceptor app | `systemctl --user status wasp-tracker` |
| laptop `ground_planner.py` | Map, camera, GO / ABORT | http://127.0.0.1:9002 |

**Restart everything after code changes:**

```bash
cd ~/Documents/Interceptor && git pull
systemctl --user restart wasp-tracker.service
```

**Logs:**

```bash
# App logs
tail -f ~/wasp-logs/wasp-tracker.log

# Cloud tunnel
sudo journalctl -u frpc -f

# Camera daemon
sudo journalctl -u nvargus-daemon -n 50
```

---

## Safety checklist before every flight

- [ ] Props tight, arms locked
- [ ] Battery charged, voltage above 12.0 V (3S) / 16.0 V (4S)
- [ ] GPS lock: planner shows satellites and a position on the map
- [ ] Compass healthy (EKF position, not only a satellite count)
- [ ] Camera: live picture in the planner
- [ ] FC linked: planner shows the mode (ALT_HOLD before GO)
- [ ] Mode switch DOWN = ACRO, MIDDLE = STABILIZE, UP = ALT_HOLD
- [ ] Geofence drawn on the planner if the flight should stay inside one
- [ ] Pilot can take over at any time: mode switch UP → MIDDLE
- [ ] Wind < 5 m/s for first flights

---

## Troubleshooting

| Symptom | Fix |
|---------|-----|
| Camera black | `sudo systemctl restart nvargus-daemon && systemctl --user restart wasp-tracker` |
| FC not linked | Check USB cable, `ls /dev/ttyACM*`, restart service |
| Planner says no drone | Same Wi-Fi, `curl http://<jetson>:8080/hello`, or `--drone <ip>` |
| GO refused | The planner prints the drone's reason (no GPS, no target, already following) |
| Pilot can't take over | Mode switch UP → MIDDLE (off GUIDED) |

---

## Related documents

| Document | What it covers |
|----------|---------------|
| [overview.md](overview.md) | What the drone does on this branch |
| [install.md](install.md) | Detailed hardware tuning (camera modes, FOV, FC env vars, SITL) |
| [controller.md](controller.md) | Every FC parameter the app depends on and why |
| [fly.md](fly.md) | Pull, same Wi-Fi, `python3 src/ground_planner.py` |
| [status.md](status.md) | What is on this branch and how it fits together |
| `deploy/fc/TBS_LUCID_H7_2026-10-28.param` | Reference FC parameter file |
| `deploy/wasp-config/detection.json` | Detection settings (camera mode, sky gate, engine) |
| [video.md](video.md) | Video stabilization details |
| [lte.md](lte.md) | LTE USB stick |
