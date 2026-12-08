# Seeker: move to another Jetson

For the `seeker` branch: the Jetson flies a Wi-Fi target from the laptop
ground planner. WASP, ASTERIX, the RFD radio and the phone UI are not on this
branch. Keep the controller disarmed during installation and bench checks.

## 1. Clone the complete project

```bash
mkdir -p "$HOME/Documents"
git clone --branch seeker git@github.com:ikh-innovation/Interceptor.git "$HOME/Documents/wasp"
cd "$HOME/Documents/wasp"
PROJECT_ROOT="$PWD"
WASP_PY="$PROJECT_ROOT/.env/yolo/bin/python"
sha256sum -c models.sha256
```

The trained `runs/detect/v0/weights/best.pt` and its `best.engine` (640 px) and
`best_960.engine` (960 px) are in Git, built on an Orin Nano Super with TensorRT 10.3.
The repository-root engines are older alternatives; the configured model is the
pair under `runs/detect/v0/weights`. Code, UI, fonts, logo, tests, launchers and
service template are included. Python environments and flight logs are local.

## 2. Install the matching Jetson environment

Reference system: Orin Nano Super; Jetson Linux **R36.5.2**; Ubuntu 22.04;
Python 3.10; CUDA 12.6; TensorRT 10.3; PyTorch 2.8.0 / Torchvision 0.23.0;
OpenCV 4.5.4 with GStreamer; Ultralytics 8.4.67.

Flash JetPack for the destination board. Install its system camera/TensorRT
packages, then create a local Python environment:

```bash
sudo apt update
sudo apt install -y nvidia-jetpack python3-venv python3-pip python3-opencv \
  python3-libnvinfer python3-scipy python3-matplotlib python3-yaml \
  python3-requests python3-pil python3-lxml python3-future libopenblas-dev \
  git v4l-utils gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good
sudo usermod -aG dialout,video,render "$USER"
python3 -m venv --system-site-packages .env/yolo
"$WASP_PY" -m pip install --upgrade pip
"$WASP_PY" -m pip install --no-deps -r requirements-jetson.txt
# Reference JetPack 6 / CUDA 12.6 wheels; use the destination's matching builds.
"$WASP_PY" -m pip install --no-deps torch==2.8.0 torchvision==0.23.0 \
  --index-url https://pypi.jetson-ai-lab.io/jp6/cu126
```

Log out/in after changing groups. Keep system OpenCV and TensorRT; pip OpenCV
wheels can replace the GStreamer build. For a different JetPack, select matching
CUDA PyTorch/Torchvision builds using the [Jetson installation guide](https://docs.ultralytics.com/guides/nvidia-jetson/).

```bash
"$WASP_PY" - <<'PY'
import re, cv2, torch, torchvision, tensorrt, ultralytics, pymavlink
assert torch.cuda.is_available(), 'CUDA unavailable'
assert re.search(r'GStreamer:\s+YES', cv2.getBuildInformation()), 'GStreamer unavailable'
print(torch.cuda.get_device_name(0), torch.__version__, torchvision.__version__)
print('TensorRT', tensorrt.__version__, 'OpenCV', cv2.__version__, 'YOLO', ultralytics.__version__)
PY
```

## 3. Verify or rebuild TensorRT

First try the shipped engine on a matching Jetson/JetPack installation:

```bash
"$WASP_PY" scripts/export-engine.py --verify-only
```

If the GPU or TensorRT differs, rebuild **on the destination** from the tracked
`.pt`. Serialized engines have hardware/version compatibility limits; see
[NVIDIA's engine portability notes](https://docs.nvidia.com/deeplearning/tensorrt/latest/getting-started/support-matrix.html#engine-portability).

```bash
"$WASP_PY" -m pip install --no-deps -r requirements-export.txt
"$WASP_PY" scripts/export-engine.py
```

Export uses FP16, 640 × 640, batch 1, static shapes, workspace 2 GiB.
A larger input for far, small targets is built the same way next to it, without touching
`best.engine`: `"$WASP_PY" scripts/export-engine.py --imgsz 960` writes `best_960.engine`.
The tracker loads every `best_<size>.engine` beside the selected engine at start; the app's
Detection > Engine row switches between them between frames and saves the choice as the default.
The rebuilt engine will have a different checksum. Verify the shipped checksums
before rebuilding; the source `.pt` stays unchanged. Select the verified engine
explicitly with `WASP_MODEL=/absolute/path/to/best.engine`. For a CPU/PyTorch
diagnostic run, set `WASP_MODEL` to `best.pt` and `USE_ENGINE=0`.

## 4. Tune for the new controller and camera

| Item | Where / what to set |
| --- | --- |
| FC USB and baud | `FC_DEV=/dev/serial/by-id/...`, `FC_BAUD=115200`; check the actual port and firmware |
| Camera connection | CSI sensor ID, ribbon/driver; `CAM_DEV`, `CAM_SENSOR_ID` |
| Camera modes | `CameraConfig` and `CAM_MODES` in `src/tracker.py`; current IMX219: mode 3 / 1280×960 / 30 FPS, mode 4 / 1280×720 / 60 FPS, mode 0 / 3280×2464 / 21 FPS (8 MP). Frames stay in NVMM memory: `src/hw_capture.py` scales the preview and detection crops on the VIC (`HW_CAPTURE=0` forces the old CPU pipeline, which is also the automatic fallback). A switch only counts once the camera delivers the mode's frame size; the app's Camera row shows what it is delivering |
| Camera field of view | Measure lens/sensor FOV; set `CAM_HFOV_DEG`, `CAM_VFOV_DEG`, and the 60 FPS crop fractions in `CAM_MODES` |
| Physical mounting | `MOUNT_TILT_DEG` in `src/flight_config.py`, `CAMERA_MOUNT_DEG` in `src/mission.py`; the camera is fixed at 15° above the horizon (`camera-mount-15.png`) |
| Image rotation | `CAM_FLIP_METHOD`; the image axes must match the body axes |
| Detector | `WASP_MODEL`, `TARGET_CLASS`; the shipped model has one class named `0` |
| Target size | `TARGET_WIDTH_M` in `src/flight_config.py`; match the real target width |
| Seeker tuning | `MAX_LEAN_DEG`, `ROLL_PN_GAIN` and `MODES['sky']` in `src/flight_config.py` |
| Processing / network | `CV_THREADS` (reference 4), `STREAM_PORT` (8080), `STREAM_FPS` (15; use 30 for a 30 FPS web preview), `STREAM_QUALITY` (70) |
| Jetson performance | Choose a supported `nvpmodel` power mode and cooling; run `sudo jetson_clocks` if appropriate for the board |

Calibrate the new FC's sensors, RC channels, motor/frame setup and failsafes using
its normal setup procedure. GO refuses to arm without a GPS fix and an EKF
position; the planner shows the reason. Keep controller-specific tuning out of
the shared model files.

Stabilization starts OFF. It uses full-frame black padding and fresh existing
gyro rates when mounting/axes are known; otherwise optical flow. It changes the
preview only. See [stabilization details](src/VIDEO_STABILIZATION.md).

## 4b. Replacement flight controller, camera or settings

**Jetsons that already fly:** pull `seeker` and restart the app:

```bash
cd "$PROJECT_ROOT"
git pull
systemctl --user restart wasp-tracker.service
```

The geofence is not in git: it stays in `~/.config/wasp/geofence.json` on that
Jetson. Draw it in the ground planner for each aircraft.

Everything needed to rebuild the drone is in the repository:

| What | Where |
| --- | --- |
| FC parameters (all 1271, read 2026-10-28, GPS and compass on) | `deploy/fc/TBS_LUCID_H7_2026-10-28.param` |
| What each app-critical parameter does | `controller-settings.md` |
| Detection settings (camera mode, sky gate, engine) | `deploy/wasp-config/detection.json` |
| Mission procedure (Greek) | `HOW-TO-FLY-el-seeker.md` |

**New FC (same model, ArduCopter):**
1. Flash the same ArduCopter version.
2. Stop the app (`systemctl --user stop wasp-tracker`) and run
   `"$WASP_PY" src/tests/fc_param_check.py --conn /dev/serial/by-id/usb-ArduPilot_*-if00 --apply`:
   it lists every difference from `deploy/fc/TBS_LUCID_H7_2026-10-28.param` and writes the ones
   you accept, one by one, read back (sensor calibrations and IDs are never copied). Or in
   Mission Planner: Full Parameter List → Load from file → Write Params. Reboot the FC, start
   the app again.
3. **Recalibrate on the new board.** The file carries the old board's sensor
   offsets. Do the accelerometer, compass, radio (RC) and ESC calibration, and
   check motor order and direction with Motor Test, props off.
4. Run `fc_param_check.py` again without `--apply`: every line under "App, GPS and ARM
   checks" must read OK (`ACRO_TRAINER=0`, `RC_OVERRIDE_TIME=1`, `FLTMODE_CH=6` with switch
   low ACRO / middle STABILIZE / high ALT_HOLD, `SYSID_MYGCS=255`, `RC5_OPTION=154`, GPS in the
   EKF, compass on and detected). All the values and why are in `controller-settings.md`.
5. For a different FC model or frame, don't load the whole file. Set only
   section 1 of `controller-settings.md` by hand.

**New camera:** same IMX219 module, nothing to change. For another sensor or
lens, measure the field of view and set `CAM_HFOV_DEG`, `CAM_VFOV_DEG` and the
`CAM_MODES` table (section 4). The mount stays at 90°.

**App settings:** with identical hardware, copy them before the first start:
`mkdir -p ~/.config/wasp && cp deploy/wasp-config/detection.json ~/.config/wasp/`.
Otherwise leave them out; the tracker uses its built-in detection defaults.

**GPS with compass:** the drone uses a **CAN (DroneCAN)** GPS + compass module on the FC's CAN
port (`GPS1_TYPE 9`, `CAN_P1_DRIVER 1`, `CAN_D1_PROTOCOL 1`). A serial module instead: TX to R2,
RX to T2 (SERIAL2, `GPS1_TYPE 1`), compass SDA / SCL to the FC's I2C. Calibrate the compass in
Mission Planner, outdoors. The ground planner must show a GPS position before GO.

**After any replacement:** do a props-off bench check, outdoors (GO needs a GPS
position): power up flat, mode switch UP (ALT_HOLD), throttle and arm switch
down. On the laptop, `python3 src/ground_planner.py` must show **connected**,
a position and the camera. Do not press GO with the props on. See
`HOW-TO-FLY-el-seeker.md`.

## 5. Start manually, then install automatic startup

```bash
cd "$PROJECT_ROOT"
WASP_YOLO_PY="$WASP_PY" src/start-wasp.sh
```

On the laptop, same Wi-Fi, `python3 src/ground_planner.py` and open
http://127.0.0.1:9002 (`hostname -I` on the Jetson is the drone IP if discovery
misses it). Confirm the camera and **connected**, then stop the manual process
before installing the service:

```bash
mkdir -p "$HOME/.config/systemd/user/wasp-tracker.service.d" "$HOME/wasp-logs"
cp src/wasp-tracker.service "$HOME/.config/systemd/user/wasp-tracker.service"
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
sudo systemctl enable --now nvargus-daemon.service
sudo loginctl enable-linger "$USER"
systemctl --user daemon-reload
systemctl --user enable --now wasp-tracker.service
systemctl --user status wasp-tracker.service --no-pager
```

The template expects `~/Documents/wasp`; adjust `WorkingDirectory` and `ExecStart`
if you clone elsewhere. Add the destination's serial/camera/FOV settings to
`runtime.conf`. Check existing overrides with `systemctl --user cat wasp-tracker`.
Logs go to `~/wasp-logs/` and, while the drone is armed, a local
`control_*.csv` under the tracker's log directory. Saved detection and geofence
files live in `~/.config/wasp/`. Local logs, captures, credentials, and Python
environments are intentionally not committed.

## 6. Verify the transfer

```bash
"$WASP_PY" src/tests/test_video_stabilization.py
"$WASP_PY" src/tests/test_wifi_target.py
"$WASP_PY" src/tests/test_camera_modes.py
curl --fail http://127.0.0.1:8080/hello
curl --fail http://127.0.0.1:8080/state | python3 -m json.tool
```

`/hello` answers `{"service":"seeker-drone",...}`. Camera-only diagnostics (stop
the service so the diagnostic owns the camera):

```bash
systemctl --user stop wasp-tracker
CAM_SENSOR_MODE=3 CAM_WIDTH=1280 CAM_HEIGHT=960 CAM_FPS=30 \
  "$WASP_PY" src/tests/cameraTest.py --headless --seconds 15
systemctl --user start wasp-tracker
```

Verify startup after reboot while disarmed. Flying is in
`HOW-TO-FLY-el-seeker.md`: same Wi-Fi, then `python3 src/ground_planner.py` on
the laptop.
