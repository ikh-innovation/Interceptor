# Seeker: flight controller settings

ArduCopter settings for the Seeker drone (Wi-Fi target follower): what the app and
the pilot's takeover need, and what the pilot decides.
The full current list is `readme/TBS_LUCID_H7_2026-12-18.param`. It was read live
on 2026-12-18 from the connected TBS Lucid H7 (Copter 4.6.1, disarmed, 1285
parameters). The read did not write anything to the board.

On that read the board was holding `WPNAV_SPEED` 3500, `WPNAV_ACCEL` 566,
`WPNAV_SPEED_UP` 1000, `WPNAV_SPEED_DN` 1000, `WPNAV_ACCEL_Z` 400, `WPNAV_JERK` 2,
`ANGLE_MAX` 3000, `PSC_JERK_XY` 5, `PSC_JERK_Z` 5, `GUID_TIMEOUT` 3,
`FS_GCS_ENABLE` 0 and `RTL_SPEED` 0.

The "Now" column in the tables below is the older reference
`deploy/fc/TBS_LUCID_H7_2026-10-28.param` (read back on 2026-10-28, GPS and compass
on). `src/tests/fc_param_check.py` still compares an FC with that October file and
writes the differences one by one (`--apply`). Or change parameters in Mission
Planner / QGC (Full Parameter List → Write Params → Refresh Params, and check that
the value stuck). Then restart the app (`systemctl --user restart wasp-tracker`):
it reads the parameters when it connects.

## 1. Required: the app and the pilot's takeover

| Parameter | Needed | Now | Why |
| --- | --- | --- | --- |
| `SYSID_MYGCS` | the Jetson's system ID | 255 | Commands and overrides from any other system ID are ignored. |
| `RC_OVERRIDE_TIME` | **> 0 and ≤ 1** | 1 | If the Jetson hangs, its last override lapses after 1 s. |
| `RC_OPTIONS` bit 1 | **clear** | 32 (clear) | Bit 1 makes the FC ignore every MAVLink override. |
| `FLTMODE_CH` / `FLTMODE1..6` | ch6: low ACRO, middle STABILIZE, high ALT_HOLD | 6 / 1,0,0,0,0,2 | Missions start with the switch **UP** (ALT_HOLD). Moving it is the pilot's takeover. |
| `FLTMODE_GCSBLOCK` | bits for GUIDED, RTL, LAND, BRAKE **clear** | 0 | The missions switch the FC to GUIDED, BRAKE (hover / ABORT), RTL and LAND over MAVLink. |
| `RC1..RC4_MIN/MAX/TRIM/DZ`, `RCMAP_*` | calibrated | `RCMAP_THROTTLE` 1, ROLL 2, PITCH 3, YAW 4 | The pre-flight check reads the throttle stick (must be DOWN for ARM). Recalibrate on a new FC or transmitter. |
| `RC5_OPTION` | 154 (arm / disarm switch) | 154 | The pilot's arm switch. Missions arm with a MAVLink command (GUIDED arms only from a GCS). |
| `ACRO_TRAINER` | 0 | 0 | Kept from the reference file. |
| `FENCE_ACTION` / `FENCE_ENABLE` | **0** / 0 | 0 / 0 | The geofence is the app's (section 5). An FC fence fights the missions' own mode changes. If `FENCE_ENABLE` is on with an altitude fence, missions must stay 2 m under `FENCE_ALT_MAX` (checked before START). |

**Pilot takeover**, checked 50 times a second while a mission flies:
- the mode switch moves away from where it was at ARM (normally UP → MIDDLE, STABILIZE,
  throttle stick at middle by then);
- the FC is in a mode the mission didn't ask for (and not a failsafe mode) for more than 2.5 s;
- ACRO with the throttle stick above 70 %, or the CH8 button (`WASP_TAKEOVER_CH`).

From then on the mission sends nothing more.

## 2. Read by the missions

The app reads these at connect and uses them in the pre-flight checks and the
mission geometry. Change them only knowing what the missions will do.

| Parameter | Now | Used for |
| --- | --- | --- |
| `WPNAV_SPEED` / `WPNAV_SPEED_UP` / `WPNAV_SPEED_DN` | 2000 / 250 / 250 | Speeds the FC flies GUIDED targets and RTL at. Copter 4.6 only documents horizontal speed up to 2000 cm/s (20 m/s). It does not clamp a higher value. The saved 2000 stays, so RTL stays at 20 m/s. |
| `WPNAV_ACCEL` / `WPNAV_ACCEL_Z` | 500 / 200 | How hard the FC brakes on RTL and on a stop. |
| `RTL_ALT` | 1500 | Every mission returns with RTL: at least 15 m before flying home. |
| `DISARM_DELAY` | 10 s | Armed and still on the ground, the FC disarms itself after this. |
| `BATT_FS_LOW_ACT` / `BATT_LOW_VOLT` | 1 (LAND) / 10.5 V | The battery check needs the pack at least 0.3 V above the FC's low level. |
| `FS_GCS_ENABLE` / `FS_GCS_TIMEOUT` | 1 (RTL) / 2 s | M7 (link loss) needs it: the Jetson goes silent and the FC flies home by itself. Missions set it to 0 for ARM and restore it at once. |
| `FENCE_ENABLE`, `FENCE_TYPE`, `FENCE_ALT_MAX` | 0 | See the last row of section 1. |

## 2b. Written only while looking or engaging

The table above is what the board keeps. For a look or an engage the Jetson
writes the values below, then writes the previous numbers back. `ANGLE_MAX`
stays 4000.

| Phase | What it writes | Why |
| --- | --- | --- |
| Look, Auto-engage off | `WPNAV_ACCEL` 100 (1 m/s²) | A harder stop pitches the nose up and the 15° camera loses the box. |
| Look, Auto-engage on, and Engage | `WPNAV_SPEED` = the hit ceiling in cm/s (default 3500, which is 35 m/s), `WPNAV_ACCEL` 687, `WPNAV_SPEED_UP` and `WPNAV_SPEED_DN` = min(hit, 10) m/s in cm/s, `WPNAV_ACCEL_Z` 400 | The ceilings go up at the start of the lock. During the lock the command only centers the box. The nose only pitches as far as the box can stay in the frame. Climb stays at 10 m/s. `ANGLE_MAX` stays 4000: that is lean, not top speed. |

## 3. Failsafes: the pilot decides these

| Parameter | Now | What it does |
| --- | --- | --- |
| `FS_THR_ENABLE` | 1 (RTL) | On radio loss the FC flies home and lands; LAND where it is without a GPS position. In ACRO or STABILIZE with the throttle at zero ArduCopter can also disarm at once, even in the air: keep the transmitter on and bound for the whole flight. |
| `FS_THR_VALUE` | 975 | Must stay more than 10 below RC1_MIN (988). |
| `FS_GCS_ENABLE` | 1 (RTL) | The Jetson-dead failsafe: no Jetson heartbeat for `FS_GCS_TIMEOUT` → RTL. The pilot can override it by flipping the mode switch. |
| `BATT_FS_LOW_ACT` | 1 (LAND) at 10.5 V | Voltage sag can trigger LAND; the mission sees a failsafe mode and stops. Check against your pack. |
| `FS_EKF_ACTION` | 1 (LAND) | A failed EKF lands. |
| `DISARM_DELAY` | 10 s | Auto-disarms on the ground after 10 s at zero throttle. |

## 4. Return home (RTL), and a landing on the spot (ABORT)

| Parameter | Now | What it does |
| --- | --- | --- |
| `RTL_ALT` | 1500 | Climbs to at least 15 m before flying home. Raise it if there are trees or buildings on the way. |
| `RTL_SPEED` | 0 | 0 = `WPNAV_SPEED` (20 m/s). 1000 (10 m/s) is gentler. |
| `RTL_LOIT_TIME` | 5000 | Hovers 5 s over home before it descends. |
| `RTL_ALT_FINAL` | 0 | Lands and disarms at home. |
| `LAND_SPEED` / `LAND_SPEED_HIGH` | 50 / 0 | Descent speed in the last 10 m, cm/s; above that `WPNAV_SPEED_DN`. |
| `MOT_THST_HOVER` | 0.152 on this board | Learned in flight (`MOT_HOVER_LEARN` 2). Do not copy it onto another drone. |

## 5. The geofence

A polygon drawn on the laptop ground planner (`~/.config/wasp/geofence.json`).
While following, the drone returns home (RTL) if it leaves the polygon or comes
within 15 m of the edge. The fence cannot be changed while it is following. It
is the app's fence, not the FC's: keep `FENCE_ACTION = 0`.

## 6. GPS and compass: required for every flying mission

The pre-flight check needs a GPS fix and an EKF position (M3–M7). It is a **CAN
(DroneCAN) module**. Calibrate the compass in Mission Planner after fitting it (Setup →
Compass → Onboard Mag Calibration, outdoors, then reboot).

| Parameter | Set to | Now | Why |
| --- | --- | --- | --- |
| `GPS1_TYPE` | **9** (DroneCAN), or 1 for a serial module | 9 | Where the FC looks for the GPS. |
| `CAN_P1_DRIVER` / `CAN_P1_BITRATE` / `CAN_D1_PROTOCOL` | 1 / 1000000 / 1 | 1 / 1000000 / 1 | The CAN port the module is on. |
| `SERIAL2_PROTOCOL` / `SERIAL2_BAUD` | 5 / 57 | 5 / 57 | Only for a serial GPS (TX to R2, RX to T2). |
| `GPS_AUTO_CONFIG` | 1 | 1 | The FC sets up the receiver itself. |
| `COMPASS_ENABLE` / `COMPASS_USE` | 1 / 1 | 1 / 1 | Without a heading the EKF never uses the GPS. |
| `COMPASS_AUTODEC` | 1 | 1 | Declination from the GPS position. |
| `COMPASS_EXTERNAL` | 1 | 1 | The module's compass. |
| `EK3_SRC1_POSXY` / `EK3_SRC1_VELXY` | 3 / 3 | 3 / 3 | Position and velocity from the GPS. |
| `EK3_SRC1_POSZ` / `EK3_SRC1_YAW` | 1 / 1 | 1 / 1 | Height from the barometer, heading from the compass. |
| `ARMING_CHECK` | 8524 recommended (adds compass and GPS checks) | 8512 | The FC itself then refuses to arm without them. The app checks GPS anyway. |

The ground planner shows the satellite count from the FC. GO still needs a 3D
fix and an EKF position; the follower refuses to arm without them.

## 7. Recommended (not blocking)

| Parameter | Recommended | Now | Why |
| --- | --- | --- | --- |
| `LOG_BACKEND_TYPE` | 1, with an SD card fitted | 1 | Without FC logs a crash can't be diagnosed. |
| `INS_LOG_BAT_MASK` | 1 | 0 | IMU batch log, for vibration (FFT). |
| `ATC_INPUT_TC` | 0.15–0.25 | 0.15 | Softer response to a new command. |
| `ANGLE_MAX` | 4000 | 4000 | ok |

## After writing parameters

1. Refresh Params in Mission Planner and confirm each value.
2. Restart the app: `systemctl --user restart wasp-tracker`.
3. Or check from the Jetson: `"$WASP_PY" src/tests/fc_param_check.py` (every line under
   "App, GPS and ARM checks" must read OK), or `scripts/verify-fc-params.py` with the app stopped.
4. On the laptop, `python3 src/ground_planner.py`. Connected, with a GPS
   position, is the check that used to be the phone's NOT READY list.
