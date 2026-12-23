# Seeker: flight controller settings

ArduCopter settings for the Seeker drone (Wi-Fi target follower): what the app and
the pilot's takeover need, and what the pilot decides.

The full current list is `readme/TBS_LUCID_H7_2026-12-22.param`. It was read live
on 2026-12-22 from the connected TBS Lucid H7 (Copter 4.6.1, disarmed, STABILIZE,
1285 of 1285 parameters) on `udpin:127.0.0.1:14551` with the tracker stopped.
The read did not write anything to the board. The tracker was started again after.

On that read the board was holding the rest ceilings `WPNAV_SPEED` 2000,
`WPNAV_SPEED_UP` 250, `WPNAV_SPEED_DN` 250, `WPNAV_ACCEL` 500, `WPNAV_ACCEL_Z` 200,
`WPNAV_JERK` 1, and `ANGLE_MAX` 3000, `PSC_JERK_XY` 5, `PSC_JERK_Z` 5,
`GUID_OPTIONS` 0, `GUID_TIMEOUT` 3, `ATC_SLEW_YAW` 6000, `ATC_ANGLE_BOOST` 1,
`EK3_SRC1_VELZ` 3, `EK3_SRC_OPTIONS` 1, `PSC_VELXY_I` 0, `FS_GCS_ENABLE` 1,
`FS_THR_ENABLE` 3, `GPS1_TYPE` 1, `LOG_BACKEND_TYPE` 3, `LOG_BITMASK` 180223,
`FENCE_ENABLE` 0, `FENCE_ACTION` 1, `RTL_SPEED` 0.

`readme/TBS_LUCID_H7_2026-12-18.param` is the earlier read. It still has the
ceilings left behind by a 35 m/s engage (`WPNAV_SPEED` 3500, `WPNAV_ACCEL` 566,
`WPNAV_SPEED_UP` 1000, `WPNAV_SPEED_DN` 1000, `WPNAV_ACCEL_Z` 400, `WPNAV_JERK` 2)
and `FS_GCS_ENABLE` 0. Those were put back before the 22 Dec read. Do not load
that file onto the board.

The "Now" column below is this board on 2026-12-22, not the October reference.
`deploy/fc/TBS_LUCID_H7_2026-10-28.param` is what `src/tests/fc_param_check.py`
still compares against. `--apply` writes differences one by one. Do not run it
to "match October": this board's GPS type, throttle failsafe, log backend and
the six chase values below are intentional. Change a parameter in Mission
Planner / QGC (Full Parameter List → Write Params → Refresh Params, and check
that the value stuck). Then restart the app (`systemctl --user restart wasp-tracker`):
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
| `ACRO_TRAINER` | 0 | 0 | No auto-level in ACRO. |
| `FENCE_ENABLE` | 0 | 0 | The geofence is the app's (section 5). `FENCE_ACTION` is 1 on this board and does nothing while enable is 0. |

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
| `WPNAV_SPEED` / `WPNAV_SPEED_UP` / `WPNAV_SPEED_DN` | 2000 / 250 / 250 | 20 m/s horizontal, 2.5 m/s up, 2.5 m/s down. Copter 4.6.1 copies these into the GUIDED velocity controller when that submode starts, and does not re-read them on a later parameter write. See section 2b. `RTL_SPEED` 0 means RTL uses `WPNAV_SPEED`, so RTL stays at 20 m/s while these rest values are what is saved. |
| `WPNAV_ACCEL` / `WPNAV_ACCEL_Z` | 500 / 200 | 5 m/s² horizontal and 2 m/s² vertical, copied the same way, at the start of GUIDED velocity. |
| `WPNAV_JERK` | 1 | Waypoint S-curve. The GUIDED velocity shaper uses `PSC_JERK_XY` and `PSC_JERK_Z`, not this. |
| `RTL_ALT` | 1500 | RTL climbs to at least 15 m before flying home. |
| `DISARM_DELAY` | 10 s | Armed and still on the ground, the FC disarms itself after this. |
| `BATT_FS_LOW_ACT` / `BATT_LOW_VOLT` | 1 (LAND) / 10.5 V | The battery check needs the pack at least 0.3 V above the FC's low level. |
| `FS_GCS_ENABLE` / `FS_GCS_TIMEOUT` | 1 (RTL) / 2 s | A dead Jetson: no heartbeat for 2 s and the FC flies home. Missions set it to 0 for ARM and restore it at once. |
| `FENCE_ENABLE`, `FENCE_TYPE`, `FENCE_ALT_MAX` | 0, 7, 100 | The FC fence is off. `FENCE_ALT_MAX` 100 m is unused while enable is 0. The app's own cap is 120 m. |

## 2b. What the chase writes, and what the board keeps flying

For a look or an engage the Jetson writes the values below, then writes the
previous numbers back when the look or the chase ends. `ANGLE_MAX` is not written.

| Phase | What the Jetson writes | What Copter 4.6.1 actually flies |
| --- | --- | --- |
| Look, Auto-engage off | `WPNAV_ACCEL` 100 (1 m/s²) | A position hold (`guided_goto`) restarts the controller and can pick this up. A pure velocity command does not. |
| Look, Auto-engage on | nothing | The lock yaws and climbs on the ceilings already copied at the first velocity command after takeoff: 20 m/s, 5 m/s², 2.5 m/s up and down, 2 m/s² vertical. The code asks up to 6 m/s of climb during the lock. The board keeps 2.5. |
| Engage | `WPNAV_SPEED` = hit ceiling in cm/s (default 3500, 35 m/s). `WPNAV_ACCEL` = lean acceleration, 566 at `ANGLE_MAX` 3000 (about 5.7 m/s²). The code never asks past 35° (`BANK_MAX_DEG`), so 4000 would still write about 687, not the 40° figure. `WPNAV_SPEED_UP` and `WPNAV_SPEED_DN` = min(hit, 10) m/s in cm/s. `WPNAV_ACCEL_Z` 400. `WPNAV_JERK` 2. | On a normal chase the velocity submode is already running, so this write does not raise the live limits. The board keeps 20 m/s, 5 m/s², 2.5 m/s up and down, and 2 m/s² vertical. The code asks up to 8 m/s of climb. The packet's own pitch cap is 20° on the crosshair and 14° off it, so the 35 m/s ceiling is not what the aircraft is asked to do in a short pass anyway. A `guided_goto` in between switches submode, and the next velocity command reads `WPNAV_*` again. |

`PSC_JERK_XY` 5 and `PSC_JERK_Z` 5 are read live. They are the jerk of the GUIDED velocity shaper. `WPNAV_JERK` is not.

## 2c. On the board today, not yet flown as a change

These are the live values. None of the right-hand column has been written or flown.

| Parameter | On the board | A later flight test, not done |
| --- | --- | --- |
| `PSC_JERK_XY` | 5 | 8, and back to 5 if the picture shakes |
| `ANGLE_MAX` | 3000 (30°) | 4000 only after the chase stops treating bank as target motion. The command's own cap is still 35°. |
| `ATC_SLEW_YAW` | 6000 (60°/s) | 8000. The chase already asks 80°/s and the board stops the nose at 60. |
| `GUID_OPTIONS` | 0 | 16 for one flight, then back to 0. Bit 4 drops the position tug and, with `PSC_VELXY_I` at 0, the wind hold. |
| `ATC_ANGLE_BOOST` | 1 | 0, the October tune. At 30° of bank the board adds about 15% throttle. |
| `EK3_SRC1_VELZ` / `EK3_SRC_OPTIONS` | 3 / 1 | 0 / 0. 3 is GPS up-speed. The October tune used the barometer and did not fuse every velocity source. |
| `PSC_VELXY_P` / `PSC_VELXY_I` / `PSC_VELXY_D` | 2 / 0 / 0.25 | Leave them. P = 2 already asks more acceleration than the 30° bank allows. |
| `PSC_ANGLE_MAX` | 0 | Leave it. 0 means use `ANGLE_MAX`. |
| `PSC_VELZ_P` | 5 | Leave it. The 2 m/s² vertical accel copied at GUIDED start is the tighter limit. |

`ATC_RAT_*` rate gains match the October tune. They are not a chase ceiling.

## 3. Failsafes: the pilot decides these

| Parameter | Now | What it does |
| --- | --- | --- |
| `FS_THR_ENABLE` | 3 (Land) | On radio loss the FC lands. It does not RTL. In ACRO or STABILIZE with the throttle at zero ArduCopter can also disarm at once, even in the air: keep the transmitter on and bound for the whole flight. |
| `FS_THR_VALUE` | 975 | Must stay more than 10 below RC1_MIN (988). |
| `FS_GCS_ENABLE` | 1 (RTL) | The Jetson-dead failsafe: no Jetson heartbeat for `FS_GCS_TIMEOUT` → RTL. The pilot can override it by flipping the mode switch. |
| `BATT_FS_LOW_ACT` | 1 (LAND) at 10.5 V | Voltage sag can trigger LAND; the mission sees a failsafe mode and stops. Check against your pack. |
| `FS_EKF_ACTION` | 1 (LAND) | A failed EKF lands. |
| `DISARM_DELAY` | 10 s | Auto-disarms on the ground after 10 s at zero throttle. |

## 4. Return home (RTL), and a landing on the spot (ABORT)

| Parameter | Now | What it does |
| --- | --- | --- |
| `RTL_ALT` | 1500 | Climbs to at least 15 m before flying home. Raise it if there are trees or buildings on the way. |
| `RTL_SPEED` | 0 | 0 = `WPNAV_SPEED` (20 m/s at the saved rest value). |
| `RTL_LOIT_TIME` | 5000 | Hovers 5 s over home before it descends. |
| `RTL_ALT_FINAL` | 0 | Lands and disarms at home. |
| `LAND_SPEED` / `LAND_SPEED_HIGH` | 50 / 0 | Descent speed in the last 10 m, cm/s; above that `WPNAV_SPEED_DN` (2.5 m/s at the rest value). |
| `MOT_THST_HOVER` | 0.164 on this board | Learned in flight (`MOT_HOVER_LEARN` 2). Do not copy it onto another drone. |

Stick modes do not use `WPNAV_*`. `PILOT_SPEED_UP` is 2500 (25 m/s) and `PILOT_SPEED_DN` is 400 (4 m/s). `PILOT_ACCEL_Z` is 1500.

## 5. The geofence

A polygon drawn on the laptop ground planner (`~/.config/wasp/geofence.json`).
While following, the drone returns home (RTL) if it leaves the polygon or comes
within 15 m of the edge. The fence cannot be changed while it is following. It
is the app's fence, not the FC's. `FENCE_ENABLE` is 0. `FENCE_ACTION` is 1 and
does not run while the FC fence is off.

## 6. GPS and compass: required for every flying mission

The pre-flight check needs a GPS fix and an EKF position (M3–M7). This board's
GPS is serial (`GPS1_TYPE` 1), not DroneCAN. The October reference used DroneCAN
(`GPS1_TYPE` 9). Do not write 9 onto this board.

| Parameter | On this board | Why |
| --- | --- | --- |
| `GPS1_TYPE` | 1 (serial) | Where the FC looks for the GPS. 9 would look on CAN. |
| `CAN_P1_DRIVER` / `CAN_P1_BITRATE` / `CAN_D1_PROTOCOL` | 1 / 1000000 / 1 | Present, and unused by this serial GPS. |
| `SERIAL2_PROTOCOL` / `SERIAL2_BAUD` | 5 / 115 | Serial GPS on SERIAL2. 115 is 115200 baud, not the 57600 in the October note. |
| `GPS_AUTO_CONFIG` | 1 | The FC sets up the receiver itself. |
| `COMPASS_ENABLE` / `COMPASS_USE` | 1 / 1 | Without a heading the EKF never uses the GPS. |
| `COMPASS_AUTODEC` | 1 | Declination from the GPS position. |
| `COMPASS_EXTERNAL` | 1 | The module's compass. |
| `EK3_SRC1_POSXY` / `EK3_SRC1_VELXY` | 3 / 3 | Position and horizontal velocity from the GPS. |
| `EK3_SRC1_POSZ` / `EK3_SRC1_YAW` | 1 / 1 | Height from the barometer, heading from the compass. |
| `EK3_SRC1_VELZ` / `EK3_SRC_OPTIONS` | 3 / 1 | Vertical speed from GPS, and every velocity source fused. See section 2c. |
| `ARMING_CHECK` | 8512 | 8524 would also make the FC itself refuse to arm without compass and GPS. The app checks GPS anyway. |

The ground planner shows the satellite count from the FC. GO still needs a 3D
fix and an EKF position; the follower refuses to arm without them.

## 7. Recommended (not blocking)

| Parameter | Recommended | Now | Why |
| --- | --- | --- | --- |
| `LOG_BACKEND_TYPE` | 3 on this board | 3 | This Lucid H7 has no SD card. 3 is file plus MAVLink. The Jetson bin logger is what stores the `.bin`. Do not set 1: that expects an SD card the board does not have. `LOG_BITMASK` is 180223. |
| `INS_LOG_BAT_MASK` | 1 | 0 | IMU batch log, for vibration (FFT). Not set. |
| `ATC_INPUT_TC` | 0.15–0.25 | 0.15 | Softer response to a new command. |
| `ANGLE_MAX` | leave 3000 until a planned test | 3000 | 30° bank, about 5.7 m/s². The chase reads it for the sideways step and then caps that step at 35°. |

## After writing parameters

1. Refresh Params in Mission Planner and confirm each value.
2. Restart the app: `systemctl --user restart wasp-tracker`.
3. Or check from the Jetson: `"$WASP_PY" src/tests/fc_param_check.py` (every line under
   "App, GPS and ARM checks" must read OK), or `scripts/verify-fc-params.py` with the app stopped.
   The checker still diffs against the October file, so a difference is not automatically a fault.
4. On the laptop, `python3 src/ground_planner.py`. Connected, with a GPS
   position, is the check that used to be the phone's NOT READY list.
