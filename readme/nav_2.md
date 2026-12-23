# nav_2

This page is the Lucid simulation and the navigation law named nav_2.
The simulator selects it with `--law nav_2`. That is the default.
`--law seeker` runs `WifiTarget` as it is on this branch, which is
today's `origin/seeker`. That aim is still bearing rate times a horizon
of up to 3.5 s, clamped at 40°, applied immediately. The same class
also writes the WPNAV ceilings: accel 100 while looking, and the chase
ceilings once engage starts.

Checking out `seeker-simulation` does not switch the Jetson. The app
still imports `WifiTarget`. Only the simulator chooses nav_2 or seeker.

A hit is a closest approach of 0.50 m or less. The aircraft flies through.
The score is the closest 3D distance along the path, so a fast pass cannot
step over the target.

The Lucid test is ArduCopter SITL with the 18 December board parameters and
this repo's JSON quad. The parameters are
`readme/TBS_LUCID_H7_2026-12-18.param` (WPNAV_SPEED 3500, WPNAV_ACCEL 566,
ANGLE_MAX 3000, FRAME_TYPE 18). The October file in `deploy/fc` is an older
board. `readme/TBS_LUCID_H7_2026-12-22.param` is the later board dump. The
scored runs below used the 18 December file. The lens constants in
`wifi_target.py` on this branch are the current camera, 62.2° by 48.8°.
The passes already flown below were scored on the previous 52.8° by 31.2°
lens. A new run uses the constants in the file. Home is 37.9838, 23.7275. The command is the same call the Jetson
uses: `ArduPilotAcro.guided_velocity`, which sends
`SET_POSITION_TARGET_LOCAL_NED` in m/s, north/east/down.

Every scored run is this JSON simulation. It has no graphics. The 3D
view of a run is a replay of that same log, so the path on the page is
the path that was flown. Gazebo is not that view. The script in this
repo starts a second ArduCopter whose motion comes from the hus_net
iris and `gazebo-iris.parm`. Same guidance call, different aircraft,
different path. Do not quote a Gazebo distance as a Lucid result.

Run one SITL at a time, from the `Interceptor` directory. Ports 5760,
5762, 5501, 9002, and 8765 have to be free. Do not start the ROS asset
adapter on the same link.

## Run the Lucid simulation

Binary: `~/ardupilot/build/sitl/bin/arducopter`. Python needs pymavlink.
The plant stands flat (`stand_pitch_deg=0`). Wind is off. The box is the
15° camera projected onto the target (the lens in `wifi_target.py`,
frame 640×480), with the desk sim's camera vibration. The box is refreshed only
while its centre is inside the frame. YOLO is not started.

Does a held velocity get flown? Four known vectors, 8 s each, scored on
the mean of the last 3 s after the climb has settled at 10 m:

```bash
python3 src/tests/sitl_velocity.py --suite --json
```

A commanded axis must be within 0.5 m/s. An axis commanded to zero must
stay within 0.3 m/s. On a horizontal case the altitude may drift by at
most 1 m.

nav_2 is the new module. A bare run does the same thing:

```bash
python3 src/tests/sitl_intercept.py --law nav_2
```

The law on this branch, today's `origin/seeker`:

```bash
python3 src/tests/sitl_intercept.py --law seeker
```

The default suite is the three starts that match the shape of a real
morning: a still target ahead, a still target off to the side, and an
8 m/s cross. The aircraft climbs to 10 m, looks north, and flies through
each target. `--suite sweep` is 15 starts, `--suite thirty` is 30, and
`--suite stills` is five stationary targets, 20 m to 80 m due north.
`--only` keeps the cases whose name contains the text, split on `|`.

To add a target, add a dict to `CASES`, `SWEEP`, `SWEEP_THIRTY`, or
`STILL_FIVE` in `src/tests/sitl_intercept.py`. `n` and `e` are metres
north and east. `vn` and `ve` are the target speed in m/s. Keep the
start inside about 26° of north so the north look can see it. The
README on this branch has a copy-paste example.

```bash
python3 src/tests/sitl_intercept.py --law nav_2 --suite stills
python3 src/tests/sitl_intercept.py --law seeker --suite sweep
```

While a run is in the air, the top-down view is
<http://127.0.0.1:8765>. Each run writes a folder under
`/tmp/interceptor-intercept/run-YYYYMMDD-HHMMSS-<law>-<suite>/`.
`TEAM_REPORT.txt` is the scores for that run. `intercept.jsonl` is every
tick. `index.html` in the same folder is the 3D replay of that log. Open
it in a browser. To rebuild the pages from a folder that is already on
disk:

```bash
python3 src/tests/sitl_view.py /tmp/interceptor-intercept/run-...
```

The script prints `intercept MEASURED` when every case has a closest
distance and the velocity that was sent is the velocity the law computed.
A miss does not fail that line.

Green is the start on the ground, red means the camera had a box, blue is
airborne with no box, orange is the target, and the dashed stub is the
closest pass. Drag orbits, scroll zooms.

## The 3D view

The picture of a scored run is the HTML replay. It reads `intercept.jsonl`
from the JSON simulation and draws that track. Opening a page does not
fly again, and it does not start Gazebo.

The Gazebo script is a different simulation. `sitl_gazebo.sh` launches
ArduCopter with `-f gazebo-iris`. The ArduPilot Gazebo plugin integrates
the iris motors and sends the pose back, so Gazebo is the flight model
on that run. The parameters are `gazebo-iris.parm` plus the hus_net swarm
file, not `TBS_LUCID_H7_2026-12-18.param`. One such chase, a still target
40 m north, came within 0.66 m
(`/tmp/interceptor-intercept/gazebo-20261221-172033`). The same start on
the JSON plant with the 40° law came within 0.08 m. Those are two flights.

A Gazebo window of the JSON run would have to follow the pose the JSON
plant already computed, with Gazebo's physics not moving the aircraft.
That viewer is not built. Until it is, the HTML pages are the 3D of the
runs we score.

## Does ArduPilot go where we tell it?

Yes. A velocity that is held in GUIDED is flown.

The four-vector run is `/tmp/lucid-velocity-suite.log`. Parameters were
the December Lucid file. The plant was the JSON quad, flat on the stand.
The climb had settled at 10 m before the first vector. Each line is the
mean of the last 3 s.

| Vector | Commanded N, E, D (m/s) | Flown N, E, D (m/s) | Worst axis error | Result |
| --- | --- | --- | --- | --- |
| North | 4, 0, 0 | 4.02, 0.01, 0.00 | 0.02 m/s | PASS |
| East | 0, 4, 0 | −0.07, 4.08, 0.00 | 0.08 m/s | PASS |
| Diagonal | 3, 3, 0 | 3.02, 3.00, 0.00 | 0.02 m/s | PASS |
| Down | 0, 0, 1 | −0.06, −0.01, 0.99 | 0.01 m/s | PASS |

The suite printed `suite PASS`. The largest error is 0.08 m/s, on the
east axis of the east vector. Altitude on the three horizontal vectors
stayed within 0.01 m of 10 m.

On the intercept runs the same check is split in two. The velocity that
left the Jetson code matched the velocity the law had just computed, on
every visual command, worst difference 0.0000 m/s. A chase command rarely
holds still for 2 s, so the 0.5 m/s band is usually not scored during a
pass. The four-vector suite is the clean answer, because there the
command is held on purpose.

## Does the simulation act like the real flights?

The real logs are `logs/2026-12-17.zip` and `logs/2026-12-22.zip`, eight
Jetson control CSVs each day. They were read and not modified.

The 22 December morning flew `origin/seeker` at `e7c58f1`. That morning
was replayed on the Lucid plant with the same three starts, camera shake
on, the box dropped when its centre leaves the frame, and a fly-through
score. Both laws sent exactly what they computed.

| Start | Original, seeker `e7c58f1` | 40° law, `768a51d` |
| --- | ---: | ---: |
| Still, 40 m north | 0.93 m miss | 0.08 m hit |
| Still, 30 m north, 12 m east | 0.77 m miss | 0.07 m hit |
| Crosses east at 8 m/s | 2.27 m miss | 0.77 m miss |

Folders: `/tmp/interceptor-intercept/run-20261222-175953-seeker` and
`run-20261222-180253-fix`. A new run writes the same kind of 3D page as
`index.html` in its own folder.

Pitch at speed is the airframe check. On a level charge at 9–11 m/s the
JSON plant holds about −29° to −30° (median −29.4° on the 40 m still,
−29.9° on the 8 m/s cross, −29.6° on the later 50 m still). That is the
drag trim at ANGLE_MAX 30°.

The 17 December GUIDED logs have the same cruise, on the samples that are
actually level (|roll| under 8°, |climb| under 0.5 m/s, horizontal speed
over 8 m/s):

| Log | Samples | Median pitch | At about |
| --- | ---: | ---: | ---: |
| 17 Dec flight 2, GUIDED | 15 | −28.7° | 8.6 m/s |
| 17 Dec flight 3, GUIDED | 19 | −29.2° | 9.7 m/s |

Flight 2 sits between −29.5° and −28.0° for the whole set. Flight 3's
median is −29.2°, and one sample in that set is nose-up.

The 22 December logs do not contain that cruise. Flight 7 is the only one
with a level segment above 8 m/s: 63 samples, median pitch −12.7° near
9.2 m/s, and the aircraft then climbs with the nose up. Commanded speed
on that piece was about 10–15 m/s while the flown speed was about 7–11 m/s.
Those logs check the guidance that flew that morning. They are not a
second pitch-trim measurement. Rotor drag was left where it is.

## The law

The purpose is one guidance law for a target that sits still and for a
target that crosses in front.

A hit is a bearing that stops moving while the range is still falling.
The original aim was where the bearing would be a few seconds later:
bearing rate times a horizon of up to 3.5 s, clamped at 40°. That aim
shrinks when the bearing slows down. The slowdown is the moment the
aircraft should be holding the angle.

nav_2 aims the angle that cancels the target's speed
across the line of sight:

```text
lead = asin(crossing speed / our speed)
```

stopped at 40°. Crossing speed is the bearing rate times the range, plus
the part of our own speed that is already across the line of sight. Range
comes from the box width and a target width of 0.30 m. In this simulator
that is the width of the drawn target. On a flight it is the target size
that is set.

The charge keeps going, with the aim on the line of sight, when that
angle does not fit inside 40°, or when the crossing speed is already
falling. The pause happens only when the crossing speed is steady, the
angle fits in 40°, and the nose can turn onto the aim in the time that is
left. The turn is measured from the heading the aircraft is flying. A nose
that is already on the way makes the pause easier. A nose that is still
on the wrong side of the aim makes it wait. If the crossing speed then
leaves 40°, or falls away, the pause ends and the charge resumes.

`ANGLE_MAX`, `PSC_VELXY_P`, and `ATC_SLEW_YAW` were not changed. The code
is the class `Nav2` in `src/wifi_target.py`. `WifiTargetV4` and
`WifiTargetCollision` stay in that file because `Nav2` is built on them.
They are not command-line switches.

To change this plan, edit `Nav2`. To add another plan, add a class and
one line in `_target_cls` in `src/tests/sitl_intercept.py`.

## Results against the original

The paired benchmark of the same 25 starts is in the
[README](../README.md), under RESULTS. The tables below are the earlier
passes, with the distances as flown that day.

The original in this table is the 22 December law, seeker `e7c58f1`.
Today's `WifiTarget` still aims that way. It also writes the WPNAV
ceilings during the flight, which those runs did not. The 40° law
(`768a51d`) was a local change and is not the class on this branch.
nav_2 was not re-flown on the two still targets of the
three-start replay. The crossing start is the same geometry in both
suites: 40 m north, 16 m west, moving east at 8 m/s.

| Start | Original seeker | 40° law | nav_2 |
| --- | ---: | ---: | ---: |
| Still, 40 m north | 0.93 m miss | 0.08 m hit | not flown |
| Still, 30 m north, 12 m east | 0.77 m miss | 0.07 m hit | not flown |
| Crosses east at 8 m/s, from 40 m | 2.27 m miss | 0.77 m miss | 0.48 m hit |

The 40° law flew that same cross a second time, on the ten-start, and the
closest was 0.50 m, still a miss (the stored distance is 0.503 m).

On the ten-start the 40° law hit every still target: 15 m 0.31 m, 40 m
0.13 m, 60 m 0.12 m, 20 m north and 8 m east 0.20 m, 50 m north and 18 m
east 0.19 m. The starts that both laws flew:

| Start | 40° law | nav_2 |
| --- | ---: | ---: |
| 4 m/s east from 40 m | 4.90 m miss | 0.78 m miss |
| 8 m/s east from 25 m | 0.26 m hit | not flown |
| 8 m/s east from 40 m | 0.50 m miss | 0.48 m hit |
| 8 m/s east from 60 m | 0.64 m miss | 0.08 m hit |
| 8 m/s west from 40 m | 0.34 m hit | 0.34 m hit |

The 0.26 m is a re-fly. The first pass on that start scored 24.99 m
because the run stopped as the engage began. That score is discarded.
Folder for the ten-start:
`/tmp/interceptor-intercept/run-20261222-184136-fix-sweep`. The re-fly is
`run-20261222-185035-fix-sweep-only`.

nav_2 was then flown on 20 crossing starts and on five
stills at 20, 35, 50, 70, and 80 m north. It was not flown as one paired
30-start against the original on every start. These are the measured
passes. Folders:
`/tmp/interceptor-intercept/run-20261223-181523-fix-v5.3-thirty-only` and
`run-20261223-183704-fix-v5.3-stills`. Sent matched computed on every
case. Both runs printed `intercept MEASURED`.

Stills, all hits: 20 m 0.17 m, 35 m 0.16 m, 50 m 0.16 m, 70 m 0.41 m,
80 m 0.12 m.

Crossing starts:

| Start | Closest | Result |
| --- | ---: | --- |
| 4 m/s east from 40 m | 0.78 m | miss |
| 8 m/s east from 40 m | 0.48 m | hit |
| 8 m/s east from 60 m | 0.08 m | hit |
| 8 m/s west from 40 m | 0.34 m | hit |
| 4 m/s east from 15 m | 0.68 m | miss |
| 4 m/s east from 25 m | 0.08 m | hit |
| 4 m/s west from 40 m | 0.10 m | hit |
| 6 m/s east from 40 m | 0.17 m | hit |
| 3 m/s east from 40 m | 0.53 m | miss |
| 5 m/s east from 40 m | 0.04 m | hit |
| 5 m/s west from 40 m | 2.90 m | miss |
| 7 m/s east from 40 m | 0.14 m | hit |
| 7 m/s west from 40 m | 2.30 m | miss |
| 6 m/s west from 40 m | 0.05 m | hit |
| 6 m/s east from 60 m | 1.15 m | miss |
| 4 m/s west from 25 m | 1.19 m | miss |
| 4 m/s east from 30 m | 0.40 m | hit |
| 8 m/s west from 25 m | 0.79 m | miss |
| 8 m/s east from 50 m | 0.12 m | hit |
| 10 m/s east from 40 m | 7.20 m | miss |

That is 11 hits out of these 20 crosses, and 5 hits out of 5 stills.
16 hits out of the 25 flights in the 3D viewer.

The 10 m/s miss is the aircraft. A 10 m/s beam needs a lead of
`asin(10 / speed)`. Inside the 40° stop that needs at least 15.6 m/s, and
this airframe has almost no turn left near 11 m/s. The law keeps charging
on that pass. Three other misses are just outside the bar: 0.78 m, 0.68 m,
and 0.53 m.
