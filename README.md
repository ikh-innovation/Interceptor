# Seeker simulation

This branch is today's `seeker` plus the Lucid simulation and the `nav_2` law.
Checking it out does not switch the Jetson. The app still imports `WifiTarget`.
Only the simulator chooses the law.

The full page, with the scores and what `nav_2` changes, is [readme/nav_2.md](readme/nav_2.md).

## What a run does

The aircraft is the JSON quad with the 18 December Lucid parameters. It arms, climbs to 10 m, and looks north. There is no camera and no YOLO. Each target is a scripted point. The simulator draws a box when that point sits inside the 15° camera, and the guidance flies the box the way the Jetson would.

The default run flies three targets, one after another, on one boot:

1. Still, 40 m north, same height.
2. Still, 30 m north and 12 m east.
3. Crossing, starting 40 m north and 16 m west, moving east at 8 m/s.

The aircraft flies through the target. It does not stop on it. A hit is a closest approach of 0.5 m or less. The score is that closest distance along the path.

Run one simulation at a time, from this directory. Ports 5760, 5762, 5501, 9002, and 8765 have to be free.

`nav_2`, the new module. A bare run does the same thing:

```bash
python3 src/tests/sitl_intercept.py --law nav_2
```

The law the aircraft flies on `seeker` today:

```bash
python3 src/tests/sitl_intercept.py --law seeker
```

While a run is in the air, the top-down view is http://127.0.0.1:8765.
Each run writes a folder under `/tmp/interceptor-intercept/`.
`TEAM_REPORT.txt` is the scores. `index.html` in that folder is the 3D replay of the same log. Open it in a browser.

Other sets of targets are already in the file:

```bash
python3 src/tests/sitl_intercept.py --law nav_2 --suite sweep
python3 src/tests/sitl_intercept.py --law nav_2 --suite thirty
python3 src/tests/sitl_intercept.py --law nav_2 --suite stills
```

`sweep` is 15 starts, `thirty` is 30, `stills` is five stationary targets from 20 m to 80 m north. `--only` keeps the cases whose name contains the text. Several pieces are split on `|`.

```bash
python3 src/tests/sitl_intercept.py --law nav_2 --only "8 m/s"
python3 src/tests/sitl_intercept.py --law nav_2 --suite sweep --only "still|4 m/s"
```

Gazebo is a different aircraft. It is not how these runs are played.

## RESULTS

Same 25 starts. A hit is a closest approach of 0.5 m or less. The aircraft flies through the target. The distance is the closest point on the path.

`nav_2` is the set already flown. The original column is `--law seeker` flown on this branch, on those same starts. The `nav_2` passes used the 52.8° by 31.2° lens. This original run uses the lens in `wifi_target.py`, 62.2° by 48.8°, and the WPNAV writes in today's `WifiTarget`.

Stills, all hits:

| Start | Original | nav_2 |
| --- | ---: | ---: |
| Still, 20 m north | 0.14 m hit | 0.17 m hit |
| Still, 35 m north | 0.21 m hit | 0.16 m hit |
| Still, 50 m north | 0.05 m hit | 0.16 m hit |
| Still, 70 m north | 0.19 m hit | 0.41 m hit |
| Still, 80 m north | 0.12 m hit | 0.12 m hit |

Crossings. `nav_2` hit 11 of 20. The original hit 0 of 20.

| Start | Original | nav_2 |
| --- | ---: | ---: |
| 4 m/s east from 40 m | 5.24 m miss | 0.78 m miss |
| 8 m/s east from 40 m | 9.66 m miss | 0.48 m hit |
| 8 m/s east from 60 m | 0.84 m miss | 0.08 m hit |
| 8 m/s west from 40 m | 4.38 m miss | 0.34 m hit |
| 4 m/s east from 15 m | 2.16 m miss | 0.68 m miss |
| 4 m/s east from 25 m | 2.80 m miss | 0.08 m hit |
| 4 m/s west from 40 m | 5.33 m miss | 0.10 m hit |
| 6 m/s east from 40 m | 9.58 m miss | 0.17 m hit |
| 3 m/s east from 40 m | 4.12 m miss | 0.53 m miss |
| 5 m/s east from 40 m | 7.32 m miss | 0.03 m hit |
| 5 m/s west from 40 m | 6.56 m miss | 2.90 m miss |
| 7 m/s east from 40 m | 11.77 m miss | 0.14 m hit |
| 7 m/s west from 40 m | 10.28 m miss | 2.30 m miss |
| 6 m/s west from 40 m | 9.43 m miss | 0.05 m hit |
| 6 m/s east from 60 m | 2.79 m miss | 1.15 m miss |
| 4 m/s west from 25 m | 3.52 m miss | 1.19 m miss |
| 4 m/s east from 30 m | 4.75 m miss | 0.40 m hit |
| 8 m/s west from 25 m | 2.13 m miss | 0.79 m miss |
| 8 m/s east from 50 m | 1.80 m miss | 0.12 m hit |
| 10 m/s east from 40 m | 3.33 m miss | 7.20 m miss |

## Add a target

Targets live in `src/tests/sitl_intercept.py`. `CASES` is the default three. `SWEEP`, `SWEEP_THIRTY`, and `STILL_FIVE` are the other sets. Add a dict to the set you want to fly.

`n` is metres north of home, `e` is metres east. `vn` and `ve` are the target's speed in m/s. `climb` is its vertical speed. `alt` stays `TAKEOFF_ALT` when the target is at the aircraft's height. `name` is the label in the report.

A still target 25 m north and 6 m east, added to `CASES`:

```python
dict(name="still 25 m north, 6 m east", n=25.0, e=6.0, alt=TAKEOFF_ALT,
     vn=0.0, ve=0.0, climb=0.0),
```

A target crossing east at 5 m/s, starting 40 m north and 12 m west:

```python
dict(name="crosses east at 5 m/s from 40 m", n=40.0, e=-12.0, alt=TAKEOFF_ALT,
     vn=0.0, ve=5.0, climb=0.0),
```

The aircraft looks north and only chases a box it can see. At the start, keep the bearing from north inside about 26°, or the target is never in the picture and the miss is not a chase. For a crossing target, start it about two seconds of travel off to the side, so it is still ahead when the lock ends.

Then fly just that name:

```bash
python3 src/tests/sitl_intercept.py --law nav_2 --only "25 m north, 6 m east"
```

`--only` searches the suite you selected. A target added only to `SWEEP` needs `--suite sweep`.

To change the aim, edit the class `Nav2` in `src/wifi_target.py`. That does not change `--law seeker`.
