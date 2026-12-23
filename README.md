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
