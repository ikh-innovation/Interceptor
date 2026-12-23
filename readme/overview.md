# Interceptor (seeker)

The Jetson flies an ArduCopter quad in GUIDED from a laptop ground planner on
the same Wi-Fi. The camera is fixed 15° above the horizon
(`camera-mount-15.png`). The frame covers about 9° below the horizon to
about 39° above it.

## What the drone does

All of this stays in GUIDED.

1. **Search.** The planner sends a point, a line, or a circle. A point holds
   the heading aimed on the map. A line or a circle follows the marker, nose
   along the track.
2. **Look.** A bounding box yaws the nose onto the box and climbs or descends
   to put it on the crosshair, still in GUIDED. Auto-engage off holds position
   and yaws. Auto-engage on spends the lock time only on centering, including
   a target above the camera.
3. **Engage.** Auto-engage on, after the lock time (default 2 s), flies toward
   the target and keeps the box on the crosshair. Hit m/s is the chase ceiling
   (default 35, from 5 to 35). The drone uses less of that ceiling while the
   box is well off the crosshair. The nose only pitches as far as the box can
   stay in the frame.

While it is still looking, the box gone for 2 s returns to the search. Auto
RTL is ticked unless you clear it: once the chase has started, the box gone
for 3 s returns home. Clear the tick and that loss returns to the search. The
planner gone for 5 s hovers, and for 15 s returns home. The pilot takes over
by moving the mode switch off
GUIDED. The fence, the 120 m cap, RTL, and ABORT stay. RTL flies home. ABORT
lands on the spot.

## Fly

On the drone and on the laptop, follow [fly.md](fly.md).

```bash
python3 src/ground_planner.py
```

Open http://127.0.0.1:9002

## Desk check

A point-mass model drives the real guidance. A hit is a miss of 1 m or less.
This is not a flight.

```bash
python3 src/tests/sim_seeker_engage.py
```

It prints one table with Auto-engage off and one with it on.

## Lucid simulation

The scored runs are the JSON aircraft with the December Lucid parameters.
How to run both laws, where the scores land, and what nav_2 changes are
in [nav_2.md](nav_2.md). Gazebo is a different aircraft. It is not the
way to play these runs.

nav_2, the new module:

```bash
python3 src/tests/sitl_intercept.py --law nav_2
```

The law on this branch, today's `origin/seeker`:

```bash
python3 src/tests/sitl_intercept.py --law seeker
```

While a run is in the air, the top-down view is http://127.0.0.1:8765.
`TEAM_REPORT.txt` and `index.html` are in the run folder under
`/tmp/interceptor-intercept/`.

## Documents

| File | What it covers |
| --- | --- |
| [fly.md](fly.md) | Pull, connect, GO |
| [status.md](status.md) | What this branch is |
| [jetson.md](jetson.md) | Jetson setup from scratch |
| [install.md](install.md) | Move the app to another Jetson |
| [controller.md](controller.md) | Flight-controller parameters |
| [lte.md](lte.md) | LTE USB stick on the Jetson |
| [video.md](video.md) | Preview stabilization |
| [nav_2.md](nav_2.md) | Lucid simulation and the nav_2 law |
