# Interceptor (seeker)

The Jetson flies an ArduCopter quad in GUIDED from a laptop ground planner on
the same Wi-Fi. The camera is fixed 15° above the horizon
(`camera-mount-15.png`). The frame covers about 9° below the horizon to
about 39° above it.

## What the drone does

All of this stays in GUIDED.

1. **Search.** The planner sends a point, a line, or a circle. The drone holds
   the point or follows the moving marker.
2. **Look.** A bounding box yaws the nose onto the box, still in GUIDED, at
   the same height. Auto-engage off slows to a stop at about 1 m/s² and holds.
   Auto-engage on keeps the closing speed it already has and matches the
   target's sideways speed, so the picture stays on the box.
3. **Engage.** Auto-engage on, after the lock time (default 2 s), flies a
   collision course: the target's velocity plus a closing speed along the
   line of sight. Hit m/s is the chase ceiling (default 35, from 5 to 35).
   The drone uses less of that ceiling when the box is near the edge of the
   picture or the turn would be too hard. Roll builds the sideways lead.
   Pitch stays small enough that the box remains in the picture.

The box gone for 2 s returns to the search. The planner gone for 5 s hovers,
and for 15 s returns home. The pilot takes over by moving the mode switch off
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
