# Fly the seeker over Wi-Fi

The Jetson flies GUIDED toward a target the laptop sends over Wi-Fi. The laptop
and the drone have to be on the same network. The drone listens on port 8080.
There is no phone UI and no cloud upload.

The drone arms itself in GUIDED, climbs to 10 m, then flies at the target
altitude. A target that stops updating makes it hover after 5 s and return
home after 15 s. RTL flies home. ABORT lands on the spot. Above 120 m, or
leaving a drawn geofence, or coming within 15 m of its edge, including during
the climb, is RTL.

## On the drone

The running checkout is `~/Documents/Interceptor`. The service uses the
`~/Documents/wasp` symlink from [jetson.md](jetson.md).

```bash
cd ~/Documents/Interceptor
git checkout seeker
git pull
systemctl --user restart wasp-tracker
```

The tracker prints `drone API http://<jetson-ip>:8080/`. Check it on the Jetson:

```bash
curl --fail http://127.0.0.1:8080/hello
```

## On the laptop

Same Wi-Fi as the drone.

```bash
cd ~/Desktop/dev/Interceptor
git checkout seeker
git pull
python3 src/ground_planner.py
```

Open http://127.0.0.1:9002

The menu at the top left shows the drone this laptop last reached on this
Wi-Fi, and its address, even when that address is not answering. Press Scan
to check the network again. Type an address and press Add to put a drone
on the list and connect to it. Nothing is searched until you press Scan. A
drone on a different Wi-Fi stays hidden. Each one keeps the Jetson's own id,
so a new Wi-Fi address still finds the same drone. Click the drone to connect.
The gear on that row is detection and the return, landing and speed numbers:
the planner sends them to the Jetson, and the flight numbers are written on
the controller.

```bash
python3 src/ground_planner.py --drone 192.168.x.x
```

## Before GO

1. Status reads **connected**. GPS has a fix. The camera picture is live.
2. Draw a **point**, a **line**, or a **circle**. Set the target altitude and,
   for a line or circle, the speed. The moving marker is the target the drone
   is being sent, five times a second. A point holds the heading you aim on
   the map, on the way there and while it searches. A line or a circle is
   flown as that marker moves, nose along the track.
3. The camera is fixed **15° above the horizon** (`camera-mount-15.png`).
   While it is searching, a bounding box makes it yaw onto the box and climb
   or descend to put the box on the crosshair, still in GUIDED. With
   Auto-engage off it holds position and yaws. With Auto-engage on, the lock
   time is spent only on centering. If the box and its prediction are gone
   for 2 seconds while it is still looking, it goes back to the search
   pattern. **Auto RTL** is ticked unless you clear it. Once the chase has
   started, the same loss for 3 seconds sends it home. Clear the tick and
   that loss returns to the search.
4. **Auto-engage** is off unless you tick it. Off: it keeps looking and holds.
   On: for **Lock** seconds (default 2) it centers the box, including a target
   above the camera, and does not chase yet. Then it flies toward the target
   and keeps the box on the crosshair. The nose only pitches as far as the
   box can stay in the frame. **Hit m/s** is the chase ceiling
   (default 35, from 5 to 35). The drone uses less of that ceiling while the
   box is well off the crosshair. While it is looking with Auto-engage on, and
   during the engage, the Jetson raises the controller's speed and acceleration
   ceilings, and puts the old values back when the box is lost or the engage
   ends. The saved board speed stays 20 m/s, so RTL stays at 20 m/s. Climb
   during the chase stays at 10 m/s.
5. Optional: draw a **fence** (at least three corners, Finish). The drone must
   be inside it. Clear fence removes it. The fence cannot be changed while it
   is following.
6. Optional, while the laptop still has internet: **Cache map** stores the
   satellite tiles around the screen (`~/.cache/wasp-planner`).
7. Pilot: transmitter on, mode switch **up** (ALT_HOLD), throttle **down**.

## GO, RTL and ABORT

**GO** arms in GUIDED, climbs, and follows. **RTL** flies home and lands
there. **ABORT** lands on the spot. After it disarms, GO can be used again.

Pilot takeover: move the mode switch off GUIDED (up to middle, STABILIZE). The
follower stops and the sticks are the pilot's. Throttle at middle once it is
airborne; throttle down on the ground.

While the drone is armed the Jetson writes a local `control_*.csv`. That file
stays on the Jetson.

## If the link drops

No target updates for 5 s: hover. No updates for 15 s: RTL. Jetson dead: the
FC's GCS failsafe RTLs (`FS_GCS_ENABLE`). Transmitter off: radio failsafe RTL
(`FS_THR_ENABLE`).

Parameters are in [controller.md](controller.md). Setup from scratch is
[jetson.md](jetson.md).
