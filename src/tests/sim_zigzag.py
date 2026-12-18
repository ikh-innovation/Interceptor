#!/usr/bin/env python3
"""A drone sits still, then leaves in a zigzag: right, up, left, down.

Same plant and law as sim_thirty. The run keeps going after a 1 m pass so
the rest of the snake stays on the page. A hit is still a 3D miss of 1 m
or less. This is not a flight.

Writes flight_reconstruction/flight_test/zigzag.html.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

import sim_pass_gallery as gallery  # noqa: E402
import sim_thirty as thirty  # noqa: E402

OUT = os.path.join(ROOT, "flight_reconstruction", "flight_test", "zigzag.html")

# After the hold, each leg is one of right, up, left, down, and it repeats.
# flee is north the whole time, so the target is leaving, not hovering in place.
_ORDERS = {
    "right": ((1, 0.0), (0, 1.0), (-1, 0.0), (0, -1.0)),
    "left": ((-1, 0.0), (0, 1.0), (1, 0.0), (0, -1.0)),
    "up": ((0, 1.0), (1, 0.0), (0, -1.0), (-1, 0.0)),
}


def _zigzag(name, n, e, alt, hold, flee, lat, vert, leg, first="right"):
    order = _ORDERS[first]

    def target(t, n=n, e=e, alt=alt, hold=hold, flee=flee, lat=lat, vert=vert,
               leg=leg, order=order):
        if t <= hold:
            return (n, e, alt)
        dt = t - hold
        whole = int(dt // leg)
        n_pos, e_pos, a_pos = n, e, alt
        for i in range(whole):
            east_sign, up_sign = order[i % 4]
            n_pos += flee * leg
            e_pos += east_sign * lat * leg
            a_pos += up_sign * vert * leg
        frac = dt - whole * leg
        east_sign, up_sign = order[whole % 4]
        return (n_pos + flee * frac,
                e_pos + east_sign * lat * frac,
                a_pos + up_sign * vert * frac)

    return dict(name=name, target=target, stop_on_hit=False)


# Nose starts north, at the origin, 40 m up. The first two seconds are only
# the lock, and the aircraft is still slow. The hold runs on into the chase,
# so the break happens while it is already closing.
CASES = [
    _zigzag("slow leave after the chase has speed, 6 m/s",
            50, 0, 40, 7.0, 6, 8, 3, 1.8),
    _zigzag("medium leave, 8 m/s, while it is closing",
            48, 0, 40, 6.5, 8, 10, 4, 1.4),
    _zigzag("fast leave, 12 m/s, hard legs",
            55, 0, 40, 7.5, 12, 14, 5, 1.1),
    _zigzag("breaks inside the last 15 m, 16 m/s sideways",
            40, 0, 41, 8.0, 10, 16, 6, 0.8),
    _zigzag("starts 8 m up and 14 m right, first leg climbs",
            52, 14, 48, 7.0, 8, 10, 4, 1.3, first="up"),
    _zigzag("starts 16 m left, first leg runs further left",
            48, -16, 40, 7.0, 8, 12, 4, 1.2, first="left"),
    _zigzag("close start, breaks once the chase is on",
            36, 0, 42, 6.0, 14, 12, 5, 1.0),
    _zigzag("long legs, 2.5 s, turn is obvious",
            50, 0, 40, 7.5, 5, 8, 3, 2.5),
]


def _turned(points):
    acc = 0.0
    peak = 0.0
    prev = points[0]["yaw"]
    for point in points[1:]:
        step = point["yaw"] - prev
        if step > 180.0:
            step -= 360.0
        elif step < -180.0:
            step += 360.0
        acc += step
        peak = max(peak, abs(acc))
        prev = point["yaw"]
    return peak


def main():
    if len(CASES) != 8:
        raise SystemExit("expected 8 cases, got %d" % len(CASES))
    runs = []
    hits = 0
    for i, case in enumerate(CASES, 1):
        run = thirty.run_case(case)
        runs.append(run)
        if run["hit"]:
            hits += 1
        roll = max(abs(p["roll"]) for p in run["points"])
        pitch = max(abs(p["pitch"]) for p in run["points"])
        yaw = _turned(run["points"])
        verdict = "HIT " if run["hit"] else "miss"
        seen = "no box" if run["acquire_s"] is None else "saw %.1f s" % run["acquire_s"]
        print("%2d  %-4s %6.1f m  roll %5.1f  pitch %5.1f  yaw %5.0f  %-8s  %s"
              % (i, verdict, run["min_m"], roll, pitch, yaw, run["state"], case["name"]))
        print("      %s  peak %4.0f m/s  end %.1f s" % (seen, run["peak_mps"], run["end_t"]))
        run["name"] = "%02d  %s %4.1f m   roll %4.0f°  pitch %4.0f°  yaw %4.0f°  —  %s" % (
            i, verdict, run["min_m"], roll, pitch, yaw, case["name"])
    note = (
        "Eight passes. The target sits still through the lock and into the chase, then leaves. "
        "Each leg is right, up, left, down, and it keeps fleeing north. "
        "A 1 m pass does not end the run, so the rest of the snake stays on the page. "
        "Auto-engage on, hit ceiling 35 m/s, Auto RTL on. "
        "The traces are roll, pitch, and how far the nose has turned from the start. "
        "North and east share one acceleration vector, the 30° lean. "
        "The nose stays inside the lens, so pitch stays near 14°. "
        "A hit is under 1 m at any moment. East wind about 2 m/s. "
        "Desk plant, not a flight. %d of 8 came inside 1 m." % hits
    )
    gallery.write_page(OUT, "Zigzag breaks", runs, note=note)
    print("hits %d / %d" % (hits, len(CASES)))
    print(OUT)


if __name__ == "__main__":
    main()
