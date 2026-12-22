#!/usr/bin/env python3
"""Twenty harder desk passes, for the page that shows roll, pitch, and yaw.

Same plant and law as sim_thirty. A hit is a 3D miss of 1 m or less.
This is not a flight.

Writes flight_reconstruction/flight_test/hard.html.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

import sim_pass_gallery as gallery  # noqa: E402
import sim_seeker_engage as sim  # noqa: E402
import sim_thirty as thirty  # noqa: E402

OUT = os.path.join(ROOT, "flight_reconstruction", "flight_test", "hard.html")


def _line(name, n, e, alt, vn, ve, climb, **kw):
    def target(t, n=n, e=e, alt=alt, vn=vn, ve=ve, climb=climb):
        return (n + vn * t, e + ve * t, alt + climb * t)
    return dict(name=name, target=target, **kw)


def _still(name, n, e, alt, **kw):
    return dict(name=name, target=lambda t, n=n, e=e, alt=alt: (n, e, alt), **kw)


def _orbit(name, cn, ce, alt, radius, omega):
    """Circle. At t = 0 the target sits on the west side of the circle."""
    def target(t, cn=cn, ce=ce, alt=alt, radius=radius, omega=omega):
        return (cn + radius * math.sin(omega * t),
                ce - radius * math.cos(omega * t),
                alt)
    return dict(name=name, target=target)


def _bolt(name, n, e, alt, bolt_s, vn, ve, climb):
    """Holds, then runs. The break is what the nose and the bank have to follow."""
    def target(t, n=n, e=e, alt=alt, bolt_s=bolt_s, vn=vn, ve=ve, climb=climb):
        if t < bolt_s:
            return (n, e, alt)
        dt = t - bolt_s
        return (n + vn * dt, e + ve * dt, alt + climb * dt)
    return dict(name=name, target=target)


def _switch(name, n, e, alt, switch_s, ve1, ve2, climb):
    """Crosses one way, then reverses. Roll and yaw have to change sign."""
    def target(t, n=n, e=e, alt=alt, switch_s=switch_s, ve1=ve1, ve2=ve2, climb=climb):
        if t < switch_s:
            return (n, e + ve1 * t, alt + climb * t)
        dt = t - switch_s
        return (n, e + ve1 * switch_s + ve2 * dt, alt + climb * t)
    return dict(name=name, target=target)


# Nose starts north, at the origin, 40 m up. Each case is inside the
# 62.2° x 48.8° lens at the moment the box is allowed to appear, or it
# enters while the search is already moving.
CASES = [
    _still("yaw onto a box 22° right", 55, 22, 40),
    _still("yaw onto a box 21° left and 8 m up", 50, -20, 48),
    _line("yaw reverses, left to right at 10 m/s", 40, -16, 42, 0, 10, 0),
    _orbit("orbit 18 m, yaw keeps turning", 42, 0, 43, 18, 0.55),
    _line("pitch, 14 m above and climbing 4 m/s", 40, 0, 54, 0, 0, 4),
    _line("pitch, 16 m above and diving 4 m/s", 42, 0, 56, 0, 0, -4),
    _bolt("pitch, holds then climbs at 5 m/s", 35, 0, 40, 3.5, 0, 0, 5),
    _still("pitch, 22 m above at 60 m", 60, 0, 62),
    _line("roll, close cross east at 16 m/s", 32, -10, 41, 0, 16, 0),
    _line("roll, cross east at 18 m/s, 6 m up", 50, -18, 46, 0, 18, 0),
    _line("roll and yaw, cross 12 m/s from 22 m", 22, -8, 41, 0, 12, 0),
    dict(name="roll reverses, weave ±16 m",
         target=lambda t: (40.0, 16.0 * math.sin(0.85 * t), 42.0)),
    _switch("roll reverses, east 14 then west 14", 38, -12, 42, 3.2, 14, -14, 0),
    _line("climb and cross, 12 m/s and 3 m/s up", 38, -14, 46, 0, 12, 3),
    _line("dive and cross, 14 m/s and 3 m/s down", 48, 16, 54, 0, -14, -3),
    _line("quarter away, 12 north and 12 east, 8 m up", 30, 0, 48, 12, 12, 0),
    _line("head-on 16 m/s, 10 m left, 6 m up", 80, -10, 46, -16, 0, 0),
    _bolt("breaks east at 16 m/s after the look", 40, 0, 44, 3.2, 0, 16, 0),
    _bolt("breaks west at 14 m/s and climbs", 36, 4, 40, 3.0, 0, -14, 4),
    dict(name="searching, box appears up and right, moving",
         search=(200.0, 0.0, 40.0), see_after=2.2,
         target=lambda t: (78.0 + 4.0 * t, 14.0 + 6.0 * t, 46.0)),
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
    if len(CASES) != 20:
        raise SystemExit("expected 20 cases, got %d" % len(CASES))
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
        print("      %s  peak %4.0f m/s" % (seen, run["peak_mps"]))
        run["name"] = "%02d  %s %4.1f m   roll %4.0f°  pitch %4.0f°  yaw %4.0f°  —  %s" % (
            i, verdict, run["min_m"], roll, pitch, yaw, case["name"])
    note = (
        "Twenty harder passes. Auto-engage on, lock 2 s, hit ceiling 35 m/s, Auto RTL on. "
        "The traces are roll, pitch, and how far the nose has turned from the start. "
        "The orange line is the moment under the cursor. "
        "North and east share one acceleration vector, the 30° lean. "
        "The nose stays inside the lens, so pitch stays near 14°. "
        "A hit is under 1 m. East wind about 2 m/s. Desk plant, not a flight. "
        "%d of 20 hit." % hits
    )
    gallery.write_page(OUT, "20 hard passes", runs, note=note)
    print("hits %d / %d" % (hits, len(CASES)))
    print(OUT)


if __name__ == "__main__":
    main()
