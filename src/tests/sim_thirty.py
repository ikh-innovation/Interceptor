#!/usr/bin/env python3
"""Thirty desk passes of the current seeker law.

Drives the real WifiTarget, after commit 8c31dbe, against the same point-mass
plant as sim_seeker_engage. The plant starts on the Lucid H7 ceilings
(WPNAV_SPEED 20 m/s, WPNAV_ACCEL 5 m/s², vertical 2.5 m/s) and the Jetson
overwrites them when a lock starts, exactly as the flight code does.

The loop is 50 Hz, the same SEND_HZ the tracker uses. A hit is a 3D miss of
1 m or less. This is not a flight.

Writes flight_reconstruction/flight_test/scenarios.html.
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

OUT = os.path.join(ROOT, "flight_reconstruction", "flight_test", "scenarios.html")
DT = 0.02
SECONDS = 24.0
HIT_M = 1.0
LOCK_S = 2.0
HIT_MPS = 35.0


def _wind(north, east):
    return lambda _t, north=north, east=east: (north, east)


def _hold(name, n, e, alt, **kw):
    return dict(name=name, target=lambda t, n=n, e=e, alt=alt: (n, e, alt), **kw)


def _line(name, n, e, alt, vn, ve, climb, **kw):
    def target(t, n=n, e=e, alt=alt, vn=vn, ve=ve, climb=climb):
        return (n + vn * t, e + ve * t, alt + climb * t)
    return dict(name=name, target=target, **kw)


# Aircraft starts at north 0, east 0, 40 m, nose north.
# A crossing target is placed so it is inside the 15° lens at t = 0.
CASES = [
    _hold("static, 40 m ahead, same height", 40, 0, 40),
    _hold("static, 40 m ahead, 12 m above", 40, 0, 52),
    _hold("static, 50 m ahead, 25 m above", 50, 0, 65),
    _hold("static, 40 m ahead, 4 m below", 40, 0, 36),
    _hold("static, 30 m ahead, 12 m right", 30, 12, 40),
    _hold("static, 45 m ahead, 8 m left and 8 m up", 45, -8, 48),
    _line("cross east 4 m/s, 30 m ahead", 30, -12, 40, 0, 4, 0),
    _line("cross east 8 m/s, 40 m ahead", 40, -18, 40, 0, 8, 0),
    _line("cross east 12 m/s, 45 m ahead", 45, -16, 40, 0, 12, 0),
    _line("cross east 15 m/s, 50 m ahead", 50, -18, 40, 0, 15, 0),
    _line("cross east 18 m/s, 55 m ahead", 55, -16, 40, 0, 18, 0),
    _line("cross west 10 m/s, 8 m above", 35, 20, 48, 0, -10, 0),
    _line("cross east 8 m/s, 4 m below", 32, -14, 36, 0, 8, 0),
    _line("cross east 10 m/s, climbing 2 m/s", 36, -18, 36, 0, 10, 2),
    _line("cross west 10 m/s, descending 2 m/s", 36, 18, 52, 0, -10, -2),
    _line("head-on 6 m/s from 70 m", 70, 0, 40, -6, 0, 0),
    _line("head-on 14 m/s from 90 m, 4 m above", 90, 0, 44, -14, 0, 0),
    _line("flies away north at 6 m/s", 25, 0, 40, 6, 0, 0),
    _line("flies away north at 12 m/s, 6 m above", 30, 0, 46, 12, 0, 0),
    _line("quarters away, 6 m/s north and east", 40, 0, 42, 6, 6, 0),
    _line("quarters away, 8 m/s north and 10 m/s west", 28, 8, 46, 8, -10, 0),
    dict(name="weaves ±12 m, 40 m ahead",
         target=lambda t: (40.0, 12.0 * math.sin(0.35 * t), 42.0)),
    _line("dives across at 12 m/s", 40, -16, 48, 0, 12, -2.5),
    _line("climbs in place at 3 m/s, 40 m ahead", 40, 0, 40, 0, 0, 3),
    _line("descends at 2 m/s from 15 m above", 40, 0, 55, 0, 0, -2),
    dict(name="searching north, box appears ahead-right",
         search=(200.0, 0.0, 40.0), see_after=3.0,
         target=lambda t: (80.0, 10.0, 42.0)),
    _hold("low and right, just inside the lens", 28, 10, 36),
    _hold("static 40 m ahead, 8 m/s headwind", 40, 0, 40, wind=_wind(-8.0, 0.0)),
    _hold("static 40 m ahead, 6 m/s tailwind", 40, 0, 40, wind=_wind(6.0, 0.0)),
    _line("cross east 8 m/s, box blank for 0.6 s", 40, -18, 40, 0, 8, 0,
          blind=((3.2, 3.8),)),
]


def _arm(wt, fc, mission, search):
    t = 1000.0
    lat, lon = sim.ll(search[0], search[1])
    wt.set_target(lat, lon, search[2])
    wt._target_t = t
    wt.set_auto_engage("1")
    wt.set_auto_rtl("1")
    wt.set_lock_s(LOCK_S)
    wt.set_hit_mps(HIT_MPS)
    wt.keep_fc(t, fc)
    wt.request_go()
    for _ in range(int(6.0 / DT)):
        t += DT
        wt.set_target(lat, lon, search[2])
        wt._target_t = t
        wt.keep_fc(t, fc)
        wt.cycle(t, mission)
        if wt.state == "FOLLOWING":
            return t
    raise RuntimeError("did not reach FOLLOWING (%s)" % wt.state)


def _command_arrow(craft):
    kind = craft.command[0]
    if kind != "vel":
        return None, None
    vn, ve, vd = craft.command[1], craft.command[2], craft.command[3]
    sp = math.sqrt(vn * vn + ve * ve + vd * vd)
    if sp < 0.05:
        return None, 0.0
    return (vn / sp, ve / sp, -vd / sp), sp


def run_case(case):
    craft = sim.Craft()
    # The 30° lean is one acceleration vector. North and east share it, so a
    # command that is much faster than the aircraft cannot also turn hard.
    craft.vector_accel = True
    if case.get("wind") is not None:
        craft.wind = case["wind"]
    fc = sim.SimFC(craft)
    mission = type("M", (), {"fence": None, "_fence_state": (None, None)})()
    wt = sim.WifiTarget()
    search = case.get("search", (0.0, 0.0, 40.0))
    t = _arm(wt, fc, mission, search)
    see_after = case.get("see_after", 0.0)
    t0 = t
    acquire_t = None
    min_range = 1e9
    peak = 0.0
    hit = False
    saw_visual = False
    prev_here = (craft.n, craft.e, craft.alt)
    prev_tgt = case["target"](0.0)
    rows = []
    steps = int(SECONDS / DT)
    stop = False
    for i in range(steps):
        t += DT
        elapsed = t - t0
        craft.step(DT)
        tgt = case["target"](elapsed)
        here = (craft.n, craft.e, craft.alt)
        for k in range(4):
            s = (k + 1) / 4.0
            p_own = sim.lerp(prev_here, here, s)
            p_tgt = sim.lerp(prev_tgt, tgt, s)
            min_range = min(min_range, sim.dist3(p_own, p_tgt))
        prev_here, prev_tgt = here, tgt
        if min_range <= HIT_M:
            hit = True
        peak = max(peak, math.hypot(craft.vn, craft.ve))
        lat, lon = sim.ll(search[0], search[1])
        wt.set_target(lat, lon, search[2])
        wt._target_t = t
        sight = sim.project(craft, tgt, elapsed) if elapsed + 1e-9 >= see_after else None
        sight = sim.apply_sight(sight, elapsed, case)
        wt.keep_fc(t, fc)
        if sight is not None:
            if acquire_t is None:
                acquire_t = elapsed
            wt.set_sight(sight["ex"], sight["ey"], sim.FW, sim.FH,
                         sight["bw"], sight["bh"], t=t)
        wt.cycle(t, mission)
        if wt.state in ("LOOK", "ENGAGE"):
            saw_visual = True
        # A viewing case can fly past a 1 m pass. Recording every step after
        # that pass would bloat the page, so only the cases that stop there
        # keep the extra sample.
        record = (i % 5 == 0) or wt.state in ("RTL", "LAND") or i == steps - 1
        if case.get("stop_on_hit", True):
            record = record or hit
        if record:
            aim, cmd = _command_arrow(craft)
            dist = sim.dist3(here, tgt)
            rows.append(dict(
                t=round(elapsed, 2),
                e=round(craft.e, 2), n=round(craft.n, 2), alt=round(craft.alt, 2),
                roll=round(math.degrees(craft.roll), 1),
                pitch=round(math.degrees(craft.pitch), 1),
                yaw=round(math.degrees(craft.yaw) % 360.0, 1),
                box=sight is not None,
                ex=None if sight is None else round(sight["ex"], 1),
                ey=None if sight is None else round(sight["ey"], 1),
                bw=None if sight is None else round(sight["bw"], 1),
                bh=None if sight is None else round(sight["bh"], 1),
                fw=sim.FW, fh=sim.FH,
                label=None,
                phase=wt.state,
                speed=round(math.hypot(craft.vn, craft.ve), 2),
                climb=round(-craft.vd, 2),
                aim_n=None if aim is None else round(aim[0], 3),
                aim_e=None if aim is None else round(aim[1], 3),
                aim_u=None if aim is None else round(aim[2], 3),
                cmd=None if cmd is None else round(cmd, 2),
                rng=round(dist, 1),
                tgt=dict(e=round(tgt[1], 2), n=round(tgt[0], 2), alt=round(tgt[2], 2)),
            ))
        if wt.state in ("RTL", "LAND") or (case.get("stop_on_hit", True) and hit):
            stop = True
        elif (saw_visual and wt.state == "FOLLOWING" and acquire_t is not None
              and elapsed > acquire_t + 2.0):
            stop = True
        if stop:
            break
    if not rows:
        raise RuntimeError("no samples for %s" % case["name"])
    for sec in range(1, int(rows[-1]["t"]) + 1):
        chosen = min(range(len(rows)), key=lambda k, sec=sec: abs(rows[k]["t"] - sec))
        if abs(rows[chosen]["t"] - sec) <= 0.2:
            rows[chosen]["label"] = sec
    return dict(
        name=case["name"], min_m=min_range, state=wt.state, hit=hit,
        peak_mps=peak, acquire_s=acquire_t, end_t=rows[-1]["t"],
        points=rows,
    )


def main():
    if len(CASES) != 30:
        raise SystemExit("expected 30 cases, got %d" % len(CASES))
    runs = []
    hits = 0
    for i, case in enumerate(CASES, 1):
        run = run_case(case)
        runs.append(run)
        if run["hit"]:
            hits += 1
        verdict = "HIT " if run["hit"] else "miss"
        seen = "no box" if run["acquire_s"] is None else "saw %.1f s" % run["acquire_s"]
        print("%2d  %-4s %6.1f m  peak %4.0f  %-8s  %-9s  %s"
              % (i, verdict, run["min_m"], run["peak_mps"], run["state"], seen, run["name"]))
        run["name"] = "%02d  %s %4.1f m  —  %s" % (i, verdict, run["min_m"], case["name"])
    note = (
        "Auto-engage on, lock 2 s, hit ceiling 35 m/s, Auto RTL on. "
        "The plant starts on the Lucid H7 ceilings (20 m/s, 5 m/s², vertical 2.5 m/s) "
        "and the Jetson raises them when the chase starts. The lock holds forward speed at rest. Loop is 50 Hz. "
        "A hit is under 1 m. East wind about 2 m/s, except the headwind and tailwind cases. "
        "Desk plant, not a flight. %d of 30 hit." % hits
    )
    gallery.write_page(OUT, "30 seeker passes", runs, note=note)
    print("hits %d / 30" % hits)
    print(OUT)


if __name__ == "__main__":
    main()
