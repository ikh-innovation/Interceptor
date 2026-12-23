#!/usr/bin/env python3
"""Intercept a scripted target on the December Lucid JSON SITL.

The box is not a detector. Each tick projects the target through the same 15°
camera as the desk sim, with that sim's camera vibration. The centre has to
sit inside the 640×480 frame or the sight is not refreshed. One missed frame
does not clear the sight: WifiTarget ages it out on its own timer. YOLO is
not started.

The aircraft is the repo's own JSON physics with the 2026-12-18 parameters.
It arms through WifiTarget (the GO path), climbs to 10 m, holds a search
point on the stand, and looks north. Three targets then start:

    static, 40 m north, same height
    static, 30 m north and 12 m east, same height, still inside the frame
    crossing, 40 m north and 16 m west, moving east at 8 m/s

The aircraft flies through the target. The score is the closest 3D distance
along the path between ticks, so a fast pass cannot step over the target. A
hit is still 0.5 m or less, and the run does not stop when it crosses that
line. Sent velocity must be the velocity WifiTarget just computed. A chase
command that holds steady for 2 s, above 1 m/s, must be flown inside the same
0.5 / 0.3 m/s band as sitl_velocity.py. The look hover is not that window.

    python3 src/tests/sitl_intercept.py --law nav_2
    python3 src/tests/sitl_intercept.py --law seeker

--law nav_2 is the new navigation, and it is the default. --law seeker is
the WifiTarget on this branch, which is origin/seeker. --suite is core
(the default), sweep, thirty, or stills.

Each run writes a folder under /tmp/interceptor-intercept/run-YYYYMMDD-HHMMSS-<law>:
intercept.jsonl and intercept.csv are every tick, TEAM_REPORT.txt is the
scores, index.html is the 3D replay, and the dataflash BIN is copied in
beside them.
""",

import csv
import json
import math
import shutil
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fc_control import ArduPilotAcro  # noqa: E402
from wifi_target import (  # noqa: E402
    EARTH_R, H_FOV_DEG, TAKEOFF_ALT, V_FOV_DEG, Nav2, WifiTarget,
)

OUT = Path("/tmp/interceptor-intercept")
HIT_M = 0.5
TOL_ON = 0.5
TOL_OFF = 0.3
DT = 0.05
PORT = 8765
# Guidance states whose velocity packet is WifiTarget's own integrator.
VISUAL = ("LOOK", "ENGAGE")

CASES = (
    dict(name="static 40 m north", n=40.0, e=0.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=0.0, climb=0.0),
    dict(name="static 30 m north, 12 m east", n=30.0, e=12.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=0.0, climb=0.0),
    dict(name="crosses east at 8 m/s", n=40.0, e=-16.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=8.0, climb=0.0),
)

# One boot. Bearings stay inside the north look cone (half width 26°), so a
# miss is the chase and not a target that was never in the picture.
SWEEP = (
    dict(name="still 15 m north", n=15.0, e=0.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=0.0, climb=0.0),
    dict(name="still 40 m north", n=40.0, e=0.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=0.0, climb=0.0),
    dict(name="still 60 m north", n=60.0, e=0.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=0.0, climb=0.0),
    dict(name="still 20 m north, 8 m east", n=20.0, e=8.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=0.0, climb=0.0),
    dict(name="still 50 m north, 18 m east", n=50.0, e=18.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=0.0, climb=0.0),
    dict(name="crosses east at 4 m/s from 40 m", n=40.0, e=-12.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=4.0, climb=0.0),
    dict(name="crosses east at 8 m/s from 25 m", n=25.0, e=-8.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=8.0, climb=0.0),
    dict(name="crosses east at 8 m/s from 40 m", n=40.0, e=-16.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=8.0, climb=0.0),
    dict(name="crosses east at 8 m/s from 60 m", n=60.0, e=-24.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=8.0, climb=0.0),
    dict(name="crosses west at 8 m/s from 40 m", n=40.0, e=16.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=-8.0, climb=0.0),
    # Same cone. The five below are the slow-cross shapes the first ten do not cover.
    dict(name="crosses east at 4 m/s from 15 m", n=15.0, e=-5.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=4.0, climb=0.0),
    dict(name="crosses east at 4 m/s from 25 m", n=25.0, e=-8.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=4.0, climb=0.0),
    dict(name="crosses east at 4 m/s from 60 m", n=60.0, e=-18.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=4.0, climb=0.0),
    dict(name="crosses west at 4 m/s from 40 m", n=40.0, e=12.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=-4.0, climb=0.0),
    dict(name="crosses east at 6 m/s from 40 m", n=40.0, e=-14.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=6.0, climb=0.0),
)

# The same 15, then the speeds and directions that set does not fly.
# Every start stays inside the 26° look cone. Offsets are about two seconds
# of the crossing speed, so the target is still ahead when the lock ends.
SWEEP_THIRTY = SWEEP + (
    dict(name="still 30 m north, 10 m west", n=30.0, e=-10.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=0.0, climb=0.0),
    dict(name="still 45 m north", n=45.0, e=0.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=0.0, climb=0.0),
    dict(name="crosses east at 3 m/s from 40 m", n=40.0, e=-16.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=3.0, climb=0.0),
    dict(name="crosses east at 5 m/s from 40 m", n=40.0, e=-14.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=5.0, climb=0.0),
    dict(name="crosses west at 5 m/s from 40 m", n=40.0, e=14.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=-5.0, climb=0.0),
    dict(name="crosses east at 7 m/s from 40 m", n=40.0, e=-16.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=7.0, climb=0.0),
    dict(name="crosses west at 7 m/s from 40 m", n=40.0, e=16.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=-7.0, climb=0.0),
    dict(name="crosses east at 6 m/s from 25 m", n=25.0, e=-11.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=6.0, climb=0.0),
    dict(name="crosses west at 6 m/s from 40 m", n=40.0, e=14.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=-6.0, climb=0.0),
    dict(name="crosses east at 6 m/s from 60 m", n=60.0, e=-22.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=6.0, climb=0.0),
    dict(name="crosses west at 4 m/s from 25 m", n=25.0, e=8.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=-4.0, climb=0.0),
    dict(name="crosses east at 4 m/s from 30 m", n=30.0, e=-10.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=4.0, climb=0.0),
    dict(name="crosses west at 8 m/s from 25 m", n=25.0, e=8.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=-8.0, climb=0.0),
    dict(name="crosses east at 8 m/s from 50 m", n=50.0, e=-20.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=8.0, climb=0.0),
    dict(name="crosses east at 10 m/s from 40 m", n=40.0, e=-18.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=10.0, climb=0.0),
)

# Stationary targets, north, at ranges the thirty-start does not fly.
STILL_FIVE = (
    dict(name="still 20 m north", n=20.0, e=0.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=0.0, climb=0.0),
    dict(name="still 35 m north", n=35.0, e=0.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=0.0, climb=0.0),
    dict(name="still 50 m north", n=50.0, e=0.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=0.0, climb=0.0),
    dict(name="still 70 m north", n=70.0, e=0.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=0.0, climb=0.0),
    dict(name="still 80 m north", n=80.0, e=0.0, alt=TAKEOFF_ALT,
         vn=0.0, ve=0.0, climb=0.0),
)


def _suite():
    if "--suite" not in sys.argv:
        return "core", CASES
    i = sys.argv.index("--suite")
    if i + 1 >= len(sys.argv):
        sys.exit("--suite needs core, sweep, thirty, or stills")
    name = sys.argv[i + 1]
    if name == "core":
        return name, CASES
    if name == "sweep":
        cases = SWEEP
    elif name == "thirty":
        cases = SWEEP_THIRTY
    elif name == "stills":
        cases = STILL_FIVE
    else:
        sys.exit(f"unknown suite {name}")
    if "--only" in sys.argv:
        i = sys.argv.index("--only")
        if i + 1 >= len(sys.argv):
            sys.exit("--only needs part of a case name")
        needle = sys.argv[i + 1]
        needles = [part.strip() for part in needle.split("|") if part.strip()]
        cases = tuple(
            c for c in cases if any(part in c["name"] for part in needles))
        if not cases:
            sys.exit(f"no case matches {needle}")
        name = name + "-only"
    return name, cases


def _law_variant():
    """nav_2 is the new navigation. seeker is origin/seeker at e7c58f1."""
    if "--law" not in sys.argv:
        return "nav_2"
    i = sys.argv.index("--law")
    if i + 1 >= len(sys.argv):
        sys.exit("--law needs nav_2 or seeker")
    name = sys.argv[i + 1]
    if name not in ("nav_2", "seeker"):
        sys.exit(f"unknown law {name}: --law needs nav_2 or seeker")
    return name


def _target_cls():
    if _law_variant() == "seeker":
        return WifiTarget
    return Nav2


def _run_label():
    if "--label" in sys.argv:
        i = sys.argv.index("--label")
        if i + 1 >= len(sys.argv):
            sys.exit("--label needs a name")
        return sys.argv[i + 1]
    return _law_variant()


def _wait(pred, timeout, period=0.2):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if pred():
            return True
        time.sleep(period)
    return False


def _texts(fc, n=6):
    return " | ".join(t for _, t in fc.fc_text[-n:])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _add(a, b, s=1.0):
    return (a[0] + s * b[0], a[1] + s * b[1], a[2] + s * b[2])


def _point_seg(q, a, b):
    ab = _sub(b, a)
    denom = _dot(ab, ab)
    if denom < 1e-12:
        d = _sub(q, a)
        return math.sqrt(_dot(d, d))
    t = max(0.0, min(1.0, _dot(_sub(q, a), ab) / denom))
    d = _sub(q, _add(a, ab, t))
    return math.sqrt(_dot(d, d))


def seg_dist(p0, p1, q0, q1):
    """Shortest distance between two 3D segments.

    A zero-length segment is a point. The parallel-line formula pins one end
    in that case and would report the wrong miss for a target that does not move.
    """
    if _dot(_sub(q1, q0), _sub(q1, q0)) < 1e-12:
        return _point_seg(q0, p0, p1)
    if _dot(_sub(p1, p0), _sub(p1, p0)) < 1e-12:
        return _point_seg(p0, q0, q1)
    u, v, w = _sub(p1, p0), _sub(q1, q0), _sub(p0, q0)
    a, b, c, d, e = _dot(u, u), _dot(u, v), _dot(v, v), _dot(u, w), _dot(v, w)
    D = a * c - b * b
    sN, sD, tN, tD = 0.0, D, 0.0, D
    if D < 1e-9:
        sN, sD = 0.0, 1.0
        tN, tD = e, c
    else:
        sN = b * e - c * d
        tN = a * e - b * d
        if sN < 0.0:
            sN, tN, tD = 0.0, e, c
        elif sN > sD:
            sN, tN, tD = sD, e + b, c
    if tN < 0.0:
        tN = 0.0
        if -d < 0.0:
            sN = 0.0
        elif -d > a:
            sN = sD
        else:
            sN, sD = -d, a
    elif tN > tD:
        tN = tD
        if -d + b < 0.0:
            sN = 0.0
        elif -d + b > a:
            sN = sD
        else:
            sN, sD = -d + b, a
    sc = 0.0 if abs(sN) < 1e-12 or abs(sD) < 1e-12 else sN / sD
    tc = 0.0 if abs(tN) < 1e-12 or abs(tD) < 1e-12 else tN / tD
    delta = _add(w, _sub(_add((0.0, 0.0, 0.0), u, sc), _add((0.0, 0.0, 0.0), v, tc)))
    return math.sqrt(_dot(delta, delta))


def _ne(lat, lon, origin):
    n = math.radians(lat - origin[0]) * EARTH_R
    e = math.radians(lon - origin[1]) * EARTH_R * math.cos(math.radians(origin[0]))
    return n, e


class View:
    """One page, polled by the browser. The last picture is also written to disk."""

    def __init__(self, port):
        self.port = port
        self._lock = threading.Lock()
        self.state = {
            "case": "", "phase": "booting", "t": 0.0, "range_m": None,
            "min_m": None, "sent": None, "flown": None, "own": None, "tgt": None,
            "trail_own": [], "trail_tgt": [], "note": "starting SITL",
        }
        self._httpd = None
        self._thread = None

    def start(self):
        view = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = self.path.split("?", 1)[0]
                if path == "/state":
                    body = json.dumps(view.snapshot()).encode()
                    kind = "application/json"
                else:
                    body = PAGE.encode()
                    kind = "text/html; charset=utf-8"
                self.send_response(200)
                self.send_header("Content-Type", kind)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *_a):
                pass

        self._httpd = ThreadingHTTPServer(("127.0.0.1", self.port), Handler)
        self._thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)
        self._thread.start()

    def stop(self):
        if self._httpd is not None:
            self._httpd.shutdown()

    def snapshot(self):
        with self._lock:
            return json.loads(json.dumps(self.state))

    def update(self, **kw):
        with self._lock:
            self.state.update(kw)

    def push_trail(self, own, tgt):
        with self._lock:
            if own is not None:
                self.state["trail_own"].append([round(own[0], 2), round(own[1], 2)])
            if tgt is not None:
                self.state["trail_tgt"].append([round(tgt[0], 2), round(tgt[1], 2)])


def _fmt(v):
    return "  -- " if v is None else f"{v:7.2f}"


def _hdg(vn, ve, min_speed=0.4):
    if vn is None or ve is None or math.hypot(vn, ve) < min_speed:
        return None
    return math.degrees(math.atan2(ve, vn)) % 360.0


def _bearing(own, tgt):
    if own is None or tgt is None:
        return None
    dn = tgt[0] - own[0]
    de = tgt[1] - own[1]
    if math.hypot(dn, de) < 0.05:
        return None
    return math.degrees(math.atan2(de, dn)) % 360.0


def _ang_err(a, b):
    if a is None or b is None:
        return None
    return (a - b + 540.0) % 360.0 - 180.0


def _rnd(v, n=2):
    return None if v is None else round(float(v), n)


def _vec(v, n=3):
    return None if v is None else [round(float(x), n) for x in v]


def _score_sent(rows):
    """rows are (computed, sent) during LOOK and ENGAGE."""
    bad = 0
    worst = 0.0
    for comp, sent in rows:
        if comp is None or sent is None:
            bad += 1
            continue
        err = max(abs(a - b) for a, b in zip(comp, sent))
        worst = max(worst, err)
        if err > 1e-3:
            bad += 1
    ok = bool(rows) and bad == 0
    detail = f"{len(rows)} visual commands, {bad} differed, worst {worst:.4f} m/s"
    return ok, detail


def _score_track(samples):
    """Pass when a 2 s steady chase command is flown inside the velocity-suite band.

    samples are (t, sn, se, sd, fn, fe, fd). The look hover sits near 0 m/s
    and used to pass this check before the aircraft had started the chase.
    None when the chase never held still long enough to score, which is a
    result, not a pass.
    """
    samples = [s for s in samples if math.hypot(s[1], s[2]) >= 1.0]
    if len(samples) < 8:
        return None, "chase command never held above 1 m/s for 2 s"
    for i, end in enumerate(samples):
        window = [s for s in samples if end[0] - 2.0 <= s[0] <= end[0]]
        if len(window) < 8 or window[-1][0] - window[0][0] < 1.8:
            continue
        steady = True
        for axis in (1, 2, 3):
            vals = [s[axis] for s in window]
            if max(vals) - min(vals) > 0.3:
                steady = False
                break
        if not steady:
            continue
        last = [s for s in window if s[0] >= end[0] - 1.0]
        if len(last) < 4:
            continue
        cmd = [sum(s[i] for s in last) / len(last) for i in (1, 2, 3)]
        got = [sum(s[i] for s in last) / len(last) for i in (4, 5, 6)]
        ok = True
        parts = []
        for axis, c, g in zip("NED", cmd, got):
            err = abs(g - c)
            tol = TOL_ON if abs(c) >= 0.05 else TOL_OFF
            good = err <= tol
            ok = ok and good
            parts.append(f"{axis} {g:.2f} cmd {c:.2f} err {err:.2f}/{tol:.1f}"
                         f"{'' if good else ' FAIL'}")
        return ok, "steady 2 s  " + "  ".join(parts)
    return None, "command never held steady for 2 s"


def _on_ground(fc):
    alt = fc.telemetry().get("rel_alt")
    vel = fc.ned_velocity()
    if fc.armed or alt is None or vel is None:
        return False
    return alt < 0.8 and abs(vel[0]) < 0.4 and abs(vel[1]) < 0.4 and abs(vel[2]) < 0.4


def _prepare(fc, sitl):
    print("waiting for a GPS position", flush=True)
    if not _wait(lambda: fc.gps_fix_ok() and fc.position_ok(), 90):
        text = _texts(fc, 4)
        sys.exit("no GPS position after 90 s" + (f" ({text})" if text else ""))
    # The arm switch disarms while it is low. Drop it only once the previous
    # landing is finished, then wait until the aircraft is actually stopped.
    # Starting the next case in the air makes the search point a different
    # place from the aircraft.
    sitl.rc.set_stick("throttle", 0)
    sitl.rc.set(5, 1100)
    if fc.armed:
        fc.request_disarm(force=True)
    if not _wait(lambda: _on_ground(fc), 60):
        alt = fc.telemetry().get("rel_alt")
        text = _texts(fc, 4)
        sys.exit(f"not settled on the ground before GO (alt {alt})"
                 + (f" ({text})" if text else ""))
    print("on the ground, stopped", flush=True)


def _land(fc, sitl, wt, mission, seconds=45):
    """LAND while the arm switch stays high, then disarm on the ground.

    Dropping the switch in the air disarms immediately and the next case
    starts from a falling aircraft.
    """
    if wt.active:
        wt.request_abort()
    else:
        fc.request_mode("LAND")
    deadline = time.time() + seconds
    while time.time() < deadline:
        now = time.perf_counter()
        wt.keep_fc(now, fc)
        wt.cycle(now, mission)
        alt = fc.telemetry().get("rel_alt")
        vel = fc.ned_velocity()
        slow = vel is not None and abs(vel[2]) < 0.4
        if alt is not None and alt < 0.6 and slow:
            break
        time.sleep(DT)
    sitl.rc.set(5, 1100)
    if fc.armed:
        fc.request_disarm(force=True)
        _wait(lambda: not fc.armed, 10)


def _run_case(fc, sitl, case, view, logf, project):
    import sim_seeker_engage as desk

    name = case["name"]
    print(f"\ncase {name}", flush=True)
    _prepare(fc, sitl)
    # Where it is sitting now, not the home from the previous arm. A landing
    # away from that home would otherwise send the search back across the field.
    origin = fc.position()
    if origin is None:
        return dict(name=name, hit=False, note="no home position", min_m=None,
                    sent_ok=False, track=None, track_detail="no flight")
    search = (origin[0], origin[1], TAKEOFF_ALT)

    sent_now = {"v": None}
    original = fc.guided_velocity

    def guided_velocity(vn, ve, vd, yaw_deg=None):
        sent_now["v"] = (float(vn), float(ve), float(vd))
        return original(vn, ve, vd, yaw_deg=yaw_deg)

    fc.guided_velocity = guided_velocity
    wt = _target_cls()(log=lambda line: print(line, flush=True))
    wt.set_auto_engage("1")
    wt.set_lock_s(2.0)
    wt.set_hit_mps(35.0)
    wt.set_look(0.0)
    wt.set_target(*search)
    mission = type("M", (), {"fence": None, "_fence_state": (None, None)})()

    view.update(case=name, phase="arming", note="GO", min_m=None,
                trail_own=[], trail_tgt=[], range_m=None)
    t0 = time.time()
    air_t = None
    raised = False
    prev_own = prev_tgt = None
    min_range = 1e9
    sent_pairs = []
    track = []
    next_print = 0.0
    note = "timeout"
    chased = False
    stall_since = None
    try:
        now = time.perf_counter()
        wt.keep_fc(now, fc)
        refused = wt.request_go()
        if refused:
            return dict(name=name, hit=False, note=refused, min_m=None,
                        sent_ok=False, track=None, track_detail="no flight")
        while time.time() - t0 < 100.0:
            now = time.perf_counter()
            elapsed = 0.0 if air_t is None else time.time() - air_t
            tgt = (case["n"] + case["vn"] * elapsed,
                   case["e"] + case["ve"] * elapsed,
                   case["alt"] + case["climb"] * elapsed)
            pos = fc.position()
            att = fc.attitude()
            alt = fc.telemetry().get("rel_alt")
            own = None
            if pos is not None and alt is not None:
                n, e = _ne(pos[0], pos[1], origin)
                own = (n, e, alt)
            box = None
            if (own is not None and att is not None and air_t is not None
                    and wt.state in ("FOLLOWING", "LOOK", "ENGAGE", "HOVER")):
                craft = type("C", (), {})()
                craft.n, craft.e, craft.alt = own
                craft.roll = att["roll"]
                craft.pitch = att["pitch"]
                craft.yaw = att["yaw"]
                # Shake uses the chase clock. t=0 is still, then a few tenths of a degree.
                sight = project(craft, tgt, t=elapsed, shake=True)
                centre_in = (
                    sight is not None
                    and abs(sight["ex"]) <= desk.FW / 2.0
                    and abs(sight["ey"]) <= desk.FH / 2.0)
                if centre_in:
                    box = (sight["ex"], sight["ey"], sight["bw"])
                    wt.set_sight(sight["ex"], sight["ey"], desk.FW, desk.FH,
                                 sight["bw"], sight["bh"], t=now)
                # Out of frame: do not clear_sight. A single empty frame would
                # drop the lock and RTL. The engage timer ages the last box.
            wt.set_target(*search)
            sent_now["v"] = None
            wt.keep_fc(now, fc)
            state = wt.cycle(now, mission)
            if not raised and state == "ARMING":
                sitl.rc.set_stick("throttle", 0)
                sitl.rc.set(5, 1900)
                raised = True
            sent = sent_now["v"]
            comp = (wt._vn, wt._ve, wt._vd) if state in VISUAL else None
            if state in VISUAL and sent is not None:
                sent_pairs.append((comp, sent))
            flown = fc.ned_velocity()
            # The desk cases start from a hover. Starting the target while the
            # climb is still moving gives the crosser a head start the law never had.
            climbed = (alt is not None and abs(alt - TAKEOFF_ALT) < 0.6
                       and flown is not None and abs(flown[2]) < 0.35)
            if air_t is None and state in ("FOLLOWING", "LOOK", "ENGAGE", "HOVER") and climbed:
                air_t = time.time()
                print(f"hover settled, target clock started at alt {_fmt(alt).strip()}", flush=True)
            # The frozen command after the box leaves is not the chase.
            if state in VISUAL and box is not None and sent is not None and flown is not None:
                track.append((time.time() - t0, sent[0], sent[1], sent[2],
                              flown[0], flown[1], flown[2]))
            rng = None
            if air_t is not None and own is not None and prev_own is not None and prev_tgt is not None:
                rng = seg_dist(prev_own, own, prev_tgt, tgt)
                if rng < min_range:
                    min_range = rng
            elif air_t is not None and own is not None:
                rng = math.dist(own, tgt)
                if rng < min_range:
                    min_range = rng
            if own is not None:
                prev_own, prev_tgt = own, tgt
            wall = time.time() - t0
            air_s = None if air_t is None else time.time() - air_t
            brg = _bearing(own, tgt)
            sent_hdg = _hdg(sent[0], sent[1]) if sent is not None else None
            flown_hdg = _hdg(flown[0], flown[1]) if flown is not None else None
            sent_err = _ang_err(sent_hdg, brg)
            flown_err = _ang_err(flown_hdg, brg)
            los = wt._los_prev
            path = wt._path_hdg
            lead = None if los is None or path is None else math.degrees(
                (path - los + math.pi) % (2.0 * math.pi) - math.pi)
            rate = wt._los_rate_f
            att_deg = None
            if att is not None and att.get("yaw") is not None:
                att_deg = [
                    math.degrees(att.get("roll") or 0.0),
                    math.degrees(att.get("pitch") or 0.0),
                    math.degrees(att.get("yaw") or 0.0) % 360.0,
                ]
            box_age = None if not wt._sight_t else now - wt._sight_t
            rec = dict(
                t=round(wall, 3),
                air_s=_rnd(air_s, 3),
                case=name,
                state=state,
                mode=fc.mode_name,
                own=_vec(own),
                tgt=_vec(tgt),
                range_m=_rnd(rng, 3),
                min_m=None if min_range > 1e8 else round(min_range, 3),
                bearing_deg=_rnd(brg, 2),
                sent=_vec(sent),
                computed=_vec(comp),
                flown=_vec(flown),
                sent_hdg=_rnd(sent_hdg, 2),
                flown_hdg=_rnd(flown_hdg, 2),
                sent_hdg_err=_rnd(sent_err, 2),
                flown_hdg_err=_rnd(flown_err, 2),
                sent_mps=_rnd(math.hypot(sent[0], sent[1]) if sent else None, 2),
                flown_mps=_rnd(math.hypot(flown[0], flown[1]) if flown else None, 2),
                att_deg=_vec(att_deg, 2),
                box=_vec(box, 2),
                box_age_s=_rnd(box_age, 3),
                los_deg=_rnd(None if los is None else math.degrees(los) % 360.0, 2),
                path_deg=_rnd(None if path is None else math.degrees(path) % 360.0, 2),
                lead_deg=_rnd(lead, 2),
                los_rate_dps=_rnd(None if rate is None else math.degrees(rate), 2),
            )
            logf.write(json.dumps(rec) + "\n")
            if wall >= next_print:
                pitch = None if att_deg is None else att_deg[1]
                print(f"{wall:5.1f}  {state:<9}  box {'yes' if box else 'no ':3}"
                      f"  age {_fmt(box_age)}  brg {_fmt(brg)}"
                      f"  sentH {_fmt(sent_hdg)}  flyH {_fmt(flown_hdg)}"
                      f"  err {_fmt(sent_err)}"
                      f"  spd {_fmt(rec['sent_mps'])}/{_fmt(rec['flown_mps'])}"
                      f"  pitch {_fmt(pitch)}"
                      f"  range {_fmt(None if rng is None else rng)}"
                      f"  min {_fmt(None if min_range > 1e8 else min_range)}",
                      flush=True)
                next_print += 0.5
            view.update(
                phase=state, t=round(wall, 1),
                range_m=None if rng is None else round(rng, 2),
                min_m=None if min_range > 1e8 else round(min_range, 2),
                sent=None if sent is None else [round(v, 2) for v in sent],
                flown=None if flown is None else [round(v, 2) for v in flown],
                own=None if own is None else [round(own[1], 2), round(own[0], 2), round(own[2], 2)],
                tgt=[round(tgt[1], 2), round(tgt[0], 2), round(tgt[2], 2)],
                note="" if not wt.error else wt.error)
            if own is not None and int(wall / DT) % 2 == 0:
                view.push_trail((own[1], own[0]), (tgt[1], tgt[0]))
            if state == "ENGAGE":
                chased = True
            # Stop once the pass is over. Eight metres of opening is about a
            # second at chase speed, so the closest sample is already in the log.
            # A hover that never goes past ends after two seconds of holding.
            # Only after the aircraft has actually arrived. A sideways target
            # can open the range by 8 m while we are still accelerating, and
            # that is not a pass.
            if (chased and rng is not None and min_range < 12.0
                    and rng > min_range + 8.0):
                note = "passed the closest point"
                break
            if chased and rng is not None and flown is not None and rng < 15.0:
                spd_h = math.hypot(flown[0], flown[1])
                if spd_h < 1.5 and rng <= min_range + 0.4:
                    if stall_since is None:
                        stall_since = time.time()
                    elif time.time() - stall_since >= 2.0:
                        note = "held short of the target"
                        break
                else:
                    stall_since = None
            else:
                stall_since = None
            if wt.error:
                note = wt.error
                break
            if state in ("RTL", "LAND", "DONE") and air_t is not None:
                note = f"left the chase ({state})"
                break
            if state == "DONE" and air_t is None:
                note = wt.error or "stopped before takeoff"
                break
            time.sleep(DT)
        if min_range > 1e8:
            min_range = None
        hit = min_range is not None and min_range <= HIT_M
        sent_ok, sent_detail = _score_sent(sent_pairs)
        track_ok, track_detail = _score_track(track)
        print(f"{'HIT' if hit else 'MISS'}  {name}  closest "
              f"{'--' if min_range is None else f'{min_range:.2f}'} m  {note}", flush=True)
        print(f"sent vs computed  {'PASS' if sent_ok else 'FAIL'}  {sent_detail}", flush=True)
        if track_ok is None:
            print(f"flown vs sent     not scored  {track_detail}", flush=True)
        else:
            print(f"flown vs sent     {'PASS' if track_ok else 'FAIL'}  {track_detail}", flush=True)
        return dict(name=name, hit=hit, note=note, min_m=min_range,
                    sent_ok=sent_ok, sent_detail=sent_detail,
                    track=track_ok, track_detail=track_detail)
    finally:
        fc.guided_velocity = original
        _land(fc, sitl, wt, mission)


def _draw(rows_by_case, path, cases):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    n = max(1, len(cases))
    # One row stays readable through the 15-start. The 30-start wraps.
    if n <= 15:
        cols, rows = n, 1
    else:
        cols = 6
        rows = math.ceil(n / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(4.6 * cols, 5.2 * rows), squeeze=False)
    flat = list(axes.ravel())
    for ax in flat[n:]:
        ax.axis("off")
    for ax, case in zip(flat, cases):
        rows = rows_by_case.get(case["name"], [])
        oe, on, te, tn = [], [], [], []
        for r in rows:
            if r.get("own"):
                oe.append(r["own"][1])
                on.append(r["own"][0])
            if r.get("tgt"):
                te.append(r["tgt"][1])
                tn.append(r["tgt"][0])
        if te:
            ax.plot(te, tn, color="#e6b0aa", lw=1.4, label="target")
        if oe:
            ax.plot(oe, on, color="#7fa3c4", lw=1.4, label="interceptor")
            ax.scatter([oe[0]], [on[0]], c="#1f4e79", s=28, zorder=5)
            ax.scatter([oe[-1]], [on[-1]], c="#1f4e79", s=28, zorder=5)
        if te:
            ax.scatter([te[-1]], [tn[-1]], c="#a93226", s=28, zorder=5)
        ax.set_aspect("equal", adjustable="datalim")
        ax.grid(True, alpha=0.3)
        ax.set_xlabel("east, m")
        ax.set_ylabel("north, m")
        ax.set_title(case["name"])
        ax.legend(loc="best", fontsize=8)
    fig.suptitle("Lucid JSON SITL, camera shake on, flown through. North is up.")
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


CSV_COLS = (
    "t", "air_s", "case", "state", "mode",
    "own_n", "own_e", "own_alt", "tgt_n", "tgt_e", "tgt_alt",
    "range_m", "min_m", "bearing_deg",
    "sent_n", "sent_e", "sent_d", "sent_hdg", "sent_mps", "sent_hdg_err",
    "flown_n", "flown_e", "flown_d", "flown_hdg", "flown_mps", "flown_hdg_err",
    "roll_deg", "pitch_deg", "yaw_deg",
    "box_ex", "box_ey", "box_bw", "box_age_s",
    "los_deg", "path_deg", "lead_deg", "los_rate_dps",
)


def _cell(row, name):
    groups = {
        "own": ("own_n", "own_e", "own_alt"),
        "tgt": ("tgt_n", "tgt_e", "tgt_alt"),
        "sent": ("sent_n", "sent_e", "sent_d"),
        "flown": ("flown_n", "flown_e", "flown_d"),
        "att_deg": ("roll_deg", "pitch_deg", "yaw_deg"),
        "box": ("box_ex", "box_ey", "box_bw"),
    }
    for key, names in groups.items():
        if name in names:
            vec = row.get(key)
            if not vec:
                return ""
            return vec[names.index(name)]
    value = row.get(name)
    return "" if value is None else value


def _write_csv(rows, path):
    with path.open("w", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(CSV_COLS)
        for row in rows:
            writer.writerow([_cell(row, name) for name in CSV_COLS])


def _median(values):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[len(ordered) // 2]


def _fmt_m(v):
    return "--" if v is None else f"{v:.2f}"


def _case_blurb(name, rows):
    ranged = [r for r in rows if r.get("range_m") is not None]
    closest = min(ranged, key=lambda r: r["range_m"]) if ranged else None
    # Fresh box during the chase, still far enough that a heading error is a
    # choice rather than the geometry of flying through the target.
    closing = [
        r for r in rows
        if r.get("state") == "ENGAGE" and r.get("box")
        and (r.get("box_age_s") is not None and r["box_age_s"] <= 0.20)
        and r.get("range_m") is not None and r["range_m"] > 3.0
        and r.get("sent_hdg_err") is not None
    ]
    sent_err = [abs(r["sent_hdg_err"]) for r in closing]
    fly_err = [abs(r["flown_hdg_err"]) for r in closing if r.get("flown_hdg_err") is not None]
    leads = [r["lead_deg"] for r in closing if r.get("lead_deg") is not None]
    off = [r for r in closing if abs(r["sent_hdg_err"]) > 10.0 and r.get("sent_mps") is not None]
    on = [r for r in closing if abs(r["sent_hdg_err"]) <= 10.0 and r.get("sent_mps") is not None]
    lines = [name]
    if closest is None:
        lines.append("  no range samples")
        return "\n".join(lines), None
    own = closest.get("own") or [None, None, None]
    tgt = closest.get("tgt") or [None, None, None]
    att = closest.get("att_deg") or [None, None, None]
    box = closest.get("box")
    lines.append(
        f"  closest {closest['range_m']:.2f} m at t={closest['t']:.2f} s"
        f"  air={_fmt_m(closest.get('air_s'))} s  state={closest.get('state')}"
        f"  mode={closest.get('mode')}")
    lines.append(
        f"  own  N {_fmt_m(own[0])}  E {_fmt_m(own[1])}  alt {_fmt_m(own[2])}")
    lines.append(
        f"  tgt  N {_fmt_m(tgt[0])}  E {_fmt_m(tgt[1])}  alt {_fmt_m(tgt[2])}")
    lines.append(
        f"  bearing {_fmt_m(closest.get('bearing_deg'))} deg"
        f"   sent heading {_fmt_m(closest.get('sent_hdg'))}"
        f" (err {_fmt_m(closest.get('sent_hdg_err'))})"
        f"   flown heading {_fmt_m(closest.get('flown_hdg'))}"
        f" (err {_fmt_m(closest.get('flown_hdg_err'))})")
    lines.append(
        f"  speed sent {_fmt_m(closest.get('sent_mps'))} m/s"
        f"   flown {_fmt_m(closest.get('flown_mps'))} m/s"
        f"   lead {_fmt_m(closest.get('lead_deg'))} deg"
        f"   los rate {_fmt_m(closest.get('los_rate_dps'))} deg/s")
    lines.append(
        f"  attitude roll {_fmt_m(att[0])}  pitch {_fmt_m(att[1])}"
        f"  yaw {_fmt_m(att[2])} deg")
    if box:
        lines.append(
            f"  box px ex {box[0]:.1f}  ey {box[1]:.1f}  bw {box[2]:.1f}"
            f"   age {_fmt_m(closest.get('box_age_s'))} s"
            f"   fresh={str(closest.get('box_age_s') is not None and closest['box_age_s'] <= 0.20)}")
    else:
        lines.append(
            f"  box not in frame at the closest sample"
            f"   last age {_fmt_m(closest.get('box_age_s'))} s")
    lines.append(
        f"  while ENGAGE, box fresh, range > 3 m: {len(closing)} samples")
    if sent_err:
        lines.append(
            f"    |sent heading - bearing|  median {_median(sent_err):.1f} deg"
            f"   max {max(sent_err):.1f} deg")
    if fly_err:
        lines.append(
            f"    |flown heading - bearing| median {_median(fly_err):.1f} deg"
            f"   max {max(fly_err):.1f} deg")
    if leads:
        lines.append(
            f"    lead  median {_median(leads):.1f} deg"
            f"   max |lead| {max(abs(v) for v in leads):.1f} deg")
    if on:
        lines.append(
            f"    speed while heading error <= 10 deg:"
            f" median sent {_median([r['sent_mps'] for r in on]):.1f} m/s")
    if off:
        lines.append(
            f"    speed while heading error > 10 deg:"
            f" median sent {_median([r['sent_mps'] for r in off]):.1f} m/s"
            f"  ({len(off)} samples)")
    else:
        lines.append("    heading error stayed within 10 deg on those samples")
    return "\n".join(lines), closest


def _git_line(root):
    try:
        head = subprocess.check_output(
            ["git", "-C", str(root), "rev-parse", "--short", "HEAD"],
            text=True).strip()
        branch = subprocess.check_output(
            ["git", "-C", str(root), "rev-parse", "--abbrev-ref", "HEAD"],
            text=True).strip()
        dirty = subprocess.check_output(
            ["git", "-C", str(root), "status", "--short"],
            text=True).strip()
    except (OSError, subprocess.CalledProcessError) as exc:
        return f"git unavailable ({exc})"
    lines = [f"branch {branch}  commit {head}"]
    if dirty:
        lines.append("local changes:")
        lines.extend("  " + line for line in dirty.splitlines())
    else:
        lines.append("working tree clean")
    return "\n".join(lines)


def _law_blurb():
    if _law_variant() == "seeker":
        lines = (
            "Guidance law: origin/seeker WifiTarget",
            "  Every line-of-sight rate gets lead immediately, clamped to 40 deg.",
            "  The command is not pulled back to the speed already flown.",
            "  Look sets WPNAV_ACCEL to 100. Engage writes the chase ceilings",
            "  and restores the rest values afterwards.",
            "  ANGLE_MAX, PSC_VELXY_P, and ATC_SLEW_YAW were not changed.",
        )
    else:
        lines = (
            "Guidance law: nav_2",
            "  The lead is asin(crossing speed / flown speed), stopped at 40 deg.",
            "  Crossing speed is bearing rate times range, plus the part of our",
            "  speed already across the line of sight. Range is the box width",
            "  and a 0.30 m target.",
            "  A falling crossing speed, or one that does not fit in 40 deg,",
            "  keeps the charge and aims on the line of sight.",
            "  A steady crossing speed that fits pauses only when the nose can",
            "  reach that aim in the time left. The turn is measured from the",
            "  flown heading, not from the line of sight.",
            "  The pause ends if the crossing speed leaves 40 deg or falls away.",
            "  The shared loop also writes the WPNAV ceilings during look and engage.",
            "  ANGLE_MAX, PSC_VELXY_P, and ATC_SLEW_YAW were not changed.",
        )
    return "\n".join(lines)

def _write_team_report(run_dir, results, rows, fc_params, param_file, bin_path, label):
    root = Path(__file__).resolve().parents[2]
    by_case = {}
    for row in rows:
        by_case.setdefault(row["case"], []).append(row)
    parts = [
        "Interceptor guidance run",
        f"folder: {run_dir}",
        f"label: {label}",
        "plant: December Lucid JSON SITL, stand pitch 0, not the Gazebo iris",
        f"parameters: {param_file}",
        f"detection: 15 deg camera ({H_FOV_DEG:.1f} x {V_FOV_DEG:.1f} deg), vibration on.",
        "  The box is refreshed only while its centre is inside 640x480.",
        "  A missed frame ages out. It is not cleared. No YOLO.",
        "score: closest 3D distance on the fly-through. The aircraft is not stopped at 0.50 m.",
        "hit: that closest distance <= 0.50 m",
        "",
        _law_blurb(),
        "",
        _git_line(root),
        "",
        "FC parameters read back at connect (blank means the board did not answer in 5 s):",
    ]
    for key in ("PSC_VELXY_P", "ATC_SLEW_YAW", "WPNAV_ACCEL", "WPNAV_SPEED", "ANGLE_MAX"):
        parts.append(f"  {key} {fc_params.get(key)}")
    parts.append("")
    parts.append("Headings are degrees, 0 = north, 90 = east. Positive pitch is nose up.")
    parts.append("sent_hdg_err is the command heading minus the bearing to the target.")
    parts.append("Nose near -16 deg puts a same-height target on the 15 deg camera.")
    parts.append("Nose near -30 deg walks that target to the top of the frame.")
    parts.append("")
    for result in results:
        blurb, _closest = _case_blurb(result["name"], by_case.get(result["name"], []))
        parts.append(blurb)
        flag = "HIT" if result["hit"] else "MISS"
        parts.append(f"  result {flag}  {result['note']}")
        parts.append(f"  sent vs computed  {'PASS' if result['sent_ok'] else 'FAIL'}  {result['sent_detail']}")
        track = result["track"]
        track_word = "not scored" if track is None else ("PASS" if track else "FAIL")
        parts.append(f"  flown vs sent     {track_word}  {result['track_detail']}")
        parts.append("")
    parts.append("Files in this folder")
    parts.append("  intercept.jsonl   one JSON object per tick, the full record")
    parts.append("  intercept.csv     the same ticks, one row per sample, open in a spreadsheet")
    parts.append("  intercept.png     top-down tracks, north up")
    if (run_dir / "index.html").is_file():
        parts.append("  index.html        3D replay of this run. Open it in a browser.")
    else:
        parts.append("  index.html        not written")
    parts.append("  report.json       the pass/fail numbers")
    if bin_path is not None:
        parts.append(f"  {bin_path.name}   ArduCopter dataflash. PSCN/PSCE are the velocity the FC was given.")
    else:
        parts.append("  no dataflash BIN was found")
    parts.append("")
    parts.append("CSV columns: " + ", ".join(CSV_COLS))
    text = "\n".join(parts) + "\n"
    path = run_dir / "TEAM_REPORT.txt"
    path.write_text(text)
    return path


def main():
    from sitl_launch import FC_PARAMS, Sitl
    from sitl_physics import PhysicsConfig
    import sim_seeker_engage as desk

    label = _run_label()
    variant = _law_variant()
    suite, cases = _suite()

    OUT.mkdir(parents=True, exist_ok=True)
    run_dir = OUT / (time.strftime("run-%Y%m%d-%H%M%S") + f"-{label}-{suite}")
    run_dir.mkdir(parents=True)
    print(f"log folder {run_dir}", flush=True)
    cap = getattr(_target_cls(), "LEAD_CAP_DEG", 40)
    if variant == "seeker":
        hold = "  lead on every bearing rate, clamped at 40 deg"
    else:
        hold = "  collision lead, pause only when the nose can reach the aim"
    print(f"law {label}  lead stop {cap} deg{hold}  suite {suite}  {len(cases)} cases",
          flush=True)
    print(f"parameters {FC_PARAMS}", flush=True)
    sitl = Sitl(0, PhysicsConfig(stand_pitch_deg=0),
                workdir=Path("/tmp/interceptor-sitl-intercept"))
    for key in ("WPNAV_SPEED", "WPNAV_ACCEL", "WPNAV_SPEED_DN", "ANGLE_MAX", "FRAME_TYPE"):
        print(f"  {key} {sitl.params.get(key)}", flush=True)
    if sitl.params.get("WPNAV_SPEED") != 3500:
        sys.exit("WPNAV_SPEED is not the December board's 3500. Refusing to fly the wrong file.")

    view = View(PORT)
    try:
        view.start()
    except OSError as exc:
        sys.exit(f"could not open the live view on {PORT}: {exc}")
    print(f"live view  http://127.0.0.1:{PORT}", flush=True)

    log_path = run_dir / "intercept.jsonl"
    results = []
    fc = None
    try:
        print("starting ArduCopter JSON physics", flush=True)
        sitl.start()
        sitl.wait_ready()
        print(f"ready {sitl.mavlink_url}  mode {sitl.mode}", flush=True)
        fc = ArduPilotAcro(sitl.mavlink_url, verbose=False)
        try:
            fc.connect()
        except Exception as exc:
            sys.exit(f"no link: {exc}")
        print(f"linked  mode {fc.mode_name}  armed {fc.armed}", flush=True)
        want = ("PSC_VELXY_P", "ATC_SLEW_YAW", "WPNAV_ACCEL", "WPNAV_SPEED", "ANGLE_MAX")
        fc.request_params(want)
        if not _wait(lambda: all(k in fc.params for k in want), 5):
            missing = [k for k in want if k not in fc.params]
            print(f"FC did not answer {missing}; the law uses its own defaults for those",
                  flush=True)
        for key in want:
            print(f"  fc {key} {fc.params.get(key)}", flush=True)
        with log_path.open("w") as logf:
            for case in cases:
                results.append(_run_case(fc, sitl, case, view, logf, desk.project))
                logf.flush()
        rows = []
        if log_path.is_file():
            for line in log_path.read_text().splitlines():
                if line.strip():
                    rows.append(json.loads(line))
        by_case = {}
        for row in rows:
            by_case.setdefault(row["case"], []).append(row)
        png = run_dir / "intercept.png"
        try:
            _draw(by_case, png, cases)
            print(f"picture {png}", flush=True)
        except Exception as exc:
            print(f"no picture ({exc})", flush=True)
        csv_path = run_dir / "intercept.csv"
        _write_csv(rows, csv_path)
        log_dir = Path("/tmp/interceptor-sitl-intercept/logs")
        bins = sorted(log_dir.glob("*.BIN"), key=lambda p: p.stat().st_mtime) if log_dir.is_dir() else []
        bin_copy = None
        if bins:
            bin_copy = run_dir / bins[-1].name
            shutil.copy2(bins[-1], bin_copy)
        try:
            from sitl_view import write_run
            index = write_run(run_dir)
            print(f"3d {index.as_uri()}", flush=True)
        except Exception as exc:
            print(f"no 3d page ({exc})", flush=True)
        report = _write_team_report(
            run_dir, results, rows, dict(fc.params), FC_PARAMS, bin_copy, label)
        for r in results:
            r["law"] = variant
            r["label"] = label
        (run_dir / "report.json").write_text(json.dumps(results, indent=2) + "\n")
        (OUT / "LATEST.txt").write_text(str(run_dir) + "\n")
        print(f"csv {csv_path}", flush=True)
        print(f"team report {report}", flush=True)
        broken = []
        summary = []
        for r in results:
            dist = "--" if r["min_m"] is None else f"{r['min_m']:.2f}"
            flag = "HIT" if r["hit"] else "MISS"
            summary.append(f"{r['name']} {dist} m {flag}")
            if r["min_m"] is None or not r["sent_ok"]:
                broken.append(r["name"])
        print(f"closest  {label}  " + " | ".join(summary), flush=True)
        print("intercept " + ("MEASURED" if results and not broken else "BROKEN"), flush=True)
        view.update(phase="done", note="MEASURED" if not broken else "BROKEN " + ", ".join(broken))
        return 0 if results and not broken else 1
    finally:
        if fc is not None and fc.armed:
            fc.request_disarm(force=True)
            _wait(lambda: not fc.armed, 8)
        sitl.stop()
        view.stop()


PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Intercept</title>
<style>
  html, body { margin: 0; height: 100%; background: #12161c; color: #e7ecf1;
    font: 15px/1.4 ui-sans-serif, system-ui, sans-serif; }
  header { padding: 12px 16px 0; }
  h1 { font-size: 18px; font-weight: 600; margin: 0 0 4px; }
  p { margin: 0; color: #b7c0ca; }
  #wrap { position: absolute; inset: 72px 12px 12px; }
  canvas { width: 100%; height: 100%; background: #1b212b; border-radius: 8px; }
</style>
</head>
<body>
<header>
  <h1 id="title">Intercept</h1>
  <p id="meta">waiting</p>
</header>
<div id="wrap"><canvas id="c"></canvas></div>
<script>
const canvas = document.getElementById("c");
const ctx = canvas.getContext("2d");
function resize() {
  const r = canvas.getBoundingClientRect();
  canvas.width = Math.max(1, r.width * devicePixelRatio);
  canvas.height = Math.max(1, r.height * devicePixelRatio);
}
addEventListener("resize", resize);
resize();
function line(pts, color) {
  if (pts.length < 2) return;
  ctx.beginPath();
  ctx.strokeStyle = color;
  ctx.lineWidth = 2 * devicePixelRatio;
  pts.forEach((p, i) => i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1]));
  ctx.stroke();
}
function dot(p, color, radius) {
  ctx.beginPath();
  ctx.fillStyle = color;
  ctx.arc(p[0], p[1], radius * devicePixelRatio, 0, Math.PI * 2);
  ctx.fill();
}
async function tick() {
  try {
    const s = await (await fetch("/state", {cache: "no-store"})).json();
    document.getElementById("title").textContent = s.case || "Intercept";
    const range = s.range_m == null ? "--" : s.range_m.toFixed(1);
    const closest = s.min_m == null ? "--" : s.min_m.toFixed(1);
    const sent = s.sent ? s.sent.map(v => v.toFixed(1)).join(" ") : "--";
    const flown = s.flown ? s.flown.map(v => v.toFixed(1)).join(" ") : "--";
    document.getElementById("meta").textContent =
      `${s.phase}   t ${s.t.toFixed(0)} s   range ${range} m   closest ${closest} m`
      + `   sent ${sent}   flown ${flown}` + (s.note ? `   ${s.note}` : "");
    resize();
    const w = canvas.width, h = canvas.height;
    ctx.clearRect(0, 0, w, h);
    const own = s.trail_own || [], tgt = s.trail_tgt || [];
    const all = own.concat(tgt);
    if (!all.length) { requestAnimationFrame(() => {}); return; }
    let minE = Infinity, maxE = -Infinity, minN = Infinity, maxN = -Infinity;
    all.forEach(p => { minE = Math.min(minE, p[0]); maxE = Math.max(maxE, p[0]);
                       minN = Math.min(minN, p[1]); maxN = Math.max(maxN, p[1]); });
    const pad = 30 * devicePixelRatio;
    const span = Math.max(maxE - minE, maxN - minN, 20);
    const scale = Math.min((w - 2 * pad) / span, (h - 2 * pad) / span);
    const cx = (minE + maxE) / 2, cy = (minN + maxN) / 2;
    const xy = p => [w / 2 + (p[0] - cx) * scale, h / 2 - (p[1] - cy) * scale];
    line(own.map(xy), "#7fa3c4");
    line(tgt.map(xy), "#e6b0aa");
    if (own.length) dot(xy(own[own.length - 1]), "#5dade2", 6);
    if (tgt.length) dot(xy(tgt[tgt.length - 1]), "#e74c3c", 6);
    ctx.fillStyle = "#8b97a3";
    ctx.font = `${12 * devicePixelRatio}px sans-serif`;
    ctx.fillText("N", w / 2 + 8, 18 * devicePixelRatio);
  } catch (e) {}
}
setInterval(tick, 200);
tick();
</script>
</body>
</html>
"""


if __name__ == "__main__":
    sys.exit(main())
