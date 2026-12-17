#!/usr/bin/env python3
"""Pre-flight checks for the seeker engage law.

Four layers, in order. A later layer does not excuse an earlier failure.

1. Contract. The file that flies and the sim share one camera angle, one lens,
   one chase cap, one time before a lost look returns to the search, and
   one time before a lost engage returns home.
2. Nominal. The 16 closed-loop cases, with the light east wind and the small
   camera shake. Auto-engage on must reach 1 m. Auto-engage off must not chase.
3. Hard. The cases the nominal list leaves out: a box near the frame edge, a
   fast cross, a close pass, a dive, a headwind, a wind reversal, box-size
   noise, a short sight gap, and a search that is already at speed. A lost
   look for longer than 2 s returns to the search. A lost engage for longer
   than 3 s returns home. A target that never enters the frame must not be
   chased.
4. Aircraft. Read-only. It reads the tracker process and http://127.0.0.1:8080/state.
   It does not arm, write a parameter, or restart anything.

There is no ArduCopter SITL binary on this machine. Layers 2 and 3 use the
point-mass plant in sim_seeker_engage.py. They are not a flight.

Exit 0 when the flight is ready. Exit 1 when the software passed and the
aircraft is not ready. Exit 2 when the software failed.
"""
import json
import math
import os
import subprocess
import sys
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))

import sim_seeker_engage as sim  # noqa: E402
from wifi_target import (  # noqa: E402
    CAM_TILT_DEG, H_FOV_DEG, HIT_MPS_DEFAULT, HIT_MPS_MAX, HIT_MPS_MIN,
    ENGAGE_LOST_S, TARGET_WIDTH_M, V_FOV_DEG, VISUAL_LOST_S, WifiTarget,
)
from flight_config import MOUNT_TILT_DEG  # noqa: E402
from mission import CAMERA_MOUNT_DEG  # noqa: E402


def _static(name, n, e, alt, **kw):
    case = sim._static(name, n, e, alt)
    case.update(kw)
    return case


def _move(name, n, e, alt, vn, ve, climb, **kw):
    case = sim._move(name, n, e, alt, vn, ve, climb)
    case.update(kw)
    return case


def _headwind(t):
    return (-5.0, 0.4 * math.sin(t * 1.1))


def _reversal(t):
    if t < 3.0:
        return (0.0, 3.0)
    return (0.0, -4.0)


def _gust_east(t):
    return (0.0, 4.0)


# Auto-engage on. Each of these must end in a 1 m hit.
PROMISE = [
    _static("box near the right edge of the frame", 40, 22, 40),
    _static("box near the bottom edge of the frame", 60, 0, 33),
    _static("box near the top edge of the frame", 40, 0, 68),
    _move("crosses at 18 m/s", 38, -8, 40, 0, 18, 0),
    _move("closes from 20 m at 10 m/s", 20, 3, 40, -10, 0, 0),
    _static("appears 12 m ahead and to the right", 11, 4, 41),
    _move("dives while crossing", 45, -16, 58, 0, 9, -3.5),
    _static("sight gone for 1.2 s, then back", 40, 0, 40, blind=((0.6, 1.8),)),
    _static("box width jitters by 30 percent", 40, 0, 40, bw_jitter=0.30),
    _static("eight extra pixels of shake", 40, 2, 40, pix=8.0),
    _static("5 m/s headwind", 40, 0, 40, wind=_headwind),
    _static("wind reverses from east to west", 40, 0, 40, wind=_reversal),
    _static("flicker, four short gaps", 40, 0, 42,
            blind=((0.8, 1.15), (2.4, 2.75), (4.0, 4.35), (5.6, 5.95))),
    dict(name="already at search speed, box ahead-right",
         search=(200.0, 0.0, 40.0), see_after=3.0,
         target=lambda t: (50.0, 15.0, 42.0)),
    _move("fast cross, lock only 0.5 s", 36, -6, 40, 0, 16, 0, lock_s=0.5),
]

# Must not become a chase hit.
REFUSE = [
    ("sight gone for 6 s", True,
     _static("sight gone for 6 s", 40, 0, 40, blind=((0.2, 8.0),))),
    ("never enters the frame", True,
     _static("50 m above the frame", 40, 0, 90)),
    ("auto-engage off does not chase a cross", False,
     _move("crosses at 12 m/s, auto-engage off", 40, -16, 40, 0, 12, 0)),
    ("auto-engage off holds in a 4 m/s gust", False,
     _static("4 m/s east wind, auto-engage off", 40, 0, 40, wind=_gust_east)),
]


def _line(name, row):
    drift = row["drift_m"]
    drift_s = "  - " if drift is None else "%4.1f" % drift
    return "  %-46s %-28s closest %5.1f m  drift %s m  peak %4.0f m/s" % (
        name, row["note"], row["min_m"], drift_s, row["peak_mps"])


def check_contract():
    """Shared numbers. A mismatch means the sim is not the code that flies."""
    problems = []
    tilt = (CAM_TILT_DEG, MOUNT_TILT_DEG, CAMERA_MOUNT_DEG)
    if tilt != (15.0, 15, 15.0) and tilt != (15.0, 15.0, 15.0):
        problems.append("camera tilt split: wifi %s, flight_config %s, mission %s" % tilt)
    run_text = (ROOT / "src" / "run.py").read_text()
    if 'HARDCODED_CAM_TILT_DEG = "15"' not in run_text:
        problems.append('run.py does not hardcode the camera at 15 degrees')
    if (H_FOV_DEG, V_FOV_DEG) != (52.8, 31.2):
        problems.append("lens is %s x %s, the IMX477 6 mm frame is 52.8 x 31.2" % (H_FOV_DEG, V_FOV_DEG))
    if TARGET_WIDTH_M != 0.30:
        problems.append("range assumes a %.2f m target, the sim uses 0.30 m" % TARGET_WIDTH_M)
    if VISUAL_LOST_S != 2.0:
        problems.append("a lost look resumes the search after %.1f s, the brief says 2 s" % VISUAL_LOST_S)
    if ENGAGE_LOST_S != 3.0:
        problems.append("a lost engage returns home after %.1f s, the brief says 3 s" % ENGAGE_LOST_S)
    if (HIT_MPS_MIN, HIT_MPS_DEFAULT, HIT_MPS_MAX) != (5.0, 35.0, 35.0):
        problems.append("hit speed is %s / %s / %s, expected 5 / 35 / 35" % (
            HIT_MPS_MIN, HIT_MPS_DEFAULT, HIT_MPS_MAX))
    wt = WifiTarget()
    if wt._auto or not wt._auto_rtl or wt._lock_s != 2.0 or wt._hit_mps != 35.0:
        problems.append(
            "a fresh target is auto %s, auto rtl %s, lock %.1f s, hit %.0f" % (
                wt._auto, wt._auto_rtl, wt._lock_s, wt._hit_mps))
    if sim.HIT_M != 1.0:
        problems.append("the sim calls a hit at %.1f m" % sim.HIT_M)
    return problems


def check_nominal():
    off, on, off_blind, on_blind = sim.fly_all()
    problems = []
    misses = [r["name"] for r in on if r["note"] != "hit"]
    if misses:
        problems.append("auto-engage on missed: " + "; ".join(misses))
    for r in off:
        if not r["acquired"]:
            problems.append("auto-engage off never saw %s" % r["name"])
        elif r["hit"] and not (r["peak_mps"] < 1.5 and (r["drift_m"] or 0) < 1.0):
            problems.append("auto-engage off chased %s (peak %.0f, drift %.1f)" % (
                r["name"], r["peak_mps"], r["drift_m"] or 0))
    for r in off_blind + on_blind:
        if r["acquired"] or r["hit"] or r["state"] != "FOLLOWING":
            problems.append("a target outside the frame was flown: %s" % r["name"])
    return problems, off, on


def check_hard():
    problems = []
    rows = []
    for case in PROMISE:
        row = sim.run_case(True, case)
        rows.append(("promise", row))
        if row["note"] != "hit":
            problems.append("hard case missed: %s (%s, closest %.1f m)" % (
                case["name"], row["note"], row["min_m"]))
    for title, auto, case in REFUSE:
        row = sim.run_case(auto, case)
        rows.append(("refuse", row))
        chased = row["note"] == "hit" and not (
            (not auto) and row["peak_mps"] < 1.5 and (row["drift_m"] or 0) < 1.0)
        if chased:
            problems.append("should not have chased: %s (%s, closest %.1f m, peak %.0f)" % (
                title, row["note"], row["min_m"], row["peak_mps"]))
        if auto and row["state"] == "ENGAGE" and row["note"] == "hit":
            problems.append("engage continued without a box: %s" % title)
    return problems, rows


def _git(args):
    out = subprocess.run(["git", "-C", str(ROOT)] + args,
                         capture_output=True, text=True)
    return out.returncode, out.stdout.strip(), out.stderr.strip()


def _epoch_started(pid):
    try:
        up = float(Path("/proc/uptime").read_text().split()[0])
        stat = Path("/proc/%d/stat" % pid).read_text()
        fields = stat[stat.rfind(")") + 2:].split()
        ticks = int(fields[19])
        hz = os.sysconf("SC_CLK_TCK")
    except (OSError, IndexError, ValueError):
        return None
    import time
    return time.time() - up + ticks / float(hz)


def _pids(fragment):
    found = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            cmd = (entry / "cmdline").read_bytes().replace(b"\x00", b" ").decode()
        except OSError:
            continue
        if fragment in cmd and "ready.py" not in cmd:
            found.append((int(entry.name), cmd.strip()))
    return found


def _unit(args):
    out = subprocess.run(["systemctl", "--user"] + args,
                         capture_output=True, text=True)
    return out.stdout.strip()


def check_aircraft():
    """Read-only. Nothing here is allowed to command the flight controller."""
    blockers = []
    warnings = []
    facts = []

    code, head, err = _git(["rev-parse", "--short", "HEAD"])
    if code != 0:
        blockers.append("git HEAD unreadable (%s)" % err)
        head = ""
    code_o, origin, _ = _git(["rev-parse", "--short", "origin/seeker"])
    code_c, commit_epoch, _ = _git(["log", "-1", "--format=%ct"])
    dirty, dirty_out, _ = _git(["status", "--porcelain"])
    if dirty == 0 and dirty_out:
        flying = []
        other = []
        for line in dirty_out.splitlines():
            path = line[3:].strip()
            if path.startswith("src/") and not path.startswith("src/tests/"):
                flying.append(path)
            else:
                other.append(path)
        if flying:
            blockers.append("uncommitted flight code, so the running process may not match HEAD: "
                            + ", ".join(flying[:6]))
        elif other:
            warnings.append("this check is not committed yet. The tracker does not load it.")
    if code == 0 and code_o == 0 and head != origin:
        blockers.append("HEAD %s is not origin/seeker %s. Pull or push before flying." % (head, origin))
    elif head:
        facts.append("code %s matches origin/seeker" % head)

    trackers = _pids("src/tracker.py")
    runners = _pids("src/run.py")
    if not trackers or not runners:
        blockers.append("tracker is not running from this checkout")
    else:
        pid, cmd = trackers[0]
        started = _epoch_started(pid)
        facts.append("tracker pid %d" % pid)
        if commit_epoch and started is not None and started + 2 < float(commit_epoch):
            blockers.append("tracker pid %d started before commit %s. Restart it on the ground." % (
                pid, head))
        elif "Interceptor/src/tracker.py" not in cmd and str(ROOT) not in cmd:
            blockers.append("tracker command is not this checkout: %s" % cmd)

    active = _unit(["is-active", "wasp-tracker"])
    if active != "active":
        warnings.append("systemd unit wasp-tracker is %s. A reboot will not start this process." % (
            active or "missing"))

    try:
        raw = urllib.request.urlopen("http://127.0.0.1:8080/state", timeout=3).read()
        state = json.loads(raw)
    except Exception as exc:
        blockers.append("tracker /state did not answer (%s)" % exc)
        return blockers, warnings, facts

    mission = state.get("mission") or {}
    gps = mission.get("gps") or {}
    target = mission.get("target") or {}
    battery = mission.get("battery") or {}
    facts.append("fc %s, armed %s, linked %s" % (
        state.get("fc_mode"), bool(state.get("armed")), bool(state.get("linked"))))
    facts.append("camera %s at %.0f fps, tilt %.0f°, lens %.1f x %.1f" % (
        state.get("cam_frame"), state.get("fps") or 0,
        state.get("tilt_deg") or mission.get("camera_mount_deg") or 0,
        state.get("cam_hfov") or 0, state.get("cam_vfov") or 0))
    facts.append("gps fix %s, %s sats, position %s" % (
        gps.get("fix"), gps.get("sats"), "ok" if mission.get("position_ok") else "not ok"))
    facts.append("target idle auto-engage %s, auto RTL %s, lock %.0f s, hit %.0f m/s" % (
        target.get("auto_engage"), target.get("auto_rtl"),
        target.get("lock_s") or 0, target.get("hit_mps") or 0))

    if not state.get("linked"):
        blockers.append("flight controller link is down")
    if state.get("armed"):
        blockers.append("the aircraft is armed. Disarm before treating this as a pre-flight check.")
    if state.get("cam_error"):
        blockers.append("camera error: %s" % state.get("cam_error"))
    if not state.get("cam_frame") or (state.get("fps") or 0) < 10:
        blockers.append("camera is not delivering frames")
    tilt = state.get("tilt_deg")
    if tilt is None:
        tilt = mission.get("camera_mount_deg")
    if tilt != 15 and tilt != 15.0:
        blockers.append("live camera tilt is %s, the law expects 15°" % tilt)
    hfov, vfov = state.get("cam_hfov"), state.get("cam_vfov")
    if hfov is not None and abs(hfov - 52.8) > 0.2:
        blockers.append("live horizontal field is %.1f°, the law uses 52.8" % hfov)
    if vfov is not None and abs(vfov - 31.2) > 0.2:
        blockers.append("live vertical field is %.1f°, the law uses 31.2" % vfov)
    if not gps.get("ok") or not mission.get("position_ok"):
        blockers.append("GPS is not ready (fix %s, %s satellites). GUIDED will refuse to arm." % (
            gps.get("fix"), gps.get("sats")))
    if not mission.get("compass_ok"):
        blockers.append("compass is not ok")
    if target.get("state") not in (None, "IDLE"):
        blockers.append("a target is already active (%s). Stop it before GO." % target.get("state"))
    if target.get("auto_engage"):
        warnings.append("auto-engage is already on. The planner default is off.")
    if target.get("auto_rtl") is False:
        warnings.append("auto RTL is off. A lost chase returns to the search.")
    if target.get("hit_mps") not in (None, 35, 35.0):
        warnings.append("hit ceiling on the drone is %s m/s" % target.get("hit_mps"))
    volts = battery.get("v")
    if volts is None or volts < 6.0:
        blockers.append("battery monitor reads %s V. A pack should be well above that before GO." % volts)
    vibe = mission.get("vibe") or {}
    if vibe.get("clip"):
        warnings.append("IMU clipping is set. The bench is shaking the gyros.")
    return blockers, warnings, facts


def main():
    print("Seeker ready check")
    print("Desk layers use the point-mass plant. They are not a flight.")
    print()

    contract = check_contract()
    print("1. Contract  %s" % ("OK" if not contract else "FAIL"))
    for item in contract:
        print("  " + item)

    nominal_problems, off, on = check_nominal()
    on_hits = sum(1 for r in on if r["note"] == "hit")
    print("2. Nominal   %s  (%d/%d hits with auto-engage on)" % (
        "OK" if not nominal_problems else "FAIL", on_hits, len(on)))
    for item in nominal_problems:
        print("  " + item)

    hard_problems, hard_rows = check_hard()
    promised = [row for kind, row in hard_rows if kind == "promise"]
    hard_hits = sum(1 for row in promised if row["note"] == "hit")
    print("3. Hard      %s  (%d/%d promise hits)" % (
        "OK" if not hard_problems else "FAIL", hard_hits, len(promised)))
    for kind, row in hard_rows:
        print(_line(row["name"], row))
    for item in hard_problems:
        print("  " + item)

    blockers, warnings, facts = check_aircraft()
    print("4. Aircraft  %s" % ("OK" if not blockers else "NOT READY"))
    for item in facts:
        print("  " + item)
    for item in warnings:
        print("  note: " + item)
    for item in blockers:
        print("  " + item)

    software = not contract and not nominal_problems and not hard_problems
    flight = software and not blockers
    print()
    if flight:
        print("FLIGHT READY")
        return 0
    if software:
        print("SOFTWARE READY")
        print("FLIGHT NOT READY")
        return 1
    print("SOFTWARE NOT READY")
    print("FLIGHT NOT READY")
    return 2


if __name__ == "__main__":
    sys.exit(main())
