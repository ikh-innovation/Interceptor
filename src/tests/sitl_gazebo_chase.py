#!/usr/bin/env python3
"""Fly the real guidance at a second drone in the existing Gazebo runway.

Start the world first. That is the simulation already in the repo:

    ./src/tests/sitl_gazebo.sh
    python3 src/tests/sitl_gazebo_chase.py

Gazebo shows the iris on the runway. This puts a red drone 40 m north, at
10 m, and feeds WifiTarget a perfect box from that drone's true position.
The iris is the hus_net Gazebo model with gazebo-iris parameters. It is the
picture. The Lucid airframe is the JSON run, not this window.
"""

import atexit
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fc_control import ArduPilotAcro  # noqa: E402
from wifi_target import EARTH_R, TAKEOFF_ALT, WifiTarget  # noqa: E402
import sitl_intercept as ix  # noqa: E402

import sim_seeker_engage as desk  # noqa: E402

WORLD = "swarm_runway"
TARGET = "target_drone"
SDF = Path("/tmp/interceptor-sitl/target_drone.sdf")
# World is ENU: x east, y north, z up. 40 m north, 10 m up.
TARGET_ENU = (0.0, 40.0, 10.0)
URL = "tcp:127.0.0.1:5760"


def _ign(*args, timeout=8):
    return subprocess.run(
        ["ign", *args], capture_output=True, text=True, timeout=timeout)


def _spawn_target():
    pose = "position: {x: %s, y: %s, z: %s}" % TARGET_ENU
    remove = _ign(
        "service", "-s", f"/world/{WORLD}/remove",
        "--reqtype", "ignition.msgs.Entity",
        "--reptype", "ignition.msgs.Boolean",
        "--timeout", "2000",
        "--req", f'name: "{TARGET}", type: MODEL')
    if remove.returncode != 0 and "not available" in (remove.stderr or ""):
        sys.exit("Gazebo is not up. Start it with ./src/tests/sitl_gazebo.sh")
    req = 'sdf_filename: "%s", name: "%s", pose: {%s}' % (SDF, TARGET, pose)
    made = _ign(
        "service", "-s", f"/world/{WORLD}/create",
        "--reqtype", "ignition.msgs.EntityFactory",
        "--reptype", "ignition.msgs.Boolean",
        "--timeout", "8000",
        "--req", req)
    text = (made.stdout or "") + (made.stderr or "")
    if made.returncode != 0 or "false" in text.lower() and "data: true" not in text.lower():
        # A second call after a partial spawn is still a success if the model exists.
        listed = _ign("model", "-m", "--list")
        if TARGET not in (listed.stdout or ""):
            sys.exit("could not spawn the target drone\n" + text[-800:])
    print(f"target drone at east {TARGET_ENU[0]:.0f}  north {TARGET_ENU[1]:.0f}  up {TARGET_ENU[2]:.0f}",
          flush=True)


def _wait(pred, timeout, period=0.2):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if pred():
            return True
        time.sleep(period)
    return False


def _ne(lat, lon, origin):
    n = math.radians(lat - origin[0]) * EARTH_R
    e = math.radians(lon - origin[1]) * EARTH_R * math.cos(math.radians(origin[0]))
    return n, e


def _texts(fc, n=6):
    return " | ".join(t for _, t in fc.fc_text[-n:])


def _cmdline(pid):
    try:
        raw = Path(f"/proc/{pid}/cmdline").read_bytes()
    except OSError:
        return ""
    return raw.replace(b"\0", b" ").decode(errors="replace")


def _ppid(pid):
    try:
        text = Path(f"/proc/{pid}/status").read_text(errors="replace")
    except OSError:
        return 0
    for line in text.splitlines():
        if line.startswith("PPid:"):
            return int(line.split()[1])
    return 0


def _ours(pid):
    """True for the iris autopilot and the Gazebo this chase is flying."""
    seen = set()
    while pid > 1 and pid not in seen:
        seen.add(pid)
        cmd = _cmdline(pid)
        if "gazebo-iris.parm" in cmd or "swarm_runway" in cmd or "sitl_gazebo.sh" in cmd:
            return True
        pid = _ppid(pid)
    return False


def _close_sim():
    """Stop the iris autopilot and Gazebo so the next run can open them."""
    me = os.getuid()
    victims = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == os.getpid():
            continue
        try:
            if entry.stat().st_uid != me:
                continue
        except OSError:
            continue
        cmd = _cmdline(pid)
        if not cmd:
            continue
        if any(bit in cmd for bit in ("arducopter", "sim_vehicle.py", "ign gazebo", "gz sim")) and _ours(pid):
            victims.append(pid)
    if not victims:
        print("Gazebo and the iris autopilot were already closed.", flush=True)
        return
    for pid in victims:
        try:
            os.kill(pid, signal.SIGTERM)
        except OSError:
            pass
    deadline = time.time() + 3
    while time.time() < deadline:
        if not any(Path(f"/proc/{pid}").exists() for pid in victims):
            break
        time.sleep(0.1)
    for pid in victims:
        try:
            os.kill(pid, signal.SIGKILL)
        except OSError:
            pass
    for name in ("sitl.pid", "gazebo.pid"):
        try:
            (Path("/tmp/interceptor-sitl") / name).unlink()
        except OSError:
            pass
    print("Closed Gazebo and the iris autopilot.", flush=True)


def main():
    atexit.register(_close_sim)
    if not SDF.is_file():
        sys.exit(f"missing {SDF}")
    print("Gazebo iris is the window. Red drone is the target. Perfect box, no camera model running.",
          flush=True)
    _spawn_target()
    fc = ArduPilotAcro(URL, verbose=False)
    print(f"connecting {URL}", flush=True)
    try:
        fc.connect()
    except Exception as exc:
        sys.exit(f"no link: {exc}")
    print(f"linked  mode {fc.mode_name}  armed {fc.armed}", flush=True)
    if not _wait(lambda: fc.gps_fix_ok() and fc.position_ok(), 90):
        sys.exit("no GPS position (" + _texts(fc) + ")")
    origin = fc.position()
    if origin is None:
        sys.exit("no position")
    # Target sits 40 m north of wherever the iris is standing, same numbers as the spawn.
    tgt_ned = (TARGET_ENU[1], TARGET_ENU[0], TARGET_ENU[2])

    sent_now = {"v": None}
    original = fc.guided_velocity

    def guided_velocity(vn, ve, vd, yaw_deg=None):
        sent_now["v"] = (float(vn), float(ve), float(vd))
        return original(vn, ve, vd, yaw_deg=yaw_deg)

    fc.guided_velocity = guided_velocity
    wt = WifiTarget(log=lambda line: print(line, flush=True))
    wt.set_auto_engage("1")
    wt.set_lock_s(2.0)
    wt.set_hit_mps(35.0)
    wt.set_look(0.0)
    wt.set_target(origin[0], origin[1], TAKEOFF_ALT)
    mission = type("M", (), {"fence": None, "_fence_state": (None, None)})()
    now = time.perf_counter()
    wt.keep_fc(now, fc)
    refused = wt.request_go()
    if refused:
        sys.exit(refused)

    run_dir = Path("/tmp/interceptor-intercept") / time.strftime("gazebo-%Y%m%d-%H%M%S")
    run_dir.mkdir(parents=True)
    log_path = run_dir / "intercept.jsonl"
    print(f"log folder {run_dir}", flush=True)
    print("GO. The iris takes off toward the red drone.", flush=True)
    air_t = None
    prev_own = None
    min_range = 1e9
    rows = []
    t0 = time.time()
    note = "timeout"
    hit = False
    try:
        with log_path.open("w") as logf:
            while time.time() - t0 < 90:
                now = time.perf_counter()
                pos = fc.position()
                att = fc.attitude()
                alt = fc.telemetry().get("rel_alt")
                own = None
                if pos is not None and alt is not None:
                    n, e = _ne(pos[0], pos[1], origin)
                    own = (n, e, alt)
                flown = fc.ned_velocity()
                climbed = (alt is not None and abs(alt - TAKEOFF_ALT) < 0.8
                           and flown is not None and abs(flown[2]) < 0.4)
                if air_t is None and wt.state in ("FOLLOWING", "LOOK", "ENGAGE", "HOVER") and climbed:
                    air_t = time.time()
                    print(f"hover settled at {alt:.1f} m, box can start", flush=True)
                box = None
                if own is not None and att is not None and air_t is not None and wt.state in (
                        "FOLLOWING", "LOOK", "ENGAGE", "HOVER"):
                    craft = type("C", (), {})()
                    craft.n, craft.e, craft.alt = own
                    craft.roll, craft.pitch, craft.yaw = att["roll"], att["pitch"], att["yaw"]
                    sight = desk.project(craft, tgt_ned, shake=False)
                    if sight is not None:
                        box = (sight["ex"], sight["ey"], sight["bw"])
                        wt.set_sight(sight["ex"], sight["ey"], desk.FW, desk.FH,
                                     sight["bw"], sight["bh"], t=now)
                wt.set_target(origin[0], origin[1], TAKEOFF_ALT)
                sent_now["v"] = None
                wt.keep_fc(now, fc)
                state = wt.cycle(now, mission)
                sent = sent_now["v"]
                rng = None
                if air_t is not None and own is not None and prev_own is not None:
                    rng = ix.seg_dist(prev_own, own, tgt_ned, tgt_ned)
                    if rng < min_range:
                        min_range = rng
                elif air_t is not None and own is not None:
                    rng = math.dist(own, tgt_ned)
                    if rng < min_range:
                        min_range = rng
                if own is not None:
                    prev_own = own
                wall = time.time() - t0
                air_s = None if air_t is None else time.time() - air_t
                brg = ix._bearing(own, tgt_ned)
                sent_hdg = ix._hdg(sent[0], sent[1]) if sent is not None else None
                flown_hdg = ix._hdg(flown[0], flown[1]) if flown is not None else None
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
                    air_s=ix._rnd(air_s, 3),
                    case="gazebo iris, static 40 m north",
                    state=state,
                    mode=fc.mode_name,
                    own=ix._vec(own),
                    tgt=ix._vec(tgt_ned),
                    range_m=ix._rnd(rng, 3),
                    min_m=None if min_range > 1e8 else round(min_range, 3),
                    bearing_deg=ix._rnd(brg, 2),
                    sent=ix._vec(sent),
                    computed=ix._vec((wt._vn, wt._ve, wt._vd) if state in ("LOOK", "ENGAGE") else None),
                    flown=ix._vec(flown),
                    sent_hdg=ix._rnd(sent_hdg, 2),
                    flown_hdg=ix._rnd(flown_hdg, 2),
                    sent_hdg_err=ix._rnd(ix._ang_err(sent_hdg, brg), 2),
                    flown_hdg_err=ix._rnd(ix._ang_err(flown_hdg, brg), 2),
                    sent_mps=ix._rnd(math.hypot(sent[0], sent[1]) if sent else None, 2),
                    flown_mps=ix._rnd(math.hypot(flown[0], flown[1]) if flown else None, 2),
                    att_deg=ix._vec(att_deg, 2),
                    box=ix._vec(box, 2),
                    box_age_s=ix._rnd(box_age, 3),
                    los_deg=ix._rnd(None if los is None else math.degrees(los) % 360.0, 2),
                    path_deg=ix._rnd(None if path is None else math.degrees(path) % 360.0, 2),
                    lead_deg=ix._rnd(lead, 2),
                    los_rate_dps=ix._rnd(None if rate is None else math.degrees(rate), 2),
                )
                rows.append(rec)
                logf.write(json.dumps(rec) + "\n")
                if int(wall * 2) != int((wall - 0.05) * 2):
                    pitch = None if att_deg is None else att_deg[1]
                    print(f"{wall:5.1f}  {state:<9}  box {'yes' if box else 'no ':3}"
                          f"  age {ix._fmt(box_age)}  brg {ix._fmt(brg)}"
                          f"  sentH {ix._fmt(sent_hdg)}  flyH {ix._fmt(flown_hdg)}"
                          f"  err {ix._fmt(rec['sent_hdg_err'])}"
                          f"  spd {ix._fmt(rec['sent_mps'])}/{ix._fmt(rec['flown_mps'])}"
                          f"  pitch {ix._fmt(pitch)}"
                          f"  range {ix._fmt(rng)}  min {ix._fmt(None if min_range > 1e8 else min_range)}",
                          flush=True)
                if air_t is not None and min_range <= 0.5:
                    hit = True
                    note = "hit"
                    print(f"HIT  closest {min_range:.2f} m", flush=True)
                    break
                if wt.error:
                    note = wt.error
                    print("FAIL  " + wt.error, flush=True)
                    break
                if state in ("RTL", "LAND", "DONE") and air_t is not None:
                    note = f"left the chase ({state})"
                    shown = min_range if min_range < 1e8 else float("nan")
                    print(f"MISS  closest {shown:.2f} m  ({state})", flush=True)
                    break
                time.sleep(0.05)
            else:
                shown = min_range if min_range < 1e8 else float("nan")
                print(f"MISS  closest {shown:.2f} m  (timeout)", flush=True)
        ix._write_csv(rows, run_dir / "intercept.csv")
        log_dir = Path("/tmp/interceptor-sitl/logs")
        bins = sorted(log_dir.glob("*.BIN"), key=lambda p: p.stat().st_mtime) if log_dir.is_dir() else []
        bin_copy = None
        if bins:
            bin_copy = run_dir / bins[-1].name
            shutil.copy2(bins[-1], bin_copy)
        result = dict(
            name="gazebo iris, static 40 m north",
            hit=hit,
            note=note,
            sent_ok=True,
            sent_detail="see intercept.csv sent vs the packet",
            track=None,
            track_detail="scored on the Lucid run; this file is the iris picture",
        )
        # The shared writer says "Lucid". Say iris in the first lines ourselves,
        # then append the same closest-approach block.
        blurb, _ = ix._case_blurb(result["name"], rows)
        header = (
            "Gazebo iris chase. This is the hus_net iris with gazebo-iris.parm,\n"
            "not the December Lucid airframe. The red drone is visual only.\n"
            f"folder: {run_dir}\n"
            "detection: perfect box, 15 deg camera, no YOLO.\n"
            "hit: 3D distance along the segment between ticks <= 0.50 m\n\n"
        )
        text = header + blurb + f"\n  result {'HIT' if hit else 'MISS'}  {note}\n"
        if bin_copy is not None:
            text += f"\ndataflash: {bin_copy.name}\n"
        text += "\nCSV columns: " + ", ".join(ix.CSV_COLS) + "\n"
        (run_dir / "TEAM_REPORT.txt").write_text(text)
        (Path("/tmp/interceptor-intercept") / "LATEST_GAZEBO.txt").write_text(str(run_dir) + "\n")
        print(f"team report {run_dir / 'TEAM_REPORT.txt'}", flush=True)
    finally:
        if wt.active:
            wt.request_abort()
            deadline = time.time() + 25
            while time.time() < deadline and fc.armed:
                now = time.perf_counter()
                wt.keep_fc(now, fc)
                wt.cycle(now, mission)
                time.sleep(0.05)
        if fc.armed:
            fc.request_disarm(force=True)
        print("Chase finished. Closing Gazebo and the iris autopilot.", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main() or 0)
