#!/usr/bin/env python3
"""Send GUIDED velocities to ArduCopter SITL and print what the aircraft flies.

The command is the interceptor's own ArduPilotAcro.guided_velocity
(SET_POSITION_TARGET_LOCAL_NED, metres/second, north/east/down).

The Lucid check starts the interceptor's JSON physics with the 2026-12-18
parameters (no Gazebo, no ROS) and flies four known vectors:

    python3 src/tests/sitl_velocity.py --suite --json

A single vector against an already running SITL:

    python3 src/tests/sitl_velocity.py --vn 4 --ve 0 --vd 0

It only connects to loopback.
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fc_control import ArduPilotAcro


def _loopback(url):
    host = url.split(":")[1] if url.count(":") >= 2 else ""
    return host in ("127.0.0.1", "localhost", "0.0.0.0", "")


def _wait(pred, timeout, period=0.5):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if pred():
            return True
        time.sleep(period)
    return False


def _fmt(v):
    return "  -- " if v is None else f"{v:7.2f}"


# Last 3 s of each run. A commanded axis must be within 0.5 m/s.
# An axis commanded to zero must stay within 0.3 m/s.
TOL_ON = 0.5
TOL_OFF = 0.3
SUITE = (
    ("north", 4.0, 0.0, 0.0),
    ("east", 0.0, 4.0, 0.0),
    ("diagonal", 3.0, 3.0, 0.0),
    ("down", 0.0, 0.0, 1.0),
)


def _texts(fc, n=6):
    return " | ".join(t for _, t in fc.fc_text[-n:])


def _fly(fc, vn, ve, vd, seconds, yaw):
    """Stream one velocity. Samples are (t, vn, ve, vd, alt)."""
    print(f"velocity  N {vn:.1f}  E {ve:.1f}  D {vd:.1f}  for {seconds:.0f} s  yaw {yaw}",
          flush=True)
    print(f"{'t':>5}  {'cmd N':>7} {'cmd E':>7} {'cmd D':>7}"
          f"  {'fly N':>7} {'fly E':>7} {'fly D':>7}  {'alt':>6}", flush=True)
    t0 = time.time()
    next_print = 0.0
    samples = []
    alt0 = fc.telemetry().get("rel_alt")
    while True:
        elapsed = time.time() - t0
        if elapsed >= seconds:
            break
        fc.guided_velocity(vn, ve, vd, yaw_deg=yaw)
        flown = fc.ned_velocity()
        alt = fc.telemetry().get("rel_alt")
        if flown is not None:
            samples.append((elapsed, flown[0], flown[1], flown[2], alt))
        if elapsed >= next_print:
            fn = fe = fd = None
            if flown is not None:
                fn, fe, fd = flown
            print(f"{elapsed:5.1f}  {_fmt(vn)} {_fmt(ve)} {_fmt(vd)}"
                  f"  {_fmt(fn)} {_fmt(fe)} {_fmt(fd)}  {_fmt(alt)}", flush=True)
            next_print += 0.5
        time.sleep(0.1)
    return samples, alt0


def _judge(vn, ve, vd, samples, alt0, seconds):
    """Pass on the mean of the last 3 s. Horizontal cases also limit altitude drift."""
    last = [s for s in samples if s[0] >= seconds - 3.0 and s[4] is not None]
    if len(last) < 5:
        return False, "fewer than 5 samples in the last 3 s"
    mean = [sum(s[i] for s in last) / len(last) for i in (1, 2, 3)]
    alt = sum(s[4] for s in last) / len(last)
    ok = True
    parts = []
    for axis, cmd, got in zip("NED", (vn, ve, vd), mean):
        err = abs(got - cmd)
        tol = TOL_ON if abs(cmd) >= 0.05 else TOL_OFF
        good = err <= tol
        ok = ok and good
        parts.append(f"{axis} {got:.2f} (cmd {cmd:.1f}, err {err:.2f}/{tol:.1f})"
                     f"{'' if good else ' FAIL'}")
    if abs(vd) < 0.05 and alt0 is not None:
        drift = abs(alt - alt0)
        if drift > 1.0:
            ok = False
        parts.append(f"alt {alt:.2f} drift {drift:.2f}{' FAIL' if drift > 1.0 else ''}")
    return ok, "  ".join(parts)


def _prepare(fc, alt, sitl=None):
    print("waiting for a GPS position", flush=True)
    if not _wait(lambda: fc.gps_fix_ok() and fc.position_ok(), 90):
        text = _texts(fc, 4)
        sys.exit("no GPS position after 90 s" + (f" ({text})" if text else ""))

    if not fc.request_mode("GUIDED", allow_disarmed=True):
        sys.exit("GUIDED request was not sent")
    if not _wait(lambda: fc.mode_name == "GUIDED", 15):
        sys.exit(f"mode stayed {fc.mode_name}")

    # GUIDED arms from the GCS. The switch has to agree, or the FC disarms again.
    if sitl is not None:
        sitl.rc.set_stick("throttle", 0)
        sitl.rc.set(5, 1900)

    if not fc.request_arm(mavlink=True):
        sys.exit("arm request was not sent")
    if not _wait(lambda: fc.armed, 20):
        text = _texts(fc)
        sys.exit("did not arm" + (f" ({text})" if text else ""))
    print("armed, taking off", flush=True)

    if not fc.guided_takeoff(alt):
        sys.exit("takeoff command was not sent")

    def _climbed():
        # Above the target is not enough: the first case was starting while
        # the aircraft was still climbing through 8 m, and that climb was
        # then scored as altitude drift.
        height = fc.telemetry().get("rel_alt")
        flown = fc.ned_velocity()
        return (height is not None and abs(height - alt) < 0.4
                and flown is not None and abs(flown[2]) < 0.25)

    if not _wait(_climbed, 40):
        got = fc.telemetry().get("rel_alt")
        text = _texts(fc)
        sys.exit(f"climb did not settle at {alt:.0f} m (alt {got})"
                 + (f" ({text})" if text else ""))


def _land(fc, yaw):
    print("landing", flush=True)
    fc.guided_velocity(0, 0, 0, yaw_deg=yaw)
    time.sleep(1.0)
    fc.request_mode("LAND")
    _wait(lambda: not fc.armed, 60)
    print("disarmed" if not fc.armed else "still armed after 60 s", flush=True)


def _start_json():
    from sitl_launch import FC_PARAMS, Sitl
    from sitl_physics import PhysicsConfig
    print(f"parameters {FC_PARAMS}", flush=True)
    sitl = Sitl(0, PhysicsConfig(stand_pitch_deg=0),
                workdir=Path("/tmp/interceptor-sitl-json"))
    for name in ("WPNAV_SPEED", "WPNAV_ACCEL", "WPNAV_SPEED_DN", "ANGLE_MAX", "FRAME_TYPE"):
        print(f"  {name} {sitl.params.get(name)}", flush=True)
    if sitl.params.get("WPNAV_SPEED") != 3500:
        sys.exit("WPNAV_SPEED is not the December board's 3500. Refusing to fly the wrong file.")
    return sitl


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="tcp:127.0.0.1:5760",
                    help="SITL MAVLink URL (default tcp:127.0.0.1:5760)")
    ap.add_argument("--vn", type=float, default=4.0, help="north velocity, m/s")
    ap.add_argument("--ve", type=float, default=0.0, help="east velocity, m/s")
    ap.add_argument("--vd", type=float, default=0.0, help="down velocity, m/s")
    ap.add_argument("--seconds", type=float, default=8.0, help="how long to send it")
    ap.add_argument("--alt", type=float, default=10.0, help="takeoff altitude, m")
    ap.add_argument("--suite", action="store_true",
                    help="north, east, diagonal, then down. Descent is last so the "
                         "horizontal cases stay at the takeoff altitude.")
    ap.add_argument("--json", action="store_true",
                    help="start the interceptor JSON physics with the December "
                         "parameters, then fly. No Gazebo.")
    args = ap.parse_args()

    sitl = None
    try:
        if args.json:
            sitl = _start_json()
            print("starting ArduCopter JSON physics", flush=True)
            sitl.start()
            sitl.wait_ready()
            print(f"ready {sitl.mavlink_url}  mode {sitl.mode}", flush=True)
            url = sitl.mavlink_url
        else:
            url = args.url.strip()
            if not url.startswith(("tcp:", "udp:", "udpin:")) or not _loopback(url):
                sys.exit(f"refusing {url}: this check only talks to SITL on loopback")

        fc = ArduPilotAcro(url, verbose=False)
        print(f"connecting {url}", flush=True)
        try:
            fc.connect()
        except Exception as exc:
            sys.exit(f"no link: {exc}")
        print(f"linked  mode {fc.mode_name}  armed {fc.armed}", flush=True)
        _prepare(fc, args.alt, sitl)

        yaw = fc.telemetry().get("heading")
        cases = SUITE if args.suite else (("single", args.vn, args.ve, args.vd),)
        results = []
        for name, vn, ve, vd in cases:
            print(f"case {name}", flush=True)
            samples, alt0 = _fly(fc, vn, ve, vd, args.seconds, yaw)
            if args.suite:
                ok, detail = _judge(vn, ve, vd, samples, alt0, args.seconds)
                results.append((name, ok, detail))
                print(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)
            elif samples:
                last = [s for s in samples if s[0] >= args.seconds - 3.0]
                use = last or samples
                mean = tuple(sum(s[i] for s in use) / len(use) for i in (1, 2, 3))
                print(f"mean of last 3 s  N {mean[0]:.2f}  E {mean[1]:.2f}  D {mean[2]:.2f}"
                      f"   commanded  N {vn:.2f}  E {ve:.2f}  D {vd:.2f}", flush=True)
            else:
                print("no velocity telemetry during the run", flush=True)

        _land(fc, yaw)
        if args.suite:
            failed = [name for name, ok, _ in results if not ok]
            print("suite " + ("PASS" if not failed else "FAIL " + " ".join(failed)), flush=True)
            return 0 if results and not failed else 1
        return 0
    finally:
        if sitl is not None:
            sitl.stop()


if __name__ == "__main__":
    sys.exit(main())
