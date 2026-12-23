#!/usr/bin/env python3
"""Desk simulation of LOOK and ENGAGE.

Drives the real WifiTarget against a point-mass quad. The plant tracks GUIDED
velocity and position with the WPNAV speed and acceleration that are on the
fake FC at that moment. A light crosswind (about 2 m/s, with a gust) pulls on
the craft, and the camera vibrates by a few tenths of a degree. The camera is
the 15° mount and the lens in wifi_target.py. A box is supplied while the target
is inside that frame and inside 100 m.

Each case is flown twice: Auto-engage off, then Auto-engage on.
A hit is a 3D miss of 1 m or less. This is not a flight.
"""
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from wifi_target import (  # noqa: E402
    CAM_TILT_DEG, EARTH_R, H_FOV_DEG, TARGET_WIDTH_M, V_FOV_DEG, WifiTarget,
)

LAT0, LON0 = 37.90, 23.70
FW, FH = 640, 480
DT = 0.05
HIT_M = 1.0
SEE_M = 100.0
G = 9.80665
YAW_RATE = math.radians(180.0)
ATT_TAU = 0.12
P_POS = 1.0
# PSC_VELXY_P, and PSC_VELXY_FF is 0. A 1 m/s speed error asks for 2 m/s².
# The accel still cannot pass the WPNAV accel loaded on the craft.
P_VEL = 2.0

HALF_H = math.radians(H_FOV_DEG) / 2.0
HALF_V = math.radians(V_FOV_DEG) / 2.0
TILT = math.radians(CAM_TILT_DEG)


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def ll(n, e):
    lat = LAT0 + math.degrees(n / EARTH_R)
    lon = LON0 + math.degrees(e / (EARTH_R * math.cos(math.radians(LAT0))))
    return lat, lon


def ne(lat, lon):
    n = math.radians(lat - LAT0) * EARTH_R
    e = math.radians(lon - LON0) * EARTH_R * math.cos(math.radians(LAT0))
    return n, e


def apply_sight(sight, elapsed, case):
    """Optional harder camera: blank intervals, box-size error, pixel jitter.

    The nominal cases pass none of these, so they stay on the plain projection.
    """
    if sight is None:
        return None
    for lo, hi in case.get("blind", ()):
        if lo <= elapsed <= hi:
            return None
    scale = case.get("bw_scale", 1.0)
    jitter = case.get("bw_jitter", 0.0)
    pix = case.get("pix", 0.0)
    if scale == 1.0 and jitter == 0.0 and pix == 0.0:
        return sight
    sight = dict(sight)
    if scale != 1.0 or jitter:
        wobble = 1.0 + jitter * math.sin(elapsed * 37.0)
        sight["bw"] = max(1.5, sight["bw"] * scale * wobble)
        sight["bh"] = sight["bw"]
    if pix:
        sight["ex"] += pix * math.sin(elapsed * 23.0)
        sight["ey"] += pix * math.cos(elapsed * 19.0)
    return sight


def dist3(a, b):
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def lerp(a, b, s):
    return tuple(a[i] + (b[i] - a[i]) * s for i in range(3))


def body_from_ned(n, e, d, roll, pitch, yaw):
    """ArduPilot from_euler: earth = M * body, so body = M^T * earth."""
    cp, sp = math.cos(pitch), math.sin(pitch)
    sr, cr = math.sin(roll), math.cos(roll)
    sy, cy = math.sin(yaw), math.cos(yaw)
    ax = cp * cy
    ay = (sr * sp * cy) - (cr * sy)
    az = (cr * sp * cy) + (sr * sy)
    bx = cp * sy
    by = (sr * sp * sy) + (cr * cy)
    bz = (cr * sp * sy) - (sr * cy)
    cx = -sp
    cy_ = sr * cp
    cz = cr * cp
    return (ax * n + bx * e + cx * d,
            ay * n + by * e + cy_ * d,
            az * n + bz * e + cz * d)


def _camera_vibration(t):
    """A few tenths of a degree, two airframe frequencies. Both are zero at t = 0."""
    az = math.radians(0.40) * math.sin(2.0 * math.pi * 9.0 * t)
    el = math.radians(0.30) * math.sin(2.0 * math.pi * 13.0 * t)
    return az, el


def _default_wind(t):
    """East wind of about 2 m/s, with a slow gust. North component is zero."""
    return (0.0, 2.0 + 0.5 * math.sin(t * 1.3))


def project(craft, tgt, t=0.0, shake=True):
    """Pixels of a 0.30 m target. None when it is outside the 15° camera.

    shake adds the desk sim's camera vibration. A perfect-detection run
    passes shake=False so the box is the geometry alone.
    """
    rn = tgt[0] - craft.n
    re = tgt[1] - craft.e
    rd = -(tgt[2] - craft.alt)  # down
    slant = math.sqrt(rn * rn + re * re + rd * rd)
    if slant < 0.05 or slant > SEE_M:
        return None
    xb, yb, zb = body_from_ned(rn, re, rd, craft.roll, craft.pitch, craft.yaw)
    ct, st = math.cos(TILT), math.sin(TILT)
    x_cam = xb * ct - zb * st
    y_cam = yb
    z_cam = xb * st + zb * ct
    if x_cam <= 0.3:
        return None
    az = math.atan2(y_cam, x_cam)
    el = math.atan2(-z_cam, x_cam)
    if shake:
        vib_az, vib_el = _camera_vibration(t)
        az += vib_az
        el += vib_el
    if abs(az) >= HALF_H or abs(el) >= HALF_V:
        return None
    nx = math.tan(az) / math.tan(HALF_H)
    ny = -math.tan(el) / math.tan(HALF_V)
    f_px = (FW / 2.0) / math.tan(HALF_H)
    bw = f_px * TARGET_WIDTH_M / slant
    return dict(ex=nx * FW / 2.0, ey=ny * FH / 2.0, bw=bw, bh=bw,
                az=az, el=el, slant=slant)


class Craft:
    def __init__(self):
        self.n = self.e = 0.0
        self.alt = 40.0
        self.vn = self.ve = self.vd = 0.0
        self.prev_vn = self.prev_ve = 0.0
        self.yaw = self.pitch = self.roll = 0.0
        self.t = 0.0
        self.wind = _default_wind
        self.command = ("pos", 0.0, 0.0, 40.0, 0.0)
        self.params = {
            "WPNAV_SPEED": 2000.0,
            "WPNAV_ACCEL": 500.0,
            "WPNAV_SPEED_UP": 250.0,
            "WPNAV_SPEED_DN": 250.0,
            "WPNAV_ACCEL_Z": 200.0,
        }

    def step(self, dt):
        speed_xy = self.params["WPNAV_SPEED"] / 100.0
        speed_up = self.params["WPNAV_SPEED_UP"] / 100.0
        speed_dn = self.params["WPNAV_SPEED_DN"] / 100.0
        a_xy = self.params["WPNAV_ACCEL"] / 100.0
        a_z = self.params["WPNAV_ACCEL_Z"] / 100.0
        kind = self.command[0]
        if kind == "vel":
            vn_d, ve_d, vd_d, yaw_deg = self.command[1:]
        else:
            n_d, e_d, alt_d, yaw_deg = self.command[1:]
            vn_d = P_POS * (n_d - self.n)
            ve_d = P_POS * (e_d - self.e)
            sp = math.hypot(vn_d, ve_d)
            if sp > speed_xy:
                vn_d *= speed_xy / sp
                ve_d *= speed_xy / sp
            vd_d = clamp(P_POS * (self.alt - alt_d), -speed_up, speed_dn)
        dvn = vn_d - self.vn
        dve = ve_d - self.ve
        an = P_VEL * dvn
        ae = P_VEL * dve
        if getattr(self, "vector_accel", False):
            # One tilt budget, the way ANGLE_MAX works: north and east share
            # a_xy. The default plant still limits each axis on its own.
            mag = math.hypot(an, ae)
            if mag > a_xy > 0.0:
                an *= a_xy / mag
                ae *= a_xy / mag
        else:
            an = clamp(an, -a_xy, a_xy)
            ae = clamp(ae, -a_xy, a_xy)
        self.vn += an * dt
        self.ve += ae * dt
        self.vd += clamp(vd_d - self.vd, -a_z * dt, a_z * dt)
        # Drag toward the wind. The default is a light east wind. A 1 m/s²
        # position hold can still reject that. The lean is real.
        wind_n, wind_e = self.wind(self.t)
        drag = 0.22
        self.vn += drag * (wind_n - self.vn) * dt
        self.ve += drag * (wind_e - self.ve) * dt
        self.t += dt
        sp = math.hypot(self.vn, self.ve)
        if sp > speed_xy:
            self.vn *= speed_xy / sp
            self.ve *= speed_xy / sp
        self.vd = clamp(self.vd, -speed_up, speed_dn)
        an = (self.vn - self.prev_vn) / dt
        ae = (self.ve - self.prev_ve) / dt
        af = an * math.cos(self.yaw) + ae * math.sin(self.yaw)
        ar = -an * math.sin(self.yaw) + ae * math.cos(self.yaw)
        k = dt / (ATT_TAU + dt)
        self.pitch += k * (math.atan2(-af, G) - self.pitch)
        self.roll += k * (math.atan2(ar, G) - self.roll)
        self.prev_vn, self.prev_ve = self.vn, self.ve
        self.n += self.vn * dt
        self.e += self.ve * dt
        self.alt -= self.vd * dt
        err = wrap_pi(math.radians(yaw_deg) - self.yaw)
        self.yaw = wrap_pi(self.yaw + clamp(err, -YAW_RATE * dt, YAW_RATE * dt))


class SimFC:
    def __init__(self, craft):
        self.craft = craft
        self.linked = True
        self.armed = False
        self.mode_name = "ALT_HOLD"
        self.params = craft.params

    def gps_fix_ok(self):
        return True

    def position_ok(self):
        return True

    def request_arm(self, mavlink=True):
        self.armed = True
        return True

    def request_mode(self, name, allow_disarmed=False):
        self.mode_name = name
        return True

    def set_param(self, key, value):
        self.params[key] = float(value)
        return True

    def guided_takeoff(self, alt):
        if self.craft.alt < alt:
            self.craft.alt = alt

    def telemetry(self):
        return dict(rel_alt=self.craft.alt,
                    heading=math.degrees(self.craft.yaw) % 360.0,
                    vn=self.craft.vn, ve=self.craft.ve, vd=self.craft.vd)

    def position(self):
        return ll(self.craft.n, self.craft.e)

    def attitude(self):
        return dict(roll=self.craft.roll, pitch=self.craft.pitch, yaw=self.craft.yaw)

    def guided_goto(self, lat, lon, alt, yaw_deg=None):
        n, e = ne(lat, lon)
        yaw = math.degrees(self.craft.yaw) if yaw_deg is None else yaw_deg
        self.craft.command = ("pos", n, e, float(alt), float(yaw))

    def guided_velocity(self, vn, ve, vd, yaw_deg=None):
        yaw = math.degrees(self.craft.yaw) if yaw_deg is None else yaw_deg
        self.craft.command = ("vel", float(vn), float(ve), float(vd), float(yaw))


def _arm(wt, fc, mission, search):
    t = 1000.0
    lat, lon = ll(search[0], search[1])
    wt.set_target(lat, lon, search[2])
    wt._target_t = t
    wt.keep_fc(t, fc)
    wt.request_go()
    for _ in range(40):
        t += DT
        wt.set_target(lat, lon, search[2])
        wt._target_t = t
        wt.keep_fc(t, fc)
        wt.cycle(t, mission)
        if wt.state == "FOLLOWING":
            return t
    raise RuntimeError("did not reach FOLLOWING (%s)" % wt.state)


def run_case(auto, case, seconds=28.0):
    craft = Craft()
    if case.get("wind") is not None:
        craft.wind = case["wind"]
    fc = SimFC(craft)
    mission = type("M", (), {"fence": None, "_fence_state": (None, None)})()
    wt = WifiTarget()
    search = case.get("search", (0.0, 0.0, 40.0))
    t = _arm(wt, fc, mission, search)
    wt.set_auto_engage("1" if auto else "0")
    wt.set_lock_s(case.get("lock_s", 2.0))
    wt.set_hit_mps(case.get("hit", 35.0))
    see_after = case.get("see_after", 0.0)
    t0 = t
    acquire_t = None
    acquire_pos = None
    acquire_range = None
    min_range = 1e9
    peak = 0.0
    hit = False
    prev_here = (craft.n, craft.e, craft.alt)
    prev_tgt = case["target"](0.0)
    end_tgt = prev_tgt
    own_path = [prev_here + (craft.yaw, craft.pitch)]
    tgt_path = [prev_tgt + (0.0,)]
    closest_own, closest_tgt = prev_here, prev_tgt
    for _ in range(int(seconds / DT)):
        t += DT
        elapsed = t - t0
        craft.step(DT)
        tgt = case["target"](elapsed)
        end_tgt = tgt
        here = (craft.n, craft.e, craft.alt)
        for k in range(5):
            s = k / 4.0
            p_own = lerp(prev_here, here, s)
            p_tgt = lerp(prev_tgt, tgt, s)
            d = dist3(p_own, p_tgt)
            if d < min_range:
                min_range = d
                closest_own, closest_tgt = p_own, p_tgt
        own_path.append(here + (craft.yaw, craft.pitch))
        tgt_yaw = math.atan2(tgt[1] - prev_tgt[1], tgt[0] - prev_tgt[0])
        if math.hypot(tgt[0] - prev_tgt[0], tgt[1] - prev_tgt[1]) < 1e-4:
            tgt_yaw = tgt_path[-1][3]
        tgt_path.append(tgt + (tgt_yaw,))
        prev_here, prev_tgt = here, tgt
        peak = max(peak, math.hypot(craft.vn, craft.ve))
        if min_range <= HIT_M:
            hit = True
        lat, lon = ll(search[0], search[1])
        wt.set_target(lat, lon, search[2])
        wt._target_t = t
        sight = project(craft, tgt, elapsed) if elapsed + 1e-9 >= see_after else None
        sight = apply_sight(sight, elapsed, case)
        wt.keep_fc(t, fc)
        if sight is not None:
            if acquire_t is None:
                acquire_t = elapsed
                acquire_pos = here
                acquire_range = sight["slant"]
            wt.set_sight(sight["ex"], sight["ey"], FW, FH, sight["bw"], sight["bh"], t=t)
        wt.cycle(t, mission)
        if hit:
            break
        if not auto and acquire_t is not None and elapsed > acquire_t + 8.0:
            break
        if (auto and acquire_t is not None and wt.state == "FOLLOWING"
                and elapsed > acquire_t + 3.0):
            break
    drift = None
    if acquire_pos is not None:
        drift = math.hypot(craft.n - acquire_pos[0], craft.e - acquire_pos[1])
    if not hit and acquire_t is None:
        note = "no box, stayed on the search"
    elif hit and not auto and peak < 1.5 and (drift or 0.0) < 1.0:
        note = "target flew into the hover"
    elif hit:
        note = "hit"
    elif not auto and wt.state == "LOOK" and (drift or 0.0) > 5.0:
        note = "looking, still slowing down"
    elif not auto and wt.state == "LOOK":
        note = "held the look"
    elif not auto and wt.state == "FOLLOWING":
        note = "box left the frame, back on the search"
    elif wt.state == "ENGAGE":
        note = "engaging, did not reach 1 m"
    elif wt.state == "FOLLOWING":
        note = "lost the box, back on the search"
    elif wt.state == "LOOK":
        note = "still looking"
    else:
        note = wt.state
    return dict(
        name=case["name"], auto=auto, hit=hit, state=wt.state, note=note,
        min_m=min_range, acquire_m=acquire_range, drift_m=drift, peak_mps=peak,
        end_m=dist3((craft.n, craft.e, craft.alt), end_tgt),
        acquired=acquire_t is not None, error=wt.error,
        own=own_path, tgt=tgt_path, closest_own=closest_own, closest_tgt=closest_tgt,
        ceiling=wt._hit_mps,
    )


def _static(name, n, e, alt, **kw):
    return dict(name=name, target=lambda t, n=n, e=e, alt=alt: (n, e, alt), **kw)


def _move(name, n, e, alt, vn, ve, climb, **kw):
    def target(t, n=n, e=e, alt=alt, vn=vn, ve=ve, climb=climb):
        return (n + vn * t, e + ve * t, alt + climb * t)
    return dict(name=name, target=target, **kw)


# Same list for both switches. Positions are metres, north / east / altitude.
CASES = [
    _static("static, 40 m ahead, same height", 40, 0, 40),
    _static("static, 40 m ahead, 12 m above", 40, 0, 52),
    _static("static, 50 m ahead, 25 m above", 50, 0, 65),
    _static("static, 40 m ahead, 4 m below", 40, 0, 36),
    _static("static, 30 m ahead, 12 m right", 30, 12, 40),
    _static("static, 45 m ahead, 8 m left, 8 m up", 45, -8, 48),
    _move("crosses right at 8 m/s", 40, -16, 40, 0, 8, 0),
    _move("crosses right at 12 m/s, starts high-left", 50, -20, 48, 0, 12, 0),
    _move("flies away at 6 m/s", 25, 0, 40, 6, 0, 0),
    _move("flies toward us at 8 m/s", 55, 0, 40, -8, 0, 0),
    _move("climbs at 3 m/s", 40, 0, 40, 0, 0, 3),
    _move("descends at 2 m/s from 15 m above", 40, 0, 55, 0, 0, -2),
    _move("quarters away, 6 m/s north and east", 40, 0, 42, 6, 6, 0),
    _move("crosses at 15 m/s", 35, -8, 40, 0, 15, 0),
    dict(name="weaves ±12 m",
         target=lambda t: (40.0, 12.0 * math.sin(0.35 * t), 42.0)),
    dict(name="searching north, box appears ahead-right",
         search=(200.0, 0.0, 40.0), see_after=3.0,
         target=lambda t: (80.0, 8.0, 40.0)),
]

BLIND = [
    _static("50 m above, outside the frame", 40, 0, 90),
    _static("behind the drone", -30, 0, 40),
]


def _fmt(v, spec):
    return "-" if v is None or v > 1e8 else format(v, spec)


def report(rows):
    lines = []
    hits = sum(1 for r in rows if r["note"] == "hit")
    into = sum(1 for r in rows if r["note"] == "target flew into the hover")
    extra = ""
    if into:
        extra = ", %d target flew into the hover" % into
    lines.append("%d hits out of %d%s" % (hits, len(rows), extra))
    for r in rows:
        lines.append(
            "  %-44s %-40s  closest %6s m  end %6s m  drift %5s m  peak %4s m/s"
            % (r["name"], r["note"],
               _fmt(r["min_m"], ".1f"), _fmt(r["end_m"], ".1f"),
               _fmt(r["drift_m"], ".1f"), _fmt(r["peak_mps"], ".0f")))
    return hits, "\n".join(lines)


def fly_all():
    off = [run_case(False, c) for c in CASES]
    on = [run_case(True, c) for c in CASES]
    off_blind = [run_case(False, c, seconds=8.0) for c in BLIND]
    on_blind = [run_case(True, c, seconds=8.0) for c in BLIND]
    return off, on, off_blind, on_blind


class SeekerEngageSim(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.off, cls.on, cls.off_blind, cls.on_blind = fly_all()

    def test_level_target_sits_15_deg_below_the_boresight(self):
        craft = Craft()
        sight = project(craft, (40.0, 0.0, 40.0))
        self.assertIsNotNone(sight)
        self.assertAlmostEqual(math.degrees(sight["az"]), 0.0, delta=0.05)
        self.assertAlmostEqual(math.degrees(sight["el"]), -CAM_TILT_DEG, delta=0.05)

    def test_a_target_on_the_boresight_is_centred(self):
        craft = Craft()
        alt = 40.0 + 40.0 * math.tan(TILT)
        sight = project(craft, (40.0, 0.0, alt))
        self.assertAlmostEqual(math.degrees(sight["el"]), 0.0, delta=0.2)
        self.assertAlmostEqual(sight["ey"], 0.0, delta=2.0)

    def test_auto_off_does_not_chase(self):
        for r in self.off:
            self.assertTrue(r["acquired"], r["name"])
            self.assertIn(r["state"], ("LOOK", "FOLLOWING"), r)
            if r["hit"]:
                self.assertLess(r["peak_mps"], 1.5, r)
                self.assertLess(r["drift_m"], 1.0, r)

    def test_auto_on_hits_a_static_target_ahead(self):
        row = next(r for r in self.on if r["name"].startswith("static, 40 m ahead, same"))
        self.assertTrue(row["hit"], row)

    def test_auto_on_hits_every_in_frame_case(self):
        misses = [r["name"] for r in self.on if r["note"] != "hit"]
        self.assertEqual(misses, [])

    def test_a_target_outside_the_frame_is_not_chased(self):
        for r in self.off_blind + self.on_blind:
            self.assertFalse(r["hit"], r)
            self.assertFalse(r["acquired"], r)
            self.assertEqual(r["state"], "FOLLOWING")

    def test_report(self):
        print("\nAuto-engage OFF")
        _, text = report(self.off)
        print(text)
        print("\nAuto-engage ON")
        _, text = report(self.on)
        print(text)
        print("\nOutside the camera, Auto-engage OFF")
        _, text = report(self.off_blind)
        print(text)
        print("\nOutside the camera, Auto-engage ON")
        _, text = report(self.on_blind)
        print(text)


def _slug(name):
    out = []
    for ch in name.lower():
        if ch.isalnum():
            out.append(ch)
        elif not out or out[-1] != "-":
            out.append("-")
    return "".join(out).strip("-")


BLUE = "#1f4e79"
RED = "#a93226"
BLUE_PATH = "#7fa3c4"
RED_PATH = "#e6b0aa"
NOSE = "#f4d03f"


def _series(row):
    """Map series. Own points are (north, east, alt, yaw, pitch)."""
    own, tgt = row["own"], row["tgt"]
    return dict(
        oe=[p[1] for p in own], on=[p[0] for p in own], oa=[p[2] for p in own],
        oyaw=[p[3] for p in own],
        opitch=[p[4] if len(p) > 4 else 0.0 for p in own],
        te=[p[1] for p in tgt], tn=[p[0] for p in tgt], ta=[p[2] for p in tgt],
        tyaw=[p[3] if len(p) > 3 else 0.0 for p in tgt],
    )


def _map_angle(yaw):
    """Plot angle from +east, counterclockwise. Yaw 0 points north."""
    return math.pi / 2.0 - yaw


def _side_pose(yaw, pitch):
    """Nose in the north-altitude view. Head-on when it points across the view."""
    fn = math.cos(pitch) * math.cos(yaw)
    fu = math.sin(pitch)
    fe = math.cos(pitch) * math.sin(yaw)
    if math.hypot(fn, fu) < 0.35 and abs(fe) > 0.55:
        return 0.0, True
    return math.atan2(fu, fn), False


def _tangent_angle(xs, ys, i):
    j = min(len(xs) - 1, i + 4)
    k = max(0, i - 4)
    dx, dy = xs[j] - xs[k], ys[j] - ys[k]
    if math.hypot(dx, dy) < 1e-3:
        return 0.0, False
    return math.atan2(dy, dx), True


def _moved(xs, ys):
    return math.hypot(xs[-1] - xs[0], ys[-1] - ys[0]) > 1.0


def _mark_closest(ax, row, xs, ys):
    """xs/ys pick which two axes the closest segment is drawn on."""
    co, ct = row["closest_own"], row["closest_tgt"]
    chased = row["note"] == "hit"
    color = "#1e8e3e" if chased else "#d35400"
    ax.plot([xs(co), xs(ct)], [ys(co), ys(ct)], color=color, lw=1.6, zorder=11)
    ax.scatter([xs(co), xs(ct)], [ys(co), ys(ct)], c=color, s=22, zorder=12)


def _freeze(ax):
    ax.set_xlim(ax.get_xlim())
    ax.set_ylim(ax.get_ylim())
    ax.set_autoscale_on(False)


def _gap_indices(ax, xs, ys, gap_px):
    if not xs:
        return []
    pts = ax.transData.transform(list(zip(xs, ys)))
    chosen = [0]
    last = pts[0]
    for i in range(1, len(pts)):
        if math.hypot(pts[i][0] - last[0], pts[i][1] - last[1]) >= gap_px:
            chosen.append(i)
            last = pts[i]
    last_i = len(xs) - 1
    if chosen[-1] != last_i:
        if (len(chosen) > 1 and math.hypot(pts[last_i][0] - pts[chosen[-1]][0],
                                            pts[last_i][1] - pts[chosen[-1]][1]) < gap_px * 0.55):
            chosen[-1] = last_i
        else:
            chosen.append(last_i)
    return chosen


def _glyph_transform(ax, x, y, angle, size_pt):
    import matplotlib.transforms as mtransforms
    fig = ax.figure
    return (mtransforms.Affine2D().rotate(angle).scale(size_pt / 72.0)
            + fig.dpi_scale_trans
            + mtransforms.ScaledTranslation(x, y, ax.transData))


def _add_drone(ax, x, y, angle, color, size_pt, nose=True, head_on=False,
               alpha=1.0, profile=False):
    """Drone glyph in screen points, so a wide altitude axis does not stretch it.

    The map uses an X quad. The side view uses a profile, nose along the pitch.
    """
    import matplotlib.pyplot as plt

    if head_on:
        ax.scatter([x], [y], s=(size_pt * 0.95) ** 2, c=color, alpha=alpha,
                   edgecolors="white", linewidths=0.5, zorder=8)
        return
    tr = _glyph_transform(ax, x, y, angle, size_pt)
    if profile:
        ax.add_patch(plt.Polygon(
            [(0.92, 0.02), (0.42, 0.18), (-0.62, 0.12), (-0.82, 0.0),
             (-0.62, -0.12), (0.42, -0.14)],
            closed=True, facecolor=color, edgecolor="white", lw=0.3,
            alpha=alpha, transform=tr, zorder=7, clip_on=True))
        ax.plot([0.05, 0.05], [0.16, 0.46], color=color, lw=1.1, alpha=alpha,
                transform=tr, zorder=6, clip_on=True)
        ax.plot([-0.42, 0.52], [0.46, 0.46], color=color, lw=1.6, alpha=alpha,
                solid_capstyle="round", transform=tr, zorder=6, clip_on=True)
        if nose:
            ax.add_patch(plt.Polygon(
                [(1.15, 0.02), (0.55, 0.16), (0.55, -0.12)], closed=True,
                facecolor=NOSE, edgecolor=color, lw=0.35, alpha=alpha,
                transform=tr, zorder=9, clip_on=True))
        return
    arm = 0.72
    motors = ((arm, arm), (arm, -arm), (-arm, arm), (-arm, -arm))
    gx, gy = [], []
    for mx, my in motors:
        gx.extend((0.0, mx, float("nan")))
        gy.extend((0.0, my, float("nan")))
    ax.plot(gx, gy, color=color, lw=1.25, alpha=alpha, solid_capstyle="round",
            transform=tr, zorder=6, clip_on=True)
    ax.scatter([m[0] for m in motors], [m[1] for m in motors],
               s=max(7.0, size_pt * 0.28), c=color, alpha=alpha,
               transform=tr, zorder=7, clip_on=True)
    ax.scatter([0.0], [0.0], s=max(9.0, size_pt * 0.42), c=color, alpha=alpha,
               transform=tr, zorder=8, clip_on=True)
    if nose:
        ax.add_patch(plt.Polygon(
            [(1.05, 0.0), (0.28, 0.34), (0.28, -0.34)], closed=True,
            facecolor=NOSE, edgecolor=color, lw=0.4, alpha=alpha,
            transform=tr, zorder=9, clip_on=True))


def _paint_drones(ax, xs, ys, angles, color, size_pt, gap_px, noses, head_ons,
                  profile=False):
    if not xs:
        return
    for i in _gap_indices(ax, xs, ys, gap_px):
        last = i == len(xs) - 1
        _add_drone(ax, xs[i], ys[i], angles[i], color,
                   size_pt + (3 if last else 0),
                   nose=noses[i], head_on=head_ons[i],
                   alpha=1.0 if last else 0.88, profile=profile)


def _style_map(ax, row, s):
    ax.plot(s["te"], s["tn"], color=RED_PATH, lw=1.7, zorder=2)
    ax.plot(s["oe"], s["on"], color=BLUE_PATH, lw=1.7, zorder=2)
    _mark_closest(ax, row, lambda p: p[1], lambda p: p[0])
    ax.scatter([s["oe"][0]], [s["on"][0]], s=28, facecolors="none",
               edgecolors=BLUE, linewidths=1.0, zorder=3)
    ax.scatter([s["te"][0]], [s["tn"][0]], s=28, facecolors="none",
               edgecolors=RED, linewidths=1.0, zorder=3)
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.35)


def _style_side(ax, row, s):
    ax.plot(s["tn"], s["ta"], color=RED_PATH, lw=1.7, zorder=2)
    ax.plot(s["on"], s["oa"], color=BLUE_PATH, lw=1.7, zorder=2)
    _mark_closest(ax, row, lambda p: p[0], lambda p: p[2])
    alts = s["oa"] + s["ta"]
    mid = 0.5 * (min(alts) + max(alts))
    span = max(20.0, max(alts) - min(alts))
    ax.set_ylim(mid - span / 2.0, mid + span / 2.0)
    ax.grid(True, alpha=0.35)


def _paint_track(ax, s, size_pt, gap_px, side):
    if side:
        poses = [_side_pose(y, p) for y, p in zip(s["oyaw"], s["opitch"])]
        _paint_drones(
            ax, s["on"], s["oa"], [a for a, _h in poses],
            BLUE, size_pt, gap_px,
            [not h for _a, h in poses], [h for _a, h in poses], profile=True)
        tgt_angles, tgt_nose, tgt_head = [], [], []
        for i in range(len(s["tn"])):
            ang, nose = _tangent_angle(s["tn"], s["ta"], i)
            tgt_angles.append(ang)
            tgt_nose.append(nose)
            tgt_head.append(False)
        _paint_drones(ax, s["tn"], s["ta"], tgt_angles, RED, size_pt, gap_px,
                      tgt_nose, tgt_head, profile=True)
        return
    _paint_drones(
        ax, s["oe"], s["on"], [_map_angle(y) for y in s["oyaw"]],
        BLUE, size_pt, gap_px, [True] * len(s["oe"]), [False] * len(s["oe"]))
    tgt_nose = _moved(s["te"], s["tn"])
    _paint_drones(
        ax, s["te"], s["tn"], [_map_angle(y) for y in s["tyaw"]],
        RED, size_pt, gap_px, [tgt_nose] * len(s["te"]), [False] * len(s["te"]))


def draw_row(row, path):
    """Map and side view. Drones are enlarged so the nose is visible."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    s = _series(row)
    fig, (top, side) = plt.subplots(1, 2, figsize=(11.2, 5.2))
    _style_map(top, row, s)
    _style_side(side, row, s)
    top.set_xlabel("east (m)")
    top.set_ylabel("north (m)")
    side.set_xlabel("north (m)")
    side.set_ylabel("altitude (m)")
    handles = [
        Line2D([0], [0], color=BLUE, lw=2.2, label="interceptor"),
        Line2D([0], [0], color=RED, lw=2.2, label="target"),
    ]
    top.legend(handles=handles, loc="best", fontsize=8)
    end_pitch = math.degrees(s["opitch"][-1])
    fig.suptitle(
        "%s\n%s · closest %.1f m · peak %.0f m/s · ceiling %.0f · end pitch %+.0f°\n"
        "Drones are drawn large so the nose shows. North is up. "
        "Side view: the nose angle is the pitch. East wind about 2 m/s, camera shake a few tenths of a degree."
        % (row["name"], row["note"], row["min_m"], row["peak_mps"], row["ceiling"], end_pitch),
        fontsize=10)
    fig.tight_layout()
    fig.canvas.draw()
    _freeze(top)
    _freeze(side)
    _paint_track(top, s, size_pt=15, gap_px=46, side=False)
    _paint_track(side, s, size_pt=16, gap_px=52, side=True)
    fig.savefig(path, dpi=130, bbox_inches="tight")
    plt.close(fig)


def draw_sheet(rows, path, title):
    """Sixteen map views with a drone at the start and along the track."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(4, 4, figsize=(16.5, 15.2))
    styled = []
    for ax, row in zip(axes.ravel(), rows):
        s = _series(row)
        styled.append((ax, row, s))
        ax.plot(s["te"], s["tn"], color=RED_PATH, lw=1.3, zorder=2)
        ax.plot(s["oe"], s["on"], color=BLUE_PATH, lw=1.3, zorder=2)
        _mark_closest(ax, row, lambda p: p[1], lambda p: p[0])
        ax.set_aspect("equal", adjustable="datalim")
        ax.grid(True, alpha=0.28)
        ax.tick_params(labelsize=7)
        ax.set_title("%s\n%s · %.1f m · peak %.0f" % (
            row["name"], row["note"], row["min_m"], row["peak_mps"]), fontsize=7.5)
        _freeze(ax)
    fig.suptitle(
        title + "\nNorth is up. Blue interceptor, red target, yellow triangle is the nose. "
        "Drones are drawn large. Green mark is a chase within 1 m.\n"
        "East wind about 2 m/s. Camera shake is a few tenths of a degree.",
        fontsize=11, y=0.995)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.canvas.draw()
    for ax, row, s in styled:
        _paint_drones(
            ax, s["oe"], s["on"], [_map_angle(y) for y in s["oyaw"]],
            BLUE, 10, 34, [True] * len(s["oe"]), [False] * len(s["oe"]))
        tgt_nose = _moved(s["te"], s["tn"])
        _paint_drones(
            ax, s["te"], s["tn"], [_map_angle(y) for y in s["tyaw"]],
            RED, 10, 34, [tgt_nose] * len(s["te"]), [False] * len(s["te"]))
    fig.savefig(path, dpi=120, bbox_inches="tight")
    plt.close(fig)


def draw_all(directory):
    os.makedirs(directory, exist_ok=True)
    on = [run_case(True, c) for c in CASES]
    off = [run_case(False, c) for c in CASES]
    for i, row in enumerate(on, 1):
        draw_row(row, os.path.join(directory, "on-%02d-%s.png" % (i, _slug(row["name"]))))
    draw_sheet(on, os.path.join(directory, "on-sheet.png"),
               "Auto-engage ON, chase ceiling 35 m/s")
    draw_sheet(off, os.path.join(directory, "off-sheet.png"),
               "Auto-engage OFF, chase ceiling 35 m/s")
    return on, off


if __name__ == "__main__":
    if "--draw" in sys.argv:
        sys.argv.remove("--draw")
        out = os.path.abspath(os.path.join(HERE, "..", "..", "sim-engage"))
        draw_all(out)
        print("pictures in", out)
    unittest.main(verbosity=2)
