#!/usr/bin/env python3
"""WifiTarget against a fake flight controller, and mission.command dispatch."""
import json
import math
import os
import sys
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
# A chase rest value learned in a test must not land in the aircraft's file.
os.environ["WASP_WPNAV_BASELINE"] = os.path.join(
    tempfile.mkdtemp(prefix="wpnav-base-"), "baseline.json")

from geofence import Geofence
from mission import Mission, command, parse_fc_param
from wifi_target import (
    ALT_LIMIT, CAM_TILT_DEG, FENCE_MARGIN_M, H_FOV_DEG, MAX_SPEED, TAKEOFF_ALT,
    V_FOV_DEG, Nav2, WifiTarget, WifiTargetCollision,
)


def _square(lat, lon, half_m=40.0):
    dlat = half_m / 111320.0
    dlon = half_m / (111320.0 * math.cos(math.radians(lat)))
    return [[lat - dlat, lon - dlon], [lat - dlat, lon + dlon],
            [lat + dlat, lon + dlon], [lat + dlat, lon - dlon]]


class FakeFC:
    def __init__(self):
        self.linked = True
        self.armed = False
        self.mode_name = "ALT_HOLD"
        self.params = {}
        self.modes = []
        self.gotos = []
        self.vels = []
        self.takeoffs = []
        self._pos = (37.90, 23.70)
        self._alt = 0.0
        self._gps = True
        self._pos_ok = True

    def gps_fix_ok(self):
        return self._gps

    def position_ok(self):
        return self._pos_ok

    def request_arm(self, mavlink=True):
        self.armed = True
        return True

    def request_mode(self, name, allow_disarmed=False):
        self.mode_name = name
        self.modes.append(name)
        return True

    def set_param(self, key, value):
        self.params[key] = value

    def guided_takeoff(self, alt):
        self.takeoffs.append(alt)
        self._alt = alt

    def telemetry(self):
        return dict(rel_alt=self._alt)

    def position(self):
        return self._pos

    def guided_goto(self, lat, lon, alt, yaw_deg=None):
        self.gotos.append((lat, lon, alt, yaw_deg))

    def guided_velocity(self, vn, ve, vd, yaw_deg=None):
        self.vels.append((vn, ve, vd, yaw_deg))


class StubMission:
    def __init__(self):
        self.fence = Geofence()
        self._fence_state = (None, None)


def _pump(wt, fc, mission, n=25):
    for _ in range(n):
        now = time.perf_counter()
        wt.keep_fc(now, fc)
        wt.cycle(now, mission)


def _airborne(target=(37.95, 23.75, 40.0)):
    fc, mission = FakeFC(), StubMission()
    wt = WifiTarget()
    wt.keep_fc(time.perf_counter(), fc)
    wt.set_target(*target)
    wt.request_go()
    _pump(wt, fc, mission)
    return wt, fc, mission


class WifiTargetTests(unittest.TestCase):
    def setUp(self):
        path = os.environ["WASP_WPNAV_BASELINE"]
        if os.path.exists(path):
            os.remove(path)

    def test_go_needs_a_target_and_a_fix(self):
        wt = WifiTarget()
        self.assertIn("no target", wt.request_go())
        fc = FakeFC()
        fc._gps = False
        mission = StubMission()
        wt.keep_fc(time.perf_counter(), fc)
        wt.set_target(37.9, 23.7, 40)
        self.assertEqual(wt.request_go(), "")
        _pump(wt, fc, mission, 5)
        self.assertFalse(wt.active)
        self.assertIn("GPS", wt.error)
        self.assertFalse(fc.armed)

    def test_auto_engage_search_uses_the_approach_speed(self):
        wt, fc, mission = _airborne()
        wt.set_auto_engage("1")
        fc.vels.clear()
        self._clock(wt, fc, mission, 0.5)
        self.assertTrue(fc.vels)
        for vn, ve, _vd, _yaw in fc.vels:
            speed = math.hypot(vn, ve)
            self.assertGreater(speed, 6.0)
            self.assertLessEqual(speed, MAX_SPEED + 0.01)

        _off, fc_off, _mission_off = _airborne()
        vn, ve, _vd, _yaw = fc_off.vels[-1]
        self.assertGreater(math.hypot(vn, ve), 6.0)

    def test_the_packet_is_not_pulled_back_to_the_flown_speed(self):
        # Telemetry frozen at 10 m/s. The command is the chase integrator.
        # It keeps asking for more. It does not sit on the measured 10.
        wt, fc, mission = _airborne()
        wt.set_auto_engage("1")
        wt.set_lock_s(0.4)
        wt.set_hit_mps(35)
        fc.telemetry = lambda: dict(rel_alt=fc._alt, vn=10.0, ve=0.0, vd=0.0, heading=0.0)
        self._clock(wt, fc, mission, 0.8, sight=(0, 0, 640, 480, 20, 20))
        self.assertEqual(wt.state, "ENGAGE")
        fc.vels.clear()
        self._clock(wt, fc, mission, 2.5, dt=0.02, sight=(0, 0, 640, 480, 20, 20))
        self.assertTrue(fc.vels)
        speeds = [math.hypot(vn, ve) for vn, ve, _vd, _yaw in fc.vels]
        self.assertGreater(speeds[-1], speeds[0])
        self.assertGreater(speeds[-1], 11.0)
        self.assertLess(max(speeds), 36.0)

    def test_follow_uses_velocity_until_it_arrives(self):
        wt, fc, _mission = _airborne()
        self.assertEqual(wt.state, "FOLLOWING")
        self.assertTrue(wt.active)
        self.assertEqual(fc.modes[0], "GUIDED")
        self.assertEqual(fc.takeoffs, [TAKEOFF_ALT])
        self.assertTrue(fc.vels)
        vn, ve, vd, _yaw = fc.vels[-1]
        self.assertGreater(math.hypot(vn, ve), 0.5)
        self.assertGreaterEqual(vd, -5.0)

    def test_hold_at_the_target_altitude(self):
        wt, fc, _mission = _airborne(target=(37.90, 23.70, 22.0))
        fc._alt = 22.0
        fc.gotos.clear()
        wt.set_target(37.90, 23.70, 22.0)
        time.sleep(0.6)
        _pump(wt, fc, _mission, 3)
        self.assertTrue(fc.gotos)
        self.assertAlmostEqual(fc.gotos[-1][2], 22.0, places=1)

    def test_stale_hovers_and_lost_returns_home(self):
        wt, fc, mission = _airborne()
        fc.gotos.clear()
        wt._target_t = time.perf_counter() - 6.0
        _pump(wt, fc, mission, 2)
        self.assertEqual(wt.state, "HOVER")
        self.assertTrue(fc.gotos)
        wt._target_t = time.perf_counter() - 20.0
        _pump(wt, fc, mission, 2)
        self.assertEqual(fc.mode_name, "RTL")
        self.assertEqual(wt.state, "RTL")

    def test_fence_and_altitude_return_home(self):
        wt, fc, mission = _airborne()
        mission.fence.points = [(0, 0), (0, 1), (1, 1), (1, 0)]
        mission.fence.enabled = True
        self.assertTrue(mission.fence.armed)
        mission._fence_state = (True, FENCE_MARGIN_M - 1)
        _pump(wt, fc, mission, 2)
        self.assertEqual(fc.mode_name, "RTL")

        wt, fc, mission = _airborne()
        fc._alt = ALT_LIMIT + 5
        _pump(wt, fc, mission, 2)
        self.assertEqual(fc.mode_name, "RTL")

    def test_abort_lands_on_the_spot(self):
        wt, fc, mission = _airborne()
        self.assertEqual(wt.request_abort(), "")
        _pump(wt, fc, mission, 2)
        self.assertTrue(wt.active)
        self.assertEqual(wt.state, "LAND")
        self.assertEqual(fc.mode_name, "LAND")
        fc.armed = False
        _pump(wt, fc, mission, 2)
        self.assertFalse(wt.active)
        self.assertEqual(wt.state, "DONE")

    def test_rtl_flies_home(self):
        wt, fc, mission = _airborne()
        self.assertEqual(wt.request_rtl(), "")
        _pump(wt, fc, mission, 2)
        self.assertTrue(wt.active)
        self.assertEqual(wt.state, "RTL")
        self.assertEqual(fc.mode_name, "RTL")

    def test_geofence_during_the_climb_returns_home(self):
        fc, mission = FakeFC(), StubMission()
        fc.guided_takeoff = lambda alt: fc.takeoffs.append(alt)
        mission.fence.points = [(0, 0), (0, 1), (1, 1), (1, 0)]
        mission.fence.enabled = True
        mission._fence_state = (True, 100.0)
        wt = WifiTarget()
        wt.keep_fc(time.perf_counter(), fc)
        wt.set_target(37.95, 23.75, 40.0)
        wt.request_go()
        for _ in range(20):
            _pump(wt, fc, mission, 1)
            if wt.state == "TAKEOFF":
                break
        self.assertEqual(wt.state, "TAKEOFF")
        mission._fence_state = (False, 0.0)
        _pump(wt, fc, mission, 3)
        self.assertEqual(fc.mode_name, "RTL")
        self.assertEqual(wt.state, "RTL")
        self.assertTrue(wt.active)
        sent = len(fc.takeoffs)
        _pump(wt, fc, mission, 3)
        self.assertEqual(len(fc.takeoffs), sent)

    def test_pilot_takeover_releases(self):
        for mode in ("ACRO", "STABILIZE"):
            wt, fc, mission = _airborne()
            fc.mode_name = mode
            _pump(wt, fc, mission, 2)
            self.assertFalse(wt.active, mode)
            self.assertEqual(wt.state, "DONE")
            self.assertNotIn("GUIDED", fc.modes[1:])

    def _clock(self, wt, fc, mission, seconds, dt=0.1, sight=None):
        t = wt.now
        tgt = wt._target
        n = int(round(seconds / dt))
        for _ in range(n):
            t += dt
            if tgt is not None:
                wt.set_target(*tgt)
                wt._target_t = t
            wt.keep_fc(t, fc)
            if sight is not None:
                wt.set_sight(*sight, t=t)
            wt.cycle(t, mission)
        return t

    def test_a_box_holds_position_and_yaws(self):
        wt, fc, mission = _airborne()
        fc.vels.clear()
        fc.gotos.clear()
        wt.set_auto_engage("0")
        self._clock(wt, fc, mission, 0.4, sight=(0, 0, 640, 480, 20, 20))
        self.assertEqual(wt.state, "LOOK")
        self.assertFalse(fc.vels)
        self.assertTrue(fc.gotos)
        lat, lon, alt, _yaw = fc.gotos[-1]
        self.assertEqual((lat, lon), fc.position())
        self.assertAlmostEqual(alt, fc._alt, places=3)
        self._clock(wt, fc, mission, 3.0, sight=(0, 0, 640, 480, 20, 20))
        self.assertEqual(wt.state, "LOOK")
        self.assertFalse(fc.vels)

    def test_a_point_holds_the_look_heading(self):
        wt, fc, mission = _airborne()
        wt.set_look(90)
        time.sleep(0.3)
        fc.vels.clear()
        _pump(wt, fc, mission, 3)
        self.assertTrue(fc.vels)
        self.assertAlmostEqual(fc.vels[-1][3], 90.0, delta=1.0)

        held, fc_h, mission_h = _airborne(target=(37.90, 23.70, 40.0))
        fc_h._alt = 40.0
        fc_h.gotos.clear()
        held.set_look(180)
        held.set_target(37.90, 23.70, 40.0)
        held._target_t = time.perf_counter()
        time.sleep(0.6)
        _pump(held, fc_h, mission_h, 3)
        self.assertTrue(fc_h.gotos)
        self.assertAlmostEqual(fc_h.gotos[-1][3], 180.0, delta=1.0)

        plain, fc_p, mission_p = _airborne(target=(37.90, 23.70, 40.0))
        fc_p._alt = 40.0
        fc_p.gotos.clear()
        time.sleep(0.6)
        _pump(plain, fc_p, mission_p, 3)
        self.assertTrue(fc_p.gotos)
        self.assertAlmostEqual(fc_p.gotos[-1][3], 0.0, delta=1.0)

    def test_a_target_above_is_climbed_during_the_lock(self):
        wt, fc, mission = _airborne()
        wt.set_auto_engage("1")
        wt.set_lock_s(2.0)
        wt.set_hit_mps(20)
        fc.vels.clear()
        self._clock(wt, fc, mission, 1.0, sight=(0, -144, 640, 480, 20, 20))
        self.assertEqual(wt.state, "LOOK")
        downs = [row[2] for row in fc.vels]
        self.assertTrue(downs)
        self.assertLess(sum(downs) / len(downs), -1.0)
        half = downs[len(downs) // 2:]
        self.assertTrue(half)
        self.assertTrue(all(down < 0.0 for down in half))

    def test_centering_from_rest_keeps_the_forward_speed_down(self):
        wt, fc, mission = _airborne()
        wt.set_auto_engage("1")
        wt.set_lock_s(2.0)
        wt.set_hit_mps(35)
        fc.vels.clear()
        self._clock(wt, fc, mission, 1.0, sight=(80, 0, 640, 480, 20, 20))
        self.assertEqual(wt.state, "LOOK")
        self.assertTrue(fc.vels)
        for vn, ve, _vd, _yaw in fc.vels:
            self.assertLess(math.hypot(vn, ve), 1.0)
        self.assertNotIn("WPNAV_SPEED", fc.params)
        self.assertNotIn("WPNAV_JERK", fc.params)

    def test_auto_engage_hits_faster_when_the_box_is_centred(self):
        def run(err_x):
            wt, fc, mission = _airborne()
            fc.params["WPNAV_SPEED"] = 1500.0
            wt.set_auto_engage("1")
            wt.set_lock_s(0.4)
            wt.set_hit_mps(20)
            # The camera can only pitch as far as the box has room, so a
            # centred box takes several seconds to reach the ceiling.
            self._clock(wt, fc, mission, 8.5, sight=(err_x, 0, 640, 480, 20, 20))
            self.assertEqual(wt.state, "ENGAGE")
            vn, ve, _vd, _yaw = fc.vels[-1]
            return wt, fc, math.hypot(vn, ve)

        centred, fc_c, fast = run(0)
        off, fc_o, slow = run(300)
        self.assertGreater(fast, 15.0)
        self.assertLess(slow, 8.0)
        self.assertGreater(fast, slow * 2)
        self.assertEqual(fc_c.params["WPNAV_SPEED"], 2000.0)
        # 30° ANGLE_MAX, not the 35° ask: g*tan(30°) is about 5.66 m/s².
        self.assertAlmostEqual(fc_c.params["WPNAV_ACCEL"], 566.0, delta=1.0)
        self.assertEqual(fc_c.params["WPNAV_JERK"], 2.0)
        self.assertEqual(fc_c.params["WPNAV_ACCEL_Z"], 400.0)
        self.assertTrue(centred._auto_rtl)
        # No new box yet: still inside the 3 s chase coast.
        self._clock(centred, fc_c, StubMission(), 2.4)
        self.assertEqual(centred.state, "ENGAGE")
        self.assertEqual(fc_c.mode_name, "GUIDED")
        self.assertEqual(fc_c.params["WPNAV_SPEED"], 2000.0)
        # Sight gone for 3 s while already going toward the target: RTL.
        self._clock(centred, fc_c, StubMission(), 1.0)
        self.assertEqual(centred.state, "RTL")
        self.assertEqual(fc_c.mode_name, "RTL")
        self.assertEqual(fc_c.params["WPNAV_SPEED"], 1500.0)

    def test_a_box_running_out_keeps_the_commanded_speed(self):
        # A break turns the path. The command is the integrator, so a 25 m/s
        # command stays there while the aircraft is still at 12. It is not
        # pulled back to the flown speed. A box that stays put still accelerates.
        wt, fc, mission = _airborne()
        wt.set_auto_engage("1")
        wt.set_lock_s(0.4)
        wt.set_hit_mps(35)
        fc.telemetry = lambda: dict(rel_alt=fc._alt, vn=12.0, ve=0.0, vd=0.0)
        self._clock(wt, fc, mission, 0.8, sight=(0, 0, 640, 480, 20, 20))
        self.assertEqual(wt.state, "ENGAGE")
        wt._vn, wt._ve, wt._a_cmd = 25.0, 0.0, 0.0
        fc.vels.clear()
        t = wt.now
        ex = 40.0
        for _ in range(20):
            t += 0.02
            ex += 14.0
            wt.set_target(*wt._target)
            wt._target_t = t
            wt.keep_fc(t, fc)
            wt.set_sight(ex, 0, 640, 480, 20, 20, t=t)
            wt.cycle(t, mission)
        self.assertTrue(fc.vels)
        for vn, ve, _vd, _yaw in fc.vels[-5:]:
            self.assertGreater(math.hypot(vn, ve), 20.0)
        self.assertGreater(fc.vels[-1][1], 0.4)

        straight, fc_s, mission_s = _airborne()
        straight.set_auto_engage("1")
        straight.set_lock_s(0.4)
        straight.set_hit_mps(35)
        fc_s.telemetry = lambda: dict(rel_alt=fc_s._alt, vn=12.0, ve=0.0, vd=0.0)
        self._clock(straight, fc_s, mission_s, 0.8, sight=(0, 0, 640, 480, 20, 20))
        self.assertEqual(straight.state, "ENGAGE")
        straight._vn, straight._ve, straight._a_cmd = 12.0, 0.0, 0.0
        fc_s.vels.clear()
        self._clock(straight, fc_s, mission_s, 1.2, dt=0.02, sight=(0, 0, 640, 480, 20, 20))
        vn, ve, _vd, _yaw = fc_s.vels[-1]
        self.assertGreater(math.hypot(vn, ve), 12.6)

    def test_a_lost_look_returns_to_the_search(self):
        wt, fc, mission = _airborne()
        fc.params["WPNAV_SPEED"] = 1500.0
        wt.set_auto_engage("1")
        wt.set_lock_s(2.0)
        self._clock(wt, fc, mission, 1.0, sight=(80, 0, 640, 480, 20, 20))
        self.assertEqual(wt.state, "LOOK")
        self._clock(wt, fc, mission, 2.4)
        self.assertEqual(wt.state, "FOLLOWING")
        self.assertEqual(fc.mode_name, "GUIDED")
        self.assertNotIn("RTL", fc.modes)
        self.assertEqual(fc.params["WPNAV_SPEED"], 1500.0)

        held, fc_h, mission_h = _airborne()
        held.set_auto_engage("0")
        self._clock(held, fc_h, mission_h, 1.0, sight=(0, 0, 640, 480, 20, 20))
        self.assertEqual(held.state, "LOOK")
        self._clock(held, fc_h, mission_h, 2.4)
        self.assertEqual(held.state, "FOLLOWING")
        self.assertEqual(fc_h.mode_name, "GUIDED")
        self.assertNotIn("RTL", fc_h.modes)

    def test_engage_loss_without_auto_rtl_returns_to_the_search(self):
        wt, fc, mission = _airborne()
        fc.params["WPNAV_SPEED"] = 1500.0
        wt.set_auto_engage("1")
        wt.set_auto_rtl("0")
        wt.set_lock_s(0.4)
        wt.set_hit_mps(20)
        self._clock(wt, fc, mission, 1.0, sight=(0, 0, 640, 480, 20, 20))
        self.assertEqual(wt.state, "ENGAGE")
        self._clock(wt, fc, mission, 2.4)
        self.assertEqual(wt.state, "FOLLOWING")
        self.assertEqual(fc.mode_name, "GUIDED")
        self.assertNotIn("RTL", fc.modes)
        self.assertEqual(fc.params["WPNAV_SPEED"], 1500.0)

    def test_a_level_target_keeps_the_speed_ceiling(self):
        # In the 15° camera a same-height target sits about 15° below the
        # crosshair. That is inside the frame, so the ceiling stays up.
        # Nose-down pitch is what forward accel costs, so the speed takes
        # a few seconds to build.
        ny = math.tan(math.radians(15.0)) / math.tan(math.radians(V_FOV_DEG / 2.0))
        ey = ny * (480 / 2.0)
        wt, fc, _mission = _airborne()
        wt.set_auto_engage("1")
        wt.set_lock_s(0.4)
        wt.set_hit_mps(20)
        self._clock(wt, fc, _mission, 7.0, sight=(0.0, ey, 640, 480, 20, 20))
        self.assertEqual(wt.state, "ENGAGE")
        vn, ve, _vd, _yaw = fc.vels[-1]
        self.assertGreater(math.hypot(vn, ve), 12.0)

    def _yaw_rates(self, vels, dt):
        rates = []
        for (a, b) in zip(vels, vels[1:]):
            step = (b[3] - a[3] + 540.0) % 360.0 - 180.0
            rates.append(step / dt)
        return rates

    def test_yaw_uses_the_eighty_degree_clamp(self):
        wt, fc, mission = _airborne()
        wt.set_auto_engage("1")
        wt.set_lock_s(2.0)
        fc.params["ATC_SLEW_YAW"] = 6000.0
        self._clock(wt, fc, mission, 0.3, dt=0.02, sight=(320, 0, 640, 480, 20, 20))
        self.assertEqual(wt.state, "LOOK")
        rates = self._yaw_rates(fc.vels, 0.02)
        self.assertTrue(rates)
        self.assertGreater(max(rates), 65.0)
        self.assertLessEqual(max(rates), 80.5)

    def test_yaw_between_frames_moves_the_line_of_sight(self):
        wt = WifiTarget()
        los, _rate = wt._los_aim(0.0, math.radians(10.0), 0.02)
        moved, _moved_rate = wt._los_aim(math.radians(40.0), math.radians(10.0), 0.02)
        gap = (moved - los + math.pi) % (2.0 * math.pi) - math.pi
        self.assertGreater(abs(gap), math.radians(4.0))

    def test_sight_angles_do_not_take_the_bank_out(self):
        roll = math.radians(20.0)
        n, e, d = 40.0, 12.0, 0.0
        cr, sr = math.cos(roll), math.sin(roll)
        xb, yb, zb = n, cr * e + sr * d, -sr * e + cr * d
        tilt = math.radians(CAM_TILT_DEG)
        ct, st = math.cos(tilt), math.sin(tilt)
        x_cam = xb * ct - zb * st
        y_cam = yb
        z_cam = xb * st + zb * ct
        az = math.atan2(y_cam, x_cam)
        el = math.atan2(-z_cam, x_cam)
        fw = fh = 640.0
        nx = math.tan(az) / math.tan(math.radians(H_FOV_DEG) / 2.0)
        ny = -math.tan(el) / math.tan(math.radians(V_FOV_DEG) / 2.0)
        sight = (nx * fw / 2.0, ny * fh / 2.0, fw, fh, 20.0, 20.0)
        wt = WifiTarget()
        _az, el_cam, _bw, _fw = wt._angles(sight)
        self.assertAlmostEqual(el_cam, el, delta=math.radians(0.5))
        self.assertGreater(abs(el_cam + tilt), math.radians(2.0))

    def test_a_stale_picture_keeps_the_climb(self):
        wt, fc, mission = _airborne()
        wt.set_auto_engage("1")
        wt.set_lock_s(0.4)
        wt.set_hit_mps(20)
        self._clock(wt, fc, mission, 1.0, dt=0.02, sight=(0, -144, 640, 480, 20, 20))
        self.assertEqual(wt.state, "ENGAGE")
        vd_live = fc.vels[-1][2]
        self.assertLess(vd_live, -1.0)
        fc.vels.clear()
        t = wt.now
        for _ in range(25):
            t += 0.02
            wt.set_target(*wt._target)
            wt._target_t = t
            wt.keep_fc(t, fc)
            wt.cycle(t, mission)
        self.assertEqual(wt.state, "ENGAGE")
        self.assertLess(fc.vels[-1][2], -1.0)
        self.assertAlmostEqual(fc.vels[-1][2], vd_live, delta=0.8)

    def test_engage_commands_round_trip(self):
        m = Mission(None)
        self.assertEqual(command(m, "engage", "1"), "")
        self.assertTrue(m.target._auto)
        self.assertTrue(m.target._auto_rtl)
        self.assertEqual(command(m, "auto_rtl", "0"), "")
        self.assertFalse(m.target._auto_rtl)
        self.assertEqual(command(m, "auto_rtl", "1"), "")
        self.assertTrue(m.target._auto_rtl)
        self.assertEqual(command(m, "lock_s", "3.5"), "")
        self.assertEqual(m.target._lock_s, 3.5)
        self.assertEqual(command(m, "hit", "12"), "")
        self.assertEqual(m.target._hit_mps, 12.0)
        self.assertEqual(command(m, "hit", "30"), "")
        self.assertEqual(m.target._hit_mps, 30.0)
        self.assertEqual(command(m, "hit", "35"), "")
        self.assertEqual(m.target._hit_mps, 35.0)
        self.assertEqual(command(m, "hit", "80"), "")
        self.assertEqual(m.target._hit_mps, 35.0)
        self.assertEqual(command(m, "engage", "0"), "")
        self.assertFalse(m.target._auto)

    def test_acro_during_the_climb_releases(self):
        fc, mission = FakeFC(), StubMission()
        fc.guided_takeoff = lambda alt: fc.takeoffs.append(alt)
        wt = WifiTarget()
        wt.keep_fc(time.perf_counter(), fc)
        wt.set_target(37.95, 23.75, 40.0)
        wt.request_go()
        for _ in range(20):
            _pump(wt, fc, mission, 1)
            if wt.state == "TAKEOFF":
                break
        self.assertEqual(wt.state, "TAKEOFF")
        fc.mode_name = "ACRO"
        _pump(wt, fc, mission, 3)
        self.assertFalse(wt.active)
        self.assertEqual(wt.state, "DONE")
        self.assertEqual(fc.mode_name, "ACRO")

    def test_unread_ceilings_are_fetched_and_put_back(self):
        class LateFC(FakeFC):
            def request_params(self, names):
                self.params.update({
                    "WPNAV_SPEED": 3500.0,
                    "WPNAV_ACCEL": 566.0,
                    "WPNAV_JERK": 2.0,
                    "WPNAV_SPEED_UP": 1000.0,
                    "WPNAV_SPEED_DN": 1000.0,
                    "WPNAV_ACCEL_Z": 400.0,
                })

        fc = LateFC()
        wt = WifiTarget()
        mission = StubMission()
        now = time.perf_counter()
        wt.keep_fc(now, fc)
        wt.cycle(now, mission)
        self.assertEqual(fc.params["WPNAV_SPEED"], 2000.0)
        self.assertEqual(fc.params["WPNAV_ACCEL"], 500.0)
        self.assertEqual(fc.params["WPNAV_JERK"], 1.0)

    def test_a_dirty_board_is_back_at_rest_before_the_next_flight(self):
        fc = FakeFC()
        fc.params.update({
            "WPNAV_SPEED": 3500.0,
            "WPNAV_ACCEL": 566.0,
            "WPNAV_JERK": 2.0,
            "WPNAV_SPEED_UP": 1000.0,
            "WPNAV_SPEED_DN": 1000.0,
            "WPNAV_ACCEL_Z": 400.0,
        })
        wt = WifiTarget()
        mission = StubMission()
        now = time.perf_counter()
        wt.keep_fc(now, fc)
        wt.cycle(now, mission)
        self.assertEqual(fc.params["WPNAV_SPEED"], 2000.0)
        self.assertEqual(fc.params["WPNAV_ACCEL"], 500.0)
        self.assertEqual(fc.params["WPNAV_JERK"], 1.0)
        self.assertEqual(fc.params["WPNAV_SPEED_UP"], 250.0)
        self.assertEqual(fc.params["WPNAV_SPEED_DN"], 250.0)
        self.assertEqual(fc.params["WPNAV_ACCEL_Z"], 200.0)
        self.assertEqual(wt.state, "IDLE")

    def test_a_chase_ceiling_does_not_become_the_next_baseline(self):
        fc = FakeFC()
        fc.params.update({
            "WPNAV_SPEED": 3500.0,
            "WPNAV_ACCEL": 566.0,
            "WPNAV_JERK": 2.0,
            "WPNAV_SPEED_UP": 1000.0,
            "WPNAV_SPEED_DN": 1000.0,
            "WPNAV_ACCEL_Z": 400.0,
        })
        mission = StubMission()
        wt = WifiTarget()
        wt.keep_fc(time.perf_counter(), fc)
        wt.set_target(37.95, 23.75, 40.0)
        wt.request_go()
        _pump(wt, fc, mission)
        self.assertEqual(fc.params["WPNAV_SPEED"], 2000.0)
        wt.set_auto_engage("1")
        wt.set_lock_s(0.4)
        wt.set_hit_mps(35)
        self._clock(wt, fc, mission, 1.0, sight=(0, 0, 640, 480, 20, 20))
        self.assertEqual(wt.state, "ENGAGE")
        self.assertEqual(fc.params["WPNAV_SPEED"], 3500.0)
        self.assertEqual(fc.params["WPNAV_JERK"], 2.0)
        self.assertEqual(fc.params["WPNAV_ACCEL_Z"], 400.0)
        snap = wt.guide_snapshot()
        self.assertEqual(snap["guide_state"], "CHASE")
        self.assertIn("line of sight", snap["guide_why"])
        self.assertIn("g_los_deg", snap)
        self.assertIn("g_lead_deg", snap)
        self.assertIn("g_des_vn", snap)
        self.assertEqual(snap["set_hit_mps"], 35.0)
        self.assertEqual(snap["set_auto"], 1)
        self.assertEqual(snap["set_auto_rtl"], 1)
        self.assertAlmostEqual(snap["tgt_lat"], 37.95)
        t = wt.now
        for _ in range(8):
            t += 0.1
            wt.set_target(*wt._target)
            wt._target_t = t
            wt.keep_fc(t, fc)
            wt.cycle(t, mission)
        self.assertEqual(wt.guide_snapshot()["guide_state"], "COAST")
        self._clock(wt, fc, mission, 2.6)
        self.assertEqual(wt.state, "RTL")
        self.assertEqual(fc.params["WPNAV_SPEED"], 2000.0)
        self.assertEqual(fc.params["WPNAV_ACCEL"], 500.0)
        self.assertEqual(fc.params["WPNAV_JERK"], 1.0)
        self.assertEqual(fc.params["WPNAV_SPEED_UP"], 250.0)
        self.assertEqual(fc.params["WPNAV_SPEED_DN"], 250.0)
        self.assertEqual(fc.params["WPNAV_ACCEL_Z"], 200.0)
        fc.params["WPNAV_SPEED"] = 3500.0
        fc.params["WPNAV_JERK"] = 2.0
        self._clock(wt, fc, mission, 1.0)
        self.assertEqual(fc.params["WPNAV_SPEED"], 2000.0)
        self.assertEqual(fc.params["WPNAV_JERK"], 1.0)

    def test_looking_keeps_the_gentle_brake(self):
        wt, fc, mission = _airborne()
        fc.params["WPNAV_ACCEL"] = 500.0
        wt.set_auto_engage("0")
        self._clock(wt, fc, mission, 0.6, sight=(0, 0, 640, 480, 20, 20))
        self.assertEqual(wt.state, "LOOK")
        self.assertEqual(fc.params["WPNAV_ACCEL"], 100.0)
        self.assertNotIn("WPNAV_SPEED", fc.params)


class CommandTests(unittest.TestCase):
    def test_dispatch(self):
        m = Mission(None)
        self.assertIn("no target", command(m, "go", "1"))
        self.assertEqual(command(m, "target", "37.9,23.7,40,180"), "")
        self.assertAlmostEqual(m.target._look_deg, 180.0)
        m.target.set_target(37.9, 23.7, 41.0)
        self.assertAlmostEqual(m.target._look_deg, 180.0)
        self.assertEqual(command(m, "target", "37.9,23.7,40"), "")
        self.assertIsNone(m.target._look_deg)
        self.assertEqual(m.target.snapshot()["target"]["alt"], 40.0)
        self.assertEqual(command(m, "go", "1"), "")
        self.assertTrue(m.target._go_requested)
        self.assertEqual(command(m, "abort", "1"), "not following")
        m.target.active = True
        self.assertEqual(command(m, "abort", "1"), "")
        self.assertEqual(m.target._end_mode, "LAND")
        self.assertEqual(command(m, "rtl", "1"), "")
        self.assertEqual(m.target._end_mode, "RTL")
        m.target.active = False
        pts = _square(37.9, 23.7)
        self.assertEqual(command(m, "fence", "set:" + json.dumps(pts)), "")
        self.assertTrue(m.fence.armed)
        self.assertEqual(command(m, "clear", "1"), "")
        self.assertIsNone(m.target.snapshot()["target"])
        with self.assertRaises(ValueError):
            command(m, "msn", "1")

    def test_flight_setting_is_written_on_the_controller(self):
        class FC:
            linked = True
            params = {}
            def set_param(self, name, value):
                self.params[name] = value
                return True
        fc = FC()
        m = Mission(fc)
        self.assertEqual(command(m, "param", "RTL_ALT=1500"), "")
        self.assertEqual(fc.params["RTL_ALT"], 1500.0)
        self.assertIn("not a flight setting", command(m, "param", "ARMING_CHECK=0"))
        self.assertEqual(parse_fc_param("LAND_SPEED=50"), ("LAND_SPEED", 50.0))
        self.assertIn("target", command(m, "target", "nope"))


if __name__ == "__main__":
    unittest.main()


class NavLawTests(unittest.TestCase):
    def test_collision_pauses_a_steady_cross_and_charges_when_it_does_not_fit(self):
        def board(vn, ve=0.0):
            box = type("B", (), {})()
            box.vn = vn
            box.ve = ve

            def telemetry(self):
                return {"vn": self.vn, "ve": self.ve, "vd": 0.0, "heading": 0.0}

            box.telemetry = telemetry.__get__(box, type(box))
            return box

        def look(wt, range_m):
            fw = 640.0
            focal = (fw / 2.0) / math.tan(math.radians(H_FOV_DEG) / 2.0)
            bw = focal * 0.30 / range_m
            wt.set_sight(0.0, 0.0, fw, 480.0, bw, bw)

        def run(vn, range_m, v_cross, frames):
            wt = WifiTargetCollision()
            wt.state = "ENGAGE"
            wt.b = board(vn)
            look(wt, range_m)
            path = 0.0
            rate = v_cross / range_m
            for _ in range(frames):
                path = wt._steer_path(0.0, rate, 0.0, 0.05)
            return wt, path

        # 3.8 m/s across at 6.5 m/s fits inside 40° and does not fall.
        # The aim is asin(3.8/6.5), about 36°, not rate times 3.5 s.
        held, path = run(6.5, 30.0, 3.8, 46)
        self.assertIsNotNone(held._speed_ceiling)
        self.assertGreater(abs(math.degrees(path)), 33.0)
        self.assertLess(abs(math.degrees(path)), 40.0)

        # The same crossing below 5 m/s does not pause. Nor does a still,
        # nor a chase that is already within 22° of the collision lead.
        self.assertIsNone(run(4.2, 30.0, 2.2, 40)[0]._speed_ceiling)
        self.assertIsNone(run(9.0, 40.0, 0.3, 40)[0]._speed_ceiling)
        self.assertIsNone(run(9.0, 30.0, 2.4, 50)[0]._speed_ceiling)
        # 7 m/s of crossing at 7 m/s does not fit inside 40°. Pure chase.
        fast, fast_path = run(7.0, 30.0, 7.0, 40)
        self.assertIsNone(fast._speed_ceiling)
        self.assertAlmostEqual(fast_path, 0.0, places=3)

        # A crossing speed that is falling, even once it would fit, keeps charging.
        wt = WifiTargetCollision()
        wt.state = "ENGAGE"
        wt.b = board(8.0)
        look(wt, 30.0)
        for i in range(40):
            v_cross = 7.0 - 5.0 * i / 39.0
            wt._steer_path(0.0, v_cross / 30.0, 0.0, 0.05)
        self.assertIsNone(wt._speed_ceiling)

        # Held, then the crossing speed leaves 40°. The charge resumes,
        # and a reversal walks through zero instead of snapping across.
        held, path = run(6.5, 30.0, 3.8, 46)
        look(held, 30.0)
        for _ in range(2):
            path = held._steer_path(0.0, -3.8 / 30.0, 0.0, 0.05)
        self.assertGreater(math.degrees(path), 8.0)
        for _ in range(16):
            path = held._steer_path(0.0, 6.0 / 30.0, 0.0, 0.05)
        self.assertIsNone(held._speed_ceiling)

        wt = WifiTargetCollision()
        wt.state = "ENGAGE"
        wt.b = board(6.5)
        wt._speed_ceiling = 6.5
        wt._vn = 8.0
        wt._ve = 3.0
        wt._match_airframe(5.0, 2.0, 5.66)
        self.assertLessEqual(math.hypot(wt._vn, wt._ve), 6.5 + 1e-6)
        self.assertEqual(wt._slow_off_los(20.0, 0.0), 20.0)

    def test_nav_2_waits_when_the_nose_is_the_wrong_side_of_the_aim(self):
        # The 6 m/s miss: 9.3 m/s, 22 m, lead +26°, nose 9° the other way.
        # |lead| still fits the old check. The turn from the nose does not.
        speed = 9.3
        range_m = 22.0
        lead = math.radians(26.0)
        v_cross = speed * math.sin(lead)

        def board(vn, ve):
            box = type("B", (), {})()
            box.vn = vn
            box.ve = ve

            def telemetry(self):
                return {"vn": self.vn, "ve": self.ve, "vd": 0.0, "heading": 0.0}

            box.telemetry = telemetry.__get__(box, type(box))
            return box

        def look(wt):
            fw = 640.0
            focal = (fw / 2.0) / math.tan(math.radians(H_FOV_DEG) / 2.0)
            bw = focal * 0.30 / range_m
            wt.set_sight(0.0, 0.0, fw, 480.0, bw, bw)

        def fly(cls, herr):
            wt = cls()
            wt.state = "ENGAGE"
            vn = speed * math.cos(herr)
            ve = speed * math.sin(herr)
            wt.b = board(vn, ve)
            look(wt)
            rate = (v_cross - speed * math.sin(herr)) / range_m
            path = 0.0
            for _ in range(46):
                path = wt._steer_path(0.0, rate, 0.0, 0.05)
            return wt, path

        col, _col_path = fly(WifiTargetCollision, math.radians(-9.0))
        self.assertIsNotNone(col._speed_ceiling)
        late, late_path = fly(Nav2, math.radians(-9.0))
        self.assertIsNone(late._speed_ceiling)
        self.assertAlmostEqual(late_path, 0.0, places=3)
        held, held_path = fly(Nav2, math.radians(10.0))
        self.assertIsNotNone(held._speed_ceiling)
        self.assertGreater(abs(math.degrees(held_path)), 20.0)
        self.assertLess(abs(math.degrees(held_path)), 40.0)

    def test_seeker_leads_on_the_first_rate(self):
        # origin/seeker aims on the first bearing rate. One frame, box near
        # the crosshair. The lead is rate times the horizon, not zero.
        rate = math.radians(8.0)
        path = WifiTarget()._steer_path(0.0, rate)
        self.assertGreater(abs(path), math.radians(5.0))

