#!/usr/bin/env python3
"""WifiTarget against a fake flight controller, and mission.command dispatch."""
import json
import math
import os
import sys
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from geofence import Geofence
from mission import Mission, command, parse_fc_param
from wifi_target import ALT_LIMIT, FENCE_MARGIN_M, TAKEOFF_ALT, V_FOV_DEG, WifiTarget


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
            # The 6 mm frame leaves about 9.6° of nose-down room on the
            # crosshair, so the centred box is still well short of the
            # ceiling after 8.5 s. An offset box is slower still.
            self._clock(wt, fc, mission, 8.5, sight=(err_x, 0, 640, 480, 20, 20))
            self.assertEqual(wt.state, "ENGAGE")
            vn, ve, _vd, _yaw = fc.vels[-1]
            return wt, fc, math.hypot(vn, ve)

        centred, fc_c, fast = run(0)
        off, fc_o, slow = run(300)
        self.assertGreater(fast, 10.0)
        self.assertLess(slow, 8.0)
        # Nose-down room is now the limit, so the centred box is no longer
        # twice the offset box. It is still clearly faster.
        self.assertGreater(fast, slow * 1.5)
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
