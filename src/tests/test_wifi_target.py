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
from mission import Mission, command
from wifi_target import (ALT_LIMIT, FENCE_MARGIN_M, HEIGHT_BELOW, TAKEOFF_ALT,
                         WifiTarget)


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
        wt, fc, _mission = _airborne(target=(37.90, 23.70, 40.0))
        want = max(8.0, min(40.0 - HEIGHT_BELOW, ALT_LIMIT - 2.0))
        fc._alt = want
        fc.gotos.clear()
        wt.set_target(37.90, 23.70, 40.0)
        time.sleep(0.6)
        _pump(wt, fc, _mission, 3)
        self.assertTrue(fc.gotos)
        self.assertAlmostEqual(fc.gotos[-1][2], want, places=1)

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

    def test_abort_stays_active_until_disarm(self):
        wt, fc, mission = _airborne()
        self.assertEqual(wt.request_abort(), "")
        _pump(wt, fc, mission, 2)
        self.assertTrue(wt.active)
        self.assertEqual(wt.state, "RTL")
        self.assertEqual(fc.mode_name, "RTL")
        fc.armed = False
        _pump(wt, fc, mission, 2)
        self.assertFalse(wt.active)
        self.assertEqual(wt.state, "DONE")

    def test_pilot_takeover_releases(self):
        wt, fc, mission = _airborne()
        fc.mode_name = "STABILIZE"
        _pump(wt, fc, mission, 2)
        self.assertFalse(wt.active)
        self.assertEqual(wt.state, "DONE")


class CommandTests(unittest.TestCase):
    def test_dispatch(self):
        m = Mission(None)
        self.assertIn("no target", command(m, "go", "1"))
        self.assertEqual(command(m, "target", "37.9,23.7,40"), "")
        self.assertEqual(m.target.snapshot()["target"]["alt"], 40.0)
        self.assertEqual(command(m, "go", "1"), "")
        self.assertTrue(m.target._go_requested)
        self.assertEqual(command(m, "abort", "1"), "not following")
        m.target.active = True
        self.assertEqual(command(m, "abort", "1"), "")
        self.assertTrue(m.target._abort_requested)
        m.target.active = False
        pts = _square(37.9, 23.7)
        self.assertEqual(command(m, "fence", "set:" + json.dumps(pts)), "")
        self.assertTrue(m.fence.armed)
        self.assertEqual(command(m, "clear", "1"), "")
        self.assertIsNone(m.target.snapshot()["target"])
        with self.assertRaises(ValueError):
            command(m, "msn", "1")
        self.assertIn("target", command(m, "target", "nope"))


if __name__ == "__main__":
    unittest.main()
