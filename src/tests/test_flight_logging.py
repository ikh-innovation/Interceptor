import csv
import io
import json
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from time import perf_counter
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fc_control import AcroCommander, ArduPilotAcro, InterceptLaw
from mission import Mission


class FakeSeeker:
    """Stands in for SeekerMissions: only whether a run is on matters here."""
    def __init__(self):
        self.run = None

    @property
    def active(self):
        return self.run is not None

    def keep_fc(self, now, mapper):
        pass

    def cycle(self, now, mapper, mission, ctx):
        pass

    def request_abort(self):
        pass

    def snapshot(self, now):
        return dict(run=self.run)


class FlightLoggingTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.directory = Path(self.tmp.name)
        self.c = AcroCommander(conn="none", law=InterceptLaw(), mission=True,
                               log_dir=self.tmp.name, verbose=False)
        self.addCleanup(self.c.close)
        self.b = ArduPilotAcro("unused", axes=("roll", "pitch", "yaw", "throttle"), verbose=False)
        self.c.backend = self.b
        self.b.linked = self.b.armed = True
        self.b.mode_name = "GUIDED"
        self.b.params = dict(RC_OVERRIDE_TIME=1)
        self.b._send_override = lambda *_: True
        self.att = dict(roll=0.0, pitch=0.0, yaw=.2,
                        rollspeed=0.0, pitchspeed=0.0, yawspeed=0.0)
        self.b.attitude = lambda: dict(self.att)
        self.b.height = lambda: (2.0, 0.0)
        self.b.vibration = lambda: None
        self.c.mission = Mission(self.c, log=lambda *_: None)
        self.c.mission.seeker = FakeSeeker()
        self.ctx = dict(gate_ok=True, gate_why="", fc_mode="GUIDED", position=None,
                        det_t=None, det_conf=None)
        self.t = perf_counter()
        self.c.update_log_context(cam_fps=60, processing_fps=60.2,
                                  detector="TensorRT", video_recording=False)
        os.environ["WASP_RUN_STAMP"] = "test_run"
        self.addCleanup(lambda: os.environ.pop("WASP_RUN_STAMP", None))
        self.tick()

    def tick(self, dt=.02):
        self.t += dt
        self.c._mission_out = self.c.mission.cycle(self.t, self.ctx)
        self.c._det_t = self.ctx.get("det_t")
        self.c._det_conf = self.ctx.get("det_conf")
        self.c._det_bbox = (100, 100, 12, 10)
        self.c._cap_age = .04
        with redirect_stdout(io.StringIO()):
            self.c._log_row(self.t, self.c.law.neutral(), (10, -5) if self.c._det_t else None,
                            False, False)
        self.assertIsNone(self.c._log_error)

    def start(self, mid="M3"):
        self.c.mission.seeker.run = dict(id=mid, state="RUNNING")
        self.tick()
        self.assertEqual(self.c.mission.phase, "MISSION")
        self.assertEqual(self.c._flight_logs.active["flight_mode"], mid)
        return Path(self.c._flight_logs.active["csv"])

    def rows(self, path):
        with path.open() as handle:
            return list(csv.DictReader(handle))

    def test_standby_does_not_create_a_flight_and_headers_are_unique(self):
        self.assertFalse(list((self.directory / "flights").glob("flight_*"))
                         if (self.directory / "flights").exists() else [])
        with Path(self.c.log_path).open() as handle:
            reader = csv.DictReader(handle)
            self.assertEqual(len(reader.fieldnames), len(set(reader.fieldnames)))
            rows = list(reader)
        self.assertEqual(rows[-1]["flight_mode"], "standby")
        self.assertNotIn(None, rows[-1])
        self.assertEqual(float(rows[-1]["cam_fps"]), 60)
        self.assertEqual(float(rows[-1]["processing_fps"]), 60.2)

    def test_mission_run_is_one_flight_with_detection_events_until_disarm(self):
        path = self.start("M3")
        self.assertIn("_M3", path.name)
        t = self.t + .02
        self.ctx.update(det_t=t, det_conf=.9)
        self.tick()
        self.assertEqual(self.rows(path)[-1]["detection_fresh"], "1")
        self.tick(1.0)
        self.assertEqual(self.rows(path)[-1]["detection_fresh"], "0")
        self.c.mission.seeker.run["state"] = "RTL"
        self.tick()
        rows = self.rows(path)
        self.assertEqual(rows[-1]["seeker_mission"], "M3")
        self.assertEqual(rows[-1]["seeker_state"], "RTL")
        self.assertNotIn(None, rows[-1])
        self.b.armed = False
        self.tick()
        self.assertIsNone(self.c._flight_logs.active)
        events = [json.loads(line) for line in path.with_suffix(".events.jsonl").read_text().splitlines()]
        self.assertEqual([e["value"] for e in events if e["event"] == "detection_fresh"][-2:], [1, 0])
        self.assertIn("RTL", [e["value"] for e in events if e["event"] == "seeker_state"])
        meta = json.loads(path.with_suffix(".json").read_text())
        self.assertEqual(meta["settings"]["runtime"]["detector"], "TensorRT")
        self.assertEqual(meta["settings"]["fc_params"]["RC_OVERRIDE_TIME"], 1)
        self.assertEqual(meta["end_reason"], "disarmed")

    def test_service_shutdown_finalizes_logs_and_second_close_is_safe(self):
        path = self.start()
        self.c.close()
        self.c.close()
        self.assertEqual(json.loads(path.with_suffix(".json").read_text())["end_reason"], "service stopped")

    def test_per_flight_disk_failure_does_not_stop_continuous_log(self):
        self.start()
        with patch.object(self.c._flight_logs, "_changes", side_effect=OSError("disk write failure")):
            self.tick()
        self.assertEqual(self.c._flight_logs.error, "disk write failure")
        rows = self.rows(Path(self.c.log_path))
        before = len(rows)
        self.tick()
        self.assertEqual(len(self.rows(Path(self.c.log_path))), before+1)
        self.assertEqual(self.rows(Path(self.c.log_path))[-1]["flight_mode"], "M3")


class BatteryLogTests(unittest.TestCase):
    def test_battery_log_writes_at_1hz_and_integrates_energy(self):
        from flight_logging import BatteryLog
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        bl = BatteryLog(tmp.name, "test_batt")
        # Feed 50 Hz for 5 seconds at 25.0 V, 10 A
        n = 250
        dt = 0.02
        for i in range(n):
            bl.record(i * dt, 25.0, 10.0)
        # The snapshot reports the live accumulated Wh
        expected_wh = 25.0 * 10.0 * (n - 1) * dt / 3600.0
        snap = bl.snapshot()
        self.assertAlmostEqual(snap["consumed_wh"], expected_wh, delta=0.005)
        bl.close()
        rows = list(csv.DictReader(open(bl.path)))
        # At 1 Hz over ~5 s we expect 5 rows
        self.assertGreaterEqual(len(rows), 4)
        self.assertLessEqual(len(rows), 6)
        # The last written row's Wh is a bit behind the snapshot (next write
        # hadn't fired yet), but it must be within one second of energy
        last_wh = float(rows[-1]["consumed_wh"])
        one_second_wh = 25.0 * 10.0 / 3600.0
        self.assertAlmostEqual(last_wh, expected_wh, delta=one_second_wh + 0.001)
        # Every row has the right columns
        for r in rows:
            for col in ("voltage_v", "current_a", "consumed_wh",
                        "utc_time", "time_ref", "battery_pct"):
                self.assertIn(col, r)
            self.assertAlmostEqual(float(r["voltage_v"]), 25.0, places=1)
            self.assertAlmostEqual(float(r["current_a"]), 10.0, places=0)
            self.assertTrue(r["utc_time"].endswith("Z") or "+" in r["utc_time"])
            self.assertEqual(r["time_ref"], "SYS_UTC")

    def test_battery_log_skips_none_values(self):
        from flight_logging import BatteryLog
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        bl = BatteryLog(tmp.name, "test_none")
        bl.record(0.0, None, 10.0)
        bl.record(0.02, 25.0, None)
        bl.record(0.04, 25.0, 10.0)  # first valid row
        bl.close()
        rows = list(csv.DictReader(open(bl.path)))
        self.assertEqual(len(rows), 1)
        self.assertAlmostEqual(float(rows[0]["consumed_wh"]), 0.0, places=3)

    def test_battery_log_snapshot(self):
        from flight_logging import BatteryLog
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        bl = BatteryLog(tmp.name, "test_snap")
        bl.record(0.0, 24.0, 15.0, battery_pct=85)
        bl.record(1.0, 24.0, 15.0, battery_pct=84)
        snap = bl.snapshot()
        self.assertEqual(snap["rows"], 2)
        self.assertGreater(snap["consumed_wh"], 0)
        self.assertIsNone(snap["error"])
        bl.close()


if __name__ == "__main__":
    unittest.main()
