#!/usr/bin/env python3
"""Path maths and the laptop planner's HTTP proxy, against a fake drone."""
import json
import math
import os
import shutil
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
# Publishing a page replays the chase, which must not write the aircraft baseline.
os.environ.setdefault(
    "WASP_WPNAV_BASELINE",
    os.path.join(tempfile.mkdtemp(prefix="wpnav-base-"), "baseline.json"))

import ground_planner as gp


EARTH = gp.EARTH_R


def _north(lat, lon, metres):
    return lat + math.degrees(metres / EARTH), lon


class PathTests(unittest.TestCase):
    def test_point_stays(self):
        geom = gp.validate_geometry(dict(kind="point", lat=37.9, lon=23.7, alt=40, speed=8))
        self.assertEqual(gp.position_along(geom, 0), (37.9, 23.7))
        self.assertEqual(gp.position_along(geom, 12), (37.9, 23.7))
        self.assertNotIn("heading", geom)

    def test_a_point_can_carry_a_heading(self):
        point = gp.validate_geometry(dict(kind="point", lat=37.9, lon=23.7,
                                          alt=40, speed=8, heading=90.4))
        self.assertAlmostEqual(point["heading"], 90.4)
        other = gp.validate_geometry(dict(kind="point", lat=37.9, lon=23.7,
                                          alt=40, speed=8, heading=180))
        self.assertNotEqual(gp._shape_key(point), gp._shape_key(other))
        line = gp.validate_geometry(dict(kind="line", points=[[37.9, 23.7], [37.91, 23.7]],
                                         alt=30, speed=10, heading=90))
        self.assertNotIn("heading", line)
        link = gp.Link.__new__(gp.Link)
        link._lock = threading.Lock()
        link.auto_engage = False
        link.auto_rtl = True
        link.lock_s = 2.0
        link.hit_mps = 35.0
        aimed = link._target_fields(37.9, 23.7, 40, point["heading"])
        self.assertEqual(aimed["auto_rtl"], "1")
        self.assertTrue(aimed["target"].endswith(",90.4"))
        link.set_options(dict(auto=False, lock_s=2, hit=35, auto_rtl=False))
        plain = link._target_fields(37.9, 23.7, 40, None)
        self.assertEqual(plain["target"].count(","), 2)
        self.assertEqual(plain["auto_rtl"], "0")
        self.assertEqual(plain["engage"], "0")

    def test_line_ping_pongs(self):
        a = (37.9, 23.7)
        b = _north(*a, 100.0)
        geom = gp.validate_geometry(dict(kind="line", points=[list(a), list(b)], alt=30, speed=10))
        start = gp.position_along(geom, 0)
        mid = gp.position_along(geom, 5)
        end = gp.position_along(geom, 10)
        back = gp.position_along(geom, 20)
        self.assertAlmostEqual(gp._metres(start, a), 0.0, delta=0.05)
        self.assertAlmostEqual(gp._metres(mid, a), 50.0, delta=0.5)
        self.assertAlmostEqual(gp._metres(end, b), 0.0, delta=0.5)
        self.assertAlmostEqual(gp._metres(back, a), 0.0, delta=0.5)

    def test_circle_starts_north_and_keeps_the_radius(self):
        geom = gp.validate_geometry(dict(kind="circle", lat=37.9, lon=23.7,
                                         radius=100, alt=40, speed=10))
        p0 = gp.position_along(geom, 0)
        self.assertAlmostEqual(gp._metres(p0, (37.9, 23.7)), 100.0, delta=0.5)
        self.assertGreater(p0[0], 37.9)
        quarter = 2 * math.pi * 100 / 10 / 4
        p1 = gp.position_along(geom, quarter)
        self.assertAlmostEqual(gp._metres(p1, (37.9, 23.7)), 100.0, delta=0.5)
        self.assertGreater(p1[1], 23.7)

    def test_hosts_never_wider_than_a_24(self):
        hosts = gp.hosts_on("192.168.1.50", 16)
        self.assertEqual(len(hosts), 254)
        self.assertIn("192.168.1.1", hosts)
        self.assertIn("192.168.1.50", hosts)
        self.assertNotIn("192.168.1.0", hosts)
        self.assertNotIn("192.168.1.255", hosts)
        self.assertNotIn("192.168.2.1", hosts)
        self.assertEqual(gp.hosts_on("10.0.0.1", 32), [])

    def test_a_drone_keeps_its_id_when_the_address_changes(self):
        fd, path = tempfile.mkstemp(suffix=".json")
        os.close(fd)
        try:
            book = gp.DroneBook(path)
            book.remember("192.168.1.188", 8080, {"id": "", "name": "jetson"})
            self.assertEqual(book.list()[0]["id"], "ip:192.168.1.188")
            book.remember("192.168.1.188", 8080, {"id": "JETSON99", "name": "jetson"})
            book.remember("10.0.0.9", 8080, {"id": "JETSON99", "name": "jetson"})
            rows = {row["id"]: row for row in book.list()}
            self.assertNotIn("ip:192.168.1.188", rows)
            self.assertEqual(rows["JETSON99"]["ip"], "10.0.0.9")
            self.assertEqual(rows["JETSON99"]["name"], "jetson")
        finally:
            os.remove(path)

    def test_scan_keeps_a_known_drone_and_rotates_failed_addresses(self):
        hosts = ["192.168.1.%d" % i for i in range(1, 11)]
        states = {ip: "FAILED" for ip in hosts}
        states["192.168.1.2"] = "REACHABLE"
        pri, rest, cursor = gp.scan_targets(hosts, states, ["192.168.1.9"], 0, 3)
        self.assertEqual(pri, ["192.168.1.9"])
        self.assertIn("192.168.1.2", rest)
        self.assertNotIn("192.168.1.9", rest)
        first_failed = [ip for ip in rest if states.get(ip) == "FAILED"]
        self.assertEqual(len(first_failed), 3)
        pri2, rest2, cursor2 = gp.scan_targets(hosts, states, ["192.168.1.9"], cursor, 3)
        self.assertEqual(pri2, ["192.168.1.9"])
        second_failed = [ip for ip in rest2 if states.get(ip) == "FAILED"]
        self.assertEqual(len(second_failed), 3)
        self.assertNotEqual(first_failed, second_failed)
        self.assertGreater(cursor2, cursor)
        cold_pri, cold_rest, _ = gp.scan_targets(hosts, {}, ["192.168.1.9"], 0, 3)
        self.assertEqual(cold_pri, ["192.168.1.9"])
        self.assertEqual(len(cold_rest), len(hosts) - 1)

    def test_only_a_drone_that_answers_is_listed(self):
        fd, path = tempfile.mkstemp(suffix=".json")
        os.close(fd)
        try:
            book = gp.DroneBook(path)
            book.remember("192.168.1.188", 8080, {"id": "JETSON99", "name": "jetson"})
            book.remember("10.0.0.9", 8080, {"id": "OTHER", "name": "other"})
            link = gp.Link(book=book)
            orig_nets = gp.iface_networks
            gp.iface_networks = lambda: [("192.168.1.145", 24)]
            try:
                link.found = [{"ip": "192.168.1.188", "port": 8080,
                               "id": "JETSON99", "name": "jetson"}]
                shown = link.live()["drones"]
                self.assertEqual([row["ip"] for row in shown], ["192.168.1.188"])
                self.assertEqual(shown[0]["id"], "JETSON99")
                self.assertTrue(shown[0]["up"])

                link.found = []
                shown = link.live()["drones"]
                self.assertEqual([row["ip"] for row in shown], ["192.168.1.188"])
                self.assertFalse(shown[0]["up"])

                link.host = "10.0.0.9"
                link.connected = True
                link.state_t = time.monotonic()
                shown = link.live()["drones"]
                self.assertEqual([row["ip"] for row in shown], ["10.0.0.9", "192.168.1.188"])
                self.assertEqual(shown[0]["id"], "OTHER")
                self.assertTrue(shown[0]["up"])
                self.assertFalse(shown[1]["up"])
            finally:
                gp.iface_networks = orig_nets

            calls = []

            def fake_scan():
                calls.append(1)
                with link._lock:
                    link.scanning = False

            link._scan = fake_scan
            link.scanning = True
            self.assertFalse(link.discover())
            self.assertEqual(calls, [])
            link.scanning = False
            self.assertTrue(link.discover())
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline and (not calls or link.scanning):
                time.sleep(0.01)
            self.assertEqual(calls, [1])
            self.assertFalse(link.scanning)
            self.assertTrue(link.discover())
        finally:
            os.remove(path)

    def test_a_typed_address_is_kept_and_selected(self):
        fd, path = tempfile.mkstemp(suffix=".json")
        os.close(fd)
        orig = gp.iface_networks
        gp.iface_networks = lambda: [("192.168.1.145", 24)]
        try:
            book = gp.DroneBook(path)
            link = gp.Link(book=book)
            link.add("192.168.1.50")
            self.assertEqual(link.host, "192.168.1.50")
            shown = link.live()["drones"]
            self.assertEqual([row["ip"] for row in shown], ["192.168.1.50"])
            self.assertFalse(shown[0]["up"])
            link.add("192.168.1.50", 8080)
            self.assertEqual([row["ip"] for row in book.list()], ["192.168.1.50"])
            with self.assertRaises(ValueError):
                link.add("not-an-ip")
        finally:
            gp.iface_networks = orig
            os.remove(path)

    def test_hello_identifies_the_drone(self):
        self.assertTrue(gp.is_drone_hello(b'{"service":"seeker-drone","version":1}'))
        self.assertFalse(gp.is_drone_hello(b'{"service":"other"}'))
        self.assertFalse(gp.is_drone_hello(b"not json"))

    def test_bad_geometry_is_rejected(self):
        with self.assertRaises(ValueError):
            gp.validate_geometry(dict(kind="line", points=[[37.9, 23.7]]))
        with self.assertRaises(ValueError):
            gp.validate_geometry(dict(kind="circle", lat=37.9, lon=23.7, radius=1))
        self.assertEqual(gp.parse_ipv4("10.1.2.3"), "10.1.2.3")
        with self.assertRaises(ValueError):
            gp.parse_ipv4("10.1.2")

    def test_target_moves_before_a_drone_is_chosen(self):
        link = gp.Link()
        link.start()
        try:
            link.set_geometry(dict(kind="line", points=[[37.9, 23.7], list(_north(37.9, 23.7, 200))],
                                    alt=40, speed=20))
            time.sleep(0.35)
            first = link.live()["target_now"]
            time.sleep(0.8)
            second = link.live()["target_now"]
            self.assertIsNotNone(first)
            self.assertGreater(gp._metres((first["lat"], first["lon"]),
                                          (second["lat"], second["lon"])), 5)
            self.assertTrue(link.clear()["ok"])
            time.sleep(0.35)
            self.assertIsNone(link.live()["geometry"])
            self.assertIsNone(link.live()["target_now"])
            self.assertTrue(link.fence_op("clear")["ok"])
            self.assertFalse(link.fence_op("on")["ok"])
        finally:
            link.stop()


class _Drone(BaseHTTPRequestHandler):
    cmds = []
    lock = threading.Lock()

    def log_message(self, *_a):
        pass

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path == "/hello":
            self._json(dict(service="seeker-drone", version=1))
        elif path == "/state":
            self._json(dict(linked=True, armed=False, fc_mode="ALT_HOLD",
                            mission=dict(phase="PILOT", position=[37.9, 23.7],
                                         target=dict(state="IDLE", active=False))))
        elif path == "/cmd":
            q = dict(urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query))
            with self.lock:
                self.cmds.append(q)
            self._json(dict(applied=list(q), refused="", linked=True,
                            mission=dict(phase="PILOT", target=dict(state="IDLE"))))
        elif path == "/flights":
            self._json({"days": [
                {"date": "2026-12-01", "flights": [
                    {"n": 2, "name": "flight_2_2026-12-01.html"},
                    {"n": 1, "name": "flight_1_2026-12-01.html"},
                    {"n": 9, "name": "../secret.html"},
                ]},
                {"date": "2026-12-14", "flights": [
                    {"n": 1, "name": "flight_1_2026-12-14.html"},
                ]},
            ]})
        elif path == "/flights/2026-12-14/flight_1_2026-12-14.html":
            body = b"<!DOCTYPE html><title>flight_1_2026-12-14</title><p>plot</p>"
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif path == "/stream":
            body = b"--seekerframe\r\nContent-Type: image/jpeg\r\n\r\n\xff\xd8\xff\xd9\r\n"
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=seekerframe")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_error(404)

    def _json(self, obj):
        body = json.dumps(obj).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


class PlannerHttpTests(unittest.TestCase):
    def setUp(self):
        _Drone.cmds = []
        self.drone = ThreadingHTTPServer(("127.0.0.1", 0), _Drone)
        self.drone.daemon_threads = True
        threading.Thread(target=self.drone.serve_forever, daemon=True).start()
        port = self.drone.server_address[1]
        fd, self.book_path = tempfile.mkstemp(suffix=".json")
        os.close(fd)
        self.link = gp.Link(port=port, book=gp.DroneBook(self.book_path))
        self.link.select("127.0.0.1", port)
        self.link.start()
        self.httpd = gp.make_server(self.link, "127.0.0.1", 0)
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.base = "http://127.0.0.1:%d" % self.httpd.server_address[1]

    def tearDown(self):
        self.link.stop()
        self.httpd.shutdown()
        self.httpd.server_close()
        self.drone.shutdown()
        self.drone.server_close()
        try:
            os.remove(self.book_path)
        except OSError:
            pass

    def _post(self, path, obj):
        req = urllib.request.Request(
            self.base + path, data=json.dumps(obj).encode(),
            headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=3) as resp:
            return json.loads(resp.read())

    def _wait_live(self, timeout=2.0):
        deadline = time.monotonic() + timeout
        last = {}
        while time.monotonic() < deadline:
            last = json.loads(urllib.request.urlopen(self.base + "/api/live", timeout=2).read())
            if last.get("connected"):
                return last
            time.sleep(0.05)
        self.fail("planner did not connect: %r" % last)

    def _wait_cmd(self, key, timeout=2.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with _Drone.lock:
                for q in _Drone.cmds:
                    if key in q:
                        return q
            time.sleep(0.05)
        self.fail("drone never saw %s; got %r" % (key, _Drone.cmds))

    def test_page_and_target_round_trip(self):
        with urllib.request.urlopen(self.base + "/", timeout=2) as resp:
            page = resp.read().decode()
        self.assertIn("Ground planner", page)
        self.assertIn("/api/go", page)
        self.assertIn("/logo.svg", page)
        self.assertIn("Search area", page)
        self.assertIn("The drone searches at", page)
        self.assertIn("Search move", page)
        self.assertIn('id="burger"', page)
        self.assertIn('id="add-ip"', page)
        self.assertIn('id="rtl"', page)
        self.assertIn(">ABORT<", page)
        self.assertIn("Auto-engage", page)
        self.assertIn('id="auto-rtl" type="checkbox" checked', page)
        self.assertIn("Auto RTL", page)
        self.assertIn('id="hit"', page)
        self.assertIn('id="plot"', page)
        self.assertIn('id="plot-close"', page)
        self.assertIn('aria-label="Close"', page)
        self.assertIn(">X<", page)
        self.assertIn("flight-days", page)
        self.assertIn("from this point?", page)
        self.assertIn("Click again to aim the nose.", page)
        self.assertIn("Press Enter to use this arrow.", page)
        self.assertIn("pointFixed", page)
        self.assertIn('e.key !== "Enter"', page)
        self.assertIn("doubleClickZoom.disable()", page)
        self.assertNotIn("drawer-gear", page)
        self.assertNotIn("Settings for", page)
        with urllib.request.urlopen(self.base + "/logo.svg", timeout=2) as logo:
            self.assertEqual(logo.status, 200)
            self.assertIn(b"<svg", logo.read(400))
        live = self._wait_live()
        self.assertTrue(live["connected"])
        self.assertEqual(live["host"], "127.0.0.1")
        drawn = self._post("/api/geometry",
                           dict(kind="point", lat=37.91, lon=23.71, alt=40, speed=8))
        self.assertTrue(drawn["ok"])
        got = self._wait_cmd("target")
        lat, lon, alt = got["target"][0].split(",")
        self.assertAlmostEqual(float(lat), 37.91, places=5)
        self.assertAlmostEqual(float(lon), 23.71, places=5)
        self.assertAlmostEqual(float(alt), 40.0, places=1)
        go = self._post("/api/go", {})
        self.assertTrue(go["ok"], go)
        self._wait_cmd("go")
        abort = self._post("/api/abort", {})
        self.assertTrue(abort["ok"], abort)
        self._wait_cmd("abort")
        with urllib.request.urlopen(self.base + "/camera", timeout=3) as resp:
            chunk = resp.read()
        self.assertIn(b"\xff\xd8", chunk)

    def test_flight_list_is_newest_day_first(self):
        port = self.drone.server_address[1]
        q = urllib.parse.urlencode({"ip": "127.0.0.1", "port": port})
        with urllib.request.urlopen(self.base + "/api/flights?" + q, timeout=3) as resp:
            data = json.loads(resp.read())
        self.assertEqual([day["date"] for day in data["days"]], ["2026-12-14", "2026-12-01"])
        self.assertEqual([item["name"] for item in data["days"][1]["flights"]],
                         ["flight_1_2026-12-01.html", "flight_2_2026-12-01.html"])
        name = data["days"][0]["flights"][0]["name"]
        with urllib.request.urlopen(
                self.base + "/api/flight/2026-12-14/" + name + "?" + q, timeout=3) as resp:
            self.assertIn(b"flight_1_2026-12-14", resp.read())
        for bad in (
            "/api/flight/2026-12-14/flight_1_2026-12-01.html?" + q,
            "/api/flight/..%2F..%2Fetc/flight_1_2026-12-14.html?" + q,
        ):
            with self.assertRaises(urllib.error.HTTPError) as ctx:
                urllib.request.urlopen(self.base + bad, timeout=3)
            self.assertEqual(ctx.exception.code, 404)
        with urllib.request.urlopen(
                self.base + "/api/flights?ip=127.0.0.1/evil&port=80", timeout=3) as resp:
            self.assertEqual(json.loads(resp.read())["days"], [])

    def test_bad_ip_is_refused(self):
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            self._post("/api/drone", dict(ip="not-an-ip"))
        self.assertEqual(ctx.exception.code, 400)


class FlightPublishTests(unittest.TestCase):
    def test_the_arrow_points_at_the_box(self):
        import flight_reconstruction as fr

        level = dict(box=True, ex=0.0, ey=0.0, fw=640, fh=640,
                     roll=0.0, pitch=0.0, yaw=0.0)
        north, east, up = fr._aim_at_box(level)
        self.assertGreater(north, 0.9)
        self.assertAlmostEqual(east, 0.0, places=2)
        self.assertAlmostEqual(up, math.sin(math.radians(15.0)), places=2)
        above = dict(level, ey=-200.0)
        _n, _e, higher = fr._aim_at_box(above)
        self.assertGreater(higher, up)
        right = dict(level, ex=200.0)
        _n, eastward, _u = fr._aim_at_box(right)
        self.assertGreater(eastward, 0.2)
        facing_east = dict(level, yaw=90.0)
        north_e, east_e, up_e = fr._aim_at_box(facing_east)
        self.assertAlmostEqual(north_e, 0.0, places=2)
        self.assertGreater(east_e, 0.9)
        self.assertAlmostEqual(up_e, up, places=2)
        self.assertIsNone(fr._aim_at_box(dict(level, box=False)))

    def test_a_high_box_commands_more_speed_than_a_centered_one(self):
        import flight_reconstruction as fr

        def rows(ey):
            out = []
            for i in range(30):
                out.append(dict(
                    t=i * 0.05, box=True, ex=0.0, ey=ey, fw=640, fh=640,
                    bw=20.0, bh=20.0, roll=0.0, pitch=0.0, yaw=0.0,
                    mode="GUIDED", vn=0.0, ve=0.0, climb=0.0))
            return out

        high = rows(-180.0)
        level = rows(0.0)
        fr._fill_command(high)
        fr._fill_command(level)
        self.assertGreater(high[-1]["cmd"], 4.0)
        self.assertLess(level[-1]["cmd"], 0.5)
        self.assertGreater(high[-1]["cmd"], level[-1]["cmd"] + 1.0)
        chasing = rows(0.0)
        chasing.extend(rows(0.0))
        for i, point in enumerate(chasing):
            point["t"] = i * 0.05
        fr._fill_command(chasing)
        self.assertGreater(chasing[-1]["cmd"], 15.0)

    def test_command_and_flown_paths_integrate_from_the_log(self):
        import flight_reconstruction as fr

        root = tempfile.mkdtemp()
        try:
            path = os.path.join(root, "control_20261216_120000.csv")
            with open(path, "w") as handle:
                handle.write(
                    "t_s,north_m,east_m,alt_m,mode,"
                    "cmd_vn,cmd_ve,cmd_vd,psc_vn,psc_ve,psc_vd\n"
                    "0,0,0,40,GUIDED,2,0,0,1,0,-1\n"
                    "0.5,0.5,0,40.5,GUIDED,2,0,0,1,0,-1\n"
                    "1,1,0,41,GUIDED,2,0,0,1,0,-1\n")
            points = fr.load_document(path)
            self.assertAlmostEqual(points[-1]["cn"], 2.0)
            self.assertAlmostEqual(points[-1]["ce"], 0.0)
            self.assertAlmostEqual(points[-1]["ca"], 40.0)
            self.assertAlmostEqual(points[-1]["fn"], 1.0)
            self.assertAlmostEqual(points[-1]["fe"], 0.0)
            self.assertAlmostEqual(points[-1]["fa"], 41.0)
            bare = os.path.join(root, "control_20261216_130000.csv")
            with open(bare, "w") as handle:
                handle.write("t_s,north_m,east_m,alt_m,mode\n0,0,0,10,GUIDED\n1,1,0,10,GUIDED\n")
            plain = fr.load_document(bare)
            self.assertNotIn("cn", plain[-1])
            self.assertNotIn("fn", plain[-1])
            fr.write_html(points, root, "sample", "psc_sample.html")
            with open(os.path.join(root, "psc_sample.html")) as handle:
                page = handle.read()
            self.assertIn('id="showCmd"', page)
            self.assertIn('id="showFlown"', page)
            self.assertIn("#6d28d9", page)
            self.assertIn("#0f766e", page)
            self.assertIn("viewList", page)
        finally:
            shutil.rmtree(root)

    def test_second_numbers_match_the_slow_scan(self):
        import flight_reconstruction as fr
        points = [{"t": t} for t in (0.0, 0.4, 0.6, 1.2, 2.0, 2.05, 3.4)]
        self.assertEqual(fr.assign_labels(points), fr._assign_labels_scan(points))
        backwards = [{"t": t} for t in (0.0, 2.0, 1.0, 3.0)]
        self.assertEqual(fr.assign_labels(backwards), fr._assign_labels_scan(backwards))
        short = [{"t": 0.0}, {"t": 0.2}, {"t": 0.4}]
        self.assertEqual(fr.assign_labels(short), [1, 2, 3])

    def test_publish_numbers_each_day_and_skips_a_fresh_page(self):
        import flight_reconstruction as fr
        import mjpeg_stream

        root = tempfile.mkdtemp()
        try:
            logs = os.path.join(root, "logs")
            out = os.path.join(root, "by_day")
            os.makedirs(logs)
            good = "t_s,north_m,east_m,alt_m,mode\n0,0,0,10,GUIDED\n1,1,0,11,ACRO\n2,2,0,12,ACRO\n"
            names = (
                "control_20261201_100000.csv",
                "control_20261201_120000.csv",
                "control_20261214_090000.csv",
            )
            for name in names:
                with open(os.path.join(logs, name), "w") as handle:
                    handle.write(good)
            with open(os.path.join(logs, "control_20261214_100000.csv"), "w") as handle:
                handle.write("t_s,north_m,east_m,alt_m\n")
            with open(os.path.join(logs, "notes.csv"), "w") as handle:
                handle.write(good)
            with open(os.path.join(logs, "control_20261106_094200.csv"), "w") as handle:
                handle.write("t_s,mode\n0,STABILIZE\n1,STABILIZE\n")
            first = fr.publish_all(logs, out)
            self.assertEqual([day["date"] for day in first["days"]], ["2026-12-14", "2026-12-01"])
            self.assertEqual([item["name"] for item in first["days"][0]["flights"]],
                             ["flight_1_2026-12-14.html"])
            self.assertEqual(first["days"][0]["flights"][0]["time"], "09:00")
            self.assertEqual([item["time"] for item in first["days"][1]["flights"]],
                             ["10:00", "12:00"])
            cleaned = gp.flight_catalog({"days": [{"date": "2026-12-14", "flights": [
                {"n": 1, "name": "flight_1_2026-12-14.html", "time": "nope"}]}]})
            self.assertNotIn("time", cleaned["days"][0]["flights"][0])
            self.assertEqual([item["name"] for item in first["days"][1]["flights"]],
                             ["flight_1_2026-12-01.html", "flight_2_2026-12-01.html"])
            page_path = os.path.join(out, "2026-12-14", "flight_1", "flight_1_2026-12-14.html")
            copy_path = os.path.join(out, "2026-12-14", "flight_1", "flight_1_2026-12-14.csv")
            link_path = os.path.join(out, "2026-12-14", "flight_1_2026-12-14.html")
            self.assertTrue(os.path.islink(link_path))
            self.assertEqual(os.path.realpath(link_path), os.path.realpath(page_path))
            with open(copy_path) as handle:
                self.assertEqual(handle.read(), good)
            with open(page_path) as handle:
                page = handle.read()
            self.assertIn("#E6B000", page)
            self.assertIn('"mode": "ACRO"', page)
            self.assertIn("#0e7490", page)
            self.assertIn('"vn":', page)
            self.assertIn("p.aim_n", page)
            self.assertIn('if ((p.mode || "") === "ACRO") return;', page)
            self.assertIn("if (over) drawVel(FLIGHT[selected], 2.6);", page)
            self.assertNotIn("noseStep", page)
            self.assertIn("on the point under the cursor", page)
            self.assertIn("Longer is a faster command", page)
            self.assertIn("p.cmd", page)
            self.assertIn("Not on the yellow part", page)
            self.assertFalse(os.path.isdir(os.path.join(out, "2026-12-14", "frames")))
            written = os.path.getmtime(page_path)
            second = fr.publish_all(logs, out)
            self.assertEqual(second["days"], first["days"])
            self.assertEqual(os.path.getmtime(page_path), written)
            self.assertTrue(os.path.isfile(copy_path))
            orig = mjpeg_stream.FLIGHT_ROOT
            mjpeg_stream.FLIGHT_ROOT = __import__("pathlib").Path(out)
            try:
                self.assertEqual(mjpeg_stream.flight_catalog()["days"][0]["date"], "2026-12-14")
                found = mjpeg_stream.flight_file("2026-12-14", "flight_1_2026-12-14.html")
                self.assertIsNotNone(found)
                self.assertIsNone(mjpeg_stream.flight_file("2026-12-14", "flight_1_2026-12-01.html"))
                self.assertIsNone(mjpeg_stream.flight_file("..", "flight_1_2026-12-14.html"))
                self.assertIsNone(mjpeg_stream.flight_file("2026-12-14", "../flight_1_2026-12-14.html"))
            finally:
                mjpeg_stream.FLIGHT_ROOT = orig
        finally:
            import shutil
            shutil.rmtree(root)

    def test_publish_files_the_arm_bin_beside_the_page(self):
        import flight_reconstruction as fr

        root = tempfile.mkdtemp()
        try:
            logs = os.path.join(root, "logs")
            out = os.path.join(root, "by_day")
            bins = os.path.join(root, "fc-bin")
            os.makedirs(logs)
            os.makedirs(bins)
            good = "t_s,north_m,east_m,alt_m,mode\n0,0,0,10,GUIDED\n1,1,0,11,ACRO\n"
            with open(os.path.join(logs, "control_20261222_110247.csv"), "w") as handle:
                handle.write(good)
            near = os.path.join(bins, "fc_20261222_110249.BIN")
            with open(near, "wb") as handle:
                handle.write(b"\xa3\x95near")
            other = os.path.join(bins, "fc_20261222_110303.BIN")
            with open(other, "wb") as handle:
                handle.write(b"\xa3\x95other")
            fr.publish_all(logs, out, bins)
            dest = os.path.join(out, "2026-12-22", "flight_1", "flight_1_2026-12-22.bin")
            self.assertTrue(os.path.isfile(dest))
            self.assertFalse(os.path.exists(near))
            self.assertTrue(os.path.isfile(other))
            with open(dest, "rb") as handle:
                self.assertEqual(handle.read(), b"\xa3\x95near")
            fr.publish_all(logs, out, bins)
            self.assertTrue(os.path.isfile(dest))
            self.assertTrue(os.path.isfile(other))
        finally:
            shutil.rmtree(root)

    def test_publish_copies_the_onboard_video_and_leaves_the_original(self):
        import flight_reconstruction as fr

        root = tempfile.mkdtemp()
        try:
            logs = os.path.join(root, "logs")
            out = os.path.join(root, "by_day")
            video = os.path.join(root, "video")
            os.makedirs(logs)
            os.makedirs(video)
            good = "t_s,north_m,east_m,alt_m,mode\n0,0,0,10,GUIDED\n1,1,0,11,ACRO\n"
            csv_path = os.path.join(logs, "control_20261222_110247.csv")
            with open(csv_path, "w") as handle:
                handle.write(good)
            mp4 = os.path.join(video, "flight_20261222_110200_001.mp4")
            with open(mp4, "wb") as handle:
                handle.write(b"mp4-bytes")
            meta = {
                "video_path": mp4,
                "tracker_log": os.path.join(root, "wasp-tracker.log"),
                "git": "abc",
            }
            with open(os.path.join(logs, "control_20261222_110247.meta.json"), "w") as handle:
                json.dump(meta, handle)
            fr.publish_all(logs, out)
            dest = os.path.join(out, "2026-12-22", "flight_1", "flight_1_2026-12-22.mp4")
            copied_meta = os.path.join(out, "2026-12-22", "flight_1", "flight_1_2026-12-22.meta.json")
            self.assertTrue(os.path.isfile(dest))
            self.assertTrue(os.path.isfile(mp4))
            with open(dest, "rb") as handle:
                self.assertEqual(handle.read(), b"mp4-bytes")
            with open(copied_meta) as handle:
                self.assertEqual(json.load(handle)["video_path"], mp4)
        finally:
            shutil.rmtree(root)

    def test_a_controller_log_lands_in_its_run_and_a_gap_is_not_kept(self):
        import flight_reconstruction as fr
        from datetime import datetime

        noon = datetime(2026, 12, 17, 10, 43, 58)
        later = datetime(2026, 12, 17, 11, 13, 48)
        runs = [(noon, "flight_4"), (later, "flight_5")]
        self.assertEqual(fr.match_bin_flight(noon.timestamp() + 30, runs), "flight_4")
        self.assertEqual(fr.match_bin_flight(later.timestamp() - 20, runs), "flight_5")
        self.assertIsNone(fr.match_bin_flight(0, runs))
        self.assertIsNone(fr.match_bin_flight(later.timestamp() + 40 * 60, runs))

        class Msg:
            def __init__(self, ofs, data):
                self.id = 7
                self.ofs = ofs
                self.count = len(data)
                self.data = data

        class Board:
            def __init__(self, blob, hole):
                self.blob = blob
                self.hole = hole
                self.queue = []
                self.saw_hole = False
                self.ended = 0
                self.target_system = 1
                self.target_component = 1
                self.mav = self

            def log_request_data_send(self, _sys, _comp, _log_id, ofs, count):
                pos = ofs
                end = min(ofs + count, len(self.blob))
                while pos < end:
                    n = min(90, end - pos)
                    if pos == self.hole and not self.saw_hole:
                        self.saw_hole = True
                        pos += n
                        continue
                    self.queue.append(Msg(pos, self.blob[pos:pos + n]))
                    pos += n

            def log_request_end_send(self, _sys, _comp):
                self.ended += 1

            def recv_match(self, type, blocking, timeout):
                if self.queue:
                    return self.queue.pop(0)
                return None

        root = tempfile.mkdtemp()
        try:
            blob = bytes(range(256)) * 2
            board = Board(blob, hole=90)
            dest = os.path.join(root, "fc_00000007.bin")
            self.assertTrue(fr._download_bin(board, 7, len(blob), dest))
            with open(dest, "rb") as handle:
                self.assertEqual(handle.read(), blob)
            self.assertEqual(board.ended, 1)
            self.assertFalse(os.path.exists(dest + ".partial"))

            stuck = Board(blob, hole=90)
            stuck.saw_hole = True
            missing = os.path.join(root, "fc_00000008.bin")
            self.assertFalse(fr._download_bin(stuck, 8, len(blob), missing))
            self.assertFalse(os.path.exists(missing))
            self.assertFalse(os.path.exists(missing + ".partial"))
            self.assertEqual(stuck.ended, 1)

            logs = os.path.join(root, "logs")
            out = os.path.join(root, "by_day")
            os.makedirs(logs)
            with open(os.path.join(logs, "control_20261217_104358.csv"), "w") as handle:
                handle.write("t_s,north_m,east_m,alt_m,mode\n0,0,0,10,GUIDED\n1,1,0,11,GUIDED\n")
            fr.publish_all(logs, out)
            run = os.path.join(out, "2026-12-17", "flight_1")
            kept = os.path.join(run, "fc_00000001.bin")
            with open(kept, "wb") as handle:
                handle.write(b"bin")
            os.remove(os.path.join(logs, "control_20261217_104358.csv"))
            fr.publish_all(logs, out)
            self.assertFalse(os.path.exists(os.path.join(run, "flight_1_2026-12-17.html")))
            with open(kept, "rb") as handle:
                self.assertEqual(handle.read(), b"bin")
        finally:
            shutil.rmtree(root)


if __name__ == "__main__":
    unittest.main()
