#!/usr/bin/env python3
"""Path maths and the laptop planner's HTTP proxy, against a fake drone."""
import json
import math
import os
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

import ground_planner as gp


EARTH = gp.EARTH_R


def _north(lat, lon, metres):
    return lat + math.degrees(metres / EARTH), lon


class PathTests(unittest.TestCase):
    def test_point_stays(self):
        geom = gp.validate_geometry(dict(kind="point", lat=37.9, lon=23.7, alt=40, speed=8))
        self.assertEqual(gp.position_along(geom, 0), (37.9, 23.7))
        self.assertEqual(gp.position_along(geom, 12), (37.9, 23.7))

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
        self.assertIn('id="hit"', page)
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

    def test_bad_ip_is_refused(self):
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            self._post("/api/drone", dict(ip="not-an-ip"))
        self.assertEqual(ctx.exception.code, 400)


if __name__ == "__main__":
    unittest.main()
