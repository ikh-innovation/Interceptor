#!/usr/bin/env python3
"""Laptop ground planner for a Seeker drone on the same Wi-Fi.

Finds the drone's HTTP API (port 8080), draws a point, line or circle on a
map, and sends that moving target to the drone at 5 Hz.  The camera view is
proxied through this process.  GO arms and follows; ABORT returns home.

    python3 src/ground_planner.py
    python3 src/ground_planner.py --drone 192.168.1.50

Then open http://127.0.0.1:9002
"""
from __future__ import annotations

import json
import math
import os
import queue
import socket
import struct
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from geofence import parse_points

EARTH_R = 6_371_000.0
CLIENT = "planner"
DRONE_PORT = 8080
LISTEN_PORT = 9002
SCAN_TIMEOUT = 0.30
SCAN_WORKERS = 64
SEND_PERIOD = 0.20
STALE_S = 2.0

CACHE_DIR = os.path.expanduser(os.environ.get("WASP_MAP_CACHE", "~/.cache/wasp-planner"))
TILE_URL = "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}"
VENDOR = {
    "leaflet.min.js": "https://cdnjs.cloudflare.com/ajax/libs/leaflet/1.9.4/leaflet.min.js",
    "leaflet.min.css": "https://cdnjs.cloudflare.com/ajax/libs/leaflet/1.9.4/leaflet.min.css",
}
_SKIP_IFACE = ("lo", "docker", "br-", "veth", "virbr", "tun", "tap", "zt", "tailscale")


def _metres(a, b):
    lat0 = math.radians(a[0])
    return math.hypot(
        math.radians(b[1] - a[1]) * math.cos(lat0) * EARTH_R,
        math.radians(b[0] - a[0]) * EARTH_R)


def _destination(lat, lon, north_m, east_m):
    dlat = math.degrees(north_m / EARTH_R)
    dlon = math.degrees(east_m / (EARTH_R * max(0.2, math.cos(math.radians(lat)))))
    return lat + dlat, lon + dlon


def position_along(geom, elapsed):
    """(lat, lon) of the target `elapsed` seconds after the path started.

    A line ping-pongs.  A circle orbits clockwise from north.
    """
    elapsed = max(0.0, float(elapsed))
    kind = geom["kind"]
    if kind == "point":
        return float(geom["lat"]), float(geom["lon"])
    if kind == "circle":
        radius = float(geom["radius"])
        speed = max(0.1, float(geom["speed"]))
        ang = (speed / radius) * elapsed
        return _destination(float(geom["lat"]), float(geom["lon"]),
                            radius * math.cos(ang), radius * math.sin(ang))
    if kind != "line":
        raise ValueError("draw a point, a line or a circle")
    pts = [(float(p[0]), float(p[1])) for p in geom["points"]]
    segs = [_metres(a, b) for a, b in zip(pts, pts[1:])]
    total = sum(segs)
    if total < 0.5:
        return pts[0]
    speed = max(0.1, float(geom["speed"]))
    frac = (elapsed % (2.0 * total / speed)) / (2.0 * total / speed)
    dist = (2.0 * frac * total) if frac < 0.5 else (2.0 * (1.0 - frac) * total)
    walked = 0.0
    for i, sl in enumerate(segs):
        if walked + sl >= dist or i == len(segs) - 1:
            sf = 0.0 if sl < 1e-6 else min(1.0, (dist - walked) / sl)
            a, b = pts[i], pts[i + 1]
            return a[0] + sf * (b[0] - a[0]), a[1] + sf * (b[1] - a[1])
        walked += sl
    return pts[-1]


def _num(value, lo, hi, name):
    try:
        x = float(value)
    except (TypeError, ValueError):
        raise ValueError(name)
    if not math.isfinite(x) or not (lo <= x <= hi):
        raise ValueError(name)
    return x


def validate_geometry(raw):
    if not isinstance(raw, dict):
        raise ValueError("geometry")
    kind = raw.get("kind")
    alt = _num(raw.get("alt", 40), 0.0, 500.0, "altitude")
    speed = _num(raw.get("speed", 8), 0.5, 30.0, "speed")
    if kind == "point":
        return dict(kind="point", alt=alt, speed=speed,
                    lat=_num(raw.get("lat"), -90, 90, "latitude"),
                    lon=_num(raw.get("lon"), -180, 180, "longitude"))
    if kind == "circle":
        return dict(kind="circle", alt=alt, speed=speed,
                    lat=_num(raw.get("lat"), -90, 90, "latitude"),
                    lon=_num(raw.get("lon"), -180, 180, "longitude"),
                    radius=_num(raw.get("radius"), 5, 5000, "radius"))
    if kind == "line":
        pts = raw.get("points")
        if not isinstance(pts, list) or len(pts) < 2:
            raise ValueError("a line needs two points")
        if len(pts) > 50:
            raise ValueError("too many points")
        clean = []
        for p in pts:
            try:
                clean.append([_num(p[0], -90, 90, "latitude"),
                              _num(p[1], -180, 180, "longitude")])
            except (TypeError, IndexError, KeyError):
                raise ValueError("latitude")
        return dict(kind="line", alt=alt, speed=speed, points=clean)
    raise ValueError("draw a point, a line or a circle")


def _shape_key(geom):
    kind = geom["kind"]
    if kind == "point":
        return (kind, round(geom["lat"], 7), round(geom["lon"], 7))
    if kind == "circle":
        return (kind, round(geom["lat"], 7), round(geom["lon"], 7),
                round(geom["radius"], 1))
    return (kind, tuple((round(p[0], 7), round(p[1], 7)) for p in geom["points"]))


def parse_ipv4(text):
    text = str(text).strip()
    parts = text.split(".")
    if len(parts) != 4:
        raise ValueError("ip")
    try:
        nums = [int(p) for p in parts]
    except ValueError:
        raise ValueError("ip")
    if any(n < 0 or n > 255 for n in nums) or text == "0.0.0.0":
        raise ValueError("ip")
    return ".".join(str(n) for n in nums)


def hosts_on(ip, prefix):
    """Host addresses of `ip`'s subnet, never wider than a /24."""
    prefix = int(prefix)
    if prefix >= 31:
        return []
    if prefix < 24:
        prefix = 24
    ip_i = struct.unpack("!I", socket.inet_aton(ip))[0]
    mask = (0xFFFFFFFF << (32 - prefix)) & 0xFFFFFFFF
    net = ip_i & mask
    span = 1 << (32 - prefix)
    return [socket.inet_ntoa(struct.pack("!I", net + i)) for i in range(1, span - 1)]


def iface_networks():
    """[(ip, prefix), ...] for real interfaces.  Falls back to one /24."""
    try:
        import subprocess
        out = subprocess.check_output(["ip", "-4", "-j", "addr"], text=True, timeout=2)
        nets = []
        for iface in json.loads(out):
            name = str(iface.get("ifname") or "")
            if name.startswith(_SKIP_IFACE):
                continue
            for addr in iface.get("addr_info") or []:
                if addr.get("family") not in ("inet", 2):
                    continue
                ip = addr.get("local")
                if not ip or ip.startswith("127."):
                    continue
                nets.append((ip, int(addr.get("prefixlen", 24))))
        if nets:
            return nets
    except Exception:
        pass
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("192.168.1.1", 80))
        ip = s.getsockname()[0]
    except OSError:
        ip = None
    finally:
        s.close()
    if ip and not ip.startswith("127."):
        return [(ip, 24)]
    return []


def is_drone_hello(body):
    try:
        data = json.loads(body)
    except (TypeError, ValueError):
        return False
    return isinstance(data, dict) and data.get("service") == "seeker-drone"


def probe_drone(ip, port=DRONE_PORT, timeout=SCAN_TIMEOUT):
    url = f"http://{ip}:{int(port)}/hello"
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            body = resp.read(4096)
    except Exception:
        return None
    return ip if is_drone_hello(body) else None


def _fetch(url, path, timeout=6.0):
    if os.path.exists(path):
        with open(path, "rb") as f:
            return f.read()
    try:
        req = urllib.request.Request(url, headers={"User-Agent": "seeker-ground-planner"})
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            data = resp.read()
    except Exception:
        return None
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".part"
    with open(tmp, "wb") as f:
        f.write(data)
    os.replace(tmp, path)
    return data


def map_tile(z, y, x):
    return _fetch(TILE_URL.format(z=z, y=y, x=x),
                  os.path.join(CACHE_DIR, "tiles", str(z), str(y), f"{x}.jpg"))


def map_vendor(name):
    url = VENDOR.get(name)
    return None if url is None else _fetch(url, os.path.join(CACHE_DIR, "vendor", name))


def _tile_xy(lat, lon, z):
    n = 2 ** z
    x = int((lon + 180.0) / 360.0 * n)
    y = int((1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0 * n)
    return x, y


class Prefetch:
    def __init__(self):
        self.done = self.total = self.failed = 0
        self.running = False
        self._areas = []
        self._lock = threading.Lock()

    def start(self, lat, lon, radius_m=1500.0, zmin=12, zmax=18):
        with self._lock:
            for a in self._areas:
                if math.hypot((a[0] - lat) * 111320,
                              (a[1] - lon) * 111320 * math.cos(math.radians(lat))) < radius_m / 3:
                    return False
            self._areas.append((lat, lon))
        threading.Thread(target=self._run, args=(lat, lon, radius_m, zmin, zmax),
                         daemon=True, name="tile-prefetch").start()
        return True

    def _run(self, lat, lon, radius_m, zmin, zmax):
        dlat = radius_m / 111320.0
        dlon = radius_m / (111320.0 * max(0.1, math.cos(math.radians(lat))))
        jobs = []
        for z in range(zmin, zmax + 1):
            x0, y0 = _tile_xy(lat + dlat, lon - dlon, z)
            x1, y1 = _tile_xy(lat - dlat, lon + dlon, z)
            jobs += [(z, y, x) for y in range(min(y0, y1), max(y0, y1) + 1)
                     for x in range(min(x0, x1), max(x0, x1) + 1)]
        with self._lock:
            self.total += len(jobs)
            self.running = True
        q = queue.Queue()
        for job in jobs:
            q.put(job)

        def worker():
            while True:
                try:
                    z, y, x = q.get_nowait()
                except queue.Empty:
                    return
                ok = map_tile(z, y, x) is not None
                with self._lock:
                    self.done += 1
                    self.failed += 0 if ok else 1

        threads = [threading.Thread(target=worker, daemon=True) for _ in range(6)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        map_vendor("leaflet.min.js")
        map_vendor("leaflet.min.css")
        with self._lock:
            self.running = False

    def status(self):
        with self._lock:
            return dict(done=self.done, total=self.total, failed=self.failed,
                        running=self.running, areas=len(self._areas))


class Link:
    """One drone.  A background thread polls /state and sends the target."""

    def __init__(self, port=DRONE_PORT):
        self.port = int(port)
        self.host = None
        self.found = []
        self.scanning = False
        self.connected = False
        self.state = None
        self.state_t = 0.0
        self.error = ""
        self.refused = ""
        self.geometry = None
        self.geom_t0 = 0.0
        self.target_now = None
        self._lock = threading.Lock()
        self._stop = False
        self._thread = None
        self._scan_thread = None

    def start(self):
        if self._thread is not None:
            return
        self._stop = False
        self._thread = threading.Thread(target=self._loop, name="planner-link", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop = True

    def select(self, ip, port=None):
        ip = parse_ipv4(ip)
        with self._lock:
            self.host = ip
            if port is not None:
                self.port = int(port)
            self.error = ""
            self.connected = False
        return ip

    def discover(self):
        with self._lock:
            if self.scanning:
                return False
            self.scanning = True
        self._scan_thread = threading.Thread(target=self._scan, name="planner-scan", daemon=True)
        self._scan_thread.start()
        return True

    def _scan(self):
        hosts = []
        seen = set()
        for ip, prefix in iface_networks():
            for host in hosts_on(ip, prefix):
                if host not in seen:
                    seen.add(host)
                    hosts.append(host)
        found = []
        if hosts:
            q = queue.Queue()
            for host in hosts:
                q.put(host)

            def worker():
                while True:
                    try:
                        host = q.get_nowait()
                    except queue.Empty:
                        return
                    if probe_drone(host, self.port):
                        found.append(host)

            threads = [threading.Thread(target=worker, daemon=True)
                       for _ in range(min(SCAN_WORKERS, len(hosts)))]
            for t in threads:
                t.start()
            for t in threads:
                t.join()
        found.sort()
        with self._lock:
            self.found = [{"ip": ip, "port": self.port} for ip in found]
            if self.host is None and found:
                self.host = found[0]
            self.scanning = False
        if found:
            print("[planner] drone at " + ", ".join(found), flush=True)
        else:
            print("[planner] no drone answered on port %d" % self.port, flush=True)

    def set_geometry(self, raw):
        clean = validate_geometry(raw)
        with self._lock:
            same = (self.geometry is not None
                    and _shape_key(self.geometry) == _shape_key(clean))
            if same:
                clean_speed = clean.get("speed")
                self.geometry["alt"] = clean["alt"]
                self.geometry["speed"] = clean_speed
                clean = dict(self.geometry)
            else:
                self.geometry = clean
                self.geom_t0 = time.monotonic()
        return clean

    def clear_geometry(self):
        with self._lock:
            self.geometry = None
            self.target_now = None

    def live(self):
        with self._lock:
            age = None if not self.state_t else round(time.monotonic() - self.state_t, 2)
            now = self.target_now
            fresh = self.connected and age is not None and age < STALE_S
            return dict(
                host=self.host, port=self.port, connected=bool(fresh), age_s=age,
                scanning=self.scanning, found=list(self.found),
                error=self.error or None, refused=self.refused or None,
                geometry=self.geometry,
                target_now=(None if now is None else
                            dict(lat=now[0], lon=now[1], alt=now[2])),
                drone=self.state)

    def send_cmd(self, **params):
        with self._lock:
            host, port = self.host, self.port
        if not host:
            return {"ok": False, "error": "no drone"}
        q = {"c": CLIENT}
        q.update({k: v for k, v in params.items() if v is not None})
        url = f"http://{host}:{port}/cmd?{urllib.parse.urlencode(q)}"
        try:
            with urllib.request.urlopen(url, timeout=1.5) as resp:
                body = json.loads(resp.read(1_000_000) or b"{}")
        except urllib.error.HTTPError as exc:
            try:
                body = json.loads(exc.read(4000) or b"{}")
            except Exception:
                body = {"error": "HTTP %s" % exc.code}
            why = body.get("error") or body.get("refused") or ("HTTP %s" % exc.code)
            with self._lock:
                self.refused = why
            return {"ok": False, "error": why}
        except Exception as exc:
            with self._lock:
                self.error = str(exc)
                self.connected = False
            return {"ok": False, "error": str(exc)}
        if not isinstance(body, dict):
            body = {}
        refused = body.get("refused") or ""
        with self._lock:
            self.refused = refused
            self.state = body
            self.state_t = time.monotonic()
            self.connected = True
            self.error = ""
        return {"ok": not refused, "refused": refused or None,
                "applied": body.get("applied") or []}

    def go(self):
        with self._lock:
            geom = None if self.geometry is None else dict(self.geometry)
            elapsed = time.monotonic() - self.geom_t0
            host = self.host
        if not host:
            return {"ok": False, "error": "no drone"}
        if geom is None:
            return {"ok": False, "error": "draw a target first"}
        lat, lon = position_along(geom, elapsed)
        sent = self.send_cmd(target="%.7f,%.7f,%.1f" % (lat, lon, float(geom["alt"])))
        if not sent.get("ok"):
            return sent
        return self.send_cmd(go="1")

    def abort(self):
        return self.send_cmd(abort="1")

    def clear(self):
        self.clear_geometry()
        return self.send_cmd(clear="1")

    def arm_fence(self, points):
        try:
            clean = parse_points(points)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        value = "set:" + json.dumps([[p[0], p[1]] for p in clean])
        return self.send_cmd(fence=value)

    def fence_op(self, op):
        if op not in ("on", "off", "clear"):
            return {"ok": False, "error": "fence: on, off or clear"}
        return self.send_cmd(fence=op)

    def _loop(self):
        while not self._stop:
            t0 = time.monotonic()
            with self._lock:
                host, port = self.host, self.port
                geom = None if self.geometry is None else dict(self.geometry)
                elapsed = t0 - self.geom_t0
            if host:
                self._pull(host, port)
                if geom is not None:
                    lat, lon = position_along(geom, elapsed)
                    alt = float(geom["alt"])
                    with self._lock:
                        self.target_now = (lat, lon, alt)
                    self.send_cmd(target="%.7f,%.7f,%.1f" % (lat, lon, alt))
                else:
                    with self._lock:
                        self.target_now = None
            time.sleep(max(0.0, SEND_PERIOD - (time.monotonic() - t0)))

    def _pull(self, host, port):
        url = f"http://{host}:{port}/state?c={CLIENT}"
        try:
            with urllib.request.urlopen(url, timeout=0.8) as resp:
                data = json.loads(resp.read(1_000_000) or b"{}")
        except Exception as exc:
            with self._lock:
                self.connected = False
                self.error = str(exc)
            return
        if not isinstance(data, dict):
            return
        with self._lock:
            self.state = data
            self.state_t = time.monotonic()
            self.connected = True
            self.error = ""


_PREFETCH = Prefetch()


def _handler(link):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.0"

        def log_message(self, *_a):
            pass

        def do_GET(self):
            path = urlparse_path(self.path)
            if path in ("/", "/index.html"):
                body = HTML_PAGE.encode()
                self._send(200, "text/html; charset=utf-8", body, cache=False)
            elif path == "/api/live":
                self._json(link.live())
            elif path == "/api/discover":
                link.discover()
                self._json(dict(scanning=True, found=link.live()["found"]))
            elif path == "/api/prefetch":
                q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
                try:
                    lat, lon = float(q["lat"][0]), float(q["lon"][0])
                except (KeyError, ValueError, IndexError):
                    lat = lon = None
                if lat is not None and -90 <= lat <= 90 and -180 <= lon <= 180:
                    _PREFETCH.start(lat, lon)
                self._json(_PREFETCH.status())
            elif path.startswith("/tiles/"):
                parts = path.split("/")
                data = None
                if len(parts) == 5 and all(p.isdigit() for p in parts[2:]):
                    data = map_tile(int(parts[2]), int(parts[3]), int(parts[4]))
                self._bytes(data, "image/jpeg", 86400)
            elif path.startswith("/vendor/"):
                name = path[len("/vendor/"):]
                kind = "text/css" if name.endswith(".css") else "application/javascript"
                self._bytes(map_vendor(name), kind, 86400)
            elif path == "/camera":
                self._camera()
            else:
                self.send_error(404)

        def do_POST(self):
            path = urlparse_path(self.path)
            try:
                n = int(self.headers.get("Content-Length") or 0)
            except ValueError:
                n = 0
            if n > 1_000_000:
                self.send_error(413)
                return
            raw = self.rfile.read(n) if n else b"{}"
            try:
                data = json.loads(raw.decode() or "{}")
            except (UnicodeError, ValueError):
                self._json({"ok": False, "error": "bad json"}, 400)
                return
            if not isinstance(data, dict):
                data = {}
            try:
                if path == "/api/drone":
                    ip = link.select(data.get("ip", ""), data.get("port"))
                    self._json({"ok": True, "host": ip})
                elif path == "/api/geometry":
                    clean = link.set_geometry(data)
                    self._json({"ok": True, "geometry": clean})
                elif path == "/api/go":
                    self._json(link.go())
                elif path == "/api/abort":
                    self._json(link.abort())
                elif path == "/api/clear":
                    self._json(link.clear())
                elif path == "/api/fence":
                    op = data.get("op")
                    if op:
                        self._json(link.fence_op(str(op)))
                    else:
                        self._json(link.arm_fence(data.get("points")))
                else:
                    self.send_error(404)
            except ValueError as exc:
                self._json({"ok": False, "error": str(exc)}, 400)

        def _camera(self):
            with link._lock:
                host, port = link.host, link.port
            if not host:
                self.send_error(503, "no drone")
                return
            try:
                resp = urllib.request.urlopen(
                    f"http://{host}:{port}/stream", timeout=8)
            except Exception:
                self.send_error(502, "camera unavailable")
                return
            try:
                ctype = resp.headers.get("Content-Type") or "multipart/x-mixed-replace"
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                while True:
                    chunk = resp.read(16384)
                    if not chunk:
                        break
                    self.wfile.write(chunk)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                resp.close()

        def _json(self, obj, code=200):
            self._send(code, "application/json", json.dumps(obj).encode(), cache=False)

        def _send(self, code, ctype, body, cache=True):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "max-age=86400" if cache else "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(body)

        def _bytes(self, data, ctype, max_age):
            if not data:
                self.send_error(404, "not cached and no internet")
                return
            self._send(200, ctype, data, cache=True)

    return Handler


def urlparse_path(raw):
    return urllib.parse.urlparse(raw).path


def make_server(link, host="127.0.0.1", port=LISTEN_PORT):
    httpd = ThreadingHTTPServer((host, int(port)), _handler(link))
    httpd.daemon_threads = True
    return httpd


HTML_PAGE = r"""<!doctype html>
<html lang="en"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Ground planner</title>
<link rel="stylesheet" href="/vendor/leaflet.min.css">
<script src="/vendor/leaflet.min.js"></script>
<style>
:root { --bg:#0f1419; --panel:#1a212b; --line:#2c3846; --text:#e7eef6; --muted:#93a4b5;
  --ok:#3dd68c; --warn:#f5c451; --bad:#ff5d5d; --accent:#7eb6ff; }
* { box-sizing:border-box; }
html, body { margin:0; height:100%; background:var(--bg); color:var(--text);
  font:14px/1.4 ui-sans-serif, system-ui, sans-serif; }
body { display:flex; flex-direction:column; }
header { display:flex; align-items:center; gap:14px; padding:8px 14px;
  border-bottom:1px solid var(--line); background:var(--panel); }
header h1 { font-size:15px; margin:0; font-weight:650; letter-spacing:.02em; }
#status { margin-left:auto; font-weight:650; }
#status.ok { color:var(--ok); } #status.warn { color:var(--warn); } #status.bad { color:var(--bad); }
main { flex:1; display:flex; min-height:0; }
#mapwrap { flex:1; position:relative; min-width:0; }
#map { position:absolute; inset:0; background:#101820; }
.tools { position:absolute; z-index:500; top:10px; left:52px; display:flex; gap:6px; }
.tools button, .side button, .row button { border:1px solid var(--line); background:#243140;
  color:var(--text); border-radius:8px; padding:7px 10px; cursor:pointer; font:inherit; }
.tools button.on { background:var(--accent); color:#071018; border-color:var(--accent); font-weight:700; }
#hint { position:absolute; z-index:500; left:50%; bottom:14px; transform:translateX(-50%);
  background:#000c; color:#fff; padding:6px 12px; border-radius:999px; display:none; }
aside { width:340px; border-left:1px solid var(--line); background:var(--panel);
  display:flex; flex-direction:column; min-height:0; }
.side { padding:12px; overflow:auto; display:flex; flex-direction:column; gap:10px; }
label { display:block; color:var(--muted); font-size:12px; margin-bottom:3px; }
input { width:100%; background:#0f1419; color:var(--text); border:1px solid var(--line);
  border-radius:8px; padding:7px 8px; font:inherit; }
.row { display:flex; gap:8px; }
.row > div { flex:1; }
img.cam { width:100%; height:180px; object-fit:contain; background:#000; border-radius:8px;
  border:1px solid var(--line); }
.actions { display:flex; gap:8px; }
.actions button { flex:1; font-size:16px; font-weight:750; padding:12px 8px; }
#go { background:#146c43; border-color:#146c43; }
#abort { background:#9f1d1d; border-color:#9f1d1d; }
#go:disabled, #abort:disabled { opacity:.45; cursor:default; }
.meta { color:var(--muted); font-size:12px; white-space:pre-wrap; }
.meta b { color:var(--text); font-weight:650; }
.found button { display:block; width:100%; text-align:left; margin-top:4px; }
.err { color:var(--bad); min-height:1.2em; }
</style>
</head><body>
<header>
  <h1>Ground planner</h1>
  <span id="host">no drone</span>
  <span id="status" class="warn">searching</span>
</header>
<main>
  <div id="mapwrap">
    <div id="map"></div>
    <div class="tools">
      <button type="button" data-tool="point">Point</button>
      <button type="button" data-tool="line">Line</button>
      <button type="button" data-tool="circle">Circle</button>
      <button type="button" data-tool="fence">Fence</button>
      <button type="button" id="finish">Finish</button>
      <button type="button" id="cache">Cache map</button>
    </div>
    <div id="hint"></div>
  </div>
  <aside><div class="side">
    <img class="cam" id="cam" alt="drone camera">
    <div class="row">
      <div><label>Drone IP</label><input id="ip" placeholder="192.168.x.x"></div>
      <div><label>&nbsp;</label><button type="button" id="connect">Connect</button></div>
    </div>
    <div id="found" class="found"></div>
    <div class="row">
      <div><label>Target altitude m AGL</label><input id="alt" type="number" value="40" min="0" max="500"></div>
      <div><label>Speed m/s</label><input id="speed" type="number" value="8" min="0.5" max="30" step="0.5"></div>
    </div>
    <div class="meta" id="aim">The drone flies 15 m below the target altitude, and never below 8 m.</div>
    <div class="actions">
      <button type="button" id="go" disabled>GO</button>
      <button type="button" id="abort" disabled>ABORT</button>
    </div>
    <div class="row">
      <button type="button" id="clear">Clear target</button>
      <button type="button" id="fence-clear">Clear fence</button>
      <button type="button" id="rescan">Scan</button>
    </div>
    <div class="err" id="err"></div>
    <div class="meta" id="meta">Waiting for the drone.</div>
  </div></aside>
</main>
<script>
var map = L.map("map", {zoomControl:true}).setView([37.90, 23.70], 15);
L.tileLayer("/tiles/{z}/{y}/{x}", {maxZoom:19, maxNativeZoom:18, attribution:"Esri"}).addTo(map);
var drone = L.circleMarker([37.90, 23.70], {radius:7, color:"#7eb6ff", weight:2, fillColor:"#7eb6ff", fillOpacity:0.9});
var home = L.circleMarker([37.90, 23.70], {radius:5, color:"#3dd68c", weight:2, fillOpacity:0.3});
var target = L.circleMarker([37.90, 23.70], {radius:8, color:"#f5c451", weight:2, fillColor:"#f5c451", fillOpacity:0.85});
var drawn = L.layerGroup().addTo(map);
var draftLayer = L.layerGroup().addTo(map);
var tool = null, draft = [], circleAt = null, localFence = null, centered = false, camOn = false;

function alt() { return Number(document.getElementById("alt").value || 40); }
function speed() { return Number(document.getElementById("speed").value || 8); }
function dist(a, b) {
  var lat0 = a.lat * Math.PI / 180;
  var dn = (b.lat - a.lat) * Math.PI / 180 * 6371000;
  var de = (b.lng - a.lng) * Math.PI / 180 * 6371000 * Math.cos(lat0);
  return Math.hypot(dn, de);
}
function hint(t) {
  var h = document.getElementById("hint");
  h.style.display = t ? "block" : "none";
  h.textContent = t || "";
}
function post(url, body) {
  return fetch(url, {method:"POST", headers:{"Content-Type":"application/json"},
    body: JSON.stringify(body || {})}).then(function(r){ return r.json(); });
}
function showErr(j) {
  document.getElementById("err").textContent = (j && (j.error || j.refused)) || "";
}
function paintDraft() {
  draftLayer.clearLayers();
  if (draft.length) {
    draftLayer.addLayer(L.polyline(draft, {color: tool === "fence" ? "#ff5d5d" : "#f5c451", dashArray:"6 6"}));
    draft.forEach(function(p){ draftLayer.addLayer(L.circleMarker(p, {radius:4, color:"#fff"})); });
  }
  if (circleAt) draftLayer.addLayer(L.circleMarker(circleAt, {radius:5, color:"#f5c451"}));
}
document.querySelectorAll(".tools button[data-tool]").forEach(function(b){
  b.addEventListener("click", function(){
    tool = b.getAttribute("data-tool");
    draft = []; circleAt = null; paintDraft();
    document.querySelectorAll(".tools button[data-tool]").forEach(function(x){ x.classList.toggle("on", x === b); });
    hint(tool === "point" ? "Click the target point" :
         tool === "line" ? "Click the line, then Finish" :
         tool === "circle" ? "Click the centre, then a point on the edge" :
         "Click the fence corners, then Finish");
  });
});
document.getElementById("finish").addEventListener("click", function(){
  var pts = draft.map(function(p){ return [p.lat, p.lng]; });
  function accept(j) {
    showErr(j);
    if (j && j.ok) { draft = []; circleAt = null; paintDraft(); hint(""); }
  }
  if (tool === "line" && draft.length >= 2) {
    post("/api/geometry", {kind:"line", points:pts, alt:alt(), speed:speed()}).then(accept);
  } else if (tool === "fence" && draft.length >= 3) {
    post("/api/fence", {points:pts}).then(function(j){
      if (j && j.ok) localFence = pts;
      accept(j);
    });
  }
});
document.getElementById("cache").addEventListener("click", function(){
  var c = map.getCenter();
  fetch("/api/prefetch?lat=" + c.lat + "&lon=" + c.lng);
  hint("Caching the map around the screen");
});
map.on("click", function(e){
  if (!tool) return;
  if (tool === "point") {
    post("/api/geometry", {kind:"point", lat:e.latlng.lat, lon:e.latlng.lng, alt:alt(), speed:speed()}).then(showErr);
    return;
  }
  if (tool === "circle") {
    if (!circleAt) { circleAt = e.latlng; paintDraft(); hint("Click the edge of the circle"); return; }
    var r = Math.max(5, dist(circleAt, e.latlng));
    post("/api/geometry", {kind:"circle", lat:circleAt.lat, lon:circleAt.lng, radius:r, alt:alt(), speed:speed()}).then(showErr);
    circleAt = null; paintDraft(); hint("");
    return;
  }
  draft.push(e.latlng); paintDraft();
});
["alt","speed"].forEach(function(id){
  document.getElementById(id).addEventListener("change", function(){
    var aim = Math.max(8, Math.min(alt() - 15, 118));
    document.getElementById("aim").textContent = "The drone aims for about " + aim.toFixed(0) + " m AGL (15 m below the target, between 8 and 118).";
  });
});
document.getElementById("connect").addEventListener("click", function(){
  post("/api/drone", {ip:document.getElementById("ip").value}).then(showErr);
});
document.getElementById("go").addEventListener("click", function(){ post("/api/go").then(showErr); });
document.getElementById("abort").addEventListener("click", function(){ post("/api/abort").then(showErr); });
document.getElementById("clear").addEventListener("click", function(){ post("/api/clear").then(showErr); drawn.clearLayers(); });
document.getElementById("fence-clear").addEventListener("click", function(){
  localFence = null;
  post("/api/fence", {op:"clear"}).then(showErr);
});
document.getElementById("rescan").addEventListener("click", function(){ fetch("/api/discover"); });

function drawGeometry(g) {
  drawn.clearLayers();
  if (!g) return;
  if (g.kind === "point") {
    drawn.addLayer(L.circleMarker([g.lat, g.lon], {radius:4, color:"#f5c451"}));
  } else if (g.kind === "line") {
    drawn.addLayer(L.polyline(g.points, {color:"#f5c451", weight:3}));
  } else if (g.kind === "circle") {
    drawn.addLayer(L.circle([g.lat, g.lon], {radius:g.radius, color:"#f5c451", weight:2, fillOpacity:0.05}));
  }
}
function fenceLayer(points) {
  var use = (points && points.length >= 3) ? points : localFence;
  if (!use || use.length < 3) return;
  drawn.addLayer(L.polygon(use, {color:"#ff5d5d", weight:2, fillOpacity:0.06}));
}
function tick() {
  fetch("/api/live").then(function(r){ return r.json(); }).then(function(j){
    var st = document.getElementById("status");
    var host = j.host ? (j.host + ":" + j.port) : "no drone";
    document.getElementById("host").textContent = host;
    if (j.connected) { st.textContent = "connected"; st.className = "ok"; }
    else if (j.scanning) { st.textContent = "searching"; st.className = "warn"; }
    else if (j.host) { st.textContent = "lost"; st.className = "bad"; }
    else { st.textContent = "no drone"; st.className = "warn"; }
    var box = document.getElementById("found");
    box.innerHTML = "";
    (j.found || []).forEach(function(f){
      var b = document.createElement("button");
      b.type = "button"; b.textContent = f.ip;
      b.addEventListener("click", function(){ post("/api/drone", {ip:f.ip, port:f.port}); });
      box.appendChild(b);
    });
    var d = j.drone || {}, m = d.mission || {}, tgt = (m.target || {});
    var gps = m.gps || {}, bat = m.battery || {};
    document.getElementById("go").disabled = !(j.connected && j.geometry);
    document.getElementById("abort").disabled = !j.connected;
    var lines = [];
    lines.push("phase " + (m.phase || "—") + "   follow " + (tgt.state || "—"));
    lines.push("FC " + (d.fc_mode || "—") + (d.armed ? "  ARMED" : "  disarmed") + (d.linked ? "" : "  (no FC)"));
    lines.push("GPS " + (gps.sats != null ? gps.sats + " sats" : "—") + (gps.ok ? "  ok" : ""));
    lines.push("battery " + (bat.v != null ? bat.v + " V" : "—") + (bat.pct != null ? "  " + bat.pct + "%" : ""));
    lines.push("height " + (m.height_m != null ? m.height_m + " m" : "—"));
    if (tgt.error) lines.push(tgt.error);
    if (j.refused) lines.push(j.refused);
    if (j.error && !j.connected) lines.push(j.error);
    document.getElementById("meta").textContent = lines.join("\n");
    drawGeometry(j.geometry);
    var fence = (m.fence && m.fence.points) || [];
    fenceLayer(fence);
    if (j.target_now) {
      target.setLatLng([j.target_now.lat, j.target_now.lon]).addTo(map);
    } else if (map.hasLayer(target)) {
      map.removeLayer(target);
    }
    var pos = m.position, hm = m.home;
    if (pos) {
      drone.setLatLng(pos).addTo(map);
      if (!centered) { map.setView(pos, Math.max(map.getZoom(), 16)); centered = true; }
    }
    if (hm) home.setLatLng(hm).addTo(map);
    if (j.connected && !camOn) { document.getElementById("cam").src = "/camera?t=" + Date.now(); camOn = true; }
    if (!j.connected) camOn = false;
  }).catch(function(){});
}
document.getElementById("cam").addEventListener("error", function(){
  camOn = false;
  setTimeout(function(){ if (!camOn) { document.getElementById("cam").src = "/camera?t=" + Date.now(); camOn = true; } }, 1000);
});
setInterval(tick, 250);
tick();
setTimeout(function(){ map.invalidateSize(); }, 200);
</script>
</body></html>
"""


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--drone", help="drone IPv4; skip waiting for discovery")
    ap.add_argument("--drone-port", type=int, default=DRONE_PORT)
    ap.add_argument("--host", default="127.0.0.1", help="address this UI binds (default localhost)")
    ap.add_argument("--port", type=int, default=LISTEN_PORT, help="UI port (default 9002)")
    args = ap.parse_args(argv)
    link = Link(port=args.drone_port)
    if args.drone:
        link.select(args.drone, args.drone_port)
        print("[planner] using drone %s:%d" % (link.host, link.port), flush=True)
    else:
        print("[planner] scanning the local /24 for port %d" % link.port, flush=True)
        link.discover()
    link.start()
    httpd = make_server(link, args.host, args.port)
    print("[planner] open http://%s:%d/" % (args.host, httpd.server_address[1]), flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n[planner] stopped", flush=True)
    finally:
        link.stop()
        httpd.shutdown()
        httpd.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
