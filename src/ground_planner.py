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
import re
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
SCAN_TIMEOUT = 0.60
SCAN_PRIORITY_TIMEOUT = 1.50
SCAN_WORKERS = 16
SCAN_WINDOW = 48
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
        raise ValueError("%s must be between %g and %g" % (name, lo, hi))
    if not math.isfinite(x) or not (lo <= x <= hi):
        raise ValueError("%s must be between %g and %g" % (name, lo, hi))
    return x


def _heading(raw):
    """Compass degrees for a point, or None when the drawing has no heading."""
    if not isinstance(raw, dict) or "heading" not in raw:
        return None
    value = raw.get("heading")
    if value is None or value == "":
        return None
    return _num(value, -3600.0, 3600.0, "heading") % 360.0


def validate_geometry(raw):
    if not isinstance(raw, dict):
        raise ValueError("geometry")
    kind = raw.get("kind")
    alt = _num(raw.get("alt", 40), 0.0, 500.0, "altitude")
    speed = _num(raw.get("speed", 8), 0.5, 30.0, "speed")
    if kind == "point":
        point = dict(kind="point", alt=alt, speed=speed,
                     lat=_num(raw.get("lat"), -90, 90, "latitude"),
                     lon=_num(raw.get("lon"), -180, 180, "longitude"))
        heading = _heading(raw)
        if heading is not None:
            point["heading"] = heading
        return point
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
        key = (kind, round(geom["lat"], 7), round(geom["lon"], 7))
        if geom.get("heading") is not None:
            key = key + (round(float(geom["heading"]), 1),)
        return key
    if kind == "circle":
        return (kind, round(geom["lat"], 7), round(geom["lon"], 7),
                round(geom["radius"], 1))
    return (kind, tuple((round(p[0], 7), round(p[1], 7)) for p in geom["points"]))


def parse_ipv4(text):
    text = str(text).strip()
    parts = text.split(".")
    if len(parts) != 4:
        raise ValueError("enter an IPv4 address")
    try:
        nums = [int(p) for p in parts]
    except ValueError:
        raise ValueError("enter an IPv4 address")
    if any(n < 0 or n > 255 for n in nums) or text == "0.0.0.0":
        raise ValueError("enter an IPv4 address")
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


def ip_on_nets(ip, nets):
    """True when `ip` sits on one of the laptop subnets we search."""
    try:
        ip_i = struct.unpack("!I", socket.inet_aton(ip))[0]
    except OSError:
        return False
    for local, prefix in nets:
        try:
            prefix = int(prefix)
            local_i = struct.unpack("!I", socket.inet_aton(local))[0]
        except (OSError, TypeError, ValueError):
            continue
        if prefix >= 31:
            continue
        if prefix < 24:
            prefix = 24
        mask = (0xFFFFFFFF << (32 - prefix)) & 0xFFFFFFFF
        if (ip_i & mask) == (local_i & mask):
            return True
    return False


def network_label():
    """Subnets this laptop will search, one label per network."""
    labels = []
    for ip, prefix in iface_networks():
        prefix = int(prefix)
        if prefix >= 31:
            continue
        if prefix < 24:
            prefix = 24
        ip_i = struct.unpack("!I", socket.inet_aton(ip))[0]
        mask = (0xFFFFFFFF << (32 - prefix)) & 0xFFFFFFFF
        net = socket.inet_ntoa(struct.pack("!I", ip_i & mask))
        label = "%s/%d" % (net, prefix)
        if label not in labels:
            labels.append(label)
    return ", ".join(labels)


def neigh_states():
    """IPv4 neighbour state by address. Empty when `ip` cannot be read."""
    try:
        import subprocess
        out = subprocess.check_output(["ip", "-4", "neigh", "show"], text=True, timeout=2)
    except Exception:
        return {}
    states = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[0].count(".") == 3:
            states[parts[0]] = parts[-1]
    return states


def scan_targets(hosts, states, priority, cursor, window):
    """(priority, others, next_cursor).

    A drone we already know is probed on every pass. Hosts the kernel has
    marked FAILED are retried in a rotating window, so the search does not
    blast the whole subnet every time and pin those entries forever.
    """
    pri, seen = [], set()
    for ip in priority:
        if ip and ip not in seen:
            seen.add(ip)
            pri.append(ip)
    fresh, failed = [], []
    for ip in hosts:
        if not ip or ip in seen:
            continue
        if states.get(ip) == "FAILED":
            failed.append(ip)
        else:
            fresh.append(ip)
    if not failed:
        return pri, fresh, cursor
    n = min(max(1, int(window)), len(failed))
    start = int(cursor) % len(failed)
    chunk = [failed[(start + i) % len(failed)] for i in range(n)]
    return pri, fresh + chunk, start + n


def is_drone_hello(body):
    try:
        data = json.loads(body)
    except (TypeError, ValueError):
        return False
    return isinstance(data, dict) and data.get("service") == "seeker-drone"


_FLIGHT_DAY = re.compile(r"^\d{4}-\d{2}-\d{2}$")
_FLIGHT_NAME = re.compile(r"^flight_\d+_\d{4}-\d{2}-\d{2}\.html$")
_FLIGHT_HOST = re.compile(r"^[A-Za-z0-9.\-]+$")


def flight_url(day, name, ip, port):
    """Drone URL for one flight page, or None when the pieces are not safe."""
    day = str(day or "")
    name = str(name or "")
    ip = str(ip or "")
    if not _FLIGHT_DAY.match(day) or not _FLIGHT_NAME.match(name):
        return None
    if not name.endswith("_" + day + ".html"):
        return None
    if not _FLIGHT_HOST.match(ip):
        return None
    try:
        port = int(port)
    except (TypeError, ValueError):
        return None
    if port < 1 or port > 65535:
        return None
    return "http://%s:%d/flights/%s/%s" % (ip, port, day, name)


def flight_catalog(data):
    """Days newest first. Names that are not flight_N_DATE.html are dropped."""
    if not isinstance(data, dict):
        return {"days": []}
    days = []
    for day in data.get("days") or []:
        if not isinstance(day, dict):
            continue
        date = str(day.get("date") or "")
        if not _FLIGHT_DAY.match(date):
            continue
        flights = []
        for item in day.get("flights") or []:
            if not isinstance(item, dict):
                continue
            name = str(item.get("name") or "")
            if not _FLIGHT_NAME.match(name) or not name.endswith("_" + date + ".html"):
                continue
            try:
                number = int(item.get("n"))
            except (TypeError, ValueError):
                number = len(flights) + 1
            row = {"n": number, "name": name}
            clock = str(item.get("time") or "")
            if re.fullmatch(r"\d{2}:\d{2}", clock):
                row["time"] = clock
            flights.append(row)
        flights.sort(key=lambda item: item["n"])
        if flights:
            days.append({"date": date, "flights": flights})
    days.sort(key=lambda item: item["date"], reverse=True)
    return {"days": days}


def probe_drone(ip, port=DRONE_PORT, timeout=SCAN_TIMEOUT):
    """{ip, id, name} when `ip` is a seeker drone, else None."""
    url = f"http://{ip}:{int(port)}/hello"
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            body = resp.read(4096)
    except Exception:
        return None
    if not is_drone_hello(body):
        return None
    try:
        data = json.loads(body)
    except (TypeError, ValueError):
        data = {}
    if not isinstance(data, dict):
        data = {}
    return {"ip": ip, "id": str(data.get("id") or ""), "name": str(data.get("name") or "")}


BOOK_PATH = os.path.expanduser("~/.config/wasp-planner/drones.json")


class DroneBook:
    """Drones this laptop has seen. The key is the Jetson id, not the IP."""

    def __init__(self, path=BOOK_PATH):
        self.path = path
        self._lock = threading.Lock()
        self.drones = {}
        self._load()

    def _load(self):
        try:
            with open(self.path) as f:
                data = json.load(f)
        except (OSError, ValueError):
            return
        rows = data.get("drones") if isinstance(data, dict) else None
        if not isinstance(rows, list):
            return
        for row in rows:
            if not isinstance(row, dict) or not row.get("id") or not row.get("ip"):
                continue
            try:
                port = int(row.get("port") or DRONE_PORT)
            except (TypeError, ValueError):
                port = DRONE_PORT
            self.drones[str(row["id"])] = {
                "id": str(row["id"]),
                "name": str(row.get("name") or row["ip"]),
                "ip": str(row["ip"]),
                "port": port,
                "seen": str(row.get("seen") or ""),
            }

    def _save(self):
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            tmp = self.path + ".tmp"
            with open(tmp, "w") as f:
                json.dump({"drones": list(self.drones.values())}, f, indent=1)
            os.replace(tmp, self.path)
        except OSError:
            pass

    def remember(self, ip, port, ident=None):
        ident = ident or {}
        did = str(ident.get("id") or "").strip() or ("ip:" + ip)
        name = str(ident.get("name") or "").strip() or ip
        with self._lock:
            if not did.startswith("ip:"):
                for old in [k for k, row in self.drones.items()
                            if k.startswith("ip:") and row.get("ip") == ip]:
                    del self.drones[old]
            current = self.drones.get(did)
            if (current and current.get("ip") == ip and current.get("port") == int(port)
                    and current.get("name") == name):
                return dict(current)
            self.drones[did] = {
                "id": did, "name": name, "ip": ip,
                "port": int(port), "seen": time.strftime("%Y-%m-%dT%H:%M:%S"),
            }
            saved = dict(self.drones[did])
            self._save()
        return saved

    def list(self):
        with self._lock:
            rows = [dict(row) for row in self.drones.values()]
        rows.sort(key=lambda row: row.get("seen") or "", reverse=True)
        return rows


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

    def __init__(self, port=DRONE_PORT, book=None):
        self.port = int(port)
        self.book = book or DroneBook()
        self.host = None
        self.found = []
        self.fence_points = None
        self._fence_dirty = False
        self.scanning = False
        self._scan_started = 0.0
        self._scan_cursor = 0
        self._network = ""
        self._announced = None
        self.connected = False
        self.state = None
        self.state_t = 0.0
        self.error = ""
        self.refused = ""
        self.geometry = None
        self.geom_t0 = 0.0
        self.target_now = None
        self.auto_engage = False
        self.auto_rtl = True
        self.lock_s = 2.0
        self.hit_mps = 35.0
        self._lock = threading.Lock()
        self._stop = False
        self._thread = None
        self._scan_thread = None

    def start(self):
        if self._thread is not None:
            return
        self._stop = False
        with self._lock:
            if not self._network:
                self._network = network_label()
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

    def add(self, ip, port=None):
        """Remember a typed address and connect to it."""
        ip = self.select(ip, port)
        with self._lock:
            port_now = self.port
        ident = {"id": "", "name": ip}
        for row in self.book.list():
            if row.get("ip") == ip and row.get("id") and not str(row["id"]).startswith("ip:"):
                ident = {"id": row["id"], "name": row.get("name") or ip}
                break
        self.book.remember(ip, port_now, ident)
        return ip

    def discover(self):
        """Scan the local network once. Only the Scan button starts this."""
        with self._lock:
            if self.scanning:
                return False
            self.scanning = True
            self._scan_started = time.monotonic()
        self._scan_thread = threading.Thread(target=self._scan, name="planner-scan", daemon=True)
        self._scan_thread.start()
        return True

    def _scan(self):
        own, hosts, seen = set(), [], set()
        for ip, prefix in iface_networks():
            own.add(ip)
            for host in hosts_on(ip, prefix):
                if host not in seen and host not in own:
                    seen.add(host)
                    hosts.append(host)
        label = network_label()
        with self._lock:
            self._network = label or self._network
            last = [hit.get("ip") for hit in self.found]
            cursor = self._scan_cursor
        priority = []
        try:
            priority.extend(row["ip"] for row in self.book.list())
        except Exception:
            pass
        priority.extend(last)
        pri, rest, cursor = scan_targets(
            hosts, neigh_states(), [ip for ip in priority if ip not in own],
            cursor, SCAN_WINDOW)
        with self._lock:
            self._scan_cursor = cursor
        hits = []
        hit_lock = threading.Lock()
        tasks = ([(ip, SCAN_PRIORITY_TIMEOUT) for ip in pri]
                 + [(ip, SCAN_TIMEOUT) for ip in rest])
        if tasks:
            q = queue.Queue()
            for task in tasks:
                q.put(task)

            def worker():
                while True:
                    try:
                        host, timeout = q.get_nowait()
                    except queue.Empty:
                        return
                    hit = probe_drone(host, self.port, timeout=timeout)
                    if not hit:
                        continue
                    with hit_lock:
                        hits.append(hit)
                    self.book.remember(hit["ip"], self.port, hit)

            threads = [threading.Thread(target=worker, daemon=True)
                       for _ in range(min(SCAN_WORKERS, len(tasks)))]
            for t in threads:
                t.start()
            for t in threads:
                t.join()
        hits.sort(key=lambda hit: hit["ip"])
        found = [{"ip": hit["ip"], "port": self.port,
                  "id": hit.get("id") or "", "name": hit.get("name") or ""}
                 for hit in hits]
        announced = tuple(hit["ip"] for hit in found)
        with self._lock:
            self.found = found
            self.scanning = False
            changed = announced != self._announced
            self._announced = announced
        if changed:
            if announced:
                print("[planner] drone at " + ", ".join(announced), flush=True)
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

    def set_options(self, raw):
        """Auto-engage, Auto RTL, the lock time, and the hit-speed ceiling."""
        if not isinstance(raw, dict):
            raise ValueError("options")
        auto = bool(raw.get("auto"))
        auto_rtl = bool(raw.get("auto_rtl", True))
        try:
            lock_s = float(raw.get("lock_s", 2))
            hit = float(raw.get("hit", 35))
        except (TypeError, ValueError):
            raise ValueError("lock time and hit speed are numbers")
        if not (0.5 <= lock_s <= 10) or not (5 <= hit <= 35):
            raise ValueError("lock time 0.5–10 s, hit speed 5–35 m/s")
        with self._lock:
            self.auto_engage = auto
            self.auto_rtl = auto_rtl
            self.lock_s = lock_s
            self.hit_mps = hit
        return dict(auto=auto, auto_rtl=auto_rtl, lock_s=lock_s, hit=hit)

    def _target_fields(self, lat, lon, alt, heading=None):
        with self._lock:
            auto, auto_rtl, lock_s, hit = (
                self.auto_engage, self.auto_rtl, self.lock_s, self.hit_mps)
        target = "%.7f,%.7f,%.1f" % (lat, lon, float(alt))
        if heading is not None:
            target += ",%.1f" % (float(heading) % 360.0)
        return dict(
            target=target,
            engage="1" if auto else "0",
            auto_rtl="1" if auto_rtl else "0",
            lock_s="%.2f" % lock_s,
            hit="%.1f" % hit)

    def clear_geometry(self):
        with self._lock:
            self.geometry = None
            self.target_now = None

    def online_drones(self, found, host, port, connected):
        """Drones on this Wi-Fi. A saved address stays visible even if it is quiet."""
        by_ip = {}
        for row in self.book.list():
            by_ip.setdefault(row["ip"], row)
        rows, seen = [], set()
        for hit in found:
            ip = hit.get("ip")
            if not ip or ip in seen:
                continue
            seen.add(ip)
            saved = dict(by_ip.get(ip) or {})
            rows.append({
                "id": hit.get("id") or saved.get("id") or ("ip:" + ip),
                "name": hit.get("name") or saved.get("name") or ip,
                "ip": ip,
                "port": int(hit.get("port") or saved.get("port") or port),
                "seen": saved.get("seen") or "",
                "up": True,
            })
        if host and host not in seen:
            saved = by_ip.get(host) or {}
            seen.add(host)
            rows.append({
                "id": saved.get("id") or ("ip:" + host),
                "name": saved.get("name") or host,
                "ip": host,
                "port": int(saved.get("port") or port),
                "seen": saved.get("seen") or "",
                "up": bool(connected),
            })
        nets = iface_networks()
        for saved in self.book.list():
            ip = saved.get("ip")
            if not ip or ip in seen or not ip_on_nets(ip, nets):
                continue
            seen.add(ip)
            rows.append({
                "id": saved.get("id") or ("ip:" + ip),
                "name": saved.get("name") or ip,
                "ip": ip,
                "port": int(saved.get("port") or port),
                "seen": saved.get("seen") or "",
                "up": False,
            })
        return rows

    def live(self):
        with self._lock:
            age = None if not self.state_t else round(time.monotonic() - self.state_t, 2)
            now = self.target_now
            fresh = self.connected and age is not None and age < STALE_S
            found = list(self.found)
            host, port = self.host, self.port
            scanning = self.scanning
            network = self._network
            error, refused = self.error, self.refused
            geometry, state = self.geometry, self.state
        return dict(
            host=host, port=port, connected=bool(fresh), age_s=age,
            scanning=scanning, network=network or None, found=found,
            drones=self.online_drones(found, host, port, bool(fresh)),
            error=error or None, refused=refused or None,
            geometry=geometry,
            target_now=(None if now is None else
                        dict(lat=now[0], lon=now[1], alt=now[2])),
            drone=state)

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
            return {"ok": False, "error": "draw a search area first"}
        lat, lon = position_along(geom, elapsed)
        sent = self.send_cmd(**self._target_fields(
            lat, lon, geom["alt"], geom.get("heading")))
        if not sent.get("ok"):
            return sent
        return self.send_cmd(go="1")

    def abort(self):
        """Land on the spot."""
        return self.send_cmd(abort="1")

    def rtl(self):
        """Fly home."""
        return self.send_cmd(rtl="1")

    def setting(self, cmd, value):
        allowed = ("sky", "follow", "cam", "stabilization", "engine", "mode", "param")
        if cmd not in allowed:
            return {"ok": False, "error": "unknown setting"}
        return self.send_cmd(**{cmd: str(value)})

    def clear(self):
        self.clear_geometry()
        with self._lock:
            host = self.host
        if not host:
            return {"ok": True}
        return self.send_cmd(clear="1")

    def arm_fence(self, points):
        try:
            clean = parse_points(points)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        value = "set:" + json.dumps([[p[0], p[1]] for p in clean])
        with self._lock:
            self.fence_points = [[p[0], p[1]] for p in clean]
            self._fence_dirty = True
        sent = self.send_cmd(fence=value)
        if sent.get("ok"):
            with self._lock:
                self._fence_dirty = False
        return sent

    def fence_op(self, op):
        if op not in ("on", "off", "clear"):
            return {"ok": False, "error": "fence: on, off or clear"}
        with self._lock:
            host = self.host
            if op == "clear":
                self.fence_points = None
                self._fence_dirty = False
        if not host:
            if op == "clear":
                return {"ok": True}
            return {"ok": False, "error": "no drone"}
        return self.send_cmd(fence=op)

    def _loop(self):
        while not self._stop:
            t0 = time.monotonic()
            with self._lock:
                host, port = self.host, self.port
                geom = None if self.geometry is None else dict(self.geometry)
                elapsed = t0 - self.geom_t0
            if geom is not None:
                lat, lon = position_along(geom, elapsed)
                alt = float(geom["alt"])
                with self._lock:
                    self.target_now = (lat, lon, alt)
            else:
                lat = lon = alt = None
                with self._lock:
                    self.target_now = None
            if host:
                self._pull(host, port)
                self._push_fence(host)
                if geom is not None:
                    self.send_cmd(**self._target_fields(
                        lat, lon, alt, geom.get("heading")))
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
        self.book.remember(host, port, {
            "id": data.get("drone_id") or "",
            "name": data.get("drone_name") or "",
        })

    def _push_fence(self, host):
        with self._lock:
            dirty, points = self._fence_dirty, self.fence_points
        if not host or not dirty or not points:
            return
        sent = self.send_cmd(fence="set:" + json.dumps(points))
        if sent.get("ok"):
            with self._lock:
                self._fence_dirty = False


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
            elif path == "/logo.svg":
                try:
                    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                           "img", "ikd-logo.svg"), "rb") as f:
                        data = f.read()
                except OSError:
                    data = None
                self._bytes(data, "image/svg+xml", 86400)
            elif path.startswith("/vendor/"):
                name = path[len("/vendor/"):]
                kind = "text/css" if name.endswith(".css") else "application/javascript"
                self._bytes(map_vendor(name), kind, 86400)
            elif path == "/camera":
                self._camera()
            elif path == "/api/flights":
                self._flights()
            elif path.startswith("/api/flight/"):
                self._flight_page()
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
                    ip = link.add(data.get("ip", ""), data.get("port"))
                    self._json({"ok": True, "host": ip})
                elif path == "/api/geometry":
                    clean = link.set_geometry(data)
                    self._json({"ok": True, "geometry": clean})
                elif path == "/api/options":
                    self._json({"ok": True, "options": link.set_options(data)})
                elif path == "/api/go":
                    self._json(link.go())
                elif path == "/api/abort":
                    self._json(link.abort())
                elif path == "/api/rtl":
                    self._json(link.rtl())
                elif path == "/api/setting":
                    self._json(link.setting(str(data.get("cmd") or ""), data.get("value", "")))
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

        def _flight_query(self):
            q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
            ip = (q.get("ip") or [""])[0]
            port = (q.get("port") or ["8080"])[0]
            return ip, port

        def _flights(self):
            ip, port = self._flight_query()
            if flight_url("2000-01-01", "flight_1_2000-01-01.html", ip, port) is None:
                self._json({"days": []})
                return
            url = "http://%s:%d/flights" % (ip, int(port))
            try:
                with urllib.request.urlopen(url, timeout=4) as resp:
                    data = json.loads(resp.read(2_000_000).decode() or "{}")
            except Exception:
                data = {"days": []}
            self._json(flight_catalog(data))

        def _flight_page(self):
            parts = urlparse_path(self.path).split("/")
            if len(parts) != 5:
                self.send_error(404)
                return
            ip, port = self._flight_query()
            url = flight_url(parts[3], parts[4], ip, port)
            if not url:
                self.send_error(404)
                return
            try:
                resp = urllib.request.urlopen(url, timeout=60)
            except Exception:
                self.send_error(502, "flight unavailable")
                return
            try:
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                while True:
                    chunk = resp.read(65536)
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
<link rel="icon" href="/logo.svg">
<style>
:root { --bg:#f3f4f6; --panel:#fff; --line:#e4e7ec; --text:#14161c; --muted:#5e6872;
  --navy:#070835; --wine:#47012D; --ok:#0d7a45; --warn:#8a6412; --bad:#b42318; }
* { box-sizing:border-box; }
html, body { margin:0; height:100%; background:var(--bg); color:var(--text);
  font:14px/1.4 ui-sans-serif, system-ui, sans-serif; }
body { display:flex; flex-direction:column; }
header { display:flex; align-items:center; gap:14px; padding:8px 16px;
  background:var(--panel); border-bottom:1px solid var(--line); }
.logo { height:52px; width:auto; display:block; }
.title h1 { font-size:15px; margin:0; font-weight:650; color:var(--navy); }
#host { display:block; color:var(--muted); font-size:12px; margin-top:1px; }
.head-right { margin-left:auto; display:flex; align-items:center; gap:8px; }
#rescan { border:1px solid var(--line); background:#fff; color:var(--navy); border-radius:999px;
  padding:6px 12px; font:inherit; font-weight:700; cursor:pointer; }
#rescan:hover { background:#f2f3f5; }
#burger { width:40px; height:40px; border:0; background:transparent; padding:8px;
  display:flex; flex-direction:column; justify-content:center; gap:5px; cursor:pointer; }
#burger i { display:block; height:2px; border-radius:2px; background:var(--navy); }
#shade { position:fixed; inset:0; background:#07083555; z-index:2000; display:none; }
#shade.show { display:block; }
#drawer { position:fixed; z-index:2010; top:0; left:0; bottom:0; width:min(380px, 100%);
  background:#fff; border-right:1px solid var(--line); box-shadow:8px 0 32px #0002;
  display:none; flex-direction:column; }
#drawer.show { display:flex; }
.drawer-head { display:flex; align-items:center; gap:8px; padding:14px 16px;
  border-bottom:1px solid var(--line); }
.drawer-head b { font-size:15px; color:var(--navy); }
.drawer-head button { margin-left:auto; border:0; background:transparent; font:inherit;
  cursor:pointer; color:var(--muted); padding:6px 8px; }
.drawer-body { padding:14px 16px; overflow:auto; display:flex; flex-direction:column; gap:10px; }
.add-drone { display:flex; gap:8px; }
.add-drone input { margin:0; flex:1; min-width:0; }
.add-drone button { flex:none; border:0; background:var(--navy); color:#fff;
  border-radius:8px; padding:8px 14px; font-weight:650; }
#drawer-scan { border:1px solid var(--line); background:#fff; color:var(--navy);
  border-radius:8px; padding:8px 12px; font:inherit; font-weight:650; cursor:pointer; }
.drone-block { display:flex; flex-direction:column; gap:6px; }
.drone-block button.pick { text-align:left; border:1px solid var(--line); background:#fff;
  border-radius:10px; padding:8px 10px; cursor:pointer; font:inherit; }
.drone-block button.pick.on { border-color:var(--navy); background:#f4f5fb; }
.drone-block button.pick b { display:block; color:var(--navy); font-weight:650; }
.drone-block button.pick span { display:block; color:var(--muted); font-size:12px; }
.flight-days { display:flex; flex-direction:column; gap:8px; }
.flight-day { border:1px solid var(--line); border-radius:10px; overflow:hidden; background:#fff; }
.flight-day-name { width:100%; text-align:left; border:0; background:#f7f8fb; color:var(--navy);
  font:inherit; font-weight:700; font-size:13px; padding:8px 10px; cursor:pointer; }
.flight-day-name span { float:right; color:var(--muted); font-weight:650; font-size:12px; }
.flight-list { display:flex; flex-direction:column; }
.flight-list[hidden] { display:none !important; }
.flight-file { display:flex; flex-direction:column; align-items:flex-start; gap:1px;
  width:100%; text-align:left; border:0; border-top:1px solid var(--line); background:#fff;
  padding:8px 10px; cursor:pointer; font:inherit; color:var(--text); }
.flight-file b { font-weight:650; color:var(--navy); font-size:13px; }
.flight-file small { color:var(--muted); font-size:11px; }
.flight-file.on { background:#f4f5fb; }
.flight-file:hover { background:#f7f8fb; }
.flight-empty { margin:0; color:var(--muted); font-size:12px; }
#drawer-empty { margin:0; color:var(--muted); font-size:13px; }
#plot { position:absolute; inset:0; z-index:700; display:flex; padding:18px;
  background:#07083533; }
#plot[hidden] { display:none !important; }
.plot-window { flex:1; min-width:0; min-height:0; display:flex; flex-direction:column;
  background:#fff; border:1px solid var(--line); border-radius:14px;
  box-shadow:0 18px 48px #07083555; overflow:hidden; }
.plot-bar { display:flex; align-items:center; gap:12px; padding:8px 8px 8px 14px;
  background:#fff; border-bottom:1px solid var(--line); }
#plot-close { margin-left:auto; width:36px; height:36px; border:0; border-radius:8px;
  background:transparent; color:var(--navy); font:inherit; font-size:18px; font-weight:700;
  line-height:1; cursor:pointer; }
#plot-close:hover { background:#f2f3f5; }
#plot-name { color:var(--navy); font-weight:650; font-size:13px; overflow:hidden;
  text-overflow:ellipsis; white-space:nowrap; }
#plot-frame { flex:1; width:100%; border:0; background:#fff; min-height:0; }
#who { margin:0; color:var(--navy); font-weight:650; }
#status { font-size:11px; font-weight:700; letter-spacing:.06em;
  text-transform:uppercase; padding:5px 10px; border-radius:999px; background:#f6f1e2; color:var(--warn); }
#status.ok { background:#e7f6ee; color:var(--ok); }
#status.bad { background:#fdecec; color:var(--bad); }
main { flex:1; display:flex; min-height:0; position:relative; }
#mapwrap { flex:1; position:relative; min-width:0; }
#map { position:absolute; inset:0; background:#d5dbe3; }
.tools { position:absolute; z-index:500; top:12px; left:50%; transform:translateX(-50%);
  display:flex; flex-wrap:wrap; justify-content:center; gap:4px; max-width:calc(100% - 24px);
  padding:4px; background:#fff; border:1px solid var(--line); border-radius:12px;
  box-shadow:0 8px 24px #0002; }
.tools button, .side button { border:0; background:transparent; color:var(--text);
  border-radius:8px; padding:7px 10px; cursor:pointer; font:inherit; }
.tools button.on { background:var(--navy); color:#fff; font-weight:650; }
.tools button:hover, .quiet button:hover, #connect:hover { background:#f2f3f5; }
.tools button.on:hover { background:var(--navy); }
.legend { position:absolute; z-index:500; left:12px; bottom:12px; display:flex; align-items:center;
  gap:6px; background:#fff; border:1px solid var(--line); border-radius:8px; padding:6px 10px;
  font-size:12px; color:var(--navy); }
.legend i { width:10px; height:10px; border-radius:50%; background:#e0a106; display:block; }
.search-tip { font-weight:650; }
#hint { position:absolute; z-index:500; left:50%; bottom:16px; transform:translateX(-50%);
  background:var(--navy); color:#fff; padding:7px 14px; border-radius:999px; display:none;
  font-size:13px; max-width:90%; text-align:center; }
#ask { position:absolute; z-index:700; left:50%; bottom:22px; transform:translateX(-50%);
  width:min(320px, calc(100% - 24px)); background:#fff; border:1px solid var(--line); border-radius:14px;
  box-shadow:0 16px 40px #0003; padding:16px; text-align:center; display:none; }
#ask.show { display:block; }
#ask p { margin:0 0 12px; font-weight:700; color:var(--navy); }
#ask .ask-row { display:flex; gap:8px; }
#ask button { flex:1; border-radius:8px; padding:8px 10px; font-weight:700; cursor:pointer; font:inherit; }
#ask-yes { background:var(--navy); color:#fff; }
#ask-no { background:#f2f3f5; color:var(--text); }
aside { width:480px; background:var(--panel); border-left:1px solid var(--line);
  display:flex; flex-direction:column; min-height:0; }
.side { padding:16px; overflow:auto; display:flex; flex-direction:column; gap:14px; }
h2 { margin:0 0 8px; font-size:11px; font-weight:700; letter-spacing:.08em;
  text-transform:uppercase; color:var(--muted); }
label { display:block; color:var(--muted); font-size:12px; }
input { width:100%; margin-top:4px; background:#fff; color:var(--text); border:1px solid var(--line);
  border-radius:8px; padding:8px 10px; font:inherit; }
input:focus, select:focus { outline:2px solid #d9d6ea; border-color:var(--navy); }
select { width:100%; margin-top:4px; background:#fff; color:var(--text);
  border:1px solid var(--line); border-radius:8px; padding:8px 10px; font:inherit; }
.row { display:flex; gap:8px; }
.row > label { flex:1; }
.check { display:flex; align-items:center; gap:8px; margin:8px 0 4px; font-weight:650;
  color:var(--navy); font-size:14px; cursor:pointer; white-space:nowrap; }
.check input { width:16px; height:16px; margin:0; flex:none; accent-color:var(--navy); }
.fine { color:var(--muted); font-size:12px; margin:6px 0 0; }
.inline { display:flex; gap:8px; align-items:flex-end; }
.inline input { flex:1; }
#connect { background:var(--navy); color:#fff; border-radius:8px; padding:8px 12px; font-weight:650; }
#connect:hover { background:#16184a; }
.camwrap { position:relative; width:100%; height:448px; flex:0 0 auto; border-radius:12px; overflow:hidden;
  background:#0e1014; border:1px solid var(--line); }
#cam { width:100%; height:100%; object-fit:contain; background:#000; }
#cam[hidden], #cam-empty[hidden] { display:none !important; }
#cam-empty { position:absolute; inset:0; display:flex; align-items:center; justify-content:center;
  color:#9aa3ad; font-size:13px; }
#armed { display:none; text-align:center; font-weight:750; letter-spacing:.08em; color:#fff;
  background:var(--bad); border-radius:8px; padding:6px; }
#armed.show { display:block; }
.actions { display:flex; gap:8px; }
.actions button { flex:1; font-size:15px; font-weight:750; padding:12px 8px; border-radius:10px; color:#fff; }
#go { background:var(--ok); } #rtl { background:var(--navy); } #abort { background:var(--bad); }
#go:disabled, #rtl:disabled, #abort:disabled { opacity:1; background:#eef0f3; color:#98a2ad; cursor:default; }
#aim { margin:8px 0 0; color:var(--muted); font-size:12px; }
.quiet { display:flex; gap:14px; }
.quiet button { padding:0; color:var(--muted); text-decoration:underline; text-underline-offset:3px; }
.err { color:var(--bad); min-height:1.2em; margin:0; font-size:13px; }
.stats { display:grid; grid-template-columns:1fr 1fr; gap:8px 12px; margin:0; }
.stats div { display:flex; flex-direction:column; gap:1px; }
.stats span { color:var(--muted); font-size:11px; text-transform:uppercase; letter-spacing:.04em; }
.stats b { font-weight:650; }
@media (max-width: 860px) {
  main { flex-direction:column; }
  #mapwrap { min-height:48vh; }
  aside { width:auto; max-height:52vh; border-left:0; border-top:1px solid var(--line); }
  .tools { top:8px; padding:2px; gap:2px; }
  .tools button { padding:6px 8px; font-size:13px; }
}
</style>
</head><body>
<div id="shade"></div>
<div id="drawer">
  <div class="drawer-head">
    <b id="drawer-title">Drones</b>
    <button type="button" id="drawer-close" aria-label="Close">Close</button>
  </div>
  <div class="drawer-body" id="drawer-list">
    <button type="button" id="drawer-scan">Scan this network</button>
    <form id="add-drone" class="add-drone">
      <input id="add-ip" type="text" inputmode="decimal" placeholder="192.168.1.188"
             autocomplete="off" spellcheck="false" aria-label="Drone IP">
      <button type="submit">Add</button>
    </form>
    <p id="drawer-empty">No drone on this network.</p>
    <div id="drawer-drones"></div>
  </div>
</div>
<header>
  <button type="button" id="burger" aria-label="Drones"><i></i><i></i><i></i></button>
  <img class="logo" src="/logo.svg" alt="IKnowHow Defence">
  <div class="title">
    <h1>Ground planner</h1>
    <span id="host">Port 8080 on this network</span>
  </div>
  <div class="head-right">
    <button type="button" id="rescan">Scan</button>
    <span id="status" class="warn">no drone</span>
  </div>
</header>
<main>
  <div id="mapwrap">
    <div id="map"></div>
    <div class="tools">
      <button type="button" data-tool="point">Point</button>
      <button type="button" data-tool="line">Line</button>
      <button type="button" data-tool="circle">Circle</button>
      <button type="button" data-tool="fence">Fence</button>
      <button type="button" id="cache">Cache map</button>
    </div>
    <div id="ask">
      <p id="ask-text">Finish this drawing?</p>
      <div class="ask-row">
        <button type="button" id="ask-yes">Yes</button>
        <button type="button" id="ask-no">No</button>
      </div>
    </div>
    <div class="legend"><i></i>Search move</div>
    <div id="hint"></div>
    <div id="plot" hidden>
      <div class="plot-window">
        <div class="plot-bar">
          <span id="plot-name"></span>
          <button type="button" id="plot-close" aria-label="Close">X</button>
        </div>
        <iframe id="plot-frame" title="Flight"></iframe>
      </div>
    </div>
  </div>
  <aside><div class="side">
    <div class="camwrap">
      <img id="cam" alt="" hidden>
      <div id="cam-empty">No camera</div>
    </div>
    <section>
      <h2>Drone</h2>
      <p id="who">Open the menu to choose a drone.</p>
    </section>
    <section>
      <h2>Search area</h2>
      <div class="row">
        <label>Altitude m
          <input id="alt" type="number" value="40" min="0" max="500">
        </label>
        <label>Speed m/s
          <input id="speed" type="number" value="8" min="0.5" max="30" step="0.5">
        </label>
      </div>
      <p id="aim">The drone searches at 40 m.</p>
      <label class="check"><input id="auto" type="checkbox"> Auto-engage</label>
      <label class="check"><input id="auto-rtl" type="checkbox" checked> Auto RTL</label>
      <div class="row">
        <label>Lock s
          <input id="lock" type="number" value="2" min="0.5" max="10" step="0.5">
        </label>
        <label>Hit m/s
          <input id="hit" type="number" value="35" min="5" max="35" step="1">
        </label>
      </div>
      <p class="fine">Off: look at the box and hold. On: the lock time is spent centering the box, including a target above the camera, then it chases and holds the box on the crosshair. The nose only pitches as far as the box can stay in the frame. Hit speed is the chase ceiling, from 5 to 35 m/s. Auto RTL, ticked unless you clear it: once the chase has started, a box gone for 3 seconds flies home. Unticked, that loss returns to the search.</p>
    </section>
    <div id="armed">Armed</div>
    <div class="actions">
      <button type="button" id="go" disabled>GO</button>
      <button type="button" id="rtl" disabled>RTL</button>
      <button type="button" id="abort" disabled>ABORT</button>
    </div>
    <div class="quiet">
      <button type="button" id="clear">Clear search</button>
      <button type="button" id="fence-clear">Clear fence</button>
    </div>
    <p class="err" id="err"></p>
    <div class="stats" id="meta"></div>
  </div></aside>
</main>
<script>
var map = L.map("map", {zoomControl:true}).setView([37.90, 23.70], 15);
L.tileLayer("/tiles/{z}/{y}/{x}", {maxZoom:19, maxNativeZoom:18, attribution:"Esri"}).addTo(map);
var drone = L.circleMarker([37.90, 23.70], {radius:7, color:"#7eb6ff", weight:2, fillColor:"#7eb6ff", fillOpacity:0.9});
var home = L.circleMarker([37.90, 23.70], {radius:5, color:"#3dd68c", weight:2, fillOpacity:0.3});
var searchMove = L.circleMarker([37.90, 23.70], {radius:8, color:"#e0a106", weight:2, fillColor:"#e0a106", fillOpacity:0.95});
searchMove.bindTooltip("Search move", {permanent:true, direction:"right", offset:[8, 0], className:"search-tip"});
var pathLayer = L.layerGroup().addTo(map);
var fenceGroup = L.layerGroup().addTo(map);
var draftLayer = L.layerGroup().addTo(map);
var tool = null, draft = [], circleAt = null, circleR = null, localFence = null, centered = false, camOn = false;
var geom = null, listKey = "", flightTick = 0, pointHeading = 0, pointFixed = false, flightOpen = {};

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
function sayAim() {
  var n = Number(document.getElementById("alt").value);
  document.getElementById("aim").textContent = isFinite(n)
    ? ("The drone searches at " + n.toFixed(0) + " m.")
    : "Enter an altitude in metres.";
}
function pushNumbers() {
  sayAim();
  if (!geom || !isFinite(alt()) || !isFinite(speed())) return;
  var body = JSON.parse(JSON.stringify(geom));
  body.alt = alt();
  body.speed = speed();
  post("/api/geometry", body).then(showErr);
}
function pushOptions() {
  post("/api/options", {
    auto: document.getElementById("auto").checked,
    auto_rtl: document.getElementById("auto-rtl").checked,
    lock_s: Number(document.getElementById("lock").value || 2),
    hit: Number(document.getElementById("hit").value || 35)
  }).then(showErr);
}
document.getElementById("auto").addEventListener("change", pushOptions);
document.getElementById("auto-rtl").addEventListener("change", pushOptions);
document.getElementById("lock").addEventListener("change", pushOptions);
document.getElementById("hit").addEventListener("change", pushOptions);
function hideAsk() { document.getElementById("ask").classList.remove("show"); }
function showAsk(text) {
  document.getElementById("ask-text").textContent = text;
  document.getElementById("ask").classList.add("show");
}
function padHeading(deg) {
  var n = Math.round(((deg % 360) + 360) % 360);
  var s = String(n);
  while (s.length < 3) s = "0" + s;
  return s;
}
function lookAsk(deg) {
  return "Look " + padHeading(deg) + "° from this point?";
}
function headingOf(from, to) {
  if (dist(from, to) < 8) return null;
  var lat0 = from.lat * Math.PI / 180;
  var north = (to.lat - from.lat) * Math.PI / 180 * 6371000;
  var east = (to.lng - from.lng) * Math.PI / 180 * 6371000 * Math.cos(lat0);
  return (Math.atan2(east, north) * 180 / Math.PI + 360) % 360;
}
function arrowLatLng(from, headingDeg, metres) {
  var br = headingDeg * Math.PI / 180;
  var lat = from.lat;
  var dlat = metres * Math.cos(br) / 111320;
  var dlon = metres * Math.sin(br) / (111320 * Math.max(0.2, Math.cos(lat * Math.PI / 180)));
  return L.latLng(lat + dlat, from.lng + dlon);
}
function addArrow(layer, from, headingDeg) {
  var tip = arrowLatLng(from, headingDeg, 60);
  var back = arrowLatLng(from, headingDeg, 46);
  var left = arrowLatLng(back, headingDeg - 90, 6);
  var right = arrowLatLng(back, headingDeg + 90, 6);
  layer.addLayer(L.polyline([from, tip], {color:"#070835", weight:3}));
  layer.addLayer(L.polygon([tip, left, right], {color:"#070835", weight:1, fillColor:"#070835", fillOpacity:1}));
}
function dropDraft() {
  draft = []; circleAt = null; circleR = null; pointHeading = 0; pointFixed = false;
  paintDraft(); hideAsk(); hint("");
}
function maybeAsk() {
  if (tool === "point" && draft.length === 1) showAsk(lookAsk(pointHeading));
  else if (tool === "line" && draft.length >= 2) showAsk("Use this search path?");
  else if (tool === "circle" && circleAt && circleR) showAsk("Use this search area?");
  else if (tool === "fence" && draft.length >= 3) showAsk("Close this fence?");
  else hideAsk();
}
function paintDraft() {
  draftLayer.clearLayers();
  if (tool === "fence" && draft.length >= 3) {
    draftLayer.addLayer(L.polygon(draft, {color:"#47012D", weight:2, fillColor:"#47012D", fillOpacity:0.12}));
  } else if (draft.length) {
    draftLayer.addLayer(L.polyline(draft, {color: tool === "fence" ? "#47012D" : "#e0a106", weight:3, dashArray:"6 6"}));
  }
  draft.forEach(function(p){ draftLayer.addLayer(L.circleMarker(p, {radius:4, color:"#fff", fillColor:"#fff", fillOpacity:1})); });
  if (tool === "point" && draft.length === 1) addArrow(draftLayer, draft[0], pointHeading);
  if (circleAt) draftLayer.addLayer(L.circleMarker(circleAt, {radius:5, color:"#e0a106", fillColor:"#e0a106", fillOpacity:0.9}));
  if (circleAt && circleR) {
    draftLayer.addLayer(L.circle(circleAt, {radius:circleR, color:"#e0a106", weight:2, fillOpacity:0.06}));
  }
}
function toolHint() {
  hint(tool === "point" ? "Click a point, then click again to aim the nose" :
       tool === "line" ? "Click the search path" :
       tool === "circle" ? "Click the centre of the search area, then the edge" :
       tool === "fence" ? "Click the fence corners" : "");
}
document.querySelectorAll(".tools button[data-tool]").forEach(function(b){
  b.addEventListener("click", function(){
    tool = b.getAttribute("data-tool");
    dropDraft();
    if (tool === "point") map.doubleClickZoom.disable();
    else map.doubleClickZoom.enable();
    document.querySelectorAll(".tools button[data-tool]").forEach(function(x){ x.classList.toggle("on", x === b); });
    toolHint();
  });
});
function acceptShape(j) {
  showErr(j);
  if (j && j.ok) {
    if (j.geometry) geom = j.geometry;
    dropDraft();
  }
}
function confirmAsk() {
  var pts = draft.map(function(p){ return [p.lat, p.lng]; });
  if (tool === "point" && draft.length === 1) {
    if (!pointFixed) {
      hint("Click again to aim the nose.");
      return;
    }
    post("/api/geometry", {kind:"point", lat:pts[0][0], lon:pts[0][1], alt:alt(), speed:speed(), heading: pointHeading}).then(acceptShape);
  } else if (tool === "line" && draft.length >= 2) {
    post("/api/geometry", {kind:"line", points:pts, alt:alt(), speed:speed()}).then(acceptShape);
  } else if (tool === "circle" && circleAt && circleR) {
    post("/api/geometry", {kind:"circle", lat:circleAt.lat, lon:circleAt.lng, radius:circleR, alt:alt(), speed:speed()}).then(acceptShape);
  } else if (tool === "fence" && draft.length >= 3) {
    post("/api/fence", {points:pts}).then(function(j){
      if (j && (j.ok || j.error === "no drone")) {
        localFence = pts;
        dropDraft();
        fenceLayer([]);
        showErr({});
        if (!j.ok) hint("Fence is drawn here. It is sent when the drone is connected.");
      } else showErr(j);
    });
  }
}
document.getElementById("ask-yes").addEventListener("click", confirmAsk);
document.addEventListener("keydown", function(e) {
  if (e.key !== "Enter") return;
  var tag = e.target && e.target.tagName;
  if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT") return;
  if (!document.getElementById("ask").classList.contains("show")) return;
  e.preventDefault();
  confirmAsk();
});
document.getElementById("ask-no").addEventListener("click", function(){
  dropDraft();
  toolHint();
});
function cacheHint(s) {
  if (!s || !s.total) { hint("Caching the map around the screen"); return; }
  hint(s.running ? ("Caching map " + s.done + " / " + s.total) : "Map cache is ready");
}
document.getElementById("cache").addEventListener("click", function(){
  var c = map.getCenter();
  fetch("/api/prefetch?lat=" + c.lat + "&lon=" + c.lng).then(function(r){ return r.json(); }).then(cacheHint);
  if (window._cacheTimer) clearInterval(window._cacheTimer);
  window._cacheTimer = setInterval(function(){
    fetch("/api/prefetch").then(function(r){ return r.json(); }).then(function(s){
      cacheHint(s);
      if (s && !s.running) clearInterval(window._cacheTimer);
    });
  }, 1000);
});
map.on("click", function(e){
  if (!tool) return;
  if (tool === "point") {
    if (draft.length === 1) {
      var aim = headingOf(draft[0], e.latlng);
      if (aim == null) {
        hint("Click farther from the point to aim the nose.");
        return;
      }
      pointHeading = aim;
      pointFixed = true;
      paintDraft();
      showAsk(lookAsk(pointHeading));
      hint("Press Enter to use this arrow.");
      return;
    }
    draft = [e.latlng];
    pointHeading = 0;
    pointFixed = false;
    paintDraft();
    showAsk(lookAsk(pointHeading));
    hint("Click again to aim the nose.");
    return;
  }
  if (tool === "circle") {
    if (!circleAt || circleR) {
      circleAt = e.latlng; circleR = null; paintDraft(); hideAsk();
      hint("Click the edge of the search area");
      return;
    }
    circleR = Math.max(5, dist(circleAt, e.latlng));
    paintDraft(); maybeAsk();
    return;
  }
  draft.push(e.latlng); paintDraft(); maybeAsk();
});
map.on("mousemove", function(e){
  if (tool !== "point" || draft.length !== 1 || pointFixed) return;
  var next = headingOf(draft[0], e.latlng);
  if (next == null) return;
  pointHeading = next;
  paintDraft();
  if (document.getElementById("ask").classList.contains("show")) {
    document.getElementById("ask-text").textContent = lookAsk(pointHeading);
  }
});
["alt", "speed"].forEach(function(id){
  document.getElementById(id).addEventListener("change", pushNumbers);
});
function openDrawer() {
  document.getElementById("shade").classList.add("show");
  document.getElementById("drawer").classList.add("show");
}
function closeDrawer() {
  document.getElementById("shade").classList.remove("show");
  document.getElementById("drawer").classList.remove("show");
}
document.getElementById("burger").addEventListener("click", openDrawer);
document.getElementById("shade").addEventListener("click", closeDrawer);
document.getElementById("drawer-close").addEventListener("click", closeDrawer);
document.getElementById("plot-close").addEventListener("click", closePlot);
document.getElementById("drawer-scan").addEventListener("click", function(){ fetch("/api/discover"); });
document.getElementById("add-drone").addEventListener("submit", function(ev){
  ev.preventDefault();
  var raw = document.getElementById("add-ip").value.trim();
  if (!raw) return;
  var ip = raw, port = 8080, cut = raw.lastIndexOf(":");
  if (cut > 0 && /^\d+$/.test(raw.slice(cut + 1))) {
    ip = raw.slice(0, cut);
    port = parseInt(raw.slice(cut + 1), 10);
  }
  post("/api/drone", {ip: ip, port: port}).then(function(j){
    showErr(j);
    if (j && j.ok) document.getElementById("add-ip").value = "";
  });
});
function connectDrone(row) {
  post("/api/drone", {ip: row.ip, port: row.port}).then(showErr);
}
function shortId(id) {
  id = String(id || "");
  if (id.indexOf("ip:") === 0) return "address " + id.slice(3);
  return id.length > 10 ? id.slice(-10) : id;
}
function paintDroneList(j) {
  var rows = j.drones || [];
  var key = rows.map(function(d){ return d.id + "@" + d.ip + ":" + (d.port || 8080) + (d.up === false ? "!" : ""); }).join("|");
  var box = document.getElementById("drawer-drones");
  var empty = document.getElementById("drawer-empty");
  empty.hidden = rows.length > 0;
  var net = j.network || "this network";
  empty.textContent = (j.scanning && !rows.length) ? ("Searching " + net + "…") : ("No drone on " + net + ".");
  flightTick += 1;
  var due = (flightTick % 32) === 1;
  if (key !== listKey) {
    listKey = key;
    box.innerHTML = "";
    rows.forEach(function(row){
      var block = document.createElement("div");
      block.className = "drone-block";
      block.setAttribute("data-id", row.id);
      block.setAttribute("data-ip", row.ip);
      block.setAttribute("data-port", row.port || 8080);
      var pick = document.createElement("button");
      pick.type = "button"; pick.className = "pick";
      var name = document.createElement("b");
      var real = row.id && row.id.indexOf("ip:") !== 0;
      name.textContent = (row.name && row.name !== row.ip) ? row.name : row.ip;
      var meta = document.createElement("span");
      meta.textContent = (row.up === false) ? "not answering" : (real ? (shortId(row.id) + " · " + row.ip) : ("port " + (row.port || 8080)));
      pick.appendChild(name); pick.appendChild(meta);
      pick.addEventListener("click", function(){ connectDrone(row); });
      var days = document.createElement("div");
      days.className = "flight-days";
      block.appendChild(pick);
      block.appendChild(days);
      box.appendChild(block);
      loadFlights(block, row);
    });
  } else if (due) {
    Array.prototype.forEach.call(box.children, function(block){
      var ip = block.getAttribute("data-ip");
      var row = null;
      rows.forEach(function(item){ if (item.ip === ip) row = item; });
      if (row) loadFlights(block, row);
    });
  }
  Array.prototype.forEach.call(box.children, function(line){
    var pick = line.querySelector(".pick");
    if (pick) pick.classList.toggle("on", !!(j.connected && line.getAttribute("data-ip") === j.host));
  });
}
function loadFlights(block, row) {
  var days = block.querySelector(".flight-days");
  if (!days || !row.ip || row.up === false) {
    if (days) { days.innerHTML = ""; block.removeAttribute("data-flights"); }
    return;
  }
  var url = "/api/flights?ip=" + encodeURIComponent(row.ip) + "&port=" + encodeURIComponent(row.port || 8080);
  fetch(url).then(function(r){ return r.json(); }).then(function(data){
    if (!block.isConnected) return;
    var sig = JSON.stringify((data && data.days) || []);
    if (block.getAttribute("data-flights") === sig) return;
    block.setAttribute("data-flights", sig);
    paintFlightDays(days, row, data);
  }).catch(function(){});
}
function dayTitle(date) {
  var parts = String(date || "").split("-");
  var months = ["Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec"];
  if (parts.length !== 3) return String(date || "");
  var month = months[Number(parts[1]) - 1] || parts[1];
  return String(Number(parts[2])) + " " + month + " " + parts[0];
}
function flightWhen(flight) {
  return (flight.time && /^\d{2}:\d{2}$/.test(flight.time)) ? flight.time : flight.name;
}
function paintFlightDays(box, row, data) {
  box.innerHTML = "";
  var days = (data && data.days) || [];
  if (!days.length) {
    var note = document.createElement("p");
    note.className = "flight-empty";
    note.textContent = "No flights yet.";
    box.appendChild(note);
    return;
  }
  var openId = document.getElementById("plot").getAttribute("data-flight") || "";
  days.forEach(function(day, index){
    var key = row.ip + "|" + day.date;
    if (!(key in flightOpen)) flightOpen[key] = index === 0;
    var dir = document.createElement("div");
    dir.className = "flight-day";
    var title = document.createElement("button");
    title.type = "button";
    title.className = "flight-day-name";
    title.appendChild(document.createTextNode(dayTitle(day.date)));
    var count = document.createElement("span");
    count.textContent = String((day.flights || []).length);
    title.appendChild(count);
    var list = document.createElement("div");
    list.className = "flight-list";
    list.hidden = !flightOpen[key];
    title.addEventListener("click", function(){
      flightOpen[key] = !flightOpen[key];
      list.hidden = !flightOpen[key];
    });
    (day.flights || []).forEach(function(flight){
      var button = document.createElement("button");
      button.type = "button";
      button.className = "flight-file";
      button.title = flight.name;
      button.setAttribute("data-flight", day.date + "/" + flight.name);
      var strong = document.createElement("b");
      strong.textContent = "Flight " + flight.n;
      var small = document.createElement("small");
      small.textContent = flightWhen(flight);
      button.appendChild(strong);
      button.appendChild(small);
      if (openId === day.date + "/" + flight.name) button.classList.add("on");
      button.addEventListener("click", function(){
        openPlot(row, day.date, flight.name, "Flight " + flight.n);
      });
      list.appendChild(button);
    });
    dir.appendChild(title);
    dir.appendChild(list);
    box.appendChild(dir);
  });
}
function openPlot(row, day, name, label) {
  var frame = document.getElementById("plot-frame");
  var plot = document.getElementById("plot");
  plot.setAttribute("data-flight", day + "/" + name);
  document.getElementById("plot-name").textContent = (label || name) + " · " + dayTitle(day);
  frame.src = "/api/flight/" + encodeURIComponent(day) + "/" + encodeURIComponent(name)
    + "?ip=" + encodeURIComponent(row.ip) + "&port=" + encodeURIComponent(row.port || 8080);
  plot.hidden = false;
  document.querySelectorAll(".flight-file").forEach(function(button){
    button.classList.toggle("on", button.getAttribute("data-flight") === day + "/" + name);
  });
  closeDrawer();
}
function closePlot() {
  var plot = document.getElementById("plot");
  plot.hidden = true;
  plot.removeAttribute("data-flight");
  document.getElementById("plot-frame").src = "about:blank";
  document.getElementById("plot-name").textContent = "";
  document.querySelectorAll(".flight-file.on").forEach(function(button){
    button.classList.remove("on");
  });
}
document.getElementById("go").addEventListener("click", function(){ post("/api/go").then(showErr); });
document.getElementById("rtl").addEventListener("click", function(){ post("/api/rtl").then(showErr); });
document.getElementById("abort").addEventListener("click", function(){ post("/api/abort").then(showErr); });
document.getElementById("clear").addEventListener("click", function(){
  geom = null;
  pathLayer.clearLayers();
  if (map.hasLayer(searchMove)) map.removeLayer(searchMove);
  post("/api/clear").then(showErr);
});
document.getElementById("fence-clear").addEventListener("click", function(){
  localFence = null;
  fenceGroup.clearLayers();
  if (tool === "fence") dropDraft();
  post("/api/fence", {op:"clear"}).then(showErr);
});
document.getElementById("rescan").addEventListener("click", function(){ fetch("/api/discover"); });

function drawGeometry(g) {
  pathLayer.clearLayers();
  if (!g) return;
  if (g.kind === "point") {
    var at = L.latLng(g.lat, g.lon);
    pathLayer.addLayer(L.circleMarker(at, {radius:5, color:"#e0a106", fillColor:"#e0a106", fillOpacity:0.9}));
    if (g.heading != null && isFinite(Number(g.heading))) addArrow(pathLayer, at, Number(g.heading));
  } else if (g.kind === "line") {
    pathLayer.addLayer(L.polyline(g.points, {color:"#e0a106", weight:3}));
  } else if (g.kind === "circle") {
    pathLayer.addLayer(L.circle([g.lat, g.lon], {radius:g.radius, color:"#e0a106", weight:2, fillOpacity:0.06}));
  }
}
function fenceLayer(points) {
  fenceGroup.clearLayers();
  var use = (points && points.length >= 3) ? points : localFence;
  if (!use || use.length < 3) return;
  fenceGroup.addLayer(L.polygon(use, {color:"#47012D", weight:2, fillColor:"#47012D", fillOpacity:0.08}));
}
function tick() {
  fetch("/api/live").then(function(r){ return r.json(); }).then(function(j){
    geom = j.geometry || null;
    var st = document.getElementById("status");
    document.getElementById("host").textContent = j.host ? (j.host + ":" + j.port) : "Port 8080 on this network";
    if (j.connected) { st.textContent = "connected"; st.className = "ok"; }
    else if (j.scanning) { st.textContent = "searching"; st.className = "warn"; }
    else if (j.host) { st.textContent = "lost"; st.className = "bad"; }
    else { st.textContent = "no drone"; st.className = "warn"; }
    paintDroneList(j);
    var d = j.drone || {}, m = d.mission || {}, tgt = (m.target || {});
    var who = document.getElementById("who");
    var net = j.network || "this network";
    if (j.connected) who.textContent = (d.drone_name || j.host) + (d.drone_id ? " · " + shortId(d.drone_id) : "");
    else if (j.scanning && !(j.drones || []).length) who.textContent = "Searching " + net + "…";
    else if ((j.drones || []).length === 1 && j.drones[0].up === false) who.textContent = j.drones[0].ip + " · not answering";
    else if ((j.drones || []).length) who.textContent = "Open the menu to choose a drone.";
    else who.textContent = "No drone on " + net + ".";
    var gps = m.gps || {}, bat = m.battery || {};
    document.getElementById("go").disabled = !(j.connected && j.geometry);
    document.getElementById("rtl").disabled = !j.connected;
    document.getElementById("abort").disabled = !j.connected;
    document.getElementById("armed").className = d.armed ? "show" : "";
    function cell(k, v) { return "<div><span>" + k + "</span><b>" + v + "</b></div>"; }
    function esc(s) { return String(s).replace(/[&<>]/g, function(c){ return {"&":"&amp;","<":"&lt;",">":"&gt;"}[c]; }); }
    var note = tgt.error || j.refused || ((!j.connected && j.error) || "");
    var meta = document.getElementById("meta");
    meta.innerHTML = (!j.drone && !j.connected) ? "" : (
      cell("Follow", esc(tgt.state || "—")) +
      cell("Mode", esc((d.fc_mode || "—") + (d.linked === false ? " · no FC" : ""))) +
      cell("GPS", esc(gps.sats != null ? (gps.sats + " sats" + (gps.ok ? " · ok" : "")) : "—")) +
      cell("Battery", esc(bat.v != null ? (bat.v + " V" + (bat.pct != null ? " · " + bat.pct + "%" : "")) : "—")) +
      cell("Height", esc(m.height_m != null ? (m.height_m + " m") : "—")) +
      (note ? cell("Note", esc(note)) : ""));
    drawGeometry(j.geometry);
    var fence = (m.fence && m.fence.points) || [];
    fenceLayer(fence);
    if (j.target_now) {
      searchMove.setLatLng([j.target_now.lat, j.target_now.lon]).addTo(map);
    } else if (map.hasLayer(searchMove)) {
      map.removeLayer(searchMove);
    }
    var pos = m.position, hm = m.home;
    if (pos) {
      drone.setLatLng(pos).addTo(map);
      if (!centered) { map.setView(pos, Math.max(map.getZoom(), 16)); centered = true; }
    }
    if (hm) home.setLatLng(hm).addTo(map);
    var img = document.getElementById("cam");
    var empty = document.getElementById("cam-empty");
    if (j.connected && !camOn) {
      img.hidden = false; empty.hidden = true;
      img.src = "/camera?t=" + Date.now(); camOn = true;
    }
    if (!j.connected && camOn) {
      camOn = false; img.removeAttribute("src"); img.hidden = true; empty.hidden = false;
    }
  }).catch(function(){});
}
document.getElementById("cam").addEventListener("error", function(){
  if (!camOn) return;
  camOn = false;
  setTimeout(function(){
    if (document.getElementById("status").className !== "ok") return;
    document.getElementById("cam").src = "/camera?t=" + Date.now();
    camOn = true;
  }, 1000);
});
setInterval(tick, 250);
tick();
setTimeout(function(){ map.invalidateSize(); }, 200);
window.addEventListener("resize", function(){ map.invalidateSize(); });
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
        print("[planner] press Scan to look for a drone on port %d" % link.port, flush=True)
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
