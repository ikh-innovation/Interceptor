"""Flight logic on the Jetson: the WiFi target follower, the geofence and
the detection settings saved on the Jetson.

Commands arrive through command() from the HTTP thread; the MAVLink TX thread
calls Mission.cycle() at the send rate.  The target follower flies GUIDED, so
cycle() never returns stick overrides: the pilot's sticks stay with the pilot.
"""
from __future__ import annotations

import json
import math
import os
import threading
from time import perf_counter

from geofence import Geofence, parse_points
from wifi_target import WifiTarget

CONF_DIR = os.path.expanduser("~/.config/wasp")
DETECT_FILE = os.path.join(CONF_DIR, "detection.json")
FENCE_FILE = os.path.join(CONF_DIR, "geofence.json")
DETECT_SAVED = {"follow": bool, "cam": int, "sky": bool, "engine": int}
# Names the gear may write on the flight controller. Values are the FC's units.
FC_PARAMS = {
    "RTL_ALT": (0.0, 12000.0),       # centimetres
    "RTL_SPEED": (0.0, 2000.0),      # centimetres/second, 0 = controller default
    "LAND_SPEED": (30.0, 200.0),     # centimetres/second
}
CAMERA_MOUNT_DEG = 15.0

PHASES = ("PILOT", "FOLLOWING")


def _read_json(path):
    try:
        with open(path) as f:
            d = json.load(f)
    except (OSError, ValueError):
        return {}
    return d if isinstance(d, dict) else {}


def _write_json(path, d):
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(d, f, indent=1)
        os.replace(tmp, path)
        return True
    except OSError:
        return False


def load_detection_defaults(path=DETECT_FILE):
    out = {}
    for k, v in _read_json(path).items():
        if k in DETECT_SAVED:
            try:
                out[k] = DETECT_SAVED[k](v)
            except (TypeError, ValueError):
                pass
    return out


def save_detection_default(key, on, path=DETECT_FILE):
    if key not in DETECT_SAVED:
        return "unknown detection setting"
    d = _read_json(path)
    d[key] = DETECT_SAVED[key](on)
    return "" if _write_json(path, d) else "could not save on the Jetson"


def parse_fc_param(value):
    """(name, number) for a whitelisted flight-controller setting."""
    text = str(value).strip()
    if "=" not in text:
        raise ValueError("param: NAME=value")
    name, raw = text.split("=", 1)
    name = name.strip().upper()
    if name not in FC_PARAMS:
        raise ValueError("param: not a flight setting")
    try:
        num = float(raw)
    except ValueError:
        raise ValueError("param: a number")
    lo, hi = FC_PARAMS[name]
    if not math.isfinite(num) or not (lo <= num <= hi):
        raise ValueError("param: %s must be between %g and %g" % (name, lo, hi))
    return name, num


def command(m, key, value, now=None):
    """Dispatch a command from the ground planner."""
    value = str(value)
    if key == "abort":
        return m.request_abort()
    if key == "rtl":
        return m.request_rtl()
    if key == "param":
        return m.set_fc_param(value)
    if key == "fence":
        return m.set_fence(value)
    if key == "target":
        # target=lat,lon,alt[,heading]. A heading is only sent for a point.
        # Three fields clear any heading left from an earlier point.
        try:
            parts = [part.strip() for part in value.split(",")]
            lat, lon, alt = float(parts[0]), float(parts[1]), float(parts[2])
        except (IndexError, ValueError):
            return "target: lat,lon,alt"
        m.target.set_target(lat, lon, alt)
        if len(parts) >= 4 and parts[3] != "":
            why = m.target.set_look(parts[3])
            if why:
                return why
        else:
            m.target.set_look(None)
        return ""
    if key == "engage":
        return m.target.set_auto_engage(value)
    if key == "auto_rtl":
        return m.target.set_auto_rtl(value)
    if key == "lock_s":
        return m.target.set_lock_s(value)
    if key == "hit":
        return m.target.set_hit_mps(value)
    if key == "go":
        return m.target.request_go()
    if key == "clear":
        m.target.clear_target()
        if m.target.active:
            m.target.request_abort()
        return ""
    raise ValueError("unknown command")


class Mission:
    TARGET_FRESH_S = 0.50

    def __init__(self, mapper, min_conf=0.20, log=(lambda *_args, **_kwargs: None),
                 fence_path=None):
        self.mapper = mapper
        self.min_conf = float(min_conf)
        self.log = log
        self._lock = threading.Lock()
        self.camera_mount_deg = CAMERA_MOUNT_DEG
        self.fence = Geofence()
        self.fence_path = fence_path
        if fence_path:
            self.fence.load(_read_json(fence_path))
        self._fence_state = (None, None)
        self._position = None
        self.target = WifiTarget(log=log)
        self.phase = "PILOT"
        self.phase_t = 0.0
        self.event = ""
        self.event_t = 0.0

    # ---- commands from the ground planner (HTTP thread) ----------------------

    def set_fence(self, value):
        value = str(value).strip()
        with self._lock:
            if self.target.active:
                return "change the geofence while not following"
            if value in ("on", "off"):
                if value == "on" and len(self.fence.points) < 3:
                    return "draw the geofence first"
                self.fence.enabled = value == "on"
            elif value == "clear":
                self.fence.points, self.fence.enabled = [], False
            elif value.startswith("set:"):
                try:
                    self.fence.points = parse_points(json.loads(value[4:]))
                except (ValueError, TypeError) as exc:
                    return str(exc) if str(exc).startswith("geofence") else "geofence: bad points"
                self.fence.enabled = True
            else:
                return "geofence: on, off, clear or set:[[lat,lon],...]"
            if self.fence_path and not _write_json(self.fence_path, self.fence.to_json()):
                return "could not save the geofence on the Jetson"
        return ""

    def request_abort(self):
        """Land on the spot. RTL is request_rtl."""
        if not self.target.active:
            return "not following"
        self.target.request_abort()
        return ""

    def request_rtl(self):
        if not self.target.active:
            return "not following"
        self.target.request_rtl()
        return ""

    def set_fc_param(self, value):
        """Write one whitelisted parameter on the flight controller."""
        try:
            name, num = parse_fc_param(value)
        except ValueError as exc:
            return str(exc)
        fc = getattr(self.mapper, "backend", None) or self.mapper
        if fc is None or not getattr(fc, "linked", False):
            return "no FC link"
        if not hasattr(fc, "set_param") or not fc.set_param(name, num):
            return "the FC did not take %s" % name
        params = getattr(fc, "params", None)
        if isinstance(params, dict):
            params[name] = num
        return ""

    # ---- the cycle (MAVLink TX thread) ---------------------------------------

    def _fc_params(self):
        fc = getattr(self.mapper, "backend", None) or self.mapper
        raw = getattr(fc, "params", None) or {}
        out = {}
        for name in FC_PARAMS:
            if name in raw and raw[name] is not None:
                try:
                    out[name] = float(raw[name])
                except (TypeError, ValueError):
                    pass
        return out

    def _set_phase(self, phase, now, why=""):
        if phase == self.phase:
            return
        self.log(f"[MISSION] {self.phase} -> {phase}" + (f"  ({why})" if why else ""))
        self.phase = phase
        self.phase_t = now

    def _note(self, text, now):
        self.event, self.event_t = text, now
        self.log(f"[MISSION] {text}")

    def cycle(self, now, ctx):
        """One tick from the TX thread."""
        self._position = ctx.get("position")
        self._fence_state = self.fence.check(self._position) if self.fence.points else (None, None)
        # The follower talks to the flight controller, not the commander wrapper.
        fc = getattr(self.mapper, "backend", None) or self.mapper
        self.target.keep_fc(now, fc)
        self.target.cycle(now, self)
        active = self.target.active
        self._set_phase("FOLLOWING" if active else "PILOT", now,
                        self.target.state if active else "")
        return {}

    def snapshot(self, now=None):
        now = perf_counter() if now is None else now
        return dict(
            phase=self.phase, phase_s=round(now - self.phase_t, 1),
            event=self.event,
            event_age=round(now - self.event_t, 1) if self.event_t else None,
            min_conf=self.min_conf,
            fence=dict(self.fence.to_json(), armed=self.fence.armed,
                       inside=self._fence_state[0],
                       edge_m=None if self._fence_state[1] is None else round(self._fence_state[1], 1)),
            camera_mount_deg=self.camera_mount_deg,
            fc_params=self._fc_params(),
            target=self.target.snapshot())
