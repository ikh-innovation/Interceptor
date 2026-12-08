"""The Seeker's flight logic on the Jetson: the test missions (seeker_missions.py),
the geofence and the settings saved on the Jetson.

The phone's commands arrive through phone_command(); the MAVLink TX thread
calls Mission.cycle() at the send rate.  The missions fly GUIDED by MAVLink
commands, so cycle() never returns stick overrides: the pilot's sticks stay
with the pilot and the FC.
"""
from __future__ import annotations

import json
import os
import threading
from time import perf_counter

from geofence import Geofence, parse_points
from seeker_missions import SeekerMissions

CONF_DIR = os.path.expanduser("~/.config/wasp")
DETECT_FILE = os.path.join(CONF_DIR, "detection.json")
FENCE_FILE = os.path.join(CONF_DIR, "geofence.json")
SEEKER_FILE = os.path.join(CONF_DIR, "seeker_missions.json")
DETECT_SAVED = {"follow": bool, "cam": int, "sky": bool, "engine": int}
CAMERA_MOUNT_DEG = 90.0   # the camera is physically fixed at 90 degrees, looking up

PHASES = ("PILOT", "MISSION")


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


def phone_command(m, key, value, now=None):
    value = str(value)
    if key == "msn":
        return m.seeker_command(value)
    if key == "abort":
        return m.request_abort()
    if key == "fence":
        return m.set_fence(value)
    raise ValueError("unknown command")


class Mission:
    TARGET_FRESH_S = 0.50

    def __init__(self, mapper, min_conf=0.20, log=(lambda *_args, **_kwargs: None),
                 fence_path=None, seeker_path=None):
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
        # Seeker test missions (seeker_missions.py): scripted GUIDED flights.
        self.seeker = SeekerMissions(path=seeker_path, log=lambda text: self.log(text), log_dir=getattr(mapper, "log_dir", None)
                                     or os.path.join(os.path.dirname(os.path.abspath(__file__)), "data"))
        self.phase = "PILOT"
        self.phase_t = 0.0
        self.event = ""
        self.event_t = 0.0

    # ---- requests from the phone (HTTP thread) -------------------------------

    def set_fence(self, value):
        value = str(value).strip()
        with self._lock:
            if self.seeker.active:
                return "change the geofence on the ground"
            if value in ("on", "off"):
                # The phone saves or clears a fence; on / off stay for scripts.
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

    def seeker_command(self, value):
        verb = str(value).strip().split(":", 1)[0].lower()
        if verb == "start" and getattr(self.mapper, "armed", False):
            return "start a mission on the ground, disarmed"
        return self.seeker.command(value)

    def request_abort(self):
        if not self.seeker.active:
            return "no mission is running"
        self.seeker.request_abort()
        return ""

    # ---- the cycle (MAVLink TX thread) ---------------------------------------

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
        """One step of the running mission.  Always {}: no stick overrides."""
        self._position = ctx.get("position")
        self._fence_state = self.fence.check(self._position) if self.fence.points else (None, None)
        self.seeker.keep_fc(now, self.mapper)
        self.seeker.cycle(now, self.mapper, self, ctx)
        run = self.seeker.run
        self._set_phase("MISSION" if run is not None else "PILOT", now,
                        f"Seeker {run['id']}" if run is not None else "")
        return {}

    def snapshot(self, now=None):
        now = perf_counter() if now is None else now
        return dict(
            phase=self.phase, phase_s=round(now - self.phase_t, 1), event=self.event,
            event_age=round(now - self.event_t, 1) if self.event_t else None,
            min_conf=self.min_conf,
            fence=dict(self.fence.to_json(), armed=self.fence.armed,
                       inside=self._fence_state[0],
                       edge_m=None if self._fence_state[1] is None else round(self._fence_state[1], 1)),
            camera_mount_deg=self.camera_mount_deg,
            seeker=self.seeker.snapshot(now))
