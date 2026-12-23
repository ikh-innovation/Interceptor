"""WiFi target following: the drone flies toward a target position received
over HTTP from the ground planner laptop on the same WiFi network.

The ground planner sends target lat/lon/alt at ~5 Hz via the existing /cmd
endpoint.  WifiTarget arms in GUIDED, takes off, and flies toward the target
using guided_goto (position hold when close) or guided_velocity (approach).
Moving targets: the ground planner keeps sending updated positions and the
drone follows.

Safety:
  * Pilot takeover (switch moved, ACRO + throttle + CH8) works at all times.
  * RTL flies home. ABORT lands on the spot.
  * Above 120 m, or inside a drawn geofence and within 15 m of its edge
    (or outside it), including during the climb, the follower commands RTL.
  * Target stale for TARGET_STALE_S → hover in place; stale for
    TARGET_LOST_S → RTL.
  * A box lost while looking returns to the search after VISUAL_LOST_S.
    With Auto RTL on, a box lost after the chase has started returns home
    after ENGAGE_LOST_S. With it off, that loss returns to the search.
"""
from __future__ import annotations

import json
import math
import os
import threading
from pathlib import Path
from time import perf_counter

EARTH_R = 6_371_000.0

# ---- tunables ---------------------------------------------------------------

TAKEOFF_ALT   = 10.0     # metres above ground for the initial climb
APPROACH_TOL  = 3.0      # metres — close enough to call "at target"
ALT_LIMIT     = 120.0    # RTL above this (above home)
FENCE_MARGIN_M = 15.0    # RTL when this close to a drawn geofence
MAX_SPEED     = 15.0     # m/s horizontal approach speed cap
CLIMB_SPEED   = 5.0      # m/s vertical
RESEND_S      = 0.5      # resend the GUIDED position every this many seconds
TARGET_STALE_S = 5.0     # no update: hover
TARGET_LOST_S  = 15.0    # no update: RTL
# The camera is fixed 15° up. The lens is 62.2° x 48.8°, so a level
# airframe sees from about 9° below the horizon to about 39° above it.
CAM_TILT_DEG  = 15.0
H_FOV_DEG     = 62.2
V_FOV_DEG     = 48.8
VISUAL_LOST_S = 2.0      # look: no box this long, resume the search
ENGAGE_LOST_S = 3.0      # engage only: no box this long, RTL
LOCK_S_DEFAULT = 2.0
HIT_MPS_DEFAULT = 35.0
# Copter 4.6 documents WPNAV_SPEED up to 2000 cm/s. It only clamps the
# minimum (10 cm/s), so a higher value is flown. Engage writes this ceiling
# for the chase, then restores the saved 20 m/s so RTL stays there.
# 35 m/s is the chase cap. Hover throttle is 0.15, so the thrust is there.
HIT_MPS_MIN, HIT_MPS_MAX = 5.0, 35.0
LOCK_S_MIN, LOCK_S_MAX = 0.5, 10.0
BANK_MAX_DEG  = 35.0     # bank the command may ask for
ANGLE_MAX_DEG = 30.0     # this board, unless it reports another ANGLE_MAX
LEAD_S        = 3.5      # aim the velocity where the line of sight will be
VERT_ACCEL    = 4.0      # m/s² of the command and of WPNAV_ACCEL_Z
CMD_JERK      = 2.0      # m/s³ on the crosshair, and the WPNAV_JERK we write
CMD_JERK_OFF  = 1.4      # m/s³ while the box is off the crosshair
# Rest ceilings on this board. A chase writes 3500 / 566 / 2 (and 1000 / 400
# on the vertical axes). Those are not a new rest value. The look brake
# writes WPNAV_ACCEL 100, which is not a rest value either.
WPNAV_REST = {
    "WPNAV_SPEED": 2000.0,
    "WPNAV_SPEED_UP": 250.0,
    "WPNAV_SPEED_DN": 250.0,
    "WPNAV_ACCEL": 500.0,
    "WPNAV_ACCEL_Z": 200.0,
    "WPNAV_JERK": 1.0,
}
WPNAV_PUSH_S = 0.5
_GUIDE_NUM_KEYS = (
    "g_az_deg", "g_el_deg", "g_world_el_deg", "g_los_deg", "g_los_dps",
    "g_lead_deg", "g_want_mps", "g_a_ask", "g_a_fwd", "g_a_lat",
    "g_a_up", "g_a_down", "g_pitch_deg", "g_jerk",
    "g_des_vn", "g_des_ve", "g_vn", "g_ve", "g_vd",
    "g_vd_fb", "g_vd_los", "g_vd_d", "g_yaw_deg",
)
# The chase no longer estimates range from the box. The desk plant still
# draws a 0.30 m target, so this width stays.
TARGET_WIDTH_M = 0.30

# nav_2 only. The seeker aim above does not read these.
LEAD_OFF_DEG = 8.0
LEAD_OFF_S = 0.50
LEAD_SIGN_S = 0.45
LEAD_SIGN_DPS = 2.0
OFF_LOS_DEG = 10.0
OFF_LOS_SPAN_DEG = 20.0
SLOW_MPS = 4.0
STALE_HOLD_S = 0.25
VEL_P_DEFAULT = 2.0
PRE_ARM_TIMEOUT = 8.0
ARM_TIMEOUT     = 5.0
TAKEOFF_TIMEOUT = 30.0
MODE_TIMEOUT    = 4.0


def _baseline_path():
    raw = os.environ.get("WASP_WPNAV_BASELINE", "").strip()
    if raw:
        return Path(raw)
    return Path.home() / ".config" / "wasp" / "wpnav_baseline.json"


def _wpnav_leftover(name, value):
    """True when this number is one we wrote for a look or a chase.

    A test preset of 1500 cm/s is a real rest value. 3500 is the 35 m/s chase.
    """
    if name == "WPNAV_JERK":
        return value >= 1.5
    if name == "WPNAV_ACCEL_Z":
        return value >= 300.0
    if name in ("WPNAV_SPEED_UP", "WPNAV_SPEED_DN"):
        return value >= 800.0
    if name == "WPNAV_SPEED":
        return value >= 2500.0
    if name == "WPNAV_ACCEL":
        return value <= 150.0 or value >= 540.0
    return False


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def _wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _dist(a, b):
    lat0 = math.radians(a[0])
    return math.hypot(
        math.radians(b[1] - a[1]) * math.cos(lat0) * EARTH_R,
        math.radians(b[0] - a[0]) * EARTH_R)


def _bearing(a, b):
    lat0 = math.radians(a[0])
    return math.degrees(math.atan2(
        math.radians(b[1] - a[1]) * math.cos(lat0),
        math.radians(b[0] - a[0]))) % 360


class WifiTarget:
    """Receive target positions and fly toward them in GUIDED."""

    STATES = ("IDLE", "ARMING", "TAKEOFF", "FOLLOWING", "LOOK", "ENGAGE",
              "HOVER", "RTL", "LAND", "DONE")

    def __init__(self, log=None):
        self._lock = threading.Lock()
        self.log = log or (lambda t: None)
        # target position: set from the HTTP thread
        self._target = None          # (lat, lon, alt_m_amsl) or None
        self._target_t = 0.0         # perf_counter when last set
        # flight state
        self.state = "IDLE"
        self.active = False          # True while arming/flying/hovering
        self._gen = None             # the generator driving the flight
        self._go_requested = False
        self._end_mode = None          # "RTL" or "LAND", from the HTTP thread
        self.b = None                # the FC backend, set by keep_fc
        self.now = 0.0
        self.error = ""              # last error message
        # visual lock, written by the camera thread
        self._sight = None           # (err_x, err_y, fw, fh, bbox_w, bbox_h)
        self._sight_t = 0.0
        self._auto = False
        self._auto_rtl = True
        self._lock_s = LOCK_S_DEFAULT
        self._hit_mps = HIT_MPS_DEFAULT
        self._lock_since = None
        self._look_deg = None        # compass heading for a point search
        self._yaw_cmd = None
        self._vis_t = 0.0
        self._az_f = self._el_f = None
        self._az_prev = self._el_prev = None
        self._az_rate = self._el_rate = 0.0
        self._az_rate_f = self._el_rate_f = None
        self._w_f = self._w_prev = None
        self._w_rate = 0.0
        self._w_rate_f = None
        self._chase_since = None
        self._a_cmd = 0.0            # forward accel, slewed so the pitch can be followed
        self._path_hdg = None        # inertial heading of the velocity command
        self._los_prev = None
        self._los_rate_f = None
        self._vn = self._ve = self._vd = 0.0
        self._speed_cmd = 0.0
        # Rest WPNAV values. A chase echo must not become the next baseline.
        self._wpnav_base = {}
        self._wpnav_held = {}
        self._wpnav_holding = False
        self._wpnav_push_t = 0.0
        self._wpnav_ask_t = 0.0
        self._wpnav_logged = False
        self._wpnav_disk = None
        self._guide = {}

    # ---- called from the HTTP thread -----------------------------------------

    def set_target(self, lat, lon, alt):
        """Update the target position (called at ~5 Hz from the ground planner)."""
        with self._lock:
            self._target = (float(lat), float(lon), float(alt))
            self._target_t = perf_counter()

    def set_look(self, value):
        """Compass heading for a point search. None clears it.

        A missing heading is not a clear: the planner resends the position
        on its own, and that call must leave a heading set earlier in place.
        """
        with self._lock:
            if value is None or str(value).strip() == "":
                self._look_deg = None
                return ""
            try:
                num = float(value)
            except (TypeError, ValueError):
                return "heading: degrees"
            if not math.isfinite(num):
                return "heading: degrees"
            self._look_deg = num % 360.0
            return ""

    def clear_target(self):
        with self._lock:
            self._target = None
            self._target_t = 0.0
            self._look_deg = None

    def set_sight(self, err_x, err_y, fw, fh, bbox_w, bbox_h, t=None):
        """A bounding box, or the tracker's prediction of one.

        err_x, err_y are pixels from the frame centre (right and down positive).
        """
        with self._lock:
            self._sight = (float(err_x), float(err_y), max(1, int(fw)),
                           max(1, int(fh)), max(0.0, float(bbox_w or 0)),
                           max(0.0, float(bbox_h or 0)))
            self._sight_t = perf_counter() if t is None else float(t)

    def clear_sight(self):
        """The tracker has dropped the box and its prediction."""
        with self._lock:
            self._sight = None

    def set_auto_engage(self, on):
        with self._lock:
            self._auto = str(on).strip().lower() in ("1", "true", "on", "yes")
        return ""

    def set_auto_rtl(self, on):
        """After a chase has started, a box gone for 3 s flies home."""
        with self._lock:
            self._auto_rtl = str(on).strip().lower() in ("1", "true", "on", "yes")
        return ""

    def set_lock_s(self, value):
        try:
            num = float(value)
        except (TypeError, ValueError):
            return "lock time: seconds"
        if not math.isfinite(num):
            return "lock time: seconds"
        with self._lock:
            self._lock_s = min(LOCK_S_MAX, max(LOCK_S_MIN, num))
        return ""

    def set_hit_mps(self, value):
        """Ceiling for the engage speed. The law uses less while the box is off centre."""
        try:
            num = float(value)
        except (TypeError, ValueError):
            return "hit speed: m/s"
        if not math.isfinite(num):
            return "hit speed: m/s"
        with self._lock:
            self._hit_mps = min(HIT_MPS_MAX, max(HIT_MPS_MIN, num))
        return ""

    def request_go(self):
        """Start following: arm, take off, fly to the target."""
        with self._lock:
            if self.active:
                return "already following"
            if self._target is None:
                return "no target — draw one on the map"
            self._go_requested = True
            self.error = ""
            return ""

    def request_rtl(self):
        """Fly home and land there."""
        with self._lock:
            if not self.active:
                return "not following"
            self._end_mode = "RTL"
            return ""

    def request_abort(self):
        """Land on the spot."""
        with self._lock:
            if not self.active:
                return "not following"
            self._end_mode = "LAND"
            return ""

    # ---- called from the TX thread (AcroCommander._mission_tx) ---------------

    def keep_fc(self, now, backend):
        self.now = now
        self.b = backend

    def cycle(self, now, mission_obj):
        """One tick.  Returns the state string."""
        self.now = now
        b = self.b

        # Handle GO request
        if self._go_requested:
            self._go_requested = False
            if b is None or not getattr(b, "linked", False):
                self.error = "no FC link"
            elif self._target is None:
                self.error = "no target"
            else:
                self._gen = self._follow(mission_obj)
                self.active = True
                self.state = "ARMING"
                self.error = ""

        # RTL flies home. ABORT lands on the spot.
        end = None
        with self._lock:
            if self._end_mode:
                end = self._end_mode
                self._end_mode = None
        if end:
            self._do_end(end)

        # Step the generator
        if self._gen is not None:
            try:
                next(self._gen)
            except StopIteration:
                self._gen = None
                self.active = False
                self.state = "DONE"
            except _TargetFail as exc:
                self.log(f"[TARGET] FAIL: {exc}")
                self.error = str(exc)
                self._do_end("RTL")

        # A return or a landing drops the generator and commands that mode.
        # Stay "following" until the FC disarms, then accept another GO.
        if self.active and self._gen is None and not getattr(self.b, "armed", False):
            self.active = False
            self.state = "DONE" if self.state in ("RTL", "LAND", "DONE") else "IDLE"

        self._touch_guide_settings()
        self._maintain_wpnav()
        return self.state

    def _do_end(self, mode):
        """Stop guiding and ask the FC for RTL or LAND. Active until disarm."""
        self._leave_visual()
        self._gen = None
        if self.b is not None and self.b.armed:
            self.b.request_mode(mode)
            self.state = "LAND" if mode == "LAND" else "RTL"
            self.active = True
            self._mark_guide(self.state, "land on the spot" if mode == "LAND" else "return home")
        else:
            self.state = "IDLE"
            self.active = False

    # ---- snapshot for /state -------------------------------------------------

    def snapshot(self):
        tgt = self._target
        return dict(
            state=self.state,
            active=self.active,
            target=dict(lat=tgt[0], lon=tgt[1], alt=tgt[2]) if tgt else None,
            target_age=round(self.now - self._target_t, 1) if self._target_t else None,
            auto_engage=self._auto,
            auto_rtl=self._auto_rtl,
            lock_s=self._lock_s,
            hit_mps=self._hit_mps,
            speed_mps=round(self._speed_cmd, 1),
            lock_s_now=(None if self._lock_since is None
                        else round(max(0.0, self.now - self._lock_since), 1)),
            error=self.error or None)

    def guide_snapshot(self):
        """State, why, and the command steps, for the control CSV."""
        with self._lock:
            return dict(self._guide)

    def _mark_guide(self, state, why, **fields):
        with self._lock:
            for key in _GUIDE_NUM_KEYS:
                self._guide.pop(key, None)
            self._guide["guide_state"] = state
            self._guide["guide_why"] = why
            for key, value in fields.items():
                if value is None:
                    continue
                self._guide[key] = value

    def _touch_guide_settings(self):
        with self._lock:
            self._guide["set_hit_mps"] = self._hit_mps
            self._guide["set_lock_s"] = self._lock_s
            self._guide["set_auto"] = 1 if self._auto else 0
            self._guide["set_auto_rtl"] = 1 if self._auto_rtl else 0
            tgt = self._target
            if tgt is None:
                for key in ("tgt_lat", "tgt_lon", "tgt_alt", "tgt_age_s"):
                    self._guide.pop(key, None)
            else:
                self._guide["tgt_lat"] = tgt[0]
                self._guide["tgt_lon"] = tgt[1]
                self._guide["tgt_alt"] = tgt[2]
                self._guide["tgt_age_s"] = (
                    (self.now - self._target_t) if self._target_t else None)

    # ---- the GUIDED flight generator -----------------------------------------

    def _follow(self, mission_obj):
        """Generator: arm → take off → fly toward the target → hover/RTL."""
        b = self.b
        self.log("[TARGET] GO — arming in GUIDED")

        # ---- pre-flight checks -----------------------------------------------
        if not b.gps_fix_ok():
            raise _TargetFail("no GPS fix")
        if not b.position_ok():
            raise _TargetFail("no GPS position (EKF)")
        if b.armed:
            raise _TargetFail("already armed — disarm first")

        # Switch to GUIDED
        yield from self._mode("GUIDED")

        # Arm (clear GCS failsafe only for the arm request, then restore it)
        fs_gcs = b.params.get("FS_GCS_ENABLE")
        if fs_gcs and float(fs_gcs) > 0:
            b.set_param("FS_GCS_ENABLE", 0.0)
            t0 = self.now
            while self.now - t0 < 2.0:
                yield

        if not b.request_arm(mavlink=True):
            raise _TargetFail("ARM refused by the FC link")
        self.state = "ARMING"
        t0 = self.now
        while not b.armed:
            if self._pilot_took_over():
                return
            if self.now - t0 > ARM_TIMEOUT:
                raise _TargetFail("the FC did not arm")
            yield

        # Restore GCS failsafe
        if fs_gcs and float(fs_gcs) > 0:
            b.set_param("FS_GCS_ENABLE", float(fs_gcs))

        self.log("[TARGET] armed — taking off")
        self.state = "TAKEOFF"

        # Take off
        sent = -1e9
        t0 = self.now
        while True:
            if self._pilot_took_over():
                return
            # Leaving the geofence during the climb is the same RTL as in the follow.
            if self.state == "RTL":
                if not b.armed:
                    self.state = "DONE"
                    self.active = False
                    return
                yield
                continue
            if self._outside_fence(mission_obj):
                self.log("[TARGET] geofence — RTL")
                b.request_mode("RTL")
                self.state = "RTL"
                self._mark_guide("RTL", "geofence")
                yield
                continue
            h = self._rel_alt()
            if h is not None and h >= TAKEOFF_ALT - 1.0:
                break
            if self.now - sent >= 3.0:
                sent = self.now
                b.guided_takeoff(TAKEOFF_ALT)
                self._mark_guide("CLIMB", "takeoff")
            if self.now - t0 > TAKEOFF_TIMEOUT:
                raise _TargetFail("did not reach takeoff altitude")
            yield

        self.log(f"[TARGET] airborne at {self._rel_alt():.0f} m — following target")
        self.state = "FOLLOWING"

        # ---- main follow loop ------------------------------------------------
        sent = -1e9
        while True:
            # Check armed
            if not b.armed:
                self.log("[TARGET] disarmed — done")
                self._leave_visual()
                self.state = "DONE"
                self.active = False
                return

            # ACRO, STABILIZE, ALT_HOLD: the pilot's switch. Stop sending
            # GUIDED commands. The TX thread already releases every stick.
            if self._pilot_took_over():
                return
            mode = getattr(b, "mode_name", None)

            if mode in ("RTL", "LAND", "SMART_RTL", "AUTO_RTL"):
                # FC is going home — just watch for disarm. The last chase
                # velocity is no longer the task. Release the chase ceilings
                # too: a failsafe can enter RTL without passing the sites below.
                clear = getattr(b, "clear_guided_command", None)
                if clear:
                    clear()
                if self._wpnav_holding or self.state in ("LOOK", "ENGAGE"):
                    self._leave_visual()
                self.state = "RTL"
                self._mark_guide("RTL", "fc already returning")
                yield
                continue

            if self._outside_fence(mission_obj):
                self.log("[TARGET] geofence — RTL")
                self._leave_visual()
                b.request_mode("RTL")
                self.state = "RTL"
                self._mark_guide("RTL", "geofence")
                yield
                continue

            h_now = self._rel_alt()
            if h_now is not None and h_now > ALT_LIMIT:
                self.log("[TARGET] altitude limit — RTL")
                self._leave_visual()
                b.request_mode("RTL")
                self.state = "RTL"
                self._mark_guide("RTL", "altitude limit")
                yield
                continue

            # Target freshness. A dead planner still sends the aircraft home.
            with self._lock:
                tgt = self._target
                tgt_age = self.now - self._target_t if self._target_t else 1e9

            if tgt is None or tgt_age > TARGET_LOST_S:
                self.log("[TARGET] target lost — RTL")
                self._leave_visual()
                b.request_mode("RTL")
                self.state = "RTL"
                self._mark_guide("RTL", "target position lost")
                yield
                continue

            # A box (or its prediction) takes over, even if the search point
            # is briefly stale. Look goes back to the search. A chase that
            # has already started goes home when Auto RTL is on.
            if self._visual_locked():
                self._guide_visual()
                yield
                continue
            if self.state == "ENGAGE" and self._auto_rtl:
                self.log("[TARGET] engage lost — RTL")
                self._leave_visual()
                b.request_mode("RTL")
                self.state = "RTL"
                self._mark_guide("RTL", "engage lost")
                yield
                continue
            if self.state == "ENGAGE":
                self.log("[TARGET] engage lost — back to the search")
                self._leave_visual()
                self.state = "FOLLOWING"
            if self.state == "LOOK":
                self.log("[TARGET] visual lost — back to the search")
                self._leave_visual()
                self.state = "FOLLOWING"

            if tgt_age > TARGET_STALE_S:
                # Hover in place
                if self.state != "HOVER":
                    self.log("[TARGET] target stale — hovering")
                    self.state = "HOVER"
                pos = b.position()
                h = self._rel_alt()
                if pos and h is not None:
                    b.guided_goto(pos[0], pos[1], h)
                self._mark_guide("HOVER", "target position stale, hold here")
                yield
                continue

            # Fly toward the target
            pos = b.position()
            h = self._rel_alt()
            if pos is None or h is None:
                yield
                continue

            # Fly at the target altitude. The 120 m cap still forces RTL.
            tgt_alt = float(tgt[2])

            d = _dist(pos, (tgt[0], tgt[1]))

            yaw = self._search_yaw(pos, tgt)
            if d < APPROACH_TOL and abs(h - tgt_alt) < 2.0:
                # At the target — hold position. A point keeps the heading
                # set on the map. A line or a circle has no heading, so the
                # nose stays on the travel bearing.
                if self.now - sent >= RESEND_S:
                    sent = self.now
                    b.guided_goto(tgt[0], tgt[1], tgt_alt, yaw_deg=yaw)
                self.state = "FOLLOWING"
                self._mark_guide("HOLD", "inside the approach box, hold the point",
                                 g_yaw_deg=yaw)
            else:
                # Approach: velocity toward the target. The nose does not
                # swing onto the path when a look heading is set.
                speed = min(MAX_SPEED, max(1.0, d * 0.5))  # slow down near the target
                brg = math.radians(_bearing(pos, (tgt[0], tgt[1])))
                vn = speed * math.cos(brg)
                ve = speed * math.sin(brg)
                dh = tgt_alt - h
                vd = -min(CLIMB_SPEED, max(-CLIMB_SPEED, dh * 0.5))
                if self.now - sent >= 0.2:  # 5 Hz
                    sent = self.now
                    b.guided_velocity(vn, ve, vd, yaw_deg=yaw)
                self.state = "FOLLOWING"
                self._mark_guide("SEARCH", "fly toward the target",
                                 g_want_mps=speed, g_vn=vn, g_ve=ve, g_vd=vd,
                                 g_yaw_deg=yaw)

            yield

    # ---- helpers -------------------------------------------------------------

    def _visual_locked(self):
        with self._lock:
            sight, seen = self._sight, self._sight_t
        if sight is None or seen <= 0.0:
            return False
        chasing_home = self.state == "ENGAGE" and self._auto_rtl
        limit = ENGAGE_LOST_S if chasing_home else VISUAL_LOST_S
        return (self.now - seen) < limit

    def _guide_visual(self):
        """Hold and yaw onto the box, then engage if that option is on.

        A box already running out of the lens does not wait out the whole lock.
        """
        if self._lock_since is None:
            self._lock_since = self.now
            self._yaw_cmd = None
            self._az_f = self._el_f = None
            self._az_prev = self._el_prev = None
            self._az_rate = self._el_rate = 0.0
            self._az_rate_f = self._el_rate_f = None
            self._w_f = self._w_prev = None
            self._w_rate = 0.0
            self._w_rate_f = None
            self._chase_since = None
            self._a_cmd = 0.0
            self._path_hdg = None
            self._los_prev = None
            self._los_rate_f = None
            self._rel = None
            self._tgt = None
            self._rng = None
            # Start from the speed the aircraft already has. Unknown vn/ve is
            # left alone: the last command is not the aircraft's speed.
            self._seed_velocity()
        if self.state == "ENGAGE" and not self._auto:
            self._restore_params()
            self._vn = self._ve = self._vd = 0.0
            self._speed_cmd = 0.0
            self.state = "LOOK"
        if self.state != "ENGAGE":
            self.state = "LOOK"
            if not self._auto:
                # Hold in place. Auto-engage waits until the chase to raise
                # the ceilings, so a lock does not leave 35 m/s on the board.
                self._ease_stop()
            # Start toward the target only while the box is still arriving.
            # A look that has already lost it keeps the last aim, then
            # returns to the search. It does not chase a frozen picture
            # and then come home.
            if self._auto and self._sight_fresh(0.05) and self._lock_done():
                self._enter_engage()
                self.state = "ENGAGE"
        dt = 0.05
        if self._vis_t:
            dt = min(0.5, max(0.0, self.now - self._vis_t))
        self._vis_t = self.now
        if self.state == "ENGAGE":
            self._command_center(dt, chase=True)
        else:
            self._command_look(dt)

    def _sight_now(self):
        with self._lock:
            return self._sight

    def _angles(self, sight):
        ex, ey, fw, fh, bw, _bh = sight
        nx = _clamp(2.0 * ex / fw, -1.0, 1.0)
        ny = _clamp(2.0 * ey / fh, -1.0, 1.0)
        az = math.atan(nx * math.tan(math.radians(H_FOV_DEG) / 2.0))
        el_cam = -math.atan(ny * math.tan(math.radians(V_FOV_DEG) / 2.0))
        return az, el_cam, bw, fw

    def _att(self):
        fn = getattr(self.b, "attitude", None)
        att = fn() if fn else None
        if att and att.get("yaw") is not None:
            return att
        tel = self.b.telemetry() if self.b else {}
        heading = tel.get("heading")
        yaw = 0.0 if heading is None else math.radians(float(heading))
        return dict(yaw=yaw, pitch=0.0, roll=0.0)

    def _search_yaw(self, pos, tgt):
        """Heading while searching. A set look wins over the travel bearing."""
        with self._lock:
            look = self._look_deg
        if look is not None:
            return look % 360.0
        return _bearing(pos, (tgt[0], tgt[1]))

    def _yaw_toward(self, yaw_rad, az, dt):
        """Turn onto the box. Small errors move slowly, so the nose does not hunt."""
        desired = math.degrees(yaw_rad + az) % 360.0
        if self._yaw_cmd is None:
            self._yaw_cmd = math.degrees(yaw_rad) % 360.0
        err = (desired - self._yaw_cmd + 540.0) % 360.0 - 180.0
        rate = _clamp(err / 0.40, -80.0, 80.0)
        quiet = math.radians(1.5)
        if abs(az) < quiet:
            rate *= abs(az) / quiet
        self._yaw_cmd = (self._yaw_cmd + rate * dt) % 360.0
        return self._yaw_cmd

    def _shape_error(self, slot, measured, dt):
        """Low-passed angle error. Damping cannot flip the sign of the error."""
        filt = getattr(self, slot)
        prev = getattr(self, slot.replace("_f", "_prev"))
        if filt is None or dt <= 0.0:
            filt = measured
            rate = 0.0
        else:
            filt = filt + (dt / (0.09 + dt)) * (measured - filt)
            rate = (filt - prev) / dt
        # The rate term can cancel the error, so the command is already zero
        # when the box arrives on the crosshair. It cannot flip the sign.
        damp = _clamp(0.45 * rate, -abs(filt), abs(filt))
        setattr(self, slot, filt)
        setattr(self, slot.replace("_f", "_prev"), filt)
        setattr(self, slot.replace("_f", "_rate"), rate)
        cmd = filt + damp
        band = math.radians(2.0)
        if abs(cmd) < band:
            cmd *= abs(cmd) / band
        return cmd

    def _command_look(self, dt):
        """Yaw onto the box. Auto-engage off holds. On, the lock yaws and climbs."""
        b = self.b
        pos, h = b.position(), self._rel_alt()
        sight = self._sight_now()
        if not pos or h is None or sight is None:
            return
        if self._auto:
            self._command_center(dt, chase=False)
            return
        az, _el, _bw, _fw = self._angles(sight)
        yaw = self._yaw_toward(self._att()["yaw"], az, dt)
        self._speed_cmd = 0.0
        if self.now - getattr(self, "_look_sent", -1e9) >= 0.1:
            self._look_sent = self.now
            b.guided_goto(pos[0], pos[1], h, yaw_deg=yaw)
        self._mark_guide("LOOK", "hold position and yaw onto the box",
                         g_az_deg=math.degrees(az), g_yaw_deg=yaw)

    def _own_vel(self):
        tel = {}
        if self.b is not None and hasattr(self.b, "telemetry"):
            tel = self.b.telemetry() or {}
        vn, ve = tel.get("vn"), tel.get("ve")
        if vn is None or ve is None:
            # The command is not the aircraft's speed. Using it makes a still
            # target look like it is moving, and the speed command runs away.
            return None
        vd = tel.get("vd")
        return (float(vn), float(ve), 0.0 if vd is None else float(vd))

    def _sight_fresh(self, dt):
        with self._lock:
            seen = self._sight_t
        return seen > 0.0 and (self.now - seen) <= max(0.12, dt * 1.5)

    def _lock_done(self):
        """The centering lock is over, or the box is leaving and will not wait."""
        if self._lock_since is None:
            return False
        held = self.now - self._lock_since
        if held >= self._lock_s:
            return True
        # A static offset still waits the whole lock. A box running outward,
        # or one the nose is already on and that is sliding, does not.
        if held < 0.4:
            return False
        sight = self._sight_now()
        rate = self._az_rate_f
        if sight is None or rate is None:
            return False
        az, _el, _bw, _fw = self._angles(sight)
        # The nose is already on a target that is sliding across the frame.
        # The rest of the lock would be spent at zero speed.
        if abs(az) <= math.radians(8.0) and abs(rate) > math.radians(8.0):
            return True
        if abs(az) <= math.radians(10.0):
            return False
        if az * rate <= 0.0:
            return False
        return abs(rate) > math.radians(10.0)

    def _smooth_rate(self, slot, raw, dt, tau=0.25):
        """Low-pass a sight rate. The lead must not chase pixel jitter."""
        prev = getattr(self, slot)
        if prev is None or dt <= 0.0:
            smoothed = raw
        else:
            smoothed = prev + (dt / (tau + dt)) * (raw - prev)
        setattr(self, slot, smoothed)
        return smoothed

    def _los_aim(self, yaw, az, dt):
        """Smoothed line of sight and its rate.

        A raw frame-to-frame bearing flips sign when the camera vibrates or
        the nose moves a tick before the pixels do. Differentiating that flip
        reversed the lead every cycle, so the velocity never aimed ahead.
        """
        los = _wrap_pi(yaw + az)
        prev = self._los_prev
        if prev is None or dt <= 0.0:
            self._los_prev = los
            self._los_rate_f = 0.0
            return los, 0.0
        delta = _wrap_pi(los - prev)
        smooth = _wrap_pi(prev + (dt / (0.12 + dt)) * delta)
        raw = _clamp(_wrap_pi(smooth - prev) / dt, -1.5, 1.5)
        self._los_prev = smooth
        return smooth, self._smooth_rate("_los_rate_f", raw, dt, tau=0.15)

    def _steer_path(self, los, los_rate):
        """Aim the velocity ahead of the line of sight.

        The aim itself is not bank-limited. The command that follows it is:
        sideways accel stays inside the chase bank, and accel along the nose
        stays inside the pitch the lens can accept. A second bank limit here
        made the aim lag the crossing target, so the aircraft arrived behind it.
        """
        # Full lead while the bearing is moving, which is a crossing target.
        # When the bearing stops, the target has turned, and the long lead
        # would aim past the turn. A steady crosser keeps its rate until
        # the pass, so it keeps the lead.
        moving = min(1.0, abs(los_rate) / math.radians(5.0))
        horizon = 1.0 + (LEAD_S - 1.0) * moving
        lead = _clamp(los_rate * horizon, -math.radians(40.0), math.radians(40.0))
        self._path_hdg = _wrap_pi(los + lead)
        return self._path_hdg

    def _command_center(self, dt, chase):
        """Keep the nose on the box. Fly the velocity ahead of that line of sight.

        The camera looks 15° up, so a level target sits low in the frame.
        Altitude follows its elevation above the horizon, not that offset.
        The velocity command is its own setpoint. It is not rebuilt from the
        measured speed: that glued PSC.DV to PSC.VX and the chase never asked
        for the hit speed. Forward accel stays inside the pitch the lens can
        accept. A stale box is not a direction — the last command is resent.
        """
        b = self.b
        sight = self._sight_now()
        if sight is None:
            return
        dt = max(dt, 1e-3)
        if not self._sight_fresh(dt):
            # The pixels still stored are where the box was. Steering on them
            # after the camera has moved turns the aircraft away from it.
            yaw_deg = self._yaw_cmd
            if yaw_deg is None:
                yaw_deg = math.degrees(self._att()["yaw"])
            b.guided_velocity(self._vn, self._ve, self._vd, yaw_deg=yaw_deg)
            self._mark_guide(
                "COAST", "sight stale, last velocity resent",
                g_vn=self._vn, g_ve=self._ve, g_vd=self._vd, g_yaw_deg=yaw_deg)
            return
        az, el_cam, _bw, _fw = self._angles(sight)
        att = self._att()
        yaw = att["yaw"]
        pitch = att.get("pitch")
        if pitch is None:
            pitch = 0.0
        cmd_az = self._shape_error("_az_f", az, dt)
        cmd_el = self._shape_error("_el_f", el_cam, dt)
        # Image rate still ends a lock early when the box is running out.
        # The lead itself uses the inertial rate, below.
        self._smooth_rate("_az_rate_f", self._az_rate, dt)
        # Horizon elevation. Pitch + 15° + camera angle. A level target is 0
        # even though it is 15° below the crosshair.
        world_el = pitch + math.radians(CAM_TILT_DEG) + el_cam
        cmd_w = self._shape_error("_w_f", world_el, dt)
        w_rate = self._smooth_rate("_w_rate_f", self._w_rate, dt)
        lead_w = _clamp(w_rate * 0.5, -math.radians(8.0), math.radians(8.0))
        el_fly = cmd_w + lead_w
        with self._lock:
            v_max = self._hit_mps
        if chase:
            if self._chase_since is None:
                self._chase_since = self.now
            ramp = _clamp((self.now - self._chase_since) / 0.6, 0.0, 1.0)
            # Slow only while the box itself is off the lens. The lead is in
            # the velocity heading, so it must not look like a corner.
            az_k = max(0.0, 1.0 - abs(cmd_az) / math.radians(46.0))
            excess = max(0.0, abs(el_fly) - math.radians(12.0))
            el_k = max(0.2, 1.0 - excess / math.radians(22.0))
            s = v_max * az_k * el_k * ramp
            vd_cap = min(8.0, v_max)
        else:
            # Centering. Yaw and climb only. Forward speed stays at rest, or
            # brakes toward rest if the search was already moving. The brake
            # uses the lens pitch below, so the nose does not toss the box out.
            s = 0.0
            vd_cap = 6.0
        # Elevation the box would have with the nose level. Budgeting from
        # the measured elevation makes the cap collapse as soon as the nose
        # drops, and the accel then hunts.
        g = 9.80665
        half = math.radians(V_FOV_DEG) * 0.5
        guard = math.radians(6.0)
        el_level = el_cam + pitch
        # Extra pitch when the nose is on the aim and either the box is on
        # the crosshair or the target is already at the right height. A level
        # target sits ~15° low in this camera even when the height is right.
        on_cross = (chase and abs(cmd_az) < math.radians(6.0)
                    and (abs(cmd_el) < math.radians(6.0)
                         or abs(el_fly) < math.radians(6.0)))
        # 14° while the box is off the crosshair. On it, the lens still
        # limits the nose: half the vertical field minus the guard.
        pitch_cap = math.radians(20.0 if on_cross else 14.0)
        room_down = _clamp(half - guard - el_level, 0.0, pitch_cap)
        room_up = _clamp(half - guard + el_level, math.radians(2.0), math.radians(10.0))
        a_down = g * math.tan(room_down)
        a_up = g * math.tan(room_up)
        # Move the command toward the collision heading. The step along the
        # nose is the pitch; it stays inside the lens. The step sideways is
        # the bank. Measured speed is not copied back in, so a lag cannot
        # pull the command down with it.
        los, los_rate = self._los_aim(yaw, az, dt)
        path = self._steer_path(los, los_rate)
        des_n = s * math.cos(path)
        des_e = s * math.sin(path)
        dn = des_n - self._vn
        de = des_e - self._ve
        fx, fy = math.cos(yaw), math.sin(yaw)
        a_fwd = _clamp((dn * fx + de * fy) / dt, -a_up, a_down)
        jerk = CMD_JERK if on_cross else CMD_JERK_OFF
        self._a_cmd += _clamp(a_fwd - self._a_cmd, -jerk * dt, jerk * dt)
        df = self._a_cmd * dt
        a_lat = g * math.tan(math.radians(self._lean_deg()))
        dr = _clamp((-dn * fy + de * fx), -a_lat * dt, a_lat * dt)
        self._vn += df * fx - dr * fy
        self._ve += df * fy + dr * fx
        sp = math.hypot(self._vn, self._ve)
        if sp > v_max > 1e-3:
            self._vn *= v_max / sp
            self._ve *= v_max / sp
        v_along = math.hypot(self._vn, self._ve)
        # Full vertical speed at 8° above or below the horizon. While closing,
        # also fly along that line of sight. The two are not added: the
        # stronger one in the right direction wins, so a level target holds
        # its height instead of diving to the crosshair.
        vd_fb = -_clamp(el_fly * (vd_cap / math.radians(8.0)), -vd_cap, vd_cap)
        vd_los = 0.0
        if chase and v_along > 0.0:
            vd_los = -v_along * math.tan(
                _clamp(el_fly, math.radians(-30.0), math.radians(30.0)))
        vd_d = min(vd_fb, vd_los) if el_fly >= 0.0 else max(vd_fb, vd_los)
        vd_d = _clamp(vd_d, -vd_cap, vd_cap)
        # Same 4 m/s² as WPNAV_ACCEL_Z, so PSC.DVZ can follow the packet.
        self._vd += _clamp(vd_d - self._vd, -VERT_ACCEL * dt, VERT_ACCEL * dt)
        self._vd = _clamp(self._vd, -vd_cap, vd_cap)
        self._speed_cmd = math.hypot(self._vn, self._ve)
        yaw_cmd = self._yaw_toward(yaw, az, dt)
        b.guided_velocity(self._vn, self._ve, self._vd, yaw_deg=yaw_cmd)
        # The wanted velocity is des_n/des_e. The packet is what remains after
        # the lens pitch, the bank, and the jerk slew. There is no airframe
        # match step in this law.
        self._mark_guide(
            "CHASE" if chase else "LOOK",
            "velocity ahead of the line of sight" if chase else "centering before the chase",
            g_az_deg=math.degrees(az),
            g_el_deg=math.degrees(el_cam),
            g_world_el_deg=math.degrees(world_el),
            g_los_deg=math.degrees(los),
            g_los_dps=math.degrees(los_rate),
            g_lead_deg=math.degrees(_wrap_pi(path - los)),
            g_want_mps=s,
            g_a_ask=a_fwd,
            g_a_fwd=self._a_cmd,
            g_a_lat=a_lat,
            g_a_up=a_up,
            g_a_down=a_down,
            g_pitch_deg=math.degrees(pitch_cap),
            g_jerk=jerk,
            g_des_vn=des_n,
            g_des_ve=des_e,
            g_vn=self._vn,
            g_ve=self._ve,
            g_vd=self._vd,
            g_vd_fb=vd_fb,
            g_vd_los=vd_los,
            g_vd_d=vd_d,
            g_yaw_deg=yaw_cmd,
        )

    def _lean_deg(self):
        """Bank the board will actually fly. ANGLE_MAX is centidegrees."""
        current = getattr(self.b, "params", None) or {}
        raw = current.get("ANGLE_MAX")
        board = ANGLE_MAX_DEG
        try:
            num = float(raw)
        except (TypeError, ValueError):
            num = 0.0
        if num > 90.0:
            board = num / 100.0
        elif num > 1.0:
            board = num
        if board <= 0.0:
            board = ANGLE_MAX_DEG
        return min(BANK_MAX_DEG, board)

    def _engage_param_values(self):
        """FC ceilings for this engage. The command itself may be slower."""
        hit = self._hit_mps
        lean = self._lean_deg()
        return {
            "WPNAV_SPEED": hit * 100.0,
            "WPNAV_ACCEL": round(100.0 * 9.80665 * math.tan(math.radians(lean))),
            "WPNAV_SPEED_UP": min(hit, 10.0) * 100.0,
            "WPNAV_SPEED_DN": min(hit, 10.0) * 100.0,
            "WPNAV_ACCEL_Z": VERT_ACCEL * 100.0,
            "WPNAV_JERK": CMD_JERK,
        }

    def _ease_stop(self):
        """Brake gently while looking, so the nose-up pitch keeps the box in frame."""
        current = getattr(self.b, "params", None) or {}
        try:
            accel = float(current.get("WPNAV_ACCEL"))
        except (TypeError, ValueError):
            accel = None
        if accel == 100.0:
            return
        # The echo has not arrived yet. Another PARAM_SET every cycle floods the link.
        if (self._wpnav_holding and self._wpnav_held.get("WPNAV_ACCEL") == 100.0
                and self.now - self._wpnav_push_t < WPNAV_PUSH_S):
            return
        self._hold_params({"WPNAV_ACCEL": 100.0})

    def _seed_velocity(self):
        """Start the lock from the speed the aircraft already has."""
        tel = {}
        if self.b is not None and hasattr(self.b, "telemetry"):
            tel = self.b.telemetry() or {}
        vn, ve = tel.get("vn"), tel.get("ve")
        if vn is None or ve is None:
            return
        self._vn, self._ve = float(vn), float(ve)
        if tel.get("vd") is not None:
            self._vd = float(tel["vd"])

    def _load_disk(self):
        if self._wpnav_disk is not None:
            return
        self._wpnav_disk = {}
        try:
            raw = json.loads(_baseline_path().read_text())
        except (OSError, ValueError):
            return
        if not isinstance(raw, dict):
            return
        for name in WPNAV_REST:
            if name not in raw:
                continue
            try:
                num = float(raw[name])
            except (TypeError, ValueError):
                continue
            if _wpnav_leftover(name, num):
                continue
            self._wpnav_disk[name] = num
            self._wpnav_base.setdefault(name, num)

    def _remember_base(self, name, value):
        """Keep a rest value. A chase leftover is never stored as one."""
        if name not in WPNAV_REST:
            return
        value = float(value)
        if _wpnav_leftover(name, value):
            return
        if self._wpnav_base.get(name) == value:
            return
        self._wpnav_base[name] = value
        path = _baseline_path()
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            tmp = path.with_suffix(path.suffix + ".tmp")
            tmp.write_text(json.dumps(self._wpnav_base, sort_keys=True))
            os.replace(tmp, path)
        except OSError:
            return
        self._wpnav_disk = dict(self._wpnav_base)

    def _learn_one(self, name, current):
        """The rest value for one name, captured before we overwrite it."""
        self._load_disk()
        if name in self._wpnav_base:
            return
        raw = current.get(name) if isinstance(current, dict) else None
        try:
            num = None if raw is None else float(raw)
        except (TypeError, ValueError):
            num = None
        if num is not None and not _wpnav_leftover(name, num):
            self._remember_base(name, num)
            return
        if num is not None and _wpnav_leftover(name, num):
            self._remember_base(name, WPNAV_REST[name])

    def _rest_wanted(self, current):
        """Rest values the board is not echoing. Learns a clean value in passing."""
        self._load_disk()
        wanted = {}
        for name in WPNAV_REST:
            raw = current.get(name)
            if raw is None:
                continue
            try:
                num = float(raw)
            except (TypeError, ValueError):
                continue
            base = self._wpnav_base.get(name)
            if base is None:
                if _wpnav_leftover(name, num):
                    base = WPNAV_REST[name]
                    self._remember_base(name, base)
                else:
                    self._remember_base(name, num)
                    continue
            if abs(num - float(base)) > 0.51:
                wanted[name] = float(base)
        return wanted

    def _push_wpnav(self, force=False, baseline=False):
        """Send rest values, or the look/chase values while those are in force.

        set_param returning only means the datagram went out. The PARAM_VALUE
        echo is what the board is actually using. A late chase echo used to be
        saved as the next flight's baseline, so this keeps sending until the
        echo matches. Look and engage keep the board until they release it.
        """
        b = self.b
        if b is None or not hasattr(b, "set_param"):
            return
        current = getattr(b, "params", None)
        if not isinstance(current, dict):
            return
        if baseline or not (self._wpnav_holding or self.state in ("LOOK", "ENGAGE")):
            wanted = self._rest_wanted(current)
        else:
            wanted = dict(self._wpnav_held)
        if not wanted:
            return
        mismatched = []
        for name, value in wanted.items():
            raw = current.get(name)
            try:
                num = None if raw is None else float(raw)
            except (TypeError, ValueError):
                num = None
            if num is None or abs(num - float(value)) > 0.51:
                mismatched.append((name, float(value)))
        if not mismatched:
            return
        if not force and self._wpnav_push_t and (self.now - self._wpnav_push_t) < WPNAV_PUSH_S:
            return
        sending_rest = baseline or not (
            self._wpnav_holding or self.state in ("LOOK", "ENGAGE"))
        if sending_rest and not self._wpnav_logged:
            self._wpnav_logged = True
            self.log("[TARGET] WPNAV back to " + " ".join(
                "%s %g" % (name, value) for name, value in mismatched))
        for name, value in mismatched:
            try:
                b.set_param(name, value)
            except Exception:
                return
        self._wpnav_push_t = self.now

    def _ask_wpnav(self):
        """The cache only holds parameters something asked for.

        A chase ceiling left on the board is invisible until the echo of a
        read arrives. Ask until all six are in the cache, then the restore
        below can see them.
        """
        b = self.b
        ask = getattr(b, "request_params", None)
        if b is None or not callable(ask):
            return
        current = getattr(b, "params", None) or {}
        missing = [name for name in WPNAV_REST if name not in current]
        if not missing:
            return
        if self._wpnav_ask_t and (self.now - self._wpnav_ask_t) < 1.0:
            return
        self._wpnav_ask_t = self.now
        try:
            ask(missing)
        except Exception:
            return

    def _maintain_wpnav(self):
        self._ask_wpnav()
        self._push_wpnav(force=False)

    def _hold_params(self, updates):
        """Write FC values for this look or engage, and remember the rest values."""
        b = self.b
        if b is None:
            return
        current = getattr(b, "params", None) or {}
        for name, value in updates.items():
            self._learn_one(name, current)
            self._wpnav_held[name] = float(value)
        self._wpnav_holding = True
        self._push_wpnav(force=True)

    def _enter_engage(self):
        # Do not copy the measured speed back into the command here. The lock
        # already started the setpoint, and a copy would drop PSC.DV onto PSC.V.
        self._wpnav_logged = False
        self._hold_params(self._engage_param_values())
        self.log("[TARGET] ENGAGE — speed ceiling %.0f m/s" % self._hit_mps)

    def _restore_params(self):
        self._wpnav_holding = False
        self._wpnav_held = {}
        self._push_wpnav(force=True, baseline=True)

    def _leave_visual(self):
        self._restore_params()
        clear = getattr(self.b, "clear_guided_command", None)
        if clear:
            clear()
        self._vn = self._ve = self._vd = 0.0
        self._speed_cmd = 0.0
        self._yaw_cmd = None
        self._az_f = self._el_f = None
        self._az_prev = self._el_prev = None
        self._az_rate = self._el_rate = 0.0
        self._az_rate_f = self._el_rate_f = None
        self._w_f = self._w_prev = None
        self._w_rate = 0.0
        self._w_rate_f = None
        self._chase_since = None
        self._a_cmd = 0.0
        self._path_hdg = None
        self._los_prev = None
        self._los_rate_f = None
        self._lock_since = None
        self._vis_t = 0.0
        self._rel = None
        self._tgt = None
        self._rng = None

    def _pilot_took_over(self):
        """True once the pilot has left GUIDED for a stick mode such as ACRO."""
        mode = getattr(self.b, "mode_name", None)
        if not mode or mode in ("GUIDED", "RTL", "LAND", "BRAKE", "SMART_RTL", "AUTO_RTL"):
            return False
        self.log(f"[TARGET] pilot took over ({mode})")
        self._leave_visual()
        self.state = "DONE"
        self.active = False
        self._mark_guide("PILOT", "pilot took over")
        return True

    def _rel_alt(self):
        t = self.b.telemetry() if self.b else {}
        return t.get("rel_alt")

    def _outside_fence(self, mission_obj):
        fence = getattr(mission_obj, "fence", None)
        if fence is None or not getattr(fence, "armed", False):
            return False
        inside, edge = getattr(mission_obj, "_fence_state", (None, None))
        if inside is None:
            return False
        if inside is False:
            return True
        return edge is not None and edge < FENCE_MARGIN_M

    def _mode(self, name):
        b = self.b
        t0, sent = self.now, -1e9
        while getattr(b, "mode_name", None) != name:
            if self.now - sent >= RESEND_S:
                sent = self.now
                b.request_mode(name, allow_disarmed=True)
            if self.now - t0 > MODE_TIMEOUT:
                raise _TargetFail(f"FC did not switch to {name}")
            yield



class _NavCommand(WifiTarget):
    """Command path for nav_2. WifiTarget itself stays the seeker law.

    cycle() is still WifiTarget.cycle, so the WPNAV writes run here too.
    The aim and the velocity packet are the nav_2 path.
    """

    def __init__(self, log=None):
        super().__init__(log=log)
        self._los_prev = None
        self._los_rate_f = None
        self._los_stamp = None
        self._lead_off_t = 0.0
        self._lead_sign = 0
        self._lead_sign_t = 0.0

    def _leave_visual(self):
        super()._leave_visual()
        self._los_prev = None
        self._los_rate_f = None
        self._los_stamp = None
        self._lead_off_t = 0.0
        self._lead_sign = 0
        self._lead_sign_t = 0.0

    def _angles(self, sight, roll=0.0):
        """Azimuth and elevation of the box, with the bank taken back out.

        The camera is tilted up and fixed to the body, so a bank rotates the
        horizon in the image. Undo the tilt, undo the roll, put the tilt back.
        A target on the horizon stays at horizon elevation. roll is radians,
        positive with the right wing down.
        """
        ex, ey, fw, fh, bw, _bh = sight
        nx = _clamp(2.0 * ex / fw, -1.0, 1.0)
        ny = _clamp(2.0 * ey / fh, -1.0, 1.0)
        x_c = 1.0
        y_c = nx * math.tan(math.radians(H_FOV_DEG) / 2.0)  # right
        z_c = ny * math.tan(math.radians(V_FOV_DEG) / 2.0)  # down
        if abs(roll) > 1e-4:
            tilt = math.radians(CAM_TILT_DEG)
            ct, st = math.cos(tilt), math.sin(tilt)
            cr, sr = math.cos(roll), math.sin(roll)
            # The 15° mount is a rotation about the right axis. Invert it.
            xb = x_c * ct + z_c * st
            yb = y_c
            zb = -x_c * st + z_c * ct
            # Positive roll spins about the body forward axis.
            x0 = xb
            y0 = yb * cr - zb * sr
            z0 = yb * sr + zb * cr
            x_c = x0 * ct - z0 * st
            y_c = y0
            z_c = x0 * st + z0 * ct
        az = math.atan2(y_c, x_c)
        el_cam = math.atan2(-z_c, x_c)
        return az, el_cam, bw, fw
    def _yaw_slew_dps(self):
        """ATC_SLEW_YAW, in degrees per second. The board stores centidegrees."""
        current = getattr(self.b, "params", None) or {}
        raw = current.get("ATC_SLEW_YAW") if isinstance(current, dict) else None
        try:
            num = float(raw)
        except (TypeError, ValueError):
            num = 0.0
        if num >= 100.0:
            return num / 100.0
        return 60.0
    def _yaw_toward(self, yaw_rad, az, dt):
        """Turn onto the shaped angle. The rate stays inside the board's slew.

        az is the damped camera angle, already near zero as the box arrives,
        and it cannot point the other way until the box has crossed. The
        quiet fade inside 1.5° is the last bit of that.
        """
        desired = math.degrees(yaw_rad + az) % 360.0
        if self._yaw_cmd is None:
            self._yaw_cmd = math.degrees(yaw_rad) % 360.0
        err = (desired - self._yaw_cmd + 540.0) % 360.0 - 180.0
        slew = self._yaw_slew_dps()
        rate = _clamp(err / 0.40, -slew, slew)
        quiet = math.radians(1.5)
        if abs(az) < quiet:
            rate *= abs(az) / quiet
        self._yaw_cmd = (self._yaw_cmd + rate * dt) % 360.0
        return self._yaw_cmd
    def _los_aim(self, yaw, az, dt):
        """Line of sight and its rate, taken once per new frame.

        The yaw paired with the pixels is the yaw of that frame. Between
        frames the nose moves and the pixels do not. Counting that as target
        motion fills the lead. A delay that is the same on every frame
        cancels in the difference. Until the next frame the last rate is held.
        """
        stamp = self._sight_stamp()
        if (self._los_stamp is not None and stamp == self._los_stamp
                and self._los_prev is not None):
            return self._los_prev, self._los_rate_f or 0.0
        los = _wrap_pi(yaw + az)
        prev = self._los_prev
        prev_stamp = self._los_stamp
        self._los_stamp = stamp
        if prev is None or not prev_stamp or stamp <= prev_stamp or dt <= 0.0:
            self._los_prev = los
            self._los_rate_f = 0.0
            return los, 0.0
        frame_dt = max(1e-3, min(0.5, stamp - prev_stamp))
        delta = _wrap_pi(los - prev)
        smooth = _wrap_pi(prev + (frame_dt / (0.12 + frame_dt)) * delta)
        raw = _clamp(_wrap_pi(smooth - prev) / frame_dt, -1.5, 1.5)
        self._los_prev = smooth
        return smooth, self._smooth_rate("_los_rate_f", raw, frame_dt, tau=0.15)
    def _sight_stamp(self):
        with self._lock:
            return self._sight_t
    def _steer_path(self, los, los_rate, az, dt):
        """Aim along the line of sight. Lead only after a real cross develops.

        The aim itself is not bank-limited. The command that follows it is:
        sideways accel stays inside the chase bank, and accel along the nose
        stays inside the pitch the lens can accept. A second bank limit here
        made the aim lag the crossing target, so the aircraft arrived behind it.

        Full lead on every moving bearing did the opposite to a target that
        was still ahead. Our own miss looks like a crossing rate, LEAD_S
        aims further off the line, and the aircraft follows that crab.
        """
        if abs(az) > math.radians(LEAD_OFF_DEG):
            self._lead_off_t += dt
        else:
            self._lead_off_t = 0.0
        sign = 0
        if abs(los_rate) >= math.radians(LEAD_SIGN_DPS):
            sign = 1 if los_rate > 0.0 else -1
        if sign != 0 and sign == self._lead_sign:
            self._lead_sign_t += dt
        else:
            self._lead_sign = sign
            self._lead_sign_t = dt if sign != 0 else 0.0
        lead = 0.0
        if self._lead_off_t >= LEAD_OFF_S and self._lead_sign_t >= LEAD_SIGN_S:
            # Full lead while the bearing keeps moving. When it stops, the
            # target has turned, and the long lead would aim past the turn.
            moving = min(1.0, abs(los_rate) / math.radians(5.0))
            horizon = 1.0 + (LEAD_S - 1.0) * moving
            lead = _clamp(los_rate * horizon,
                          -math.radians(40.0), math.radians(40.0))
        self._path_hdg = _wrap_pi(los + lead)
        return self._path_hdg
    def _slow_off_los(self, speed, los):
        """Cut speed when the velocity heading has left the line of sight.

        The lower command is what _match_airframe is then allowed to publish,
        so the aircraft can brake and the turn radius shrinks. A heading
        inside OFF_LOS_DEG keeps the chase speed.
        """
        meas = self._own_vel()
        vn, ve = self._vn, self._ve
        if meas is not None and math.hypot(meas[0], meas[1]) >= 1.5:
            vn, ve = meas[0], meas[1]
        if math.hypot(vn, ve) < 1.5:
            return speed
        err = abs(_wrap_pi(math.atan2(ve, vn) - los))
        if err <= math.radians(OFF_LOS_DEG):
            return speed
        span = math.radians(OFF_LOS_SPAN_DEG)
        k = _clamp((err - math.radians(OFF_LOS_DEG)) / span, 0.0, 1.0)
        floor = min(speed, SLOW_MPS)
        return speed + (floor - speed) * k
    def _turn_toward(self, speed, a_down, a_up, los):
        """Spend the lean on the turn while the velocity is off the target.

        Commanding more speed than we are flying holds the nose near
        ANGLE_MAX. The roll is then a few degrees, the heading lags the
        line of sight, and the pass is about a metre wide. Inside 5° the
        chase speed stays. Wider than that, the command keeps the speed we
        already have and points it at the line, so the tilt becomes bank.
        Past 12° the speed itself comes down, because a 10 m/s turn cannot
        close half a metre. Once the velocity is back on the line, the chase
        may speed up again.
        """
        meas = self._own_vel()
        if meas is None:
            return speed, a_down, a_up
        ms = math.hypot(meas[0], meas[1])
        if ms < 1.5:
            return speed, a_down, a_up
        err = abs(_wrap_pi(math.atan2(meas[1], meas[0]) - los))
        # Forward accel used to take the whole ANGLE_MAX as nose-down, so the
        # roll was a few degrees and the velocity could not bend onto the
        # target. Cap that accel near 12°. A level target stays in this
        # camera, and the rest of the tilt can bank toward the line.
        a_down = min(a_down, 9.80665 * math.tan(math.radians(12.0)))
        if err > math.radians(5.0) and ms >= 6.0:
            # More than about 1 m/s of extra forward speed is what pins the
            # nose. Keep that sliver so the picture stays, and no more.
            speed = min(speed, ms + 1.0)
        return speed, a_down, a_up
    def _bleed_to_los(self, los, dt):
        """Point the remembered command along los and bleed it toward SLOW_MPS.

        Used once the picture has been gone long enough that the last fast
        heading is no longer where the target was. The airframe clamp still
        decides how hard that brake may be.
        """
        speed = math.hypot(self._vn, self._ve)
        target = min(speed, SLOW_MPS)
        dn = target * math.cos(los) - self._vn
        de = target * math.sin(los) - self._ve
        step = VERT_ACCEL * dt
        mag = math.hypot(dn, de)
        if mag > step > 0.0:
            dn *= step / mag
            de *= step / mag
        self._vn += dn
        self._ve += de
        self._a_cmd += _clamp(0.0 - self._a_cmd, -CMD_JERK_OFF * dt, CMD_JERK_OFF * dt)
        # 10° is the most nose-up this camera budgets anywhere. The picture
        # is already gone, so the brake may use that whole budget to rise
        # back toward the last line of sight.
        self._match_airframe(
            9.80665 * math.tan(math.radians(14.0)),
            9.80665 * math.tan(math.radians(10.0)),
            9.80665 * math.tan(math.radians(self._lean_deg())),
        )
    def _stop_past_path(self, path):
        """Drop any command angle that has already passed the line of sight.

        The airframe clamp is a rectangle in the nose frame. A few degrees
        off the line can sit in the corner of that rectangle, so the packet
        points past the target, the aircraft follows, and it walks through
        the line. The speed the clamp just chose stays. Only the extra angle
        is removed.
        """
        meas = self._own_vel()
        if meas is None or path is None:
            return
        flown_s = math.hypot(meas[0], meas[1])
        cmd_s = math.hypot(self._vn, self._ve)
        if flown_s < 1.5 or cmd_s < 1.0:
            return
        flown = math.atan2(meas[1], meas[0])
        commanded = math.atan2(self._ve, self._vn)
        to_path = _wrap_pi(path - flown)
        to_cmd = _wrap_pi(commanded - flown)
        if to_path * to_cmd <= 0.0:
            return
        if abs(to_cmd) <= abs(to_path) + math.radians(2.0):
            return
        self._vn = cmd_s * math.cos(path)
        self._ve = cmd_s * math.sin(path)
    def _command_center(self, dt, chase):
        """Keep the nose on the box. Fly the velocity ahead of that line of sight.

        The camera looks 15° up, so a level target sits low in the frame.
        Altitude follows its elevation above the horizon, not that offset.
        The velocity command is its own setpoint. It is not rebuilt from the
        measured speed: that glued PSC.DV to PSC.VX and the chase never asked
        for the hit speed. Forward accel stays inside the pitch the lens can
        accept. A gap of one frame repeats the last packet. After that the
        last fast heading is dropped and the last line of sight is held, slowed.
        """
        b = self.b
        sight = self._sight_now()
        if sight is None:
            return
        dt = max(dt, 1e-3)
        if not self._sight_fresh(dt):
            # The pixels still stored are where the box was. Steering on them
            # after the camera has moved turns the aircraft away from it.
            # The last climb or dive is released, so a lost picture does not
            # keep a full vertical command until the loss timer.
            self._vd += _clamp(0.0 - self._vd, -VERT_ACCEL * dt, VERT_ACCEL * dt)
            seen = self._sight_stamp()
            gone = self.now - seen if seen else 0.0
            if gone >= STALE_HOLD_S and self._los_prev is not None:
                self._bleed_to_los(self._los_prev, dt)
            yaw_deg = self._yaw_cmd
            if yaw_deg is None:
                yaw_deg = math.degrees(self._att()["yaw"])
            self._speed_cmd = math.hypot(self._vn, self._ve)
            b.guided_velocity(self._vn, self._ve, self._vd, yaw_deg=yaw_deg)
            return
        att = self._att()
        yaw = att["yaw"]
        pitch = att.get("pitch")
        if pitch is None:
            pitch = 0.0
        roll = att.get("roll") or 0.0
        az, el_cam, _bw, _fw = self._angles(sight, roll)
        cmd_az = self._shape_error("_az_f", az, dt)
        cmd_el = self._shape_error("_el_f", el_cam, dt)
        # Image rate still ends a lock early when the box is running out.
        # The lead itself uses the inertial rate, below.
        self._smooth_rate("_az_rate_f", self._az_rate, dt)
        # Horizon elevation. Pitch + 15° + camera angle. A level target is 0
        # even though it is 15° below the crosshair.
        world_el = pitch + math.radians(CAM_TILT_DEG) + el_cam
        cmd_w = self._shape_error("_w_f", world_el, dt)
        w_rate = self._smooth_rate("_w_rate_f", self._w_rate, dt)
        lead_w = _clamp(w_rate * 0.5, -math.radians(8.0), math.radians(8.0))
        el_fly = cmd_w + lead_w
        with self._lock:
            v_max = self._hit_mps
        if chase:
            if self._chase_since is None:
                self._chase_since = self.now
            ramp = _clamp((self.now - self._chase_since) / 0.6, 0.0, 1.0)
            # Slow only while the box itself is off the lens. The lead is in
            # the velocity heading, so it must not look like a corner.
            az_k = max(0.0, 1.0 - abs(cmd_az) / math.radians(46.0))
            excess = max(0.0, abs(el_fly) - math.radians(12.0))
            el_k = max(0.2, 1.0 - excess / math.radians(22.0))
            s = v_max * az_k * el_k * ramp
            vd_cap = min(8.0, v_max)
        else:
            # Centering. Yaw and climb only. Forward speed stays at rest, or
            # brakes toward rest if the search was already moving. The brake
            # uses the lens pitch below, so the nose does not toss the box out.
            s = 0.0
            vd_cap = 6.0
        # Elevation the box would have with the nose level. Budgeting from
        # the measured elevation makes the cap collapse as soon as the nose
        # drops, and the accel then hunts.
        g = 9.80665
        half = math.radians(V_FOV_DEG) * 0.5
        guard = math.radians(6.0)
        el_level = el_cam + pitch
        # Extra pitch when the nose is on the aim and either the box is on
        # the crosshair or the target is already at the right height. A level
        # target sits ~15° low in this camera even when the height is right.
        on_cross = (chase and abs(cmd_az) < math.radians(6.0)
                    and (abs(cmd_el) < math.radians(6.0)
                         or abs(el_fly) < math.radians(6.0)))
        # 14° while the box is off the crosshair. On it, the lens still
        # limits the nose: half the vertical field minus the guard.
        pitch_cap = math.radians(20.0 if on_cross else 14.0)
        room_down = _clamp(half - guard - el_level, 0.0, pitch_cap)
        room_up = _clamp(half - guard + el_level, math.radians(2.0), math.radians(10.0))
        a_down = g * math.tan(room_down)
        a_up = g * math.tan(room_up)
        # Move the command toward the collision heading. The step along the
        # nose is the pitch; it stays inside the lens. The step sideways is
        # the bank. Measured speed is not copied back in, so a lag cannot
        # pull the command down with it.
        los, los_rate = self._los_aim(yaw, az, dt)
        path = self._steer_path(los, los_rate, az, dt)
        if chase:
            s = self._slow_off_los(s, los)
            s, a_down, a_up = self._turn_toward(s, a_down, a_up, los)
        des_n = s * math.cos(path)
        des_e = s * math.sin(path)
        dn = des_n - self._vn
        de = des_e - self._ve
        fx, fy = math.cos(yaw), math.sin(yaw)
        a_fwd = _clamp((dn * fx + de * fy) / dt, -a_up, a_down)
        jerk = CMD_JERK if on_cross else CMD_JERK_OFF
        self._a_cmd += _clamp(a_fwd - self._a_cmd, -jerk * dt, jerk * dt)
        df = self._a_cmd * dt
        a_lat = g * math.tan(math.radians(self._lean_deg()))
        dr = _clamp((-dn * fy + de * fx), -a_lat * dt, a_lat * dt)
        self._vn += df * fx - dr * fy
        self._ve += df * fy + dr * fx
        sp = math.hypot(self._vn, self._ve)
        if sp > v_max > 1e-3:
            self._vn *= v_max / sp
            self._ve *= v_max / sp
        # The integrator remembers the hit speed. The packet the H7 sees
        # stays a small gap from the speed already flown, so PSC_VELXY_P
        # does not spend the whole lean catching up. The gap moves up as
        # the aircraft does, and the chase still reaches the ceiling.
        self._match_airframe(a_down, a_up, a_lat)
        self._stop_past_path(path)
        v_along = math.hypot(self._vn, self._ve)
        # Full vertical speed at 8° above or below the horizon. While closing,
        # also fly along that line of sight. The two are not added: the
        # stronger one in the right direction wins, so a level target holds
        # its height instead of diving to the crosshair.
        vd_fb = -_clamp(el_fly * (vd_cap / math.radians(8.0)), -vd_cap, vd_cap)
        vd_los = 0.0
        if chase and v_along > 0.0:
            vd_los = -v_along * math.tan(
                _clamp(el_fly, math.radians(-30.0), math.radians(30.0)))
        vd_d = min(vd_fb, vd_los) if el_fly >= 0.0 else max(vd_fb, vd_los)
        vd_d = _clamp(vd_d, -vd_cap, vd_cap)
        # Same 4 m/s² as WPNAV_ACCEL_Z, so PSC.DVZ can follow the packet.
        self._vd += _clamp(vd_d - self._vd, -VERT_ACCEL * dt, VERT_ACCEL * dt)
        self._vd = _clamp(self._vd, -vd_cap, vd_cap)
        self._speed_cmd = math.hypot(self._vn, self._ve)
        b.guided_velocity(self._vn, self._ve, self._vd,
                          yaw_deg=self._yaw_toward(yaw, cmd_az, dt))
    def _vel_p(self):
        """PSC_VELXY_P. A speed error of 1 m/s asks for this many m/s²."""
        current = getattr(self.b, "params", None) or {}
        raw = current.get("PSC_VELXY_P") if isinstance(current, dict) else None
        try:
            p = float(raw)
        except (TypeError, ValueError):
            p = 0.0
        if p <= 0.0:
            p = VEL_P_DEFAULT
        return p
    def _match_airframe(self, a_fwd, a_brake, a_lat):
        """Keep the horizontal packet inside the accel the lens and the bank can fly.

        The command is still aimed at the hit speed. Measured speed is not
        copied over it. Only the part the position controller would turn into
        extra lean is pulled back. No measured velocity means the last
        integrated command goes out unchanged.
        """
        meas = self._own_vel()
        if meas is None:
            return
        p = self._vel_p()
        yaw = self._att()["yaw"]
        fx, fy = math.cos(yaw), math.sin(yaw)
        dn = self._vn - meas[0]
        de = self._ve - meas[1]
        fwd = _clamp(dn * fx + de * fy, -a_brake / p, a_fwd / p)
        lat = _clamp(-dn * fy + de * fx, -a_lat / p, a_lat / p)
        self._vn = meas[0] + fwd * fx - lat * fy
        self._ve = meas[1] + fwd * fy + lat * fx

class WifiTargetV4(_NavCommand):
    """The fix, plus a speed ceiling when the bearing is outrunning the turn.

    Steady drag pitch on this quad leaves about 48°/s of turn at 6 m/s and
    about 12°/s at 10 m/s. A bearing rate that climbs by a few degrees over
    two seconds, and is already a sizable share of that turn, means more
    speed would be spent as nose-down and the velocity could not follow.
    The packet then stops leading the flown speed, so the aircraft holds
    the speed it has. The aim stays the current law's lead. A bearing rate
    that falls over those two seconds releases the ceiling: that is a line
    already being settled, and the chase may speed up. The current law, v2,
    and v3 are unchanged.
    """

    # Stop adding speed once the steady turn rate is under this multiple of
    # the bearing rate. At 6 m/s that multiple is a bearing of about 6°/s.
    TURN_MARGIN = 8.0
    _RATE_WINDOW = 2.0
    _RATE_RISE = math.radians(2.0)
    _RATE_RISE_MAX = math.radians(12.0)
    _RATE_FLOOR = math.radians(4.0)
    _RATE_CEIL = math.radians(25.0)
    _MASS_KG = 0.9
    _ROTOR_DRAG = 0.27
    _BODY_CDA = 0.03
    _RHO = 1.225

    def __init__(self, log=None):
        super().__init__(log=log)
        self._speed_ceiling = None
        self._rate_abs_f = None
        self._rate_hist = []

    def _turn_rate(self, speed):
        """Steady turn rate (rad/s) once the extra nose-down accel is gone.

        Rotor drag and the body drag take a pitch. ANGLE_MAX minus that
        pitch is the bank left to bend the velocity. The binary search is
        the sim's own drag balance, tan(pitch) = drag / weight.
        """
        speed = max(float(speed), 0.5)
        g = 9.80665
        lean = math.radians(self._lean_deg())
        a_max = g * math.tan(lean)
        hover = self._MASS_KG * g
        lo, hi = 1e-3, lean
        for _ in range(24):
            mid = 0.5 * (lo + hi)
            scale = min(3.0, max(0.3, 1.0 / math.sqrt(max(1e-3, math.cos(mid)))))
            drag = (self._ROTOR_DRAG * scale * speed
                    + 0.5 * self._RHO * self._BODY_CDA * speed * speed)
            if drag > hover * math.tan(mid):
                lo = mid
            else:
                hi = mid
        a_drag = g * math.tan(0.5 * (lo + hi))
        a_lat = math.sqrt(max(0.0, a_max * a_max - a_drag * a_drag))
        return a_lat / speed

    def _flown_mps(self):
        meas = self._own_vel()
        if meas is None:
            return None
        return math.hypot(meas[0], meas[1])

    def _update_speed_ceiling(self, los_rate, dt):
        """Latch the flown speed while the bearing rate is climbing into the turn.

        The first two seconds only build the comparison. A rise of a few
        degrees is the bearing running away. A rise of tens of degrees is
        the pass itself. A fall over the same window is a line being settled,
        so the ceiling comes off.
        """
        if self.state != "ENGAGE":
            self._rate_abs_f = None
            self._rate_hist = []
            return
        mag = abs(los_rate)
        if self._rate_abs_f is None or dt <= 0.0:
            self._rate_abs_f = mag
            self._rate_hist = [(0.0, mag)]
            return
        self._rate_abs_f += (dt / (0.30 + dt)) * (mag - self._rate_abs_f)
        t = self._rate_hist[-1][0] + max(dt, 0.0)
        self._rate_hist.append((t, self._rate_abs_f))
        while len(self._rate_hist) > 1 and t - self._rate_hist[0][0] > self._RATE_WINDOW + 0.5:
            self._rate_hist.pop(0)
        if t < self._RATE_WINDOW:
            return
        target_t = t - self._RATE_WINDOW
        prev_t, prev_v = min(self._rate_hist, key=lambda sample: abs(sample[0] - target_t))
        if abs(prev_t - target_t) > 0.4:
            return
        rise = self._rate_abs_f - prev_v
        if self._speed_ceiling is not None:
            if rise <= -self._RATE_RISE:
                self._speed_ceiling = None
            return
        speed = self._flown_mps()
        if speed is None or speed < 1.5:
            return
        if not (self._RATE_RISE <= rise <= self._RATE_RISE_MAX):
            return
        if self._rate_abs_f < self._RATE_FLOOR or mag > self._RATE_CEIL:
            return
        if self._turn_rate(speed) < self.TURN_MARGIN * self._rate_abs_f:
            self._speed_ceiling = speed

    def _steer_path(self, los, los_rate, az, dt):
        self._update_speed_ceiling(los_rate, dt)
        return _NavCommand._steer_path(self, los, los_rate, az, dt)

    def _turn_toward(self, speed, a_down, a_up, los):
        speed, a_down, a_up = _NavCommand._turn_toward(
            self, speed, a_down, a_up, los)
        if self._speed_ceiling is not None:
            speed = min(speed, self._speed_ceiling)
        return speed, a_down, a_up

    def _match_airframe(self, a_fwd, a_brake, a_lat):
        # A packet ahead of the flown speed is more acceleration. While the
        # ceiling is on, the forward gap is closed so the board is asked to
        # hold the speed it already has. The lateral gap still turns.
        if self._speed_ceiling is not None:
            a_fwd = 0.0
        _NavCommand._match_airframe(self, a_fwd, a_brake, a_lat)


class WifiTargetCollision(WifiTargetV4):
    """Fly the lead that stops the bearing. Charge when that lead does not fit.

    A hit is a bearing that stops moving while the range is still falling.
    The crossing speed that keeps the bearing moving is

        rate * range + flown_speed * sin(heading off the line of sight)

    and the lead that cancels it is asin(crossing / flown_speed). Range is
    the box width and TARGET_WIDTH_M (0.30 m, the width the desk plant
    draws). That lead stays put when the rate falls, because the crossing
    speed is the target's, not the rate.

    The passes that already hit are the ones whose crossing speed is
    falling, or that do not fit inside 40° at the speed we are flying.
    Those keep a pure chase: lead 0, and the charge runs. A crossing speed
    that is steady, fits inside 40°, and can be turned onto before we
    arrive pauses the charge at the current speed and flies that lead.
    If the crossing speed then climbs out of 40°, or falls away, the
    pause ends and the charge resumes. The earlier laws are unchanged.
    """

    LEAD_STOP = math.radians(40.0)
    MIN_SPEED = 5.0
    MIN_RANGE = 6.0
    MIN_CROSS = 2.0
    # A chase already this close to the collision lead is the one the fast
    # crosses win with. Pausing it to pick up the last few degrees is what
    # turned those passes away.
    MIN_LEAD = math.radians(22.0)
    FALL_WINDOW = 1.50
    FALL_MPS = 1.00
    ARM_S = 0.30
    RELEASE_S = 0.50
    QUIET_CROSS = 1.2
    DROP_MPS = 1.5
    TIME_FRACTION = 0.65
    _VC_TAU = 0.35

    def __init__(self, log=None):
        super().__init__(log=log)
        self._clear_collision()

    def _clear_collision(self):
        self._holding = False
        self._arm_t = 0.0
        self._over_t = 0.0
        self._quiet_t = 0.0
        self._drop_t = 0.0
        self._vc_f = None
        self._vc_hist = []
        self._abs_rate_hist = []
        self._hist_t = 0.0
        self._hold_cross = 0.0
        self._speed_ceiling = None

    def _update_speed_ceiling(self, los_rate, dt):
        # The rise latch sorts a pass by the bearing rate. The fast target
        # is the one with the bigger rate, so that latch cannot tell the
        # two passes apart. This law does not use it.
        return

    def _range_m(self):
        sight = self._sight_now()
        if sight is None:
            return None
        _ex, _ey, fw, _fh, bw, _bh = sight
        if bw < 2.0 or fw < 1.0:
            return None
        focal = (fw / 2.0) / math.tan(math.radians(H_FOV_DEG) / 2.0)
        return focal * TARGET_WIDTH_M / bw

    def _crossing(self, los, los_rate, speed):
        rng = self._range_m()
        meas = self._own_vel()
        if rng is None or meas is None or speed is None or speed < 1.0:
            return None, rng
        herr = _wrap_pi(math.atan2(meas[1], meas[0]) - los)
        return los_rate * rng + speed * math.sin(herr), rng

    def _push_hist(self, v_cross, los_rate, dt):
        self._hist_t += max(dt, 0.0)
        now = self._hist_t
        if v_cross is not None:
            self._vc_hist.append((now, v_cross))
            if self._vc_f is None:
                self._vc_f = v_cross
            else:
                step = max(dt, 0.0)
                self._vc_f += (step / (self._VC_TAU + step)) * (v_cross - self._vc_f)
        self._abs_rate_hist.append((now, abs(los_rate)))
        for hist in (self._vc_hist, self._abs_rate_hist):
            while len(hist) > 1 and now - hist[0][0] > 2.4:
                hist.pop(0)

    def _delta(self, hist, window):
        if len(hist) < 2:
            return None
        now_t, now_v = hist[-1]
        if now_t < window:
            return None
        target = now_t - window
        prev_t, prev_v = min(hist, key=lambda sample: abs(sample[0] - target))
        if abs(prev_t - target) > 0.25:
            return None
        return now_v - prev_v

    def _rate_falling(self):
        delta = self._delta(self._abs_rate_hist, 0.50)
        return delta is not None and delta <= -math.radians(1.0)

    def _mag_fall(self):
        """Change in crossing-speed magnitude over FALL_WINDOW. None until then."""
        if len(self._vc_hist) < 2:
            return None
        now_t, now_v = self._vc_hist[-1]
        if now_t < self.FALL_WINDOW:
            return None
        target = now_t - self.FALL_WINDOW
        prev_t, prev_v = min(self._vc_hist, key=lambda sample: abs(sample[0] - target))
        if abs(prev_t - target) > 0.25:
            return None
        return abs(now_v) - abs(prev_v)

    def _pause_ready(self, v_cross, speed, rng, los=None):
        if v_cross is None or speed is None or rng is None:
            return False
        if speed < self.MIN_SPEED or rng < self.MIN_RANGE:
            return False
        if abs(v_cross) < self.MIN_CROSS:
            return False
        if abs(v_cross) > speed * math.sin(self.LEAD_STOP):
            return False
        # Magnitude, not the signed value. A west cross is negative, and
        # a pursuit that is already winning makes that number less negative.
        fall = self._mag_fall()
        if fall is None or fall <= -self.FALL_MPS:
            return False
        lead = abs(math.asin(_clamp(v_cross / speed, -1.0, 1.0)))
        if lead < self.MIN_LEAD:
            return False
        turn = self._turn_rate(speed)
        if turn <= math.radians(5.0):
            return False
        need = self._angle_to_aim(v_cross, speed, los)
        if need / turn > self.TIME_FRACTION * rng / speed:
            return False
        return True

    def _angle_to_aim(self, v_cross, speed, los):
        """Radians the pause has to buy. This law uses the lead itself."""
        return abs(math.asin(_clamp(v_cross / speed, -1.0, 1.0)))

    def _release_hold(self, speed, los_rate, dt):
        step = max(dt, 0.0)
        vc = self._vc_f
        over = (vc is not None and speed is not None and speed > 1.0
                and abs(vc) > speed * math.sin(self.LEAD_STOP)
                and not self._rate_falling())
        self._over_t = self._over_t + step if over else 0.0
        quiet = (vc is not None and abs(vc) < self.QUIET_CROSS
                 and abs(los_rate) < math.radians(LEAD_SIGN_DPS))
        self._quiet_t = self._quiet_t + step if quiet else 0.0
        dropped = (vc is not None and abs(self._hold_cross) - abs(vc) > self.DROP_MPS)
        self._drop_t = self._drop_t + step if dropped else 0.0
        if (self._over_t >= self.RELEASE_S or self._quiet_t >= LEAD_SIGN_S
                or self._drop_t >= self.RELEASE_S):
            self._holding = False
            self._speed_ceiling = None
            self._arm_t = 0.0
            self._over_t = 0.0
            self._quiet_t = 0.0
            self._drop_t = 0.0
            self._hold_cross = 0.0

    def _steer_path(self, los, los_rate, az, dt):
        if self.state != "ENGAGE" or los is None:
            self._clear_collision()
            self._path_hdg = 0.0 if los is None else los
            return self._path_hdg
        speed = self._flown_mps()
        v_cross, rng = self._crossing(los, los_rate, speed)
        self._push_hist(v_cross, los_rate, dt)
        if self._holding:
            self._release_hold(speed, los_rate, dt)
        if not self._holding:
            if self._pause_ready(v_cross, speed, rng, los):
                self._arm_t += max(dt, 0.0)
                if self._arm_t >= self.ARM_S:
                    self._holding = True
                    self._speed_ceiling = speed
                    self._hold_cross = self._vc_f if self._vc_f is not None else v_cross
                    self._over_t = 0.0
                    self._quiet_t = 0.0
                    self._drop_t = 0.0
            else:
                self._arm_t = 0.0
                self._speed_ceiling = None
        if not self._holding or speed is None or speed < 1.0 or self._vc_f is None:
            self._path_hdg = los
            return self._path_hdg
        lead = math.asin(_clamp(self._vc_f / speed, -1.0, 1.0))
        lead = _clamp(lead, -self.LEAD_STOP, self.LEAD_STOP)
        self._path_hdg = _wrap_pi(los + lead)
        return self._path_hdg

    def _slow_off_los(self, speed, los):
        # That cut treats any heading off the line of sight as a miss and
        # brakes toward 4 m/s. The collision lead is supposed to be off the
        # line. Braking it would throw the crossing speed back out of 40°.
        if self._speed_ceiling is not None:
            return speed
        return _NavCommand._slow_off_los(self, speed, los)

    def _match_airframe(self, a_fwd, a_brake, a_lat):
        WifiTargetV4._match_airframe(self, a_fwd, a_brake, a_lat)
        cap = self._speed_ceiling
        if cap is None:
            return
        speed = math.hypot(self._vn, self._ve)
        if speed > cap > 1e-3:
            scale = cap / speed
            self._vn *= scale
            self._ve *= scale


class Nav2(WifiTargetCollision):
    """nav_2. The pause counts the turn from the nose, not the line.

    On the 6 m/s miss the nose was still 9° the other side of the line of
    sight while the lead was +26°. The old check measured the lead alone
    and started the pause, and the nose never arrived. The angle now is
    from the flown heading to that aim. A nose already on the way makes
    the pause easier. A nose on the wrong side makes it wait. A falling
    crossing speed, and one that does not fit in 40°, still keep the
    charge. WifiTargetCollision is unchanged.
    """

    def _angle_to_aim(self, v_cross, speed, los):
        lead = math.asin(_clamp(v_cross / speed, -1.0, 1.0))
        if los is None or speed is None or speed < 1.0:
            return abs(lead)
        meas = self._own_vel()
        if meas is None:
            return abs(lead)
        flown = math.atan2(meas[1], meas[0])
        return abs(_wrap_pi((los + lead) - flown))


class _TargetFail(Exception):
    pass
