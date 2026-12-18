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

import math
import threading
from time import perf_counter

EARTH_R = 6_371_000.0

# ---- tunables ---------------------------------------------------------------

TAKEOFF_ALT   = 10.0     # metres above ground for the initial climb
APPROACH_TOL  = 3.0      # metres — close enough to call "at target"
ALT_LIMIT     = 120.0    # RTL above this (above home)
FENCE_MARGIN_M = 15.0    # RTL when this close to a drawn geofence
MAX_SPEED     = 15.0     # m/s horizontal approach speed cap
# Auto-engage cannot brake a 15 m/s search during the lock. Nose-up room on a
# level target is about 2°, so two seconds of lock shed well under 1 m/s.
# 6 m/s is slow enough to yaw the velocity onto the box, and the chase then
# climbs to the hit ceiling. It does not slow down again as the box grows.
LOOK_ENTRY_MPS = 6.0
CLIMB_SPEED   = 5.0      # m/s vertical
RESEND_S      = 0.5      # resend the GUIDED position every this many seconds
TARGET_STALE_S = 5.0     # no update: hover
TARGET_LOST_S  = 15.0    # no update: RTL
# The camera is fixed 15° up. IMX477 mode 0 reads 3840x2160 at 1.55 um
# per pixel, 5.952 mm by 3.348 mm. The lens is marked 6 mm, so the frame
# is 2*atan(size/2/6mm): 52.8° by 31.2°. A level airframe then sees from
# about 0.6° below the horizon to about 30.6° above it.
CAM_TILT_DEG  = 15.0
H_FOV_DEG     = 52.8
V_FOV_DEG     = 31.2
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
# PSC_VELXY_P on this board. Feedforward on that loop is 0, so a speed
# error becomes acceleration at this gain. The packet leads the flown
# speed by the camera accel divided by this P, which keeps the lean on
# the lens instead of on ANGLE_MAX.
VEL_P_DEFAULT = 2.0
CMD_JERK      = 2.0      # m/s³ on the crosshair, and the WPNAV_JERK we write
CMD_JERK_OFF  = 1.4      # m/s³ while the box is off the crosshair
# The chase no longer estimates range from the box. The desk plant still
# draws a 0.30 m target, so this width stays.
TARGET_WIDTH_M = 0.30
PRE_ARM_TIMEOUT = 8.0
ARM_TIMEOUT     = 5.0
TAKEOFF_TIMEOUT = 30.0
MODE_TIMEOUT    = 4.0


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
        self._los_stamp = None
        self._los_rate_f = None
        self._vn = self._ve = self._vd = 0.0
        self._speed_cmd = 0.0
        self._params_saved = None    # FC values to restore after an engage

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
        """A real bounding box. A Kalman prediction is not a sight.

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

        return self.state

    def _do_end(self, mode):
        """Stop guiding and ask the FC for RTL or LAND. Active until disarm."""
        self._leave_visual()
        self._gen = None
        if self.b is not None and self.b.armed:
            self.b.request_mode(mode)
            self.state = "LAND" if mode == "LAND" else "RTL"
            self.active = True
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
                yield
                continue
            h = self._rel_alt()
            if h is not None and h >= TAKEOFF_ALT - 1.0:
                break
            if self.now - sent >= 3.0:
                sent = self.now
                b.guided_takeoff(TAKEOFF_ALT)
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
                # velocity is no longer the task.
                clear = getattr(b, "clear_guided_command", None)
                if clear:
                    clear()
                self.state = "RTL"
                yield
                continue

            if self._outside_fence(mission_obj):
                self.log("[TARGET] geofence — RTL")
                self._leave_visual()
                b.request_mode("RTL")
                self.state = "RTL"
                yield
                continue

            h_now = self._rel_alt()
            if h_now is not None and h_now > ALT_LIMIT:
                self.log("[TARGET] altitude limit — RTL")
                self._leave_visual()
                b.request_mode("RTL")
                self.state = "RTL"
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
                yield
                continue

            # A real box takes over, even if the search point is briefly
            # stale. A prediction does not. Look goes back to the search.
            # A chase that has already started goes home when Auto RTL is on.
            if self._visual_locked():
                self._guide_visual()
                yield
                continue
            if self.state == "ENGAGE" and self._auto_rtl:
                self.log("[TARGET] engage lost — RTL")
                self._leave_visual()
                b.request_mode("RTL")
                self.state = "RTL"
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
            else:
                # Approach: velocity toward the target. The nose does not
                # swing onto the path when a look heading is set.
                if self.now - sent >= 0.2:  # 5 Hz
                    sent = self.now
                    # Auto-engage has to look before it chases. A 15 m/s arrival
                    # cannot be stopped inside the lock, so the search is
                    # already at the entry speed when the box appears.
                    cap = LOOK_ENTRY_MPS if self._auto else MAX_SPEED
                    speed = min(cap, max(1.0, d * 0.5))  # slow down near the target
                    brg = math.radians(_bearing(pos, (tgt[0], tgt[1])))
                    vn = speed * math.cos(brg)
                    ve = speed * math.sin(brg)
                    dh = tgt_alt - h
                    vd = -min(CLIMB_SPEED, max(-CLIMB_SPEED, dh * 0.5))
                    b.guided_velocity(vn, ve, vd, yaw_deg=yaw)
                self.state = "FOLLOWING"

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
            self._los_stamp = None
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
        att = self._att()
        az, _el, _bw, _fw = self._angles(sight, att.get("roll") or 0.0)
        cmd_az = self._shape_error("_az_f", az, dt)
        yaw = self._yaw_toward(att["yaw"], cmd_az, dt)
        self._speed_cmd = 0.0
        if self.now - getattr(self, "_look_sent", -1e9) >= 0.1:
            self._look_sent = self.now
            b.guided_goto(pos[0], pos[1], h, yaw_deg=yaw)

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

    def _sight_stamp(self):
        with self._lock:
            return self._sight_t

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
        az, _el, _bw, _fw = self._angles(sight, self._att().get("roll") or 0.0)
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
            # The last climb or dive is released, so a lost picture does not
            # keep a full vertical command until the loss timer.
            self._vd += _clamp(0.0 - self._vd, -VERT_ACCEL * dt, VERT_ACCEL * dt)
            yaw_deg = self._yaw_cmd
            if yaw_deg is None:
                yaw_deg = math.degrees(self._att()["yaw"])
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
        # The integrator remembers the hit speed. The packet the H7 sees
        # stays a small gap from the speed already flown, so PSC_VELXY_P
        # does not spend the whole lean catching up. The gap moves up as
        # the aircraft does, and the chase still reaches the ceiling.
        self._match_airframe(a_down, a_up, a_lat)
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
        if current.get("WPNAV_ACCEL") == 100.0:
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

    def _hold_params(self, updates):
        """Write FC values for this look or engage, and remember the originals."""
        b = self.b
        if b is None:
            return
        current = getattr(b, "params", None) or {}
        if self._params_saved is None:
            self._params_saved = {}
        for name, value in updates.items():
            if name not in self._params_saved:
                old = current.get(name) if isinstance(current, dict) else None
                try:
                    self._params_saved[name] = None if old is None else float(old)
                except (TypeError, ValueError):
                    self._params_saved[name] = None
            if hasattr(b, "set_param") and b.set_param(name, value):
                if isinstance(current, dict):
                    current[name] = value

    def _enter_engage(self):
        # Do not copy the measured speed back into the command here. The lock
        # already started the setpoint, and a copy would drop PSC.DV onto PSC.V.
        self._hold_params(self._engage_param_values())
        self.log("[TARGET] ENGAGE — speed ceiling %.0f m/s" % self._hit_mps)

    def _restore_params(self):
        saved, self._params_saved = self._params_saved, None
        b = self.b
        if not saved or b is None or not hasattr(b, "set_param"):
            return
        current = getattr(b, "params", None)
        for name, old in saved.items():
            if old is None:
                continue
            if b.set_param(name, old) and isinstance(current, dict):
                current[name] = old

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
        self._los_stamp = None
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


class _TargetFail(Exception):
    pass
