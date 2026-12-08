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
CLIMB_SPEED   = 5.0      # m/s vertical
RESEND_S      = 0.5      # resend the GUIDED position every this many seconds
TARGET_STALE_S = 5.0     # no update: hover
TARGET_LOST_S  = 15.0    # no update: RTL
# The camera is fixed 15° up. The lens is 62.2° x 48.8°, so a level
# airframe sees from about 9° below the horizon to about 39° above it.
CAM_TILT_DEG  = 15.0
H_FOV_DEG     = 62.2
V_FOV_DEG     = 48.8
VISUAL_LOST_S = 2.0      # no box (and no prediction) for this long: resume search
LOCK_S_DEFAULT = 2.0
HIT_MPS_DEFAULT = 20.0
HIT_MPS_MIN, HIT_MPS_MAX = 5.0, 25.0
LOCK_S_MIN, LOCK_S_MAX = 0.5, 10.0
PN_N          = 4.0      # proportional-navigation gain
BANK_MAX_DEG  = 35.0     # turn limit inside ANGLE_MAX (40°)
YAW_SLEW_DPS  = 90.0
VERT_ACCEL    = 4.0      # m/s² the engage climb is allowed to change
TARGET_WIDTH_M = 0.30
TERMINAL_RANGE_M = 2.5
TERMINAL_FILL = 0.35
PRE_ARM_TIMEOUT = 8.0
ARM_TIMEOUT     = 5.0
TAKEOFF_TIMEOUT = 30.0
MODE_TIMEOUT    = 4.0


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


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
        self._lock_s = LOCK_S_DEFAULT
        self._hit_mps = HIT_MPS_DEFAULT
        self._lock_since = None
        self._yaw_cmd = None
        self._vis_t = 0.0
        self._los_prev = None
        self._los_rate = 0.0
        self._vn = self._ve = self._vd = 0.0
        self._speed_cmd = 0.0
        self._params_saved = None    # FC values to restore after an engage

    # ---- called from the HTTP thread -----------------------------------------

    def set_target(self, lat, lon, alt):
        """Update the target position (called at ~5 Hz from the ground planner)."""
        with self._lock:
            self._target = (float(lat), float(lon), float(alt))
            self._target_t = perf_counter()

    def clear_target(self):
        with self._lock:
            self._target = None
            self._target_t = 0.0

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
                # FC is going home — just watch for disarm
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

            # A box (or its prediction) takes over, even if the search point
            # is briefly stale. The search is used again once the box is gone.
            if self._visual_locked():
                self._guide_visual()
                yield
                continue
            if self.state in ("LOOK", "ENGAGE"):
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

            if d < APPROACH_TOL and abs(h - tgt_alt) < 2.0:
                # At the target — hold position, point nose at target
                if self.now - sent >= RESEND_S:
                    sent = self.now
                    yaw = _bearing(pos, (tgt[0], tgt[1]))
                    b.guided_goto(tgt[0], tgt[1], tgt_alt, yaw_deg=yaw)
                self.state = "FOLLOWING"
            else:
                # Approach: velocity toward the target
                if self.now - sent >= 0.2:  # 5 Hz
                    sent = self.now
                    speed = min(MAX_SPEED, max(1.0, d * 0.5))  # slow down near the target
                    brg = math.radians(_bearing(pos, (tgt[0], tgt[1])))
                    vn = speed * math.cos(brg)
                    ve = speed * math.sin(brg)
                    dh = tgt_alt - h
                    vd = -min(CLIMB_SPEED, max(-CLIMB_SPEED, dh * 0.5))
                    yaw = math.degrees(brg) % 360
                    b.guided_velocity(vn, ve, vd, yaw_deg=yaw)
                self.state = "FOLLOWING"

            yield

    # ---- helpers -------------------------------------------------------------

    def _visual_locked(self):
        with self._lock:
            sight, seen = self._sight, self._sight_t
        if sight is None or seen <= 0.0:
            return False
        return (self.now - seen) < VISUAL_LOST_S

    def _guide_visual(self):
        """Hold and yaw onto the box, then engage if that option is on."""
        if self._lock_since is None:
            self._lock_since = self.now
            self._yaw_cmd = None
            self._los_prev = None
            self._los_rate = 0.0
        if self.state == "ENGAGE" and not self._auto:
            self._restore_params()
            self._vn = self._ve = self._vd = 0.0
            self._speed_cmd = 0.0
            self.state = "LOOK"
        if self.state != "ENGAGE":
            self.state = "LOOK"
            if self._auto and (self.now - self._lock_since) >= self._lock_s:
                self._enter_engage()
                self.state = "ENGAGE"
        dt = 0.05
        if self._vis_t:
            dt = min(0.5, max(0.0, self.now - self._vis_t))
        self._vis_t = self.now
        if self.state == "ENGAGE":
            self._command_engage(dt)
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

    def _slew_yaw(self, yaw_rad, az, dt):
        desired = math.degrees(yaw_rad + az) % 360.0
        if self._yaw_cmd is None:
            self._yaw_cmd = math.degrees(yaw_rad) % 360.0
        err = (desired - self._yaw_cmd + 540.0) % 360.0 - 180.0
        step = _clamp(err, -YAW_SLEW_DPS * dt, YAW_SLEW_DPS * dt)
        self._yaw_cmd = (self._yaw_cmd + step) % 360.0
        return self._yaw_cmd

    def _command_look(self, dt):
        """Stop, hold this height, and yaw the camera onto the box."""
        b = self.b
        pos, h = b.position(), self._rel_alt()
        sight = self._sight_now()
        if not pos or h is None or sight is None:
            return
        az, _el, _bw, _fw = self._angles(sight)
        yaw = self._slew_yaw(self._att()["yaw"], az, dt)
        self._speed_cmd = 0.0
        if self.now - getattr(self, "_look_sent", -1e9) >= 0.1:
            self._look_sent = self.now
            b.guided_goto(pos[0], pos[1], h, yaw_deg=yaw)

    def _speed_cap(self, az, el_cam, los_rate, v_max):
        """Fastest horizontal speed that can still keep the box near centre."""
        half_h = math.radians(H_FOV_DEG) / 2.0
        half_v = math.radians(V_FOV_DEG) / 2.0
        center_h = max(0.0, 1.0 - abs(az) / half_h) if half_h else 1.0
        center_v = max(0.0, 1.0 - abs(el_cam) / half_v) if half_v else 1.0
        center = min(center_h, center_v)
        v_center = v_max * max(0.15, center * center)
        a_max = 9.80665 * math.tan(math.radians(BANK_MAX_DEG))
        if abs(los_rate) > 1e-3:
            v_turn = a_max / (PN_N * abs(los_rate))
        else:
            v_turn = v_max
        return min(v_max, v_center, v_turn), a_max

    def _command_engage(self, dt):
        """Proportional navigation in GUIDED. The nose stays on the box."""
        b = self.b
        sight = self._sight_now()
        if sight is None or dt <= 0.0:
            return
        az, el_cam, bw, fw = self._angles(sight)
        att = self._att()
        yaw, pitch = att["yaw"], att.get("pitch") or 0.0
        los = yaw + az
        if self._los_prev is None:
            rate = 0.0
            self._los_prev = los
        else:
            delta = los - self._los_prev
            while delta > math.pi:
                delta -= 2.0 * math.pi
            while delta < -math.pi:
                delta += 2.0 * math.pi
            rate = delta / dt
            self._los_prev += delta
        blend = dt / (0.12 + dt)
        self._los_rate += blend * (rate - self._los_rate)

        with self._lock:
            v_max = self._hit_mps
        v_cap, a_max = self._speed_cap(az, el_cam, self._los_rate, v_max)
        fill = bw / float(fw) if fw else 0.0
        rng = None
        if bw > 1.0 and fw:
            f_px = (fw / 2.0) / math.tan(math.radians(H_FOV_DEG) / 2.0)
            rng = f_px * TARGET_WIDTH_M / bw
        terminal = ((rng is not None and rng <= TERMINAL_RANGE_M)
                    or fill >= TERMINAL_FILL)
        if terminal and (fill >= TERMINAL_FILL or abs(az) < math.radians(8.0)):
            v_cap = v_max

        ux, uy = math.cos(los), math.sin(los)
        px, py = -math.sin(los), math.cos(los)
        v_along = self._vn * ux + self._ve * uy
        v_perp = self._vn * px + self._ve * py
        v_along += _clamp(v_cap - v_along, -a_max * dt, a_max * dt)
        a_perp = PN_N * max(v_along, 0.0) * self._los_rate
        v_perp += _clamp(a_perp * dt, -a_max * dt, a_max * dt)
        if terminal and (fill >= TERMINAL_FILL or abs(az) < math.radians(8.0)):
            v_along, v_perp = v_cap, 0.0
        speed = math.hypot(v_along, v_perp)
        if speed > v_cap > 1e-6:
            v_along *= v_cap / speed
            v_perp *= v_cap / speed
        self._vn = v_along * ux + v_perp * px
        self._ve = v_along * uy + v_perp * py

        el = _clamp(el_cam + pitch + math.radians(CAM_TILT_DEG),
                    math.radians(-50.0), math.radians(50.0))
        half_v = math.radians(V_FOV_DEG) / 2.0
        center_v = max(0.15, 1.0 - abs(el_cam) / half_v) if half_v else 1.0
        vd_lim = min(10.0, v_max) * (1.0 if terminal else center_v)
        vd_want = _clamp(-v_along * math.tan(el), -vd_lim, vd_lim)
        self._vd += _clamp(vd_want - self._vd, -VERT_ACCEL * dt, VERT_ACCEL * dt)
        self._speed_cmd = math.hypot(self._vn, self._ve)
        b.guided_velocity(self._vn, self._ve, self._vd,
                          yaw_deg=self._slew_yaw(yaw, az, dt))

    def _engage_param_values(self):
        """FC ceilings for this engage. The command itself may be slower."""
        hit = self._hit_mps
        return {
            "WPNAV_SPEED": hit * 100.0,
            "WPNAV_ACCEL": round(100.0 * 9.80665 * math.tan(math.radians(BANK_MAX_DEG))),
            "WPNAV_SPEED_UP": min(hit, 10.0) * 100.0,
            "WPNAV_SPEED_DN": min(hit, 10.0) * 100.0,
            "WPNAV_ACCEL_Z": VERT_ACCEL * 100.0,
        }

    def _enter_engage(self):
        if self._params_saved is not None:
            return
        b = self.b
        current = getattr(b, "params", None) or {}
        saved = {}
        for name, value in self._engage_param_values().items():
            old = current.get(name) if isinstance(current, dict) else None
            try:
                saved[name] = None if old is None else float(old)
            except (TypeError, ValueError):
                saved[name] = None
            if hasattr(b, "set_param") and b.set_param(name, value):
                if isinstance(current, dict):
                    current[name] = value
        self._params_saved = saved
        self._vn = self._ve = self._vd = 0.0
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
        self._vn = self._ve = self._vd = 0.0
        self._speed_cmd = 0.0
        self._los_prev = None
        self._los_rate = 0.0
        self._yaw_cmd = None
        self._lock_since = None
        self._vis_t = 0.0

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
