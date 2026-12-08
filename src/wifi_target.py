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
PRE_ARM_TIMEOUT = 8.0
ARM_TIMEOUT     = 5.0
TAKEOFF_TIMEOUT = 30.0
MODE_TIMEOUT    = 4.0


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

    STATES = ("IDLE", "ARMING", "TAKEOFF", "FOLLOWING", "HOVER", "RTL", "LAND", "DONE")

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
                b.request_mode("RTL")
                self.state = "RTL"
                yield
                continue

            h_now = self._rel_alt()
            if h_now is not None and h_now > ALT_LIMIT:
                self.log("[TARGET] altitude limit — RTL")
                b.request_mode("RTL")
                self.state = "RTL"
                yield
                continue

            # Target freshness
            with self._lock:
                tgt = self._target
                tgt_age = self.now - self._target_t if self._target_t else 1e9

            if tgt is None or tgt_age > TARGET_LOST_S:
                self.log("[TARGET] target lost — RTL")
                b.request_mode("RTL")
                self.state = "RTL"
                yield
                continue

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

    def _pilot_took_over(self):
        """True once the pilot has left GUIDED for a stick mode such as ACRO."""
        mode = getattr(self.b, "mode_name", None)
        if not mode or mode in ("GUIDED", "RTL", "LAND", "BRAKE", "SMART_RTL", "AUTO_RTL"):
            return False
        self.log(f"[TARGET] pilot took over ({mode})")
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
