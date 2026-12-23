#!/usr/bin/env python3
"""Rebuild one flight as a 3D path plus a white frame for every detection.

Each flight gets its own folder under flight_reconstruction/. The desk
example is flight_test. A real control log becomes flight_1, then
flight_2, and so on:

    python3 src/flight_reconstruction.py
    python3 src/flight_reconstruction.py --chase
    python3 src/flight_reconstruction.py src/data/control_YYYYMMDD_HHMMSS.csv
    python3 src/flight_reconstruction.py --publish

trajectory.html is one file. The box is drawn inside the page, so the
file still shows the box on another computer. trajectory.png is the
still. frames/ keeps the same white tiles on disk.

--publish reads every src/data/control_YYYYMMDD_HHMMSS.csv and writes
flight_reconstruction/by_day/YYYY-MM-DD/flight_N/flight_N_YYYY-MM-DD.html.
That same run folder gets the csv copy. The Jetson bin listener's
fc_YYYYMMDD_HHMMSS.BIN for that arm is moved there as
flight_N_YYYY-MM-DD.bin. The onboard flight_*.mp4 named in the
control log's meta file is copied, not moved. flight_1 is the earliest log that
day. index.json lists the days with the newest day first. A page that
already matches its log is left as it is. The csv copy is refreshed
when the log changes.

The tiles have no camera picture. They only show where the box sat
relative to the center. Roll, pitch, yaw and throttle stay on the path.

Numbers sit once per tracked second. The seeker controller logs a row
at SEND_HZ (50 Hz), so a real control file is much finer than one row
a second; the digits mark the seconds, and the hover still follows
every logged row.
"""
import bisect
import csv
import json
import math
import os
import re
import shutil
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT_ROOT = ROOT / "flight_reconstruction"
_STAMP = re.compile(r"^control_(\d{4})(\d{2})(\d{2})_(\d{6})(?:_\d+)?\.csv$")
HTML_VERSION = "8"
CAM_TILT_DEG = 15.0
H_FOV_DEG = 62.2
V_FOV_DEG = 48.8
_DAY_NAME = re.compile(r"^\d{4}-\d{2}-\d{2}$")
EARTH_R = 6378137.0
FRAME_W, FRAME_H = 640, 480
LOG_FRAME_W, LOG_FRAME_H = 640, 640
TILE_W = 160


def _num(text):
    if text is None:
        return None
    text = str(text).strip()
    if text == "":
        return None
    try:
        return float(text)
    except ValueError:
        return None


def _unwrap(degrees):
    if not degrees:
        return []
    out = [degrees[0]]
    for value in degrees[1:]:
        step = (value - out[-1] + 180.0) % 360.0 - 180.0
        out.append(out[-1] + step)
    return out


def _swing(degrees):
    series = _unwrap(degrees)
    if len(series) < 2:
        return 0.0
    return max(series) - min(series)


def _throttle(row, pwm_is_real):
    own = _num(row.get("throttle"))
    if own is not None:
        return own / 1000.0 if own > 2.0 else own
    if pwm_is_real:
        pwm = _num(row.get("pwm_thr"))
        if pwm is None:
            return None
        return max(0.0, min(1.0, (pwm - 1000.0) / 1000.0))
    stick = _num(row.get("throttle_stick"))
    if stick is None:
        return None
    return max(0.0, min(1.0, (stick + 1.0) / 2.0))


def _tgt(row):
    north = _num(row.get("tgt_north_m"))
    east = _num(row.get("tgt_east_m"))
    alt = _num(row.get("tgt_alt_m"))
    if north is None or east is None or alt is None:
        return None
    return dict(n=north, e=east, alt=alt,
                lat=_num(row.get("tgt_lat")), lon=_num(row.get("tgt_lon")))


def _has_box(row):
    fresh = row.get("detection_fresh")
    if fresh not in (None, ""):
        if str(fresh).strip() not in ("1", "true", "True"):
            return False
    width = _num(row.get("bbox_w"))
    if width is None or width <= 0 or str(row.get("ex", "")).strip() == "":
        return False
    return True


def load_document(path):
    """Rows of one flight. Position is metres north, east, and altitude."""
    with open(path, newline="") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        raise SystemExit("no rows in %s" % path)
    pwm_values = [_num(row.get("pwm_thr")) for row in rows]
    pwm_values = [v for v in pwm_values if v is not None]
    pwm_is_real = bool(pwm_values) and max(pwm_values) > 100.0

    lats, lons = [], []
    for row in rows:
        lat = _num(row.get("lat"))
        lon = _num(row.get("lon"))
        if lat is None:
            lat = _num(row.get("gps_lat"))
        if lon is None:
            lon = _num(row.get("gps_lon"))
        lats.append(lat)
        lons.append(lon)
    origin = next((i for i, lat in enumerate(lats) if lat is not None and lons[i] is not None), None)

    points = []
    for i, row in enumerate(rows):
        north = _num(row.get("north_m"))
        east = _num(row.get("east_m"))
        alt = _num(row.get("alt_m"))
        if alt is None:
            alt = _num(row.get("height_m"))
        if alt is None:
            alt = _num(row.get("rel_alt_m"))
        lat, lon = lats[i], lons[i]
        if origin is not None and lat is not None and lon is not None:
            lat0 = math.radians(lats[origin])
            north = math.radians(lat - lats[origin]) * EARTH_R
            east = math.radians(lon - lons[origin]) * EARTH_R * math.cos(lat0)
        elif north is None or east is None:
            continue
        if alt is None:
            continue
        roll = _num(row.get("roll_deg"))
        if roll is None:
            roll = _num(row.get("meas_roll_deg"))
        pitch = _num(row.get("pitch_deg"))
        if pitch is None:
            pitch = _num(row.get("meas_pitch_deg"))
        yaw = _num(row.get("yaw_deg"))
        if yaw is None:
            yaw = _num(row.get("meas_yaw_deg"))
        if yaw is None:
            yaw = _num(row.get("heading_deg"))
        frame_w = int(_num(row.get("frame_w")) or LOG_FRAME_W)
        frame_h = int(_num(row.get("frame_h")) or LOG_FRAME_H)
        points.append(dict(
            t=_num(row.get("t_s")) or 0.0,
            n=north, e=east, alt=alt,
            roll=0.0 if roll is None else roll,
            pitch=0.0 if pitch is None else pitch,
            yaw=0.0 if yaw is None else yaw,
            throttle=_throttle(row, pwm_is_real),
            box=_has_box(row),
            ex=_num(row.get("ex")) or 0.0,
            ey=_num(row.get("ey")) or 0.0,
            bw=_num(row.get("bbox_w")) or 0.0,
            bh=_num(row.get("bbox_h")) or 0.0,
            fw=frame_w, fh=frame_h,
            phase=(row.get("phase") or "").strip(),
            mode=(row.get("mode") or "").strip().upper(),
            tgt=_tgt(row),
            lat=lat, lon=lon,
            speed=_num(row.get("ground_speed_mps")),
            climb=_num(row.get("climb_mps")),
            fix=_num(row.get("gps_fix")),
            sats=_num(row.get("gps_sats")),
            battery_v=_num(row.get("battery_v")),
            battery_pct=_num(row.get("battery_pct")),
            rng=_num(row.get("range_m"))
            if _num(row.get("range_m")) is not None
            else _num(row.get("det_distance_m")),
            cmd_vn=_num(row.get("cmd_vn")),
            cmd_ve=_num(row.get("cmd_ve")),
            cmd_vd=_num(row.get("cmd_vd")),
            psc_vn=_num(row.get("psc_vn")),
            psc_ve=_num(row.get("psc_ve")),
            psc_vd=_num(row.get("psc_vd")),
        ))
    if len(points) < 2:
        raise SystemExit("need at least two positioned rows in %s" % path)
    _fill_motion(points)
    _velocity_paths(points)
    return points


def _velocity_paths(points):
    """Integrate the sent command and the flown velocity from the first fix.

    Both are north, east, and down, in m/s. A gap longer than half a second
    holds the path. A log without those columns leaves that path off the page.
    """
    def walk(keys, outs):
        north = points[0]["n"]
        east = points[0]["e"]
        alt = points[0]["alt"]
        prev_t = points[0]["t"]
        prev = None
        moved = False
        for i, point in enumerate(points):
            if i:
                dt = point["t"] - prev_t
                prev_t = point["t"]
                if prev is not None and 0.0 < dt <= 0.5:
                    north += prev[0] * dt
                    east += prev[1] * dt
                    alt -= prev[2] * dt
                    moved = True
            raw = [point.get(key) for key in keys]
            prev = None if any(value is None for value in raw) else tuple(raw)
            point[outs[0]] = north
            point[outs[1]] = east
            point[outs[2]] = alt
        if not moved:
            for point in points:
                for key in outs:
                    point.pop(key, None)

    if len(points) < 2:
        return
    walk(("cmd_vn", "cmd_ve", "cmd_vd"), ("cn", "ce", "ca"))
    walk(("psc_vn", "psc_ve", "psc_vd"), ("fn", "fe", "fa"))


def _fill_motion(points):
    """Speed and climb from the GPS track when the log did not record them."""
    for i, point in enumerate(points):
        tgt = point.get("tgt")
        if point.get("rng") is None and tgt is not None:
            point["rng"] = math.sqrt(
                (tgt["n"] - point["n"]) ** 2
                + (tgt["e"] - point["e"]) ** 2
                + (tgt["alt"] - point["alt"]) ** 2)
        if i == 0:
            continue
        prev = points[i - 1]
        dt = point["t"] - prev["t"]
        if dt <= 1e-3:
            continue
        if point.get("speed") is None:
            point["speed"] = math.hypot(point["n"] - prev["n"], point["e"] - prev["e"]) / dt
        if point.get("climb") is None:
            point["climb"] = (point["alt"] - prev["alt"]) / dt
    for i, point in enumerate(points):
        if point.get("vn") is not None and point.get("ve") is not None:
            continue
        vn, ve = _track_velocity(points, i)
        if vn is None:
            continue
        point["vn"] = vn
        point["ve"] = ve
    if len(points) > 1:
        if points[0].get("speed") is None:
            points[0]["speed"] = points[1].get("speed")
        if points[0].get("climb") is None:
            points[0]["climb"] = points[1].get("climb")
    _fill_aim(points)
    _fill_command(points)


def _track_velocity(points, index, window=0.4):
    """North and east speed from the track, averaged over a short window.

    One control row is 20 ms. A single step is mostly GPS noise.
    """
    t = points[index]["t"]
    lo = index
    while lo > 0 and t - points[lo - 1]["t"] <= window * 0.5:
        lo -= 1
    hi = index
    while hi + 1 < len(points) and points[hi + 1]["t"] - t <= window * 0.5:
        hi += 1
    if hi == lo and index + 1 < len(points):
        hi = index + 1
        lo = index
    dt = points[hi]["t"] - points[lo]["t"]
    if dt <= 1e-3:
        return None, None
    return ((points[hi]["n"] - points[lo]["n"]) / dt,
            (points[hi]["e"] - points[lo]["e"]) / dt)


def _aim_at_box(point):
    """Unit north, east, and up from the aircraft toward the box.

    The camera is fixed 15° above the nose. ex and ey are pixels from
    the center, ey positive down. A box above the center points up.
    A box to the right of center points to the right of the nose.
    """
    if not point.get("box"):
        return None
    fw = point.get("fw") or 0
    fh = point.get("fh") or 0
    if fw <= 0 or fh <= 0:
        return None
    nx = max(-1.0, min(1.0, 2.0 * point["ex"] / float(fw)))
    ny = max(-1.0, min(1.0, 2.0 * point["ey"] / float(fh)))
    az = math.atan(nx * math.tan(math.radians(H_FOV_DEG) / 2.0))
    el = -math.atan(ny * math.tan(math.radians(V_FOV_DEG) / 2.0))
    tilt = math.radians(CAM_TILT_DEG)
    cx = math.cos(el) * math.cos(az)
    cy = math.cos(el) * math.sin(az)
    cz = -math.sin(el)
    bx = math.cos(tilt) * cx + math.sin(tilt) * cz
    by = cy
    bz = -math.sin(tilt) * cx + math.cos(tilt) * cz
    roll = math.radians(point.get("roll") or 0.0)
    pitch = math.radians(point.get("pitch") or 0.0)
    yaw = math.radians(point.get("yaw") or 0.0)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cyaw, syaw = math.cos(yaw), math.sin(yaw)
    x1 = bx
    y1 = by * cr - bz * sr
    z1 = by * sr + bz * cr
    x2 = x1 * cp + z1 * sp
    y2 = y1
    z2 = -x1 * sp + z1 * cp
    north = x2 * cyaw - y2 * syaw
    east = x2 * syaw + y2 * cyaw
    up = -z2
    span = math.sqrt(north * north + east * east + up * up)
    if span < 1e-9:
        return None
    return north / span, east / span, up / span


def _fill_aim(points):
    for point in points:
        aim = _aim_at_box(point)
        if aim is None:
            point["aim_n"] = point["aim_e"] = point["aim_u"] = None
        else:
            point["aim_n"], point["aim_e"], point["aim_u"] = aim


def _fill_command(points):
    """Speed of the velocity the current guidance sends, in m/s.

    Auto-engage is on: the lock centers, then the chase runs along the nose.
    Old logs did not store that velocity, so each row is played through the
    same command the Jetson sends now. The arrow length is this speed.
    """
    from wifi_target import VISUAL_LOST_S, WifiTarget

    class Board:
        def __init__(self):
            self.vn = self.ve = self.vd = 0.0
            self.yaw = self.pitch = self.roll = 0.0
            self.cmd = None
            self.params = {}

        def telemetry(self):
            return dict(vn=self.vn, ve=self.ve, vd=self.vd, rel_alt=40.0)

        def position(self):
            return (37.9, 23.7)

        def attitude(self):
            return dict(yaw=math.radians(self.yaw),
                        pitch=math.radians(self.pitch),
                        roll=math.radians(self.roll))

        def guided_velocity(self, vn, ve, vd, yaw_deg=None):
            self.cmd = (float(vn), float(ve), float(vd))

        def set_param(self, key, value):
            self.params[key] = value
            return True

    board = Board()
    guide = WifiTarget()
    guide.b = board
    guide.set_auto_engage("on")
    guide.state = "FOLLOWING"
    seen = None
    for point in points:
        point["cmd"] = None
        guide.now = float(point["t"])
        board.yaw = point.get("yaw") or 0.0
        board.pitch = point.get("pitch") or 0.0
        board.roll = point.get("roll") or 0.0
        if point.get("vn") is not None and point.get("ve") is not None:
            board.vn = float(point["vn"])
            board.ve = float(point["ve"])
            board.vd = -float(point.get("climb") or 0.0)
        acro = (point.get("mode") or "") == "ACRO"
        lost = (seen is None or guide.now - seen >= VISUAL_LOST_S)
        if acro or not point.get("box"):
            if guide._lock_since is not None and (acro or lost):
                guide._leave_visual()
                guide.state = "FOLLOWING"
            continue
        seen = guide.now
        board.cmd = None
        guide.set_sight(point["ex"], point["ey"], point.get("fw") or 640,
                        point.get("fh") or 640, point.get("bw") or 0.0,
                        point.get("bh") or 0.0, t=guide.now)
        guide._guide_visual()
        point["cmd"] = _command_speed(guide, point)


def _command_speed(guide, point):
    """How fast the current command wants the controller to fly, in m/s.

    The packet itself only steps a little off the speed the aircraft already
    has. The arrow uses the speed that step is steering toward: no forward
    speed during the lock, then the chase, plus the climb or descent that
    centers the box.
    """
    from wifi_target import CAM_TILT_DEG, HIT_MPS_DEFAULT

    sight = guide._sight_now()
    if sight is None:
        return None
    _az, el_cam, _bw, _fw = guide._angles(sight)
    cmd_az = 0.0 if guide._az_f is None else guide._az_f
    cmd_el = 0.0 if guide._el_f is None else guide._el_f
    v_max = guide._hit_mps or HIT_MPS_DEFAULT
    chase = guide.state == "ENGAGE" and guide._chase_since is not None
    if chase:
        ramp = max(0.0, min(1.0, (guide.now - guide._chase_since) / 0.6))
        az_k = max(0.0, 1.0 - abs(cmd_az) / math.radians(28.0))
        excess = max(0.0, abs(cmd_el) - math.radians(12.0))
        el_k = max(0.2, 1.0 - excess / math.radians(22.0))
        forward = v_max * az_k * el_k * ramp
        vd_cap = min(8.0, v_max)
    else:
        forward = 0.0
        vd_cap = 6.0
    vd = -max(-vd_cap, min(vd_cap, cmd_el * (vd_cap / math.radians(8.0))))
    pitch = math.radians(point.get("pitch") or 0.0)
    if chase and abs(el_cam) < math.radians(8.0) and forward > 0.0:
        rel = max(-math.radians(35.0), min(math.radians(35.0),
                                            pitch + math.radians(CAM_TILT_DEG)))
        vd -= forward * math.tan(rel)
        vd = max(-vd_cap, min(vd_cap, vd))
    return math.hypot(forward, vd)


def write_frame(point, path):
    """White tile. Black cross is the center. Black rectangle is the box."""
    import cv2
    fw, fh = point["fw"], point["fh"]
    scale = TILE_W / float(fw)
    height = max(2, int(round(fh * scale)))
    image = np.full((height, TILE_W, 3), 255, np.uint8)
    cx = int(round(fw * 0.5 * scale))
    cy = int(round(fh * 0.5 * scale))
    cv2.line(image, (cx - 7, cy), (cx + 7, cy), (0, 0, 0), 1)
    cv2.line(image, (cx, cy - 7), (cx, cy + 7), (0, 0, 0), 1)
    box_cx = (fw * 0.5 + point["ex"]) * scale
    box_cy = (fh * 0.5 + point["ey"]) * scale
    half_w = point["bw"] * scale * 0.5
    half_h = point["bh"] * scale * 0.5
    x0 = int(round(box_cx - half_w))
    y0 = int(round(box_cy - half_h))
    x1 = int(round(box_cx + half_w))
    y1 = int(round(box_cy + half_h))
    cv2.rectangle(image, (x0, y0), (x1, y1), (0, 0, 0), 2)
    cv2.imwrite(str(path), image)


def _summary(points):
    rolls = [p["roll"] for p in points]
    pitches = [p["pitch"] for p in points]
    yaws = [p["yaw"] for p in points]
    boxes = [p for p in points if p["box"]]
    ex = [p["ex"] for p in boxes]
    ey = [p["ey"] for p in boxes]
    throttles = [p["throttle"] for p in points if p["throttle"] is not None]
    return dict(
        roll=_swing(rolls), pitch=_swing(pitches), yaw=_swing(yaws),
        ex=(max(ex) - min(ex)) if ex else 0.0,
        ey=(max(ey) - min(ey)) if ey else 0.0,
        boxes=len(boxes),
        throttle=(min(throttles), max(throttles)) if throttles else None,
    )


def _assign_labels_scan(points):
    """Nearest unused row for each second, for a log whose times go backwards."""
    n = len(points)
    labels = [None] * n
    t0 = points[0]["t"]
    used = set()
    sec = 0
    while t0 + sec <= points[-1]["t"] + 1e-3:
        target = t0 + sec
        order = sorted(range(n), key=lambda i: (abs(points[i]["t"] - target), i))
        for i in order:
            if i not in used:
                labels[i] = sec + 1
                used.add(i)
                break
        sec += 1
        if sec > int(points[-1]["t"] - t0) + 2:
            break
    return labels


def assign_labels(points):
    """1, 2, 3… once per tracked second, on the nearest logged row.

    A flight shorter than a second is numbered on every row, because a
    single digit would hide the samples.
    """
    n = len(points)
    labels = [None] * n
    if n == 0:
        return labels
    t0 = points[0]["t"]
    t1 = points[-1]["t"]
    if t1 - t0 < 1.0:
        for i in range(n):
            labels[i] = i + 1
        return labels
    times = [p["t"] for p in points]
    if any(times[i] < times[i - 1] for i in range(1, n)):
        return _assign_labels_scan(points)
    used = [False] * n
    sec = 0
    limit = int(t1 - t0) + 2
    while t0 + sec <= t1 + 1e-3:
        target = t0 + sec
        right = bisect.bisect_left(times, target)
        left = right - 1
        chosen = None
        while left >= 0 or right < n:
            if left >= 0 and (right >= n or (abs(times[left] - target), left) <= (abs(times[right] - target), right)):
                idx = left
                left -= 1
            else:
                idx = right
                right += 1
            if not used[idx]:
                chosen = idx
                break
        if chosen is not None:
            labels[chosen] = sec + 1
            used[chosen] = True
        sec += 1
        if sec > limit:
            break
    return labels


def write_png(points, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.cm import Blues
    from matplotlib.colors import Normalize

    east = [p["e"] for p in points]
    north = [p["n"] for p in points]
    alt = [p["alt"] for p in points]
    throttles = [0.0 if p["throttle"] is None else p["throttle"] for p in points]
    fig = plt.figure(figsize=(8.2, 6.4))
    ax = fig.add_subplot(111, projection="3d")
    norm = Normalize(vmin=min(throttles), vmax=max(max(throttles), min(throttles) + 0.05))
    for i in range(len(points) - 1):
        pilot = (points[i].get("mode") or "") == "ACRO"
        seen = points[i]["box"] or points[i + 1]["box"]
        if pilot:
            hue, lw = "#E6B000", 2.8
        elif seen:
            hue, lw = "#c0392b", 2.4
        else:
            hue, lw = Blues(0.35 + 0.6 * norm(throttles[i])), 2.2
        ax.plot(east[i:i + 2], north[i:i + 2], alt[i:i + 2], color=hue, lw=lw)
    ax.scatter([east[0]], [north[0]], [alt[0]], c="#1e8e3e", s=40, depthshade=False)
    ax.scatter([east[-1]], [north[-1]], [alt[-1]], c="#1c2833", s=40, depthshade=False)
    all_alt = alt
    all_east = east
    all_north = north
    mid = 0.5 * (min(all_alt) + max(all_alt))
    half = max(8.0, 0.55 * (max(all_alt) - min(all_alt)))
    labeled = [p for p in points if p.get("label")]
    if labeled:
        ax.scatter([p["e"] for p in labeled], [p["n"] for p in labeled],
                   [p["alt"] for p in labeled], c="#111111", s=14,
                   depthshade=False, zorder=5)
        lift = max(1.0, 0.08 * half)
        for p in labeled:
            ax.text(p["e"], p["n"], p["alt"] + lift, str(p["label"]),
                    color="#111111", fontsize=8, ha="center", va="bottom")
    pad_e = max(1.5, 0.08 * (max(all_east) - min(all_east)))
    pad_n = max(1.5, 0.06 * (max(all_north) - min(all_north)))
    ax.set_xlim(min(all_east) - pad_e, max(all_east) + pad_e)
    ax.set_ylim(min(all_north) - pad_n, max(all_north) + pad_n)
    ax.set_zlim(mid - half, mid + half)
    from matplotlib.ticker import MaxNLocator
    ax.xaxis.set_major_locator(MaxNLocator(4))
    ax.yaxis.set_major_locator(MaxNLocator(5))
    ax.zaxis.set_major_locator(MaxNLocator(5))
    ax.tick_params(labelsize=8)
    ax.set_xlabel("east (m)")
    ax.set_ylabel("north (m)")
    ax.set_zlabel("altitude (m)")
    info = _summary(points)
    thr = info["throttle"]
    thr_text = "throttle n/a" if thr is None else "throttle %.2f–%.2f" % thr
    ax.set_title(
        "%s\nroll swing %.0f°   pitch swing %.0f°   yaw swing %.0f°   %s\n"
        "%d boxes. Numbers 1, 2, 3… are each second. Green start. Red had a box. Yellow is the pilot in ACRO."
        % (title, info["roll"], info["pitch"], info["yaw"], thr_text,
           info["boxes"]),
        fontsize=9)
    ax.view_init(elev=32, azim=-62)
    fig.tight_layout()
    try:
        dx = max(max(all_east) - min(all_east), 1.0)
        dy = max(max(all_north) - min(all_north), 1.0)
        dz = max(2.0 * half, 1.0)
        ax.set_box_aspect((dx, dy, max(dz * 0.55, 0.25 * max(dx, dy))))
    except Exception:
        pass
    fig.savefig(path, dpi=130)
    plt.close(fig)


def write_html(points, directory, title, name="trajectory.html"):
    payload = []
    for i, p in enumerate(points):
        payload.append(dict(
            t=round(p["t"], 3), e=round(p["e"], 2), n=round(p["n"], 2),
            alt=round(p["alt"], 2), roll=round(p["roll"], 1),
            pitch=round(p["pitch"], 1), yaw=round(p["yaw"], 1),
            throttle=None if p["throttle"] is None else round(p["throttle"], 3),
            box=bool(p["box"]),
            ex=round(p["ex"], 1), ey=round(p["ey"], 1),
            bw=round(p["bw"], 1), bh=round(p["bh"], 1),
            fw=int(p["fw"]), fh=int(p["fh"]),
            label=p.get("label"),
            phase=p.get("phase") or "",
            mode=p.get("mode") or "",
            lat=None if p.get("lat") is None else round(p["lat"], 7),
            lon=None if p.get("lon") is None else round(p["lon"], 7),
            speed=None if p.get("speed") is None else round(p["speed"], 2),
            climb=None if p.get("climb") is None else round(p["climb"], 2),
            vn=None if p.get("vn") is None else round(p["vn"], 2),
            ve=None if p.get("ve") is None else round(p["ve"], 2),
            aim_n=None if p.get("aim_n") is None else round(p["aim_n"], 3),
            aim_e=None if p.get("aim_e") is None else round(p["aim_e"], 3),
            aim_u=None if p.get("aim_u") is None else round(p["aim_u"], 3),
            cmd=None if p.get("cmd") is None else round(p["cmd"], 2),
            fix=None if p.get("fix") is None else int(p["fix"]),
            sats=None if p.get("sats") is None else int(p["sats"]),
            battery_v=None if p.get("battery_v") is None else round(p["battery_v"], 2),
            battery_pct=None if p.get("battery_pct") is None else round(p["battery_pct"], 0),
            range=None if p.get("rng") is None else round(p["rng"], 1),
            cn=None if p.get("cn") is None else round(p["cn"], 2),
            ce=None if p.get("ce") is None else round(p["ce"], 2),
            ca=None if p.get("ca") is None else round(p["ca"], 2),
            fn=None if p.get("fn") is None else round(p["fn"], 2),
            fe=None if p.get("fe") is None else round(p["fe"], 2),
            fa=None if p.get("fa") is None else round(p["fa"], 2),
            tgt=None if not p.get("tgt") else dict(
                e=round(p["tgt"]["e"], 2), n=round(p["tgt"]["n"], 2),
                alt=round(p["tgt"]["alt"], 2),
                lat=None if p["tgt"].get("lat") is None else round(p["tgt"]["lat"], 7),
                lon=None if p["tgt"].get("lon") is None else round(p["tgt"]["lon"], 7)),
        ))
    info = _summary(points)
    html = HTML.replace("__TITLE__", title).replace("__DATA__", json.dumps(payload))
    html = html.replace("__ROLL__", "%.0f" % info["roll"])
    html = html.replace("__PITCH__", "%.0f" % info["pitch"])
    html = html.replace("__YAW__", "%.0f" % info["yaw"])
    html = html.replace("__BOXES__", str(info["boxes"]))
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    (directory / name).write_text(html)


HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>__TITLE__</title>
<style>
  body { margin: 0; height: 100vh; display: flex; background: #f3f4f6; color: #14161c;
    font: 14px/1.4 ui-sans-serif, system-ui, sans-serif; }
  #stage { position: relative; flex: 1; min-width: 0; }
  #view { width: 100%; height: 100%; background: #f7f8fb; display: block; cursor: grab; }
  #card { position: absolute; top: 12px; left: 12px; width: 220px; background: #fff;
    border: 1px solid #e4e7ec; border-radius: 12px; box-shadow: 0 8px 24px #0002;
    padding: 10px 12px; pointer-events: none; color: #070835; }
  #cardtag { font-weight: 700; font-size: 16px; }
  #cardnote { margin-top: 6px; font-size: 12px; white-space: pre-line; color: #14161c; }
  canvas.tile { width: 100%; height: auto; background: #fff; border: 1px solid #e4e7ec;
    border-radius: 8px; image-rendering: pixelated; display: none; margin-top: 8px; }
  canvas.tile.on { display: block; }
  aside { width: 260px; box-sizing: border-box; padding: 16px; background: #fff;
    border-left: 1px solid #e4e7ec; overflow: auto; }
  h1 { font-size: 15px; margin: 0 0 8px; color: #070835; font-weight: 650; }
  p { margin: 0 0 10px; color: #5e6872; font-size: 13px; }
  button { margin: 0 8px 8px 0; border: 1px solid #e4e7ec; background: #fff; color: #070835;
    border-radius: 8px; padding: 6px 10px; font: inherit; font-weight: 650; cursor: pointer; }
  .readout { font-variant-numeric: tabular-nums; white-space: pre-line; color: #14161c; }
  .swatch { display: inline-block; width: 10px; height: 10px; border-radius: 2px; margin-right: 4px; }
  label.tick { display: inline-flex; align-items: center; gap: 6px; margin: 0 14px 8px 0;
    color: #14161c; font-weight: 650; cursor: pointer; }
</style>
</head>
<body>
<div id="stage">
  <canvas id="view"></canvas>
  <div id="card">
    <div id="cardtag"></div>
    <canvas class="tile" id="cardimg"></canvas>
    <div id="cardnote"></div>
  </div>
</div>
<aside>
  <h1>__TITLE__</h1>
  <p>Drag to orbit. Scroll to zoom. Move along the path and that moment stays at the top left.</p>
  <p><span class="swatch" style="background:#2a6ec8"></span>throttle
     <span class="swatch" style="background:#c0392b"></span>box
     <span class="swatch" style="background:#E6B000"></span>pilot in ACRO</p>
  <p><span class="swatch" style="background:#0e7490"></span>toward the box, on the point under the cursor. Longer is a faster command. Not on the yellow part.</p>
  <p id="veltog">
    <label class="tick"><input id="showCmd" type="checkbox" checked> Command</label>
    <label class="tick"><input id="showFlown" type="checkbox" checked> Flown</label>
  </p>
  <p id="velnote"><span class="swatch" style="background:#6d28d9"></span>command, the velocity sent to the controller.
     <span class="swatch" style="background:#0f766e"></span>flown, the velocity the aircraft had.
     Both start at the same point. Untick one and that side goes away.</p>
  <p>Roll __ROLL__°. Pitch __PITCH__°. Yaw __YAW__°. __BOXES__ boxes.</p>
  <p class="readout" id="readout"></p>
  <p><button id="prev" type="button">Previous box</button><button id="next" type="button">Next box</button></p>
</aside>
<script>
const FLIGHT = __DATA__;
const canvas = document.getElementById("view");
const ctx = canvas.getContext("2d");
const cardtile = document.getElementById("cardimg");
const cardtag = document.getElementById("cardtag");
const cardnote = document.getElementById("cardnote");
const readout = document.getElementById("readout");
let camYaw = 0.9, camPitch = 0.62, dist = 1.2, selected = 0, noseM = 2, over = false;
let cx0 = 0, cy0 = 0, cz0 = 0, half = 10, floorZ = 0, viewPane = null;
function hasAxis(key) { return FLIGHT.some(p => p[key] != null); }
function viewList() {
  const cmd = document.getElementById("showCmd").checked && hasAxis("ce");
  const fly = document.getElementById("showFlown").checked && hasAxis("fe");
  if (cmd && fly) {
    const w = canvas.width / 2;
    return [{kind: "cmd", x: 0, w: w}, {kind: "fly", x: w, w: w}];
  }
  if (cmd) return [{kind: "cmd", x: 0, w: canvas.width}];
  if (fly) return [{kind: "fly", x: 0, w: canvas.width}];
  return [{kind: "gps", x: 0, w: canvas.width}];
}
function fit() {
  let minE = 1e9, maxE = -1e9, minN = 1e9, maxN = -1e9, minA = 1e9, maxA = -1e9;
  function take(e, n, a) {
    if (e == null || n == null || a == null) return;
    minE = Math.min(minE, e); maxE = Math.max(maxE, e);
    minN = Math.min(minN, n); maxN = Math.max(maxN, n);
    minA = Math.min(minA, a); maxA = Math.max(maxA, a);
  }
  FLIGHT.forEach(p => {
    take(p.e, p.n, p.alt);
    take(p.ce, p.cn, p.ca);
    take(p.fe, p.fn, p.fa);
  });
  cx0 = (minE + maxE) / 2;
  cy0 = (minN + maxN) / 2;
  cz0 = (minA + maxA) / 2;
  half = Math.max(maxE - minE, maxN - minN, maxA - minA, 8) / 2;
  floorZ = minA;
  noseM = Math.max(1.2, half * 0.16);
}
function resize() {
  canvas.width = canvas.clientWidth;
  canvas.height = canvas.clientHeight;
  draw();
}
function projectENU(e, n, alt) {
  const pane = viewPane || {x: 0, w: canvas.width};
  const x = e - cx0, y = n - cy0, z = alt - cz0;
  const cyaw = Math.cos(camYaw), syaw = Math.sin(camYaw);
  const x1 = cyaw * x + syaw * y;
  const y1 = -syaw * x + cyaw * y;
  const cp = Math.cos(camPitch), sp = Math.sin(camPitch);
  const camDist = Math.max(half, 4) * 2.5 * dist;
  const depth = y1 * cp - z * sp + camDist;
  const right = x1;
  const up = y1 * sp + z * cp;
  const fitPx = Math.min(canvas.height * 0.38, pane.w * 0.36);
  const focal = fitPx * camDist / Math.max(half, 1);
  const s = focal / Math.max(depth, camDist * 0.18);
  return [pane.x + pane.w * 0.5 + right * s, canvas.height * 0.52 - up * s, depth];
}
function place(p) {
  if (viewPane && viewPane.kind === "cmd" && p.ce != null) return {e: p.ce, n: p.cn, alt: p.ca};
  return p;
}
function project(p) {
  const q = place(p);
  return projectENU(q.e, q.n, q.alt);
}
function color(t) {
  const u = t == null ? 0.4 : Math.max(0, Math.min(1, t));
  const g = Math.round(40 + 150 * u);
  return "rgb(20," + g + ",160)";
}
function strokeFarFirst(segments) {
  segments.sort((a, b) => b.depth - a.depth);
  segments.forEach(s => {
    ctx.strokeStyle = s.color;
    ctx.lineWidth = s.lw;
    ctx.beginPath();
    ctx.moveTo(s.a[0], s.a[1]);
    ctx.lineTo(s.b[0], s.b[1]);
    ctx.stroke();
  });
}
function draw() {
  if (!canvas.width || !canvas.height) return;
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  const list = viewList();
  list.forEach((pane, index) => {
    ctx.save();
    ctx.beginPath();
    ctx.rect(pane.x, 0, pane.w, canvas.height);
    ctx.clip();
    viewPane = pane;
    drawPane();
    ctx.restore();
    if (list.length === 2 && index === 0) {
      ctx.strokeStyle = "#c5cad3";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(pane.w + 0.5, 12);
      ctx.lineTo(pane.w + 0.5, canvas.height - 12);
      ctx.stroke();
    }
  });
}
function drawIntegrated(eKey, nKey, aKey, hue, kind) {
  if (!viewPane || viewPane.kind !== kind) return;
  const segs = [];
  for (let i = 0; i < FLIGHT.length - 1; i++) {
    const p = FLIGHT[i], q = FLIGHT[i + 1];
    if (p[eKey] == null || q[eKey] == null) continue;
    const a = projectENU(p[eKey], p[nKey], p[aKey]);
    const b = projectENU(q[eKey], q[nKey], q[aKey]);
    segs.push({a, b, depth: (a[2] + b[2]) / 2, color: hue, lw: 2.8});
  }
  strokeFarFirst(segs);
}
function drawPane() {
  if (viewPane && viewPane.kind !== "gps") {
    ctx.fillStyle = viewPane.kind === "cmd" ? "#6d28d9" : "#0f766e";
    ctx.font = "600 14px sans-serif";
    ctx.textAlign = "right";
    ctx.textBaseline = "top";
    ctx.fillText(viewPane.kind === "cmd" ? "Command" : "Flown", viewPane.x + viewPane.w - 16, 14);
  }
  let minE = 1e9, maxE = -1e9, minN = 1e9, maxN = -1e9;
  function take(e, n) {
    if (e == null || n == null) return;
    minE = Math.min(minE, e); maxE = Math.max(maxE, e);
    minN = Math.min(minN, n); maxN = Math.max(maxN, n);
  }
  FLIGHT.forEach(p => {
    take(p.e, p.n);
    take(p.ce, p.cn);
    take(p.fe, p.fn);
  });
  const span = Math.max(maxE - minE, maxN - minN, 8);
  const step = span > 40 ? 10 : (span > 16 ? 5 : 2);
  const grid = [];
  const e0 = Math.floor(minE / step) * step, e1 = Math.ceil(maxE / step) * step;
  const n0 = Math.floor(minN / step) * step, n1 = Math.ceil(maxN / step) * step;
  for (let e = e0; e <= e1 + 1e-6; e += step) {
    const a = projectENU(e, n0, floorZ), b = projectENU(e, n1, floorZ);
    grid.push({a, b, depth: (a[2] + b[2]) / 2, color: "#d5d8dc", lw: 1});
  }
  for (let n = n0; n <= n1 + 1e-6; n += step) {
    const a = projectENU(e0, n, floorZ), b = projectENU(e1, n, floorZ);
    grid.push({a, b, depth: (a[2] + b[2]) / 2, color: "#d5d8dc", lw: 1});
  }
  strokeFarFirst(grid);
  const drops = [];
  FLIGHT.forEach(p => {
    if (p.label == null) return;
    const q = place(p);
    const a = projectENU(q.e, q.n, q.alt), b = projectENU(q.e, q.n, floorZ);
    drops.push({a, b, depth: (a[2] + b[2]) / 2, color: "rgba(90,100,110,0.45)", lw: 1});
  });
  strokeFarFirst(drops);
  const path = [];
  for (let i = 0; i < FLIGHT.length - 1; i++) {
    const a = project(FLIGHT[i]), b = project(FLIGHT[i + 1]);
    const pilot = (FLIGHT[i].mode || "") === "ACRO";
    const seen = FLIGHT[i].box || FLIGHT[i + 1].box;
    const hue = pilot ? "#E6B000" : (seen ? "#c0392b" : color(FLIGHT[i].throttle));
    path.push({a, b, depth: (a[2] + b[2]) / 2, color: hue, lw: pilot ? 3.2 : (seen ? 3 : 2.6)});
  }
  if (!viewPane || viewPane.kind !== "cmd") strokeFarFirst(path);
  drawIntegrated("ce", "cn", "ca", "#6d28d9", "cmd");
  drawIntegrated("fe", "fn", "fa", "#0f766e", "fly");
  function drawVel(p, width) {
    if ((p.mode || "") === "ACRO") return;
    if (p.aim_n == null || p.cmd == null || p.cmd < 0.3) return;
    const vn = p.aim_n, ve = p.aim_e, up = p.aim_u;
    const sp = Math.hypot(vn, ve, up) || 1;
    const len = Math.min(p.cmd * (noseM / 8), noseM * 4.5);
    const k = len / sp;
    const tip = projectENU(p.e + ve * k, p.n + vn * k, p.alt + up * k);
    const base = project(p);
    ctx.strokeStyle = "#0e7490";
    ctx.fillStyle = "#0e7490";
    ctx.lineWidth = width;
    ctx.beginPath();
    ctx.moveTo(base[0], base[1]);
    ctx.lineTo(tip[0], tip[1]);
    ctx.stroke();
    const dx = tip[0] - base[0], dy = tip[1] - base[1];
    const sl = Math.hypot(dx, dy) || 1;
    const ux = dx / sl, uy = dy / sl;
    const head = Math.max(7, Math.min(13, sl * 0.45));
    const px = -uy, py = ux;
    ctx.beginPath();
    ctx.moveTo(tip[0], tip[1]);
    ctx.lineTo(tip[0] - ux * head + px * head * 0.42, tip[1] - uy * head + py * head * 0.42);
    ctx.lineTo(tip[0] - ux * head - px * head * 0.42, tip[1] - uy * head - py * head * 0.42);
    ctx.closePath();
    ctx.fill();
  }
  if (!viewPane || viewPane.kind !== "cmd") {
    if (over) drawVel(FLIGHT[selected], 2.6);
  }
  ctx.fillStyle = "#111";
  FLIGHT.forEach(p => {
    if (p.label == null) return;
    const q = project(p);
    ctx.beginPath();
    ctx.arc(q[0], q[1], 2.6, 0, 7);
    ctx.fill();
  });
  const s = project(FLIGHT[0]), end = project(FLIGHT[FLIGHT.length - 1]);
  ctx.fillStyle = "#1e8e3e"; ctx.beginPath(); ctx.arc(s[0], s[1], 5, 0, 7); ctx.fill();
  ctx.fillStyle = "#1c2833"; ctx.beginPath(); ctx.arc(end[0], end[1], 5, 0, 7); ctx.fill();
  if (over) {
    const sel = project(FLIGHT[selected]);
    ctx.strokeStyle = "#e67e22"; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(sel[0], sel[1], 7, 0, 7); ctx.stroke();
  }
  ctx.font = "bold 13px sans-serif";
  ctx.textAlign = "left";
  ctx.textBaseline = "bottom";
  const placed = [];
  FLIGHT.forEach(p => {
    if (p.label == null) return;
    const q = project(p);
    const x = q[0] + 7, y = q[1] - 3;
    if (placed.some(d => (d[0] - x) ** 2 + (d[1] - y) ** 2 < 225)) return;
    placed.push([x, y]);
    const text = String(p.label);
    ctx.lineWidth = 3;
    ctx.strokeStyle = "rgba(255,255,255,0.94)";
    ctx.strokeText(text, x, y);
    ctx.fillStyle = "#111";
    ctx.fillText(text, x, y);
  });
  const origin = [(viewPane ? viewPane.x : 0) + 58, canvas.height - 58];
  function axis(x, y, z, name, hue) {
    const cyaw = Math.cos(camYaw), syaw = Math.sin(camYaw);
    const x1 = cyaw * x + syaw * y;
    const y1 = -syaw * x + cyaw * y;
    const cp = Math.cos(camPitch), sp = Math.sin(camPitch);
    const right = x1, up = y1 * sp + z * cp;
    const tip = [origin[0] + right * 34, origin[1] - up * 34];
    ctx.strokeStyle = hue; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(origin[0], origin[1]); ctx.lineTo(tip[0], tip[1]); ctx.stroke();
    ctx.fillStyle = hue; ctx.font = "12px sans-serif"; ctx.textAlign = "left"; ctx.textBaseline = "middle";
    ctx.fillText(name, tip[0] + 3, tip[1]);
  }
  axis(1, 0, 0, "E", "#1a5276");
  axis(0, 1, 0, "N", "#196f3d");
  axis(0, 0, 1, "up", "#922b21");
}
function boxes() {
  const out = [];
  FLIGHT.forEach((p, i) => { if (p.box) out.push(i); });
  return out;
}
function drawTile(el, p) {
  if (!p || !p.box) {
    el.classList.remove("on");
    return;
  }
  const fw = p.fw || 640, fh = p.fh || 640;
  const scale = 160 / fw;
  const w = 160, h = Math.max(2, Math.round(fh * scale));
  el.width = w;
  el.height = h;
  const g = el.getContext("2d");
  g.fillStyle = "#fff";
  g.fillRect(0, 0, w, h);
  const cx = fw * 0.5 * scale, cy = fh * 0.5 * scale;
  g.strokeStyle = "#000";
  g.lineWidth = 1;
  g.beginPath();
  g.moveTo(cx - 7, cy); g.lineTo(cx + 7, cy);
  g.moveTo(cx, cy - 7); g.lineTo(cx, cy + 7);
  g.stroke();
  const boxCx = (fw * 0.5 + p.ex) * scale;
  const boxCy = (fh * 0.5 + p.ey) * scale;
  const halfW = Math.max(1, p.bw * scale * 0.5);
  const halfH = Math.max(1, p.bh * scale * 0.5);
  g.lineWidth = 2;
  g.strokeRect(boxCx - halfW, boxCy - halfH, halfW * 2, halfH * 2);
  el.classList.add("on");
}
function show(i) {
  selected = i;
  const p = FLIGHT[i];
  const thr = p.throttle == null ? "-" : p.throttle.toFixed(2);
  const name = p.label == null ? "" : String(p.label);
  cardtag.textContent = name || ("t " + p.t.toFixed(1) + " s");
  drawTile(cardtile, p);
  const where = p.box
    ? ("box " + p.ex.toFixed(0) + " px right, " + p.ey.toFixed(0) + " px down from center")
    : "no detection";
  const gps = (p.lat == null || p.lon == null) ? "" : (p.lat.toFixed(7) + ", " + p.lon.toFixed(7));
  const speed = p.speed == null ? "" : (p.speed.toFixed(1) + " m/s");
  const climb = p.climb == null ? "" : ((p.climb >= 0 ? "+" : "") + p.climb.toFixed(1) + " m/s climb");
  const signed = (v) => (v >= 0 ? "+" : "") + v.toFixed(1);
  const aimText = (v) => (v >= 0 ? "+" : "") + v.toFixed(2);
  const velocity = (p.aim_n == null) ? ""
    : ("toward the box  N " + aimText(p.aim_n) + "  E " + aimText(p.aim_e)
       + "  up " + aimText(p.aim_u)
       + (p.cmd == null ? "" : "   command " + p.cmd.toFixed(1) + " m/s"));
  cardnote.textContent = (p.mode ? p.mode + "\\n" : "")
    + (p.phase ? p.phase + "\\n" : "")
    + (gps ? gps + "\\n" : "")
    + where + "\\n"
    + "t " + p.t.toFixed(2) + " s"
    + (speed ? "   " + speed : "")
    + (climb ? "\\n" + climb : "")
    + (velocity ? "\\n" + velocity : "");
  const lines = [];
  if (name) lines.push(name);
  if (p.mode) lines.push(p.mode);
  if (p.phase) lines.push(p.phase);
  lines.push("t " + p.t.toFixed(2) + " s");
  if (gps) lines.push("gps " + gps);
  if (p.fix != null || p.sats != null) {
    lines.push("fix " + (p.fix == null ? "-" : p.fix) + "   sats " + (p.sats == null ? "-" : p.sats));
  }
  lines.push("north " + p.n.toFixed(1) + " m   east " + p.e.toFixed(1) + " m   alt " + p.alt.toFixed(1) + " m");
  if (speed || climb) lines.push([speed, climb].filter(Boolean).join("   "));
  if (velocity) lines.push(velocity);
  lines.push("roll " + p.roll.toFixed(1) + "°   pitch " + p.pitch.toFixed(1) + "°   yaw " + p.yaw.toFixed(1) + "°");
  lines.push("throttle " + thr);
  if (p.battery_v != null) lines.push("battery " + p.battery_v.toFixed(2) + " V" + (p.battery_pct == null ? "" : "   " + p.battery_pct.toFixed(0) + "%"));
  if (p.range != null) lines.push("range " + p.range.toFixed(1) + " m");
  lines.push(where);
  readout.textContent = lines.join("\\n");
  draw();
}
function nearest(mx, my) {
  const proj = FLIGHT.map(project);
  let best = 0, bestD = 1e18;
  for (let i = 0; i < proj.length; i++) {
    const d = (proj[i][0] - mx) ** 2 + (proj[i][1] - my) ** 2;
    if (d < bestD) { bestD = d; best = i; }
  }
  for (let i = 0; i < proj.length - 1; i++) {
    const a = proj[i], b = proj[i + 1];
    const vx = b[0] - a[0], vy = b[1] - a[1];
    const len2 = vx * vx + vy * vy || 1;
    let u = ((mx - a[0]) * vx + (my - a[1]) * vy) / len2;
    u = Math.max(0, Math.min(1, u));
    const x = a[0] + u * vx, y = a[1] + u * vy;
    const d = (x - mx) ** 2 + (y - my) ** 2;
    if (d < bestD) { bestD = d; best = (u < 0.5 ? i : i + 1); }
  }
  return {i: best, d: Math.sqrt(bestD)};
}
let dragging = false, lx = 0, ly = 0;
function paneAt(x) {
  const list = viewList();
  for (let i = 0; i < list.length; i++) {
    if (x >= list[i].x && x < list[i].x + list[i].w) return list[i];
  }
  return list[0];
}
function aimAt(ev) {
  const r = canvas.getBoundingClientRect();
  const x = ev.clientX - r.left;
  viewPane = paneAt(x);
  const hit = nearest(x, ev.clientY - r.top);
  const near = hit.d <= 26;
  if (near) {
    over = true;
    if (hit.i !== selected) show(hit.i);
    else draw();
  } else if (over) {
    over = false;
    draw();
  }
}
canvas.addEventListener("pointerdown", ev => {
  dragging = true; lx = ev.clientX; ly = ev.clientY;
  canvas.setPointerCapture(ev.pointerId);
  if (over) { over = false; draw(); }
});
canvas.addEventListener("pointerup", ev => { dragging = false; aimAt(ev); });
canvas.addEventListener("pointerleave", () => {
  if (!over) return;
  over = false;
  draw();
});
canvas.addEventListener("pointermove", ev => {
  if (dragging) {
    camYaw += (ev.clientX - lx) * 0.008;
    camPitch = Math.max(0.15, Math.min(1.35, camPitch + (ev.clientY - ly) * 0.006));
    lx = ev.clientX; ly = ev.clientY;
    draw();
    return;
  }
  aimAt(ev);
});
canvas.addEventListener("wheel", ev => {
  ev.preventDefault();
  dist = Math.max(0.55, Math.min(3.6, dist * (ev.deltaY > 0 ? 1.08 : 0.92)));
  draw();
}, {passive: false});
canvas.addEventListener("click", ev => {
  const r = canvas.getBoundingClientRect();
  const x = ev.clientX - r.left;
  viewPane = paneAt(x);
  const hit = nearest(x, ev.clientY - r.top);
  if (hit.d <= 26) show(hit.i);
});
document.getElementById("prev").onclick = () => {
  const ids = boxes().filter(i => i < selected);
  show(ids.length ? ids[ids.length - 1] : selected);
};
document.getElementById("next").onclick = () => {
  const ids = boxes().filter(i => i > selected);
  show(ids.length ? ids[0] : selected);
};
window.addEventListener("resize", resize);
function armToggle(id, key) {
  const box = document.getElementById(id);
  if (!hasAxis(key)) {
    box.checked = false;
    box.parentElement.style.display = "none";
  }
  box.onchange = () => draw();
}
armToggle("showCmd", "ce");
armToggle("showFlown", "fe");
if (!hasAxis("ce") && !hasAxis("fe")) document.getElementById("velnote").style.display = "none";
fit();
const start = parseInt(String(location.hash || "").replace("#", ""), 10);
show(Number.isFinite(start) && start >= 0 && start < FLIGHT.length ? start : 0);
resize();
</script>
</body>
</html>
"""


def reconstruct(directory):
    directory = Path(directory)
    docs = []
    direct = directory / "flight.csv"
    if direct.is_file():
        docs.append(direct)
    docs.extend(sorted(directory.glob("control_*.csv")))
    if not docs:
        raise SystemExit("no flight.csv or control_*.csv in %s" % directory)
    points = load_document(docs[0])
    for point, label in zip(points, assign_labels(points)):
        point["label"] = label
    frames = directory / "frames"
    frames.mkdir(parents=True, exist_ok=True)
    for old in frames.glob("*.png"):
        old.unlink()
    written = 0
    for i, point in enumerate(points):
        if not point["box"]:
            continue
        write_frame(point, frames / ("%04d.png" % i))
        written += 1
    title = directory.name
    write_png(points, directory / "trajectory.png", title)
    write_html(points, directory, title)
    info = _summary(points)
    marks = sum(p.get("label") is not None for p in points)
    print("%s  %d points  %d boxes  %d numbers  roll swing %.0f°  pitch swing %.0f°  yaw swing %.0f°"
          % (directory, len(points), written, marks, info["roll"], info["pitch"], info["yaw"]))
    print("  %s" % (directory / "trajectory.html"))
    print("  %s" % (directory / "trajectory.png"))
    return points


def _load_sim():
    import importlib.util
    sim_path = ROOT / "src" / "tests" / "sim_seeker_engage.py"
    spec = importlib.util.spec_from_file_location("sim_seeker_engage", sim_path)
    sim = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sim)
    return sim


def write_chase(directory):
    """Desk flight. Planner point 20 m north, then auto-engage on a crossing climb.

    Positions are the seeker sim, written as GPS on the sim origin. This is
    not a flown log.
    """
    sim = _load_sim()
    craft = sim.Craft()
    craft.alt = 30.0
    craft.command = ("pos", 0.0, 0.0, 30.0, 0.0)
    fc = sim.SimFC(craft)
    mission = type("M", (), {"fence": None, "_fence_state": (None, None)})()
    wt = sim.WifiTarget()
    search = (20.0, 0.0, 30.0)
    t = sim._arm(wt, fc, mission, search)
    wt.set_auto_engage("1")
    wt.set_lock_s(2.0)
    wt.set_hit_mps(35.0)
    see_after = 2.0

    def moving(elapsed):
        return (22.0 + 1.5 * elapsed, -10.0 + 4.5 * elapsed, 33.0 + 1.4 * elapsed)

    directory.mkdir(parents=True, exist_ok=True)
    path = directory / "flight.csv"
    fields = ["t_s", "lat", "lon", "north_m", "east_m", "alt_m",
              "roll_deg", "pitch_deg", "yaw_deg", "throttle",
              "ground_speed_mps", "climb_mps", "phase",
              "ex", "ey", "bbox_w", "bbox_h", "frame_w", "frame_h",
              "detection_fresh", "range_m",
              "tgt_lat", "tgt_lon", "tgt_north_m", "tgt_east_m", "tgt_alt_m"]
    t0 = t
    hit = False
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fields)
        writer.writeheader()

        def emit(elapsed, sight, tgt, dist):
            own_lat, own_lon = sim.ll(craft.n, craft.e)
            tgt_lat, tgt_lon = sim.ll(tgt[0], tgt[1])
            seen = sight is not None
            writer.writerow(dict(
                t_s="%.2f" % elapsed,
                lat="%.7f" % own_lat,
                lon="%.7f" % own_lon,
                north_m="%.3f" % craft.n,
                east_m="%.3f" % craft.e,
                alt_m="%.3f" % craft.alt,
                roll_deg="%+.2f" % math.degrees(craft.roll),
                pitch_deg="%+.2f" % math.degrees(craft.pitch),
                yaw_deg="%+.2f" % math.degrees(craft.yaw),
                throttle="%.3f" % max(0.22, min(0.88, 0.46 + 0.04 * (-craft.vd))),
                ground_speed_mps="%.2f" % math.hypot(craft.vn, craft.ve),
                climb_mps="%+.2f" % (-craft.vd),
                phase=wt.state,
                ex=("%+.1f" % sight["ex"]) if seen else "",
                ey=("%+.1f" % sight["ey"]) if seen else "",
                bbox_w=("%.1f" % sight["bw"]) if seen else 0,
                bbox_h=("%.1f" % sight["bh"]) if seen else 0,
                frame_w=FRAME_W, frame_h=FRAME_H,
                detection_fresh=1 if seen else 0,
                range_m="%.2f" % dist,
                tgt_lat="%.7f" % tgt_lat,
                tgt_lon="%.7f" % tgt_lon,
                tgt_north_m="%.3f" % tgt[0],
                tgt_east_m="%.3f" % tgt[1],
                tgt_alt_m="%.3f" % tgt[2],
            ))

        tgt0 = moving(0.0)
        dist0 = math.sqrt(tgt0[0] ** 2 + tgt0[1] ** 2 + (tgt0[2] - craft.alt) ** 2)
        emit(0.0, None, tgt0, dist0)
        steps = 0
        for _ in range(int(22.0 / sim.DT)):
            t += sim.DT
            elapsed = t - t0
            craft.step(sim.DT)
            tgt = moving(elapsed)
            lat, lon = sim.ll(search[0], search[1])
            wt.set_target(lat, lon, search[2])
            wt._target_t = t
            sight = None
            if elapsed + 1e-9 >= see_after:
                sight = sim.project(craft, tgt, elapsed)
            wt.keep_fc(t, fc)
            if sight is not None:
                wt.set_sight(sight["ex"], sight["ey"], FRAME_W, FRAME_H,
                             sight["bw"], sight["bh"], t=t)
            wt.cycle(t, mission)
            steps += 1
            dist = math.sqrt((craft.n - tgt[0]) ** 2 + (craft.e - tgt[1]) ** 2
                             + (craft.alt - tgt[2]) ** 2)
            hit = dist <= 1.0
            if steps % 2 and not hit:
                continue
            emit(elapsed, sight, tgt, dist)
            if hit:
                break
    return path


def next_flight_dir():
    """flight_1, flight_2, … The desk example keeps the name flight_test."""
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    n = 1
    while (OUT_ROOT / ("flight_%d" % n)).exists():
        n += 1
    return OUT_ROOT / ("flight_%d" % n)


def take_log(path):
    """Copy one control log into the next flight folder and return that folder."""
    path = Path(path)
    dest = next_flight_dir()
    dest.mkdir()
    name = path.name
    if name != "flight.csv" and not name.startswith("control_"):
        name = "control_" + name
    shutil.copy2(path, dest / name)
    return dest


def flights_to_run(argv):
    if "--chase" in argv or "--sample" in argv:
        dest = OUT_ROOT / "flight_test"
        write_chase(dest)
        return [dest]
    args = [a for a in argv if not a.startswith("-")]
    if args:
        out = []
        for raw in args:
            path = Path(raw)
            out.append(take_log(path) if path.is_file() else path)
        return out
    found = []
    if not OUT_ROOT.is_dir():
        return found
    for child in sorted(OUT_ROOT.iterdir()):
        if not child.is_dir() or child.name == "frames":
            continue
        if (child / "flight.csv").is_file() or any(child.glob("control_*.csv")):
            found.append(child)
    return found


def _html_fresh(dest, src):
    """True when this page was built from this log and the log has not changed."""
    mark = dest.with_suffix(".src")
    try:
        if not dest.is_file() or not mark.is_file():
            return False
        saved = mark.read_text().split()
        info = src.stat()
        return (len(saved) >= 4 and saved[0] == src.name
                and saved[1] == str(info.st_size)
                and saved[2] == str(int(info.st_mtime))
                and saved[3] == HTML_VERSION
                and dest.stat().st_mtime >= info.st_mtime)
    except OSError:
        return False


def _remember_source(dest, src):
    info = src.stat()
    dest.with_suffix(".src").write_text(
        "%s %d %d %s\n" % (src.name, info.st_size, int(info.st_mtime), HTML_VERSION))


def _write_index(by_day, days):
    ordered = sorted(days, key=lambda item: item["date"], reverse=True)
    payload = json.dumps({"days": ordered}, indent=2) + "\n"
    tmp = by_day / ".index.json.tmp"
    tmp.write_text(payload)
    os.replace(tmp, by_day / "index.json")


def _flight_time(path):
    match = _STAMP.match(Path(path).name)
    if not match:
        return ""
    stamp = match.group(4)
    return "%s:%s" % (stamp[0:2], stamp[2:4])


def _has_track(path):
    """False when the log has no lat or local north, so the body is not read."""
    try:
        with open(path, newline="") as handle:
            header = next(csv.reader(handle), [])
    except OSError:
        return False
    return bool(set(header) & {"lat", "gps_lat", "north_m"})


def _load_flight(path):
    points = load_document(path)
    if not points:
        raise SystemExit("no position")
    for point, label in zip(points, assign_labels(points)):
        point["label"] = label
    return points


def _log_copy(html_path):
    """The control log that built this page, sitting next to it."""
    return Path(html_path).with_suffix(".csv")


_BIN_STAMP = re.compile(r"^fc_(\d{4})(\d{2})(\d{2})_(\d{6})(?:_\d+)?\.BIN$", re.IGNORECASE)
BIN_DIR = Path.home() / "wasp-logs" / "fc-bin"


def _control_clock(path):
    match = _STAMP.match(Path(path).name)
    if not match:
        return None
    from datetime import datetime
    year, month, day, clock = match.group(1, 2, 3, 4)
    return datetime(int(year), int(month), int(day),
                    int(clock[0:2]), int(clock[2:4]), int(clock[4:6]))


def file_flight_bin(control_csv, html_path, bin_dir=None, window_s=5.0):
    """Move the Jetson bin for this arm next to the page.

    The listener names the file from the arm second, and the control log
    uses that same second. Flights can start 16 s apart, so the match
    window stays at a few seconds. A bin already beside the page is left.
    """
    html_path = Path(html_path)
    dest = html_path.with_suffix(".bin")
    try:
        if dest.is_file() and dest.stat().st_size > 0:
            return dest
        if dest.is_file():
            dest.unlink()
    except OSError:
        return None
    stamp = _control_clock(control_csv)
    if stamp is None:
        return None
    bin_dir = Path(bin_dir) if bin_dir is not None else BIN_DIR
    if not bin_dir.is_dir():
        return None
    best = None
    best_gap = None
    seen = set()
    for pattern in ("fc_*.BIN", "fc_*.bin"):
        for path in bin_dir.glob(pattern):
            if path in seen:
                continue
            seen.add(path)
            matched = _BIN_STAMP.match(path.name)
            if not matched:
                continue
            year, month, day, clock = matched.group(1, 2, 3, 4)
            from datetime import datetime
            start = datetime(int(year), int(month), int(day),
                             int(clock[0:2]), int(clock[2:4]), int(clock[4:6]))
            gap = abs((start - stamp).total_seconds())
            if gap > window_s:
                continue
            if best_gap is None or gap < best_gap:
                best, best_gap = path, gap
    if best is None:
        return None
    try:
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(best), str(dest))
    except OSError as exc:
        print("bin %s: %s" % (best.name, exc), flush=True)
        return None
    print("bin %s -> %s" % (best.name, dest), flush=True)
    return dest


def _place_log(html_path, src):
    """Copy the control log beside its page. Same bytes, same name stem."""
    dest = _log_copy(html_path)
    try:
        if dest.is_file() and dest.stat().st_size == src.stat().st_size:
            return
        shutil.copy2(src, dest)
    except OSError as exc:
        print("publish csv %s: %s" % (src.name, exc), flush=True)


def _place_meta(html_path, src):
    """Copy the once-per-arm fingerprint next to the page."""
    meta = Path(src).with_suffix(".meta.json")
    if not meta.is_file():
        return
    dest = Path(html_path).with_suffix(".meta.json")
    try:
        if dest.is_file() and dest.stat().st_size == meta.stat().st_size:
            return
        shutil.copy2(meta, dest)
    except OSError as exc:
        print("publish meta %s: %s" % (meta.name, exc), flush=True)


def _meta_video(control_csv):
    path = Path(control_csv).with_suffix(".meta.json")
    try:
        raw = json.loads(path.read_text())
    except (OSError, ValueError):
        return None
    named = raw.get("video_path") if isinstance(raw, dict) else None
    if not named:
        return None
    video = Path(named)
    try:
        if video.is_file() and video.stat().st_size > 0:
            return video
    except OSError:
        return None
    return None


def file_flight_video(control_csv, html_path, video_dir=None, window_s=20.0):
    """Copy the onboard mp4 for this arm next to the page.

    The file in data/video stays. The writer is opened while disarmed, so
    its name stamp can be earlier than the control log. The meta file records
    the path at arm. Without that, the copy is the mp4 whose mtime is the
    disarm time of this control log. A log outside src/data is a test.
    """
    html_path = Path(html_path)
    dest = html_path.with_suffix(".mp4")
    src = _meta_video(control_csv)
    if src is None:
        src = _video_by_mtime(control_csv, video_dir, window_s)
    if src is None:
        return None
    try:
        if dest.is_file() and dest.stat().st_size == src.stat().st_size:
            return dest
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dest)
    except OSError as exc:
        print("video %s: %s" % (src.name, exc), flush=True)
        return None
    print("video %s -> %s" % (src.name, dest), flush=True)
    return dest


def _video_by_mtime(control_csv, video_dir, window_s):
    control_csv = Path(control_csv)
    if video_dir is None:
        try:
            if control_csv.resolve().parent != (ROOT / "src" / "data").resolve():
                return None
        except OSError:
            return None
        video_dir = ROOT / "src" / "data" / "video"
    video_dir = Path(video_dir)
    if not video_dir.is_dir():
        return None
    try:
        stamp = control_csv.stat().st_mtime
    except OSError:
        return None
    best = None
    best_gap = None
    for path in video_dir.glob("flight_*.mp4"):
        try:
            gap = abs(path.stat().st_mtime - stamp)
        except OSError:
            continue
        if gap > window_s:
            continue
        if best_gap is None or gap < best_gap:
            best, best_gap = path, gap
    return best


def _run_dir(day_dir, number):
    """One folder per flight that day. The page, the csv, and the .bin live here."""
    path = Path(day_dir) / ("flight_%d" % number)
    path.mkdir(parents=True, exist_ok=True)
    return path


def _link_flat(html_path):
    """The planner asks for by_day/DAY/name. That name points into the run folder."""
    html_path = Path(html_path)
    link = html_path.parent.parent / html_path.name
    target = Path(html_path.parent.name) / html_path.name
    try:
        if link.is_symlink() and link.readlink() == target:
            return
        if link.exists() and not link.is_symlink():
            return
        if link.is_symlink():
            link.unlink()
        link.symlink_to(target)
    except OSError as exc:
        print("publish link %s: %s" % (link.name, exc), flush=True)


def _drop_page(html_path):
    html_path = Path(html_path)
    if html_path.is_file():
        html_path.unlink()
    for extra in (html_path.with_suffix(".src"), _log_copy(html_path),
                  html_path.with_suffix(".mp4"), html_path.with_suffix(".meta.json")):
        if extra.is_file():
            extra.unlink()
    parent = html_path.parent
    if parent.name.startswith("flight_"):
        try:
            parent.rmdir()
        except OSError:
            pass


def _pages(day_dir):
    """Pages written flat, and pages inside flight_N/."""
    found = list(day_dir.glob("flight_*.html"))
    found.extend(day_dir.glob("flight_*/flight_*.html"))
    return found


def _drop_day(day_dir):
    for html in _pages(day_dir):
        _drop_page(html)
    for pattern in ("flight_*.src", "flight_*/flight_*.src",
                    "flight_*.csv", "flight_*/flight_*.csv"):
        for extra in day_dir.glob(pattern):
            extra.unlink()
    for run in day_dir.glob("flight_*"):
        if run.is_dir():
            try:
                run.rmdir()
            except OSError:
                pass
    try:
        day_dir.rmdir()
    except OSError:
        pass


def publish_all(log_dir=None, out_root=None, bin_dir=None):
    """One HTML per control log, grouped by day. The index lists the newest day first.

    flight_1 is the earliest log that day. A log that does not load is
    left out, and the later flights that day keep consecutive numbers.
    HTML newer than its own log, and stamped with that log, is kept.
    """
    log_dir = Path(log_dir) if log_dir else (ROOT / "src" / "data")
    by_day = Path(out_root) if out_root else (OUT_ROOT / "by_day")
    by_day.mkdir(parents=True, exist_ok=True)
    print("publish start %s" % time.strftime("%Y-%m-%d %H:%M:%S"), flush=True)
    groups = {}
    if log_dir.is_dir():
        for path in sorted(log_dir.glob("control_*.csv")):
            match = _STAMP.match(path.name)
            if not match:
                continue
            day = "%s-%s-%s" % match.group(1, 2, 3)
            groups.setdefault(day, []).append(path)
    known = set(groups)
    for child in list(by_day.iterdir()):
        if child.name.startswith("."):
            continue
        if child.is_dir() and _DAY_NAME.match(child.name) and child.name not in known:
            _drop_day(child)
    built = skipped = failed = 0
    days = []
    for day in sorted(groups):
        day_dir = by_day / day
        day_dir.mkdir(parents=True, exist_ok=True)
        flights = []
        keep = set()
        number = 0
        for path in groups[day]:
            number += 1
            name = "flight_%d_%s.html" % (number, day)
            dest = _run_dir(day_dir, number) / name
            if not _has_track(path):
                number -= 1
                failed += 1
                print("publish skip %s: no position" % path.name, flush=True)
                continue
            if _html_fresh(dest, path):
                _place_log(dest, path)
                _place_meta(dest, path)
                _link_flat(dest)
                file_flight_bin(path, dest, bin_dir=bin_dir)
                file_flight_video(path, dest)
                keep.add(name)
                flights.append({"n": number, "name": name, "time": _flight_time(path)})
                skipped += 1
                continue
            try:
                points = _load_flight(path)
            except (OSError, ValueError, csv.Error, SystemExit) as exc:
                number -= 1
                failed += 1
                print("publish skip %s: %s" % (path.name, exc), flush=True)
                continue
            write_html(points, dest.parent, name[:-5], name)
            _remember_source(dest, path)
            _place_log(dest, path)
            _place_meta(dest, path)
            _link_flat(dest)
            file_flight_bin(path, dest, bin_dir=bin_dir)
            file_flight_video(path, dest)
            keep.add(name)
            flights.append({"n": number, "name": name, "time": _flight_time(path)})
            built += 1
            print("publish %s" % dest, flush=True)
        for old in _pages(day_dir):
            if old.name in keep:
                continue
            _drop_page(old)
        for pattern in ("flight_*.src", "flight_*/flight_*.src",
                        "flight_*.csv", "flight_*/flight_*.csv"):
            for extra in list(day_dir.glob(pattern)):
                if extra.with_suffix(".html").name not in keep:
                    extra.unlink()
        if flights:
            days.append({"date": day, "flights": flights})
        _write_index(by_day, days)
    if not groups:
        _write_index(by_day, [])
    ordered = sorted(days, key=lambda item: item["date"], reverse=True)
    print("publish built %d skipped %d failed %d days %d"
          % (built, skipped, failed, len(ordered)), flush=True)
    return {"days": ordered}


def write_psc_sample(directory=None):
    """One page with a command path and a flown path, for looking at the toggles."""
    directory = Path(directory or (OUT_ROOT / "flight_test"))
    points = []
    t = 0.0
    north = east = 0.0
    alt = 40.0
    while t <= 12.0 + 1e-9:
        if t < 1.0:
            cmd = (0.0, 0.0, 0.0)
        else:
            cmd = (8.0, 0.0, 0.0)
        if t < 1.4:
            flown = (0.0, 0.0, 0.0)
        else:
            flown = (4.0, 1.2, -0.4)
        points.append(dict(
            t=round(t, 2), n=north, e=east, alt=alt,
            roll=0.0, pitch=-4.0, yaw=0.0, throttle=0.45,
            box=2.0 <= t <= 9.0,
            ex=12.0, ey=-30.0, bw=16.0, bh=16.0, fw=640, fh=640,
            phase="ENGAGE" if t >= 2.0 else "LOOK",
            mode="GUIDED",
            cmd_vn=cmd[0], cmd_ve=cmd[1], cmd_vd=cmd[2],
            psc_vn=flown[0], psc_ve=flown[1], psc_vd=flown[2],
        ))
        north += flown[0] * 0.2
        east += flown[1] * 0.2
        alt -= flown[2] * 0.2
        t += 0.2
    _velocity_paths(points)
    for point, label in zip(points, assign_labels(points)):
        point["label"] = label
    write_html(points, directory, "Command and flown", "psc_sample.html")
    return directory / "psc_sample.html"


def _fc_side_port():
    """The controller's second USB port. The tracker owns the first one."""
    by_id = Path("/dev/serial/by-id")
    if by_id.is_dir():
        found = sorted(by_id.glob("usb-ArduPilot_*-if02"))
        if found:
            return str(found[0])
    if Path("/dev/ttyACM1").exists():
        return "/dev/ttyACM1"
    return None


def match_bin_flight(log_utc, flights, window_s=15 * 60):
    """Pick the run whose start is closest to this log, within the window.

    log_utc is Unix time. flights is (local start, run folder). A log with
    no clock, or one far from every flight, matches nothing.
    """
    if not log_utc:
        return None
    from datetime import datetime
    stamp = datetime.fromtimestamp(int(log_utc))
    best = None
    best_gap = None
    for start, run in flights:
        gap = abs((stamp - start).total_seconds())
        if gap > window_s:
            continue
        if best_gap is None or gap < best_gap:
            best, best_gap = run, gap
    return best


def _flights_for_bins(by_day):
    from datetime import datetime
    found = []
    for mark in Path(by_day).glob("*/*/flight_*.src"):
        parts = mark.read_text().split()
        if not parts:
            continue
        matched = _STAMP.match(parts[0])
        if not matched:
            continue
        y, mo, d, clock = matched.group(1, 2, 3, 4)
        start = datetime(int(y), int(mo), int(d),
                         int(clock[0:2]), int(clock[2:4]), int(clock[4:6]))
        found.append((start, mark.parent))
    return found


def _list_fc_logs(master, wait_s=6.0):
    master.mav.log_request_list_send(
        master.target_system, master.target_component, 0, 0xFFFF)
    logs = {}
    deadline = time.time() + wait_s
    while time.time() < deadline:
        msg = master.recv_match(type="LOG_ENTRY", blocking=True, timeout=1)
        if msg is None:
            if logs:
                break
            continue
        logs[int(msg.id)] = (int(msg.time_utc), int(msg.size), int(msg.num_logs))
        deadline = time.time() + 1.5
        num = int(msg.num_logs)
        if num > 0 and len(logs) >= num:
            break
    return logs


def _contiguous(parts, start):
    """How far the saved blocks reach with no hole."""
    end = start
    while end in parts:
        end += len(parts[end])
    return end


def _download_bin(master, log_id, size, dest):
    """Save one controller log. A short file is removed rather than kept.

    Each request asks for a window. The board answers in 90-byte pieces.
    Only a run of pieces with no gap is written, then the next request
    starts at the first missing byte.
    """
    dest = Path(dest)
    partial = dest.with_suffix(dest.suffix + ".partial")
    window = 90 * 10
    parts = {}
    written = 0
    stall = 0
    try:
        with partial.open("wb") as handle:
            while written < size and stall < 8:
                count = min(window, size - written)
                master.mav.log_request_data_send(
                    master.target_system, master.target_component,
                    log_id, written, count)
                got = False
                while True:
                    msg = master.recv_match(
                        type="LOG_DATA", blocking=True,
                        timeout=0.5 if got else 2.0)
                    if msg is None:
                        break
                    if int(msg.id) != log_id:
                        continue
                    data = bytes(msg.data[:int(msg.count)])
                    ofs = int(msg.ofs)
                    if not data or ofs < written or ofs >= size:
                        continue
                    parts[ofs] = data
                    got = True
                    if _contiguous(parts, written) >= written + count:
                        break
                if _contiguous(parts, written) == written:
                    stall += 1
                    continue
                stall = 0
                while written in parts:
                    block = parts.pop(written)
                    handle.write(block)
                    written += len(block)
        if written < size:
            partial.unlink(missing_ok=True)
            print("bin %d short, left on the board" % log_id, flush=True)
            return False
        partial.replace(dest)
        return True
    finally:
        try:
            master.mav.log_request_end_send(
                master.target_system, master.target_component)
        except Exception:
            pass


def pull_fc_bins(by_day=None):
    """Copy the board's .bin logs into the flight folder they belong to.

    Uses the second USB port. Nothing is pulled while the aircraft is armed,
    and a log that is already saved is left alone. The board currently has
    to be logging to its card; this only copies what is already there.
    """
    by_day = Path(by_day) if by_day else (OUT_ROOT / "by_day")
    port = _fc_side_port()
    if port is None:
        print("bin pull: controller port not present", flush=True)
        return 0
    try:
        from pymavlink import mavutil
    except ImportError:
        print("bin pull: pymavlink missing", flush=True)
        return 0
    master = mavutil.mavlink_connection(port, baud=115200, source_system=255)
    try:
        hb = master.wait_heartbeat(timeout=5)
        if hb is None:
            print("bin pull: no heartbeat", flush=True)
            return 0
        if hb.base_mode & 0x80:
            print("bin pull: armed, left the logs on the board", flush=True)
            return 0
        logs = _list_fc_logs(master)
        flights = _flights_for_bins(by_day)
        saved = 0
        for log_id, (utc, size, _num) in sorted(logs.items()):
            if log_id == 0 or size <= 0:
                continue
            run = match_bin_flight(utc, flights)
            if run is None:
                run = by_day / "unmatched"
                run.mkdir(parents=True, exist_ok=True)
                print("bin %d matches no flight" % log_id, flush=True)
            dest = run / ("fc_%08d.bin" % log_id)
            if dest.is_file() and dest.stat().st_size == size:
                continue
            print("bin %d -> %s" % (log_id, dest), flush=True)
            if _download_bin(master, log_id, size, dest):
                saved += 1
        if not any(size > 0 for _utc, size, _num in logs.values()):
            print("bin pull: board has no logs", flush=True)
        return saved
    finally:
        master.close()


def main(argv):
    if "--publish" in argv:
        publish_all()
        pull_fc_bins()
        return
    if "--psc-sample" in argv:
        print(write_psc_sample())
        return
    targets = flights_to_run(argv)
    if not targets:
        dest = OUT_ROOT / "flight_test"
        if not (dest / "flight.csv").is_file():
            write_chase(dest)
        targets = [dest]
    for directory in targets:
        reconstruct(directory)


if __name__ == "__main__":
    main(sys.argv[1:])
