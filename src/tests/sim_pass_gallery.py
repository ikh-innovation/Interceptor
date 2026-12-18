#!/usr/bin/env python3
"""Twenty desk passes, drawn as two self-contained 3D pages.

The aircraft starts on the ground, climbs to 20 m, and holds the nose north.
An enemy then crosses in front. Every case keeps a detection while that enemy
is in the forward hemisphere, with pixel noise and a wobbling box. This is
not a flight. The plant is the same point-mass quad as sim_seeker_engage.

Writes flight_reconstruction/flight_test/engage.html (auto-engage on) and
flight_reconstruction/flight_test/hold.html (auto-engage off).
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.dirname(HERE))

import sim_seeker_engage as sim  # noqa: E402

OUT = os.path.join(ROOT, "flight_reconstruction", "flight_test")
SEE_AFTER = 9.0
SECONDS = 26.0
CROSS_T = 15.0
HOLD_N, HOLD_E, HOLD_ALT = 0.0, 0.0, 20.0


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


class ClimbFC(sim.SimFC):
    """Climb on a velocity instead of jumping the altitude to the takeoff height."""

    def __init__(self, craft):
        super().__init__(craft)
        self.last_cmd = None

    def guided_takeoff(self, alt):
        yaw = math.degrees(self.craft.yaw) % 360.0
        self.craft.command = ("vel", 0.0, 0.0, -5.0, yaw)
        self.last_cmd = (0.0, 0.0, -5.0)

    def guided_goto(self, lat, lon, alt, yaw_deg=None):
        super().guided_goto(lat, lon, alt, yaw_deg=yaw_deg)
        self.last_cmd = None

    def guided_velocity(self, vn, ve, vd, yaw_deg=None):
        super().guided_velocity(vn, ve, vd, yaw_deg=yaw_deg)
        self.last_cmd = (float(vn), float(ve), float(vd))


def _cross(name, north, alt, east_speed, climb=0.0):
    """Cross the north axis at CROSS_T, east_speed positive toward the east."""
    def target(t, north=north, alt=alt, east_speed=east_speed, climb=climb):
        return (north, east_speed * (t - CROSS_T), alt + climb * (t - CROSS_T))
    return dict(name=name, target=target)


def _along(name, north0, alt, north_speed, east0=0.0, east_speed=0.0, climb=0.0):
    def target(t, north0=north0, alt=alt, north_speed=north_speed,
               east0=east0, east_speed=east_speed, climb=climb):
        return (north0 + north_speed * t, east0 + east_speed * t, alt + climb * t)
    return dict(name=name, target=target)


def _enter_hold(name, outside, hold, t0=9.0, t1=13.0):
    """Fly from outside the lens into a point, then stay there."""
    def target(t, outside=outside, hold=hold, t0=t0, t1=t1):
        if t <= t0:
            return outside
        if t >= t1:
            return hold
        u = (t - t0) / (t1 - t0)
        return tuple(a + (b - a) * u for a, b in zip(outside, hold))
    return dict(name=name, target=target, real_fov=True)


CASES = [
    _cross("cross east, 4 m/s, 25 m ahead", 25, 20, 4),
    _cross("cross east, 8 m/s, 30 m ahead", 30, 20, 8),
    _cross("cross east, 12 m/s, 35 m ahead", 35, 20, 12),
    _cross("cross east, 18 m/s, 40 m ahead", 40, 20, 18),
    _cross("cross west, 6 m/s, 22 m ahead", 22, 20, -6),
    _cross("cross west, 14 m/s, 2 m above", 28, 22, -14),
    _cross("cross east, 8 m/s, 8 m above", 30, 28, 8),
    _cross("cross east, 8 m/s, 6 m below", 30, 14, 8),
    _cross("cross east, 10 m/s, climbing 2 m/s", 32, 16, 10, climb=2),
    _cross("cross west, 10 m/s, descending 2 m/s", 32, 30, -10, climb=-2),
    _along("head-on, 6 m/s from far ahead", 8 + 6 * CROSS_T, 20, -6),
    _along("head-on, 14 m/s from far ahead", 12 + 14 * CROSS_T, 22, -14),
    _along("flies away north at 5 m/s", 18, 20, 5),
    _along("flies away north at 12 m/s, 4 m above", 22, 24, 12),
    _along("quarters north-east, 8 and 8 m/s", 20, 20, 8, east0=-15, east_speed=8),
    dict(name="quarters north-west, 6 and 10 m/s",
         target=lambda t: (24 + 6 * t, 12 - 10 * t, 26)),
    _cross("cross east, 16 m/s, 15 m above", 45, 35, 16),
    _cross("cross east, 3 m/s, close and low", 18, 16, 3),
    dict(name="weaves ±16 m in front",
         target=lambda t: (28.0, 16.0 * math.sin(0.45 * (t - CROSS_T)), 21.0)),
    dict(name="dives across at 12 m/s",
         target=lambda t: (34.0, 12.0 * (t - CROSS_T), 32.0 - 2.5 * (t - CROSS_T))),
]

# The box exists only while the target is really inside the 15° lens.
# It moves in from t=9 s and is still from t=13 s.
STILL = [
    _enter_hold("enters from the right, then holds",
                (20.0, 24.0, 20.0), (22.0, 5.0, 20.0)),
    _enter_hold("enters from the left, 8 m above, holds",
                (18.0, -22.0, 28.0), (26.0, -4.0, 28.0)),
    _enter_hold("drops into frame from above, holds",
                (20.0, 0.0, 55.0), (20.0, 0.0, 24.0)),
    _enter_hold("climbs into frame from below, holds",
                (16.0, 2.0, 6.0), (20.0, 1.0, 18.0)),
    _enter_hold("comes round from behind, then holds",
                (-12.0, 16.0, 20.0), (28.0, 8.0, 21.0)),
]


def noisy_sight(craft, tgt, elapsed, phase, real_fov=False):
    """A noisy box. The passes keep one while the enemy is in front.

    real_fov waits until the target is actually inside the lens.
    """
    rn = tgt[0] - craft.n
    re = tgt[1] - craft.e
    rd = -(tgt[2] - craft.alt)
    slant = math.sqrt(rn * rn + re * re + rd * rd)
    if slant < 0.4 or slant > 140.0:
        return None
    xb, yb, zb = sim.body_from_ned(rn, re, rd, craft.roll, craft.pitch, craft.yaw)
    ct, st = math.cos(sim.TILT), math.sin(sim.TILT)
    x_cam = xb * ct - zb * st
    y_cam = yb
    z_cam = xb * st + zb * ct
    if x_cam <= 0.4:
        return None
    az = math.atan2(y_cam, x_cam)
    el = math.atan2(-z_cam, x_cam)
    if real_fov and (abs(az) >= sim.HALF_H or abs(el) >= sim.HALF_V):
        return None
    vib_az, vib_el = sim._camera_vibration(elapsed)
    az += vib_az + math.radians(1.1) * math.sin(elapsed * 23.0 + phase)
    el += vib_el + math.radians(0.9) * math.cos(elapsed * 19.0 + phase)
    az = clamp(az, -0.92 * sim.HALF_H, 0.92 * sim.HALF_H)
    el = clamp(el, -0.92 * sim.HALF_V, 0.92 * sim.HALF_V)
    nx = math.tan(az) / math.tan(sim.HALF_H)
    ny = -math.tan(el) / math.tan(sim.HALF_V)
    f_px = (sim.FW / 2.0) / math.tan(sim.HALF_H)
    wobble = 1.0 + 0.18 * math.sin(elapsed * 37.0 + phase)
    bw = max(2.0, f_px * sim.TARGET_WIDTH_M / slant * wobble)
    return dict(ex=nx * sim.FW / 2.0, ey=ny * sim.FH / 2.0, bw=bw, bh=bw,
                slant=slant)


def _aim(ex, ey, roll, pitch, yaw):
    nx = clamp(2.0 * ex / sim.FW, -1.0, 1.0)
    ny = clamp(2.0 * ey / sim.FH, -1.0, 1.0)
    az = math.atan(nx * math.tan(sim.HALF_H))
    el = -math.atan(ny * math.tan(sim.HALF_V))
    tilt = sim.TILT
    cx = math.cos(el) * math.cos(az)
    cy = math.cos(el) * math.sin(az)
    cz = -math.sin(el)
    bx = math.cos(tilt) * cx + math.sin(tilt) * cz
    by = cy
    bz = -math.sin(tilt) * cx + math.cos(tilt) * cz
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


def run_case(auto, case, phase):
    craft = sim.Craft()
    craft.n = craft.e = 0.0
    craft.alt = 0.0
    craft.vn = craft.ve = craft.vd = 0.0
    craft.yaw = craft.pitch = craft.roll = 0.0
    craft.command = ("vel", 0.0, 0.0, 0.0, 0.0)
    fc = ClimbFC(craft)
    mission = type("M", (), {"fence": None, "_fence_state": (None, None)})()
    wt = sim.WifiTarget()
    t = 1000.0
    lat, lon = sim.ll(HOLD_N, HOLD_E)
    wt.set_target(lat, lon, HOLD_ALT)
    wt._target_t = t
    wt.set_look(0.0)
    wt.keep_fc(t, fc)
    wt.request_go()
    wt.set_auto_engage("1" if auto else "0")
    wt.set_lock_s(2.0)
    wt.set_hit_mps(35.0)
    rows = [dict(
        t=0.0, e=0.0, n=0.0, alt=0.0, roll=0.0, pitch=0.0, yaw=0.0,
        box=False, ex=None, ey=None, bw=None, bh=None, fw=sim.FW, fh=sim.FH,
        label=0, phase="ARMING", speed=0.0, climb=0.0,
        aim_n=None, aim_e=None, aim_u=None, cmd=None, rng=None,
        tgt=None,
    )]
    min_range = 1e9
    steps = int(SECONDS / sim.DT)
    for i in range(steps):
        t += sim.DT
        elapsed = (i + 1) * sim.DT
        craft.step(sim.DT)
        if craft.alt < 0.0:
            craft.alt = 0.0
            if craft.vd > 0.0:
                craft.vd = 0.0
        tgt = case["target"](elapsed)
        dist = sim.dist3((craft.n, craft.e, craft.alt), tgt)
        if dist < min_range:
            min_range = dist
        wt.set_target(lat, lon, HOLD_ALT)
        wt._target_t = t
        sight = None
        if elapsed + 1e-9 >= SEE_AFTER:
            sight = noisy_sight(craft, tgt, elapsed, phase,
                                real_fov=case.get("real_fov", False))
        wt.keep_fc(t, fc)
        if sight is not None:
            wt.set_sight(sight["ex"], sight["ey"], sim.FW, sim.FH,
                         sight["bw"], sight["bh"], t=t)
        wt.cycle(t, mission)
        if i % 2 and i != steps - 1:
            continue
        aim = None
        if sight is not None:
            aim = _aim(sight["ex"], sight["ey"], craft.roll, craft.pitch, craft.yaw)
        cmd = None
        if fc.last_cmd is not None:
            cmd = math.sqrt(fc.last_cmd[0] ** 2 + fc.last_cmd[1] ** 2
                            + fc.last_cmd[2] ** 2)
        rows.append(dict(
            t=round(elapsed, 2),
            e=round(craft.e, 2), n=round(craft.n, 2), alt=round(craft.alt, 2),
            roll=round(math.degrees(craft.roll), 1),
            pitch=round(math.degrees(craft.pitch), 1),
            yaw=round(math.degrees(craft.yaw) % 360.0, 1),
            box=sight is not None,
            ex=None if sight is None else round(sight["ex"], 1),
            ey=None if sight is None else round(sight["ey"], 1),
            bw=None if sight is None else round(sight["bw"], 1),
            bh=None if sight is None else round(sight["bh"], 1),
            fw=sim.FW, fh=sim.FH,
            label=None,
            phase=wt.state,
            speed=round(math.hypot(craft.vn, craft.ve), 2),
            climb=round(-craft.vd, 2),
            aim_n=None if aim is None else round(aim[0], 3),
            aim_e=None if aim is None else round(aim[1], 3),
            aim_u=None if aim is None else round(aim[2], 3),
            cmd=None if cmd is None else round(cmd, 2),
            rng=round(dist, 1),
            tgt=dict(e=round(tgt[1], 2), n=round(tgt[0], 2), alt=round(tgt[2], 2)),
        ))
    for sec in range(1, int(rows[-1]["t"]) + 1):
        chosen = min(range(len(rows)), key=lambda k: abs(rows[k]["t"] - sec))
        if abs(rows[chosen]["t"] - sec) <= 0.2:
            rows[chosen]["label"] = sec
    return dict(name=case["name"], auto=auto, min_m=round(min_range, 1),
                state=wt.state, points=rows)


def fly(auto, cases):
    runs = []
    for i, case in enumerate(cases):
        run = run_case(auto, case, phase=i * 1.7)
        runs.append(run)
        print("  %-44s closest %5.1f m  %s" % (run["name"], run["min_m"], run["state"]))
    return runs


HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>__TITLE__</title>
<style>
  body { margin: 0; height: 100vh; display: flex; background: #f3f4f6; color: #14161c;
    font: 14px/1.4 ui-sans-serif, system-ui, sans-serif; }
  #stage { position: relative; flex: 1; min-width: 0; }
  #view { width: 100%; height: 100%; background: #f7f8fb; display: block; cursor: grab; }
  #card { position: absolute; top: 12px; left: 12px; width: 240px; background: #fff;
    border: 1px solid #e4e7ec; border-radius: 12px; box-shadow: 0 8px 24px #0002;
    padding: 10px 12px; pointer-events: none; color: #070835; }
  #cardtag { font-weight: 700; font-size: 16px; }
  #cardnote { margin-top: 6px; font-size: 12px; white-space: pre-line; color: #14161c; }
  canvas.tile { width: 100%; height: auto; background: #fff; border: 1px solid #e4e7ec;
    border-radius: 8px; display: none; margin-top: 8px; }
  canvas.tile.on { display: block; }
  aside { width: 300px; box-sizing: border-box; padding: 16px; background: #fff;
    border-left: 1px solid #e4e7ec; overflow: auto; }
  h1 { font-size: 15px; margin: 0 0 8px; color: #070835; font-weight: 650; }
  p { margin: 0 0 10px; color: #5e6872; font-size: 13px; }
  button.run { display: block; width: 100%; text-align: left; margin: 0 0 6px;
    border: 1px solid #e4e7ec; background: #fff; color: #070835; border-radius: 8px;
    padding: 6px 8px; font: inherit; cursor: pointer; }
  button.run.on { border-color: #070835; background: #f4f6fb; }
  button.step { margin: 0 8px 8px 0; border: 1px solid #e4e7ec; background: #fff;
    color: #070835; border-radius: 8px; padding: 6px 10px; font: inherit;
    font-weight: 650; cursor: pointer; }
  .readout { font-variant-numeric: tabular-nums; white-space: pre-line; color: #14161c; }
  #att { width: 100%; height: auto; background: #fff; border: 1px solid #e4e7ec;
    border-radius: 8px; margin: 0 0 6px; display: block; }
  #attnote { font-size: 12px; color: #5e6872; margin-top: 0; }
  .swatch { display: inline-block; width: 10px; height: 10px; border-radius: 2px; margin-right: 4px; }
  .nm { font-weight: 650; }
  .sub { display: block; color: #5e6872; font-size: 12px; }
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
  <p>Drag to orbit. Scroll to zoom. Move along your path and that moment stays at the top left.</p>
  <p><span class="swatch" style="background:#2a6ec8"></span>your drone
     <span class="swatch" style="background:#c0392b"></span>box in view
     <span class="swatch" style="background:#b45309"></span>enemy</p>
  <p><span class="swatch" style="background:#0e7490"></span>command toward the box, on the point under the cursor. Longer is a faster command.</p>
  <p>__NOTE__</p>
  <div id="runs"></div>
  <canvas id="att" width="268" height="108"></canvas>
  <p class="readout" id="attnote">Blue roll, red pitch, green how far the nose has turned. The orange line is this moment.</p>
  <p class="readout" id="readout"></p>
  <p><button class="step" id="prev" type="button">Previous second</button><button class="step" id="next" type="button">Next second</button></p>
</aside>
<script>
const RUNS = __DATA__;
const canvas = document.getElementById("view");
const ctx = canvas.getContext("2d");
const cardtile = document.getElementById("cardimg");
const cardtag = document.getElementById("cardtag");
const cardnote = document.getElementById("cardnote");
const readout = document.getElementById("readout");
let run = 0, FLIGHT = RUNS[0].points;
let camYaw = 0.9, camPitch = 0.62, dist = 1.2, selected = 0, noseM = 2, over = false;
let cx0 = 0, cy0 = 0, cz0 = 0, half = 10, floorZ = 0;
function fit() {
  let minE = 1e9, maxE = -1e9, minN = 1e9, maxN = -1e9, minA = 1e9, maxA = -1e9;
  function take(e, n, a) {
    minE = Math.min(minE, e); maxE = Math.max(maxE, e);
    minN = Math.min(minN, n); maxN = Math.max(maxN, n);
    minA = Math.min(minA, a); maxA = Math.max(maxA, a);
  }
  FLIGHT.forEach(p => { take(p.e, p.n, p.alt); if (p.tgt) take(p.tgt.e, p.tgt.n, p.tgt.alt); });
  take(0, 0, 0);
  cx0 = (minE + maxE) / 2;
  cy0 = (minN + maxN) / 2;
  cz0 = (minA + maxA) / 2;
  half = Math.max(maxE - minE, maxN - minN, maxA - minA, 8) / 2;
  floorZ = Math.min(minA, 0);
  noseM = Math.max(1.2, half * 0.16);
}
function resize() {
  canvas.width = canvas.clientWidth;
  canvas.height = canvas.clientHeight;
  draw();
}
function projectENU(e, n, alt) {
  const x = e - cx0, y = n - cy0, z = alt - cz0;
  const cyaw = Math.cos(camYaw), syaw = Math.sin(camYaw);
  const x1 = cyaw * x + syaw * y;
  const y1 = -syaw * x + cyaw * y;
  const cp = Math.cos(camPitch), sp = Math.sin(camPitch);
  const camDist = Math.max(half, 4) * 2.5 * dist;
  const depth = y1 * cp - z * sp + camDist;
  const right = x1;
  const up = y1 * sp + z * cp;
  const focal = canvas.height * 0.38 * camDist / Math.max(half, 1);
  const s = focal / Math.max(depth, camDist * 0.18);
  return [canvas.width * 0.5 + right * s, canvas.height * 0.52 - up * s, depth];
}
function project(p) { return projectENU(p.e, p.n, p.alt); }
function color(t) {
  const u = t == null ? 0.4 : Math.max(0, Math.min(1, (t || 0) / 0.7));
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
  let minE = 1e9, maxE = -1e9, minN = 1e9, maxN = -1e9;
  FLIGHT.forEach(p => {
    minE = Math.min(minE, p.e, p.tgt ? p.tgt.e : p.e);
    maxE = Math.max(maxE, p.e, p.tgt ? p.tgt.e : p.e);
    minN = Math.min(minN, p.n, p.tgt ? p.tgt.n : p.n);
    maxN = Math.max(maxN, p.n, p.tgt ? p.tgt.n : p.n);
  });
  const span = Math.max(maxE - minE, maxN - minN, 8);
  const step = span > 80 ? 20 : (span > 40 ? 10 : (span > 16 ? 5 : 2));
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
    const a = project(p), b = projectENU(p.e, p.n, floorZ);
    drops.push({a, b, depth: (a[2] + b[2]) / 2, color: "rgba(90,100,110,0.35)", lw: 1});
    if (p.tgt) {
      const c = projectENU(p.tgt.e, p.tgt.n, p.tgt.alt);
      const d = projectENU(p.tgt.e, p.tgt.n, floorZ);
      drops.push({a: c, b: d, depth: (c[2] + d[2]) / 2, color: "rgba(180,83,9,0.28)", lw: 1});
    }
  });
  strokeFarFirst(drops);
  const enemy = [];
  for (let i = 0; i < FLIGHT.length - 1; i++) {
    const A = FLIGHT[i].tgt, B = FLIGHT[i + 1].tgt;
    if (!A || !B) continue;
    const a = projectENU(A.e, A.n, A.alt), b = projectENU(B.e, B.n, B.alt);
    enemy.push({a, b, depth: (a[2] + b[2]) / 2, color: "#b45309", lw: 2.4});
  }
  strokeFarFirst(enemy);
  const path = [];
  for (let i = 0; i < FLIGHT.length - 1; i++) {
    const a = project(FLIGHT[i]), b = project(FLIGHT[i + 1]);
    const seen = FLIGHT[i].box || FLIGHT[i + 1].box;
    path.push({a, b, depth: (a[2] + b[2]) / 2, color: seen ? "#c0392b" : "#2a6ec8", lw: seen ? 3 : 2.6});
  }
  strokeFarFirst(path);
  const p = FLIGHT[selected];
  if (p && p.tgt) {
    const a = project(p), b = projectENU(p.tgt.e, p.tgt.n, p.tgt.alt);
    ctx.strokeStyle = "rgba(20,22,28,0.45)";
    ctx.lineWidth = 1.2;
    ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
  }
  function drawVel(q, width) {
    if (!q || q.aim_n == null || q.cmd == null || q.cmd < 0.3) return;
    const sp = Math.hypot(q.aim_n, q.aim_e, q.aim_u) || 1;
    const len = Math.min(q.cmd * (noseM / 8), noseM * 4.5);
    const k = len / sp;
    const tip = projectENU(q.e + q.aim_e * k, q.n + q.aim_n * k, q.alt + q.aim_u * k);
    const base = project(q);
    ctx.strokeStyle = "#0e7490";
    ctx.fillStyle = "#0e7490";
    ctx.lineWidth = width;
    ctx.beginPath(); ctx.moveTo(base[0], base[1]); ctx.lineTo(tip[0], tip[1]); ctx.stroke();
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
  if (over) drawVel(FLIGHT[selected], 2.6);
  function nose(q, len, hue) {
    const yaw = (q.yaw || 0) * Math.PI / 180;
    const tip = projectENU(q.e + Math.sin(yaw) * len, q.n + Math.cos(yaw) * len, q.alt);
    const base = project(q);
    ctx.strokeStyle = hue; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(base[0], base[1]); ctx.lineTo(tip[0], tip[1]); ctx.stroke();
  }
  if (over && p) nose(p, noseM * 0.85, "#1c2833");
  ctx.fillStyle = "#111";
  FLIGHT.forEach(q => {
    if (q.label == null) return;
    const s = project(q);
    ctx.beginPath(); ctx.arc(s[0], s[1], 2.4, 0, 7); ctx.fill();
  });
  const s0 = project(FLIGHT[0]), end = project(FLIGHT[FLIGHT.length - 1]);
  ctx.fillStyle = "#1e8e3e"; ctx.beginPath(); ctx.arc(s0[0], s0[1], 5, 0, 7); ctx.fill();
  ctx.fillStyle = "#1c2833"; ctx.beginPath(); ctx.arc(end[0], end[1], 5, 0, 7); ctx.fill();
  if (p && p.tgt) {
    const et = projectENU(p.tgt.e, p.tgt.n, p.tgt.alt);
    ctx.fillStyle = "#b45309";
    ctx.beginPath(); ctx.arc(et[0], et[1], 5.5, 0, 7); ctx.fill();
  }
  if (over && p) {
    const sel = project(p);
    ctx.strokeStyle = "#e67e22"; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(sel[0], sel[1], 7, 0, 7); ctx.stroke();
  }
  ctx.font = "bold 13px sans-serif";
  ctx.textAlign = "left";
  ctx.textBaseline = "bottom";
  const placed = [];
  FLIGHT.forEach(q => {
    if (q.label == null) return;
    const s = project(q);
    const x = s[0] + 7, y = s[1] - 3;
    if (placed.some(d => (d[0] - x) ** 2 + (d[1] - y) ** 2 < 225)) return;
    placed.push([x, y]);
    const text = String(q.label);
    ctx.lineWidth = 3;
    ctx.strokeStyle = "rgba(255,255,255,0.94)";
    ctx.strokeText(text, x, y);
    ctx.fillStyle = "#111";
    ctx.fillText(text, x, y);
  });
  const origin = [58, canvas.height - 58];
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
function drawTile(el, p) {
  if (!p || !p.box) { el.classList.remove("on"); return; }
  const fw = p.fw || 640, fh = p.fh || 480;
  const scale = 200 / fw;
  const w = 200, h = Math.max(2, Math.round(fh * scale));
  el.width = w; el.height = h;
  const g = el.getContext("2d");
  g.fillStyle = "#fff"; g.fillRect(0, 0, w, h);
  const cx = fw * 0.5 * scale, cy = fh * 0.5 * scale;
  g.strokeStyle = "#000"; g.lineWidth = 1;
  g.beginPath();
  g.moveTo(cx - 7, cy); g.lineTo(cx + 7, cy);
  g.moveTo(cx, cy - 7); g.lineTo(cx, cy + 7);
  g.stroke();
  const boxCx = (fw * 0.5 + p.ex) * scale;
  const boxCy = (fh * 0.5 + p.ey) * scale;
  const halfW = Math.max(1, p.bw * scale * 0.5);
  const halfH = Math.max(1, p.bh * scale * 0.5);
  g.strokeStyle = "#c0392b"; g.lineWidth = 2;
  g.strokeRect(boxCx - halfW, boxCy - halfH, halfW * 2, halfH * 2);
  el.classList.add("on");
}
function show(i) {
  selected = Math.max(0, Math.min(FLIGHT.length - 1, i));
  const p = FLIGHT[selected];
  const meta = RUNS[run];
  cardtag.textContent = (p.label == null ? ("t " + p.t.toFixed(1) + " s") : String(p.label));
  drawTile(cardtile, p);
  const where = p.box
    ? ("box " + p.ex.toFixed(0) + " px right, " + p.ey.toFixed(0) + " px down")
    : "no detection";
  const aimText = (v) => (v >= 0 ? "+" : "") + v.toFixed(2);
  const velocity = (p.aim_n == null) ? ""
    : ("toward the box  N " + aimText(p.aim_n) + "  E " + aimText(p.aim_e)
       + "  up " + aimText(p.aim_u)
       + (p.cmd == null ? "" : "   command " + p.cmd.toFixed(1) + " m/s"));
  const enemy = p.tgt
    ? ("enemy  N " + p.tgt.n.toFixed(1) + "  E " + p.tgt.e.toFixed(1) + "  alt " + p.tgt.alt.toFixed(1))
    : "";
  cardnote.textContent = meta.name + "\nclosest " + meta.min_m.toFixed(1) + " m\n"
    + (p.phase || "") + "\n" + where + "\n"
    + "t " + p.t.toFixed(2) + " s   " + (p.speed == null ? "" : p.speed.toFixed(1) + " m/s")
    + (p.climb == null ? "" : "\n" + (p.climb >= 0 ? "+" : "") + p.climb.toFixed(1) + " m/s climb")
    + (p.rng == null ? "" : "\nrange " + p.rng.toFixed(1) + " m")
    + (enemy ? "\n" + enemy : "")
    + (velocity ? "\n" + velocity : "");
  const lines = [];
  lines.push((run + 1) + ". " + meta.name);
  lines.push("closest " + meta.min_m.toFixed(1) + " m   " + (meta.state || ""));
  if (p.phase) lines.push(p.phase);
  lines.push("t " + p.t.toFixed(2) + " s");
  lines.push("you   N " + p.n.toFixed(1) + "  E " + p.e.toFixed(1) + "  alt " + p.alt.toFixed(1));
  if (enemy) lines.push(enemy);
  if (p.rng != null) lines.push("range " + p.rng.toFixed(1) + " m");
  if (p.speed != null) lines.push(p.speed.toFixed(1) + " m/s   climb " + (p.climb >= 0 ? "+" : "") + p.climb.toFixed(1));
  lines.push("roll " + p.roll.toFixed(1) + "°   pitch " + p.pitch.toFixed(1) + "°   yaw " + p.yaw.toFixed(1) + "°");
  if (velocity) lines.push(velocity);
  lines.push(where);
  readout.textContent = lines.join("\n");
  drawAtt();
  draw();
}
function drawAtt() {
  const el = document.getElementById("att");
  if (!el || !FLIGHT.length) return;
  const w = el.width, h = el.height, g = el.getContext("2d");
  g.clearRect(0, 0, w, h);
  const yaw = [0];
  for (let i = 1; i < FLIGHT.length; i++) {
    let d = (FLIGHT[i].yaw || 0) - (FLIGHT[i - 1].yaw || 0);
    if (d > 180) d -= 360;
    if (d < -180) d += 360;
    yaw.push(yaw[i - 1] + d);
  }
  const series = [
    ["roll", "#1a5276", FLIGHT.map(p => p.roll || 0)],
    ["pitch", "#922b21", FLIGHT.map(p => p.pitch || 0)],
    ["yaw", "#196f3d", yaw],
  ];
  const rowH = h / 3;
  series.forEach((s, k) => {
    const top = k * rowH;
    const vals = s[2];
    let m = 8;
    vals.forEach(v => { m = Math.max(m, Math.abs(v)); });
    g.fillStyle = "#f7f8fb";
    g.fillRect(36, top + 3, w - 40, rowH - 6);
    g.strokeStyle = "#e4e7ec";
    g.beginPath();
    g.moveTo(36, top + rowH / 2);
    g.lineTo(w - 4, top + rowH / 2);
    g.stroke();
    g.strokeStyle = s[1];
    g.lineWidth = 1.4;
    g.beginPath();
    vals.forEach((v, i) => {
      const x = 36 + (w - 40) * (i / Math.max(1, vals.length - 1));
      const y = top + rowH / 2 - (v / m) * (rowH * 0.36);
      if (i === 0) g.moveTo(x, y); else g.lineTo(x, y);
    });
    g.stroke();
    const x = 36 + (w - 40) * (selected / Math.max(1, FLIGHT.length - 1));
    g.strokeStyle = "#e67e22";
    g.lineWidth = 1;
    g.beginPath();
    g.moveTo(x, top + 4);
    g.lineTo(x, top + rowH - 4);
    g.stroke();
    const now = vals[Math.max(0, Math.min(vals.length - 1, selected))] || 0;
    g.fillStyle = "#14161c";
    g.font = "11px sans-serif";
    g.textAlign = "left";
    g.textBaseline = "middle";
    g.fillText(s[0], 1, top + rowH / 2);
    g.fillStyle = s[1];
    g.textAlign = "right";
    g.fillText((now >= 0 ? "+" : "") + now.toFixed(0) + "°", w - 6, top + 11);
  });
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
function pick(i) {
  run = i;
  FLIGHT = RUNS[i].points;
  document.querySelectorAll("button.run").forEach((b, k) => b.classList.toggle("on", k === i));
  fit();
  over = false;
  show(0);
}
function buildList() {
  const box = document.getElementById("runs");
  RUNS.forEach((r, i) => {
    const b = document.createElement("button");
    b.type = "button";
    b.className = "run" + (i === 0 ? " on" : "");
    b.innerHTML = "<span class='nm'>" + (i + 1) + ". " + r.name + "</span><span class='sub'>closest " + r.min_m.toFixed(1) + " m</span>";
    b.onclick = () => pick(i);
    box.appendChild(b);
  });
}
let dragging = false, lx = 0, ly = 0;
function aimAt(ev) {
  const r = canvas.getBoundingClientRect();
  const hit = nearest(ev.clientX - r.left, ev.clientY - r.top);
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
canvas.addEventListener("pointerleave", () => { if (!over) return; over = false; draw(); });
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
  dist = Math.max(0.45, Math.min(4.2, dist * (ev.deltaY > 0 ? 1.08 : 0.92)));
  draw();
}, {passive: false});
canvas.addEventListener("click", ev => {
  const r = canvas.getBoundingClientRect();
  const hit = nearest(ev.clientX - r.left, ev.clientY - r.top);
  if (hit.d <= 26) show(hit.i);
});
document.getElementById("prev").onclick = () => {
  let i = selected;
  while (i > 0 && FLIGHT[i].label == null) i--;
  let j = i - 1;
  while (j > 0 && FLIGHT[j].label == null) j--;
  show(j);
};
document.getElementById("next").onclick = () => {
  let i = selected + 1;
  while (i < FLIGHT.length && FLIGHT[i].label == null) i++;
  show(i < FLIGHT.length ? i : selected);
};
window.addEventListener("resize", resize);
buildList();
fit();
show(0);
resize();
</script>
</body>
</html>
"""


PASS_NOTE = ("Climb to 20 m, nose north, then the pass. The box is noisy and is "
             "kept while the enemy is in front. Desk plant, not a flight.")
STILL_NOTE = ("Climb to 20 m, nose north. Each target comes into the lens and then "
              "holds still. No box until it is really inside the frame. Desk plant, "
              "not a flight.")


def write_page(path, title, runs, note=PASS_NOTE):
    payload = [dict(name=r["name"], min_m=r["min_m"], state=r["state"], points=r["points"])
               for r in runs]
    html = (HTML.replace("__TITLE__", title).replace("__NOTE__", note)
            .replace("__DATA__", json.dumps(payload)))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as handle:
        handle.write(html)
    print(path, os.path.getsize(path))


def main():
    if len(CASES) != 20 or len(STILL) != 5:
        raise SystemExit("expected 20 passes and 5 still targets, got %d and %d"
                         % (len(CASES), len(STILL)))
    print("auto-engage on")
    engage = fly(True, CASES)
    print("auto-engage off")
    hold = fly(False, CASES)
    write_page(os.path.join(OUT, "engage.html"),
               "20 passes, auto-engage on", engage)
    write_page(os.path.join(OUT, "hold.html"),
               "20 passes, auto-engage off", hold)
    print("still targets, auto-engage on")
    still_on = fly(True, STILL)
    print("still targets, auto-engage off")
    still_off = fly(False, STILL)
    write_page(os.path.join(OUT, "still.html"),
               "5 targets enter and hold, auto-engage on", still_on, STILL_NOTE)
    write_page(os.path.join(OUT, "still-hold.html"),
               "5 targets enter and hold, auto-engage off", still_off, STILL_NOTE)


if __name__ == "__main__":
    main()
