#!/usr/bin/env python3
"""Open-loop replay of the six Dec 14 logs through the current velocity law.

The recorded boxes and the recorded attitude are played twice: once with the
box-centre average off, once with it on. Both runs integrate the same velocity
setpoint the Jetson would send. The aircraft path is the one that was flown.
A different command would have moved the camera, so this is the command, not
a new flight.
"""
import csv
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from wifi_target import VISUAL_LOST_S, WifiTarget

ROOT = HERE.parents[1]
FLIGHTS = ROOT / "flight_reconstruction"
OUT = FLIGHTS / "flight_test" / "bbox_smooth.html"
EARTH_R = 6_378_137.0
FRAME = 640
# Tried on the six logs and not put in the flying law. 80 ms lags the box.
# A gap this long is a new box and is not blended with the one before it.
BOX_POS_TAU = 0.08
BOX_POS_GAP_S = 0.50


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


def load_rows(path):
    with open(path, newline="") as handle:
        raw = list(csv.DictReader(handle))
    rows = []
    for row in raw:
        bw = _num(row.get("bbox_w"))
        ex = _num(row.get("ex"))
        box = bw is not None and bw > 0 and ex is not None
        rows.append(dict(
            t=_num(row.get("t_s")) or 0.0,
            mode=(row.get("mode") or "").strip().upper(),
            box=box,
            ex=0.0 if ex is None else ex,
            ey=_num(row.get("ey")) or 0.0,
            bw=0.0 if bw is None else bw,
            bh=_num(row.get("bbox_h")) or 0.0,
            fw=FRAME, fh=FRAME,
            yaw=_num(row.get("meas_yaw_deg")),
            pitch=_num(row.get("meas_pitch_deg")),
            roll=_num(row.get("meas_roll_deg")),
            lat=_num(row.get("lat")),
            lon=_num(row.get("lon")),
            fix=_num(row.get("gps_fix")) or 0.0,
            climb=_num(row.get("climb_mps")),
        ))
    if rows:
        t0 = rows[0]["t"]
        for row in rows:
            row["t"] -= t0
    attach_gps_velocity(rows)
    return rows


def attach_gps_velocity(rows):
    """NED velocity from GPS, for the lock's starting speed. Glitches are dropped."""
    idx = [i for i, row in enumerate(rows)
           if row["lat"] is not None and row["lon"] is not None and row["fix"] >= 3]
    found = {}
    for k, i in enumerate(idx):
        lo = k
        while lo > 0 and rows[i]["t"] - rows[idx[lo]]["t"] < 0.25:
            lo -= 1
        hi = k
        while hi < len(idx) - 1 and rows[idx[hi]]["t"] - rows[i]["t"] < 0.25:
            hi += 1
        if hi == lo:
            continue
        a, b = rows[idx[lo]], rows[idx[hi]]
        dt = b["t"] - a["t"]
        if dt < 0.15:
            continue
        lat0 = math.radians(a["lat"])
        north = math.radians(b["lat"] - a["lat"]) * EARTH_R
        east = math.radians(b["lon"] - a["lon"]) * EARTH_R * math.cos(lat0)
        vn, ve = north / dt, east / dt
        if math.hypot(vn, ve) > 40.0:
            continue
        climb = rows[i]["climb"]
        found[i] = (vn, ve, 0.0 if climb is None else -climb)
    last = None
    last_t = None
    for i, row in enumerate(rows):
        if i in found:
            last = found[i]
            last_t = row["t"]
        if last is not None and row["t"] - last_t <= 0.5:
            row["vn"], row["ve"], row["vd"] = last
        else:
            row["vn"] = row["ve"] = row["vd"] = None


class Board:
    def __init__(self):
        self.vn = self.ve = self.vd = None
        self.yaw = self.pitch = self.roll = 0.0
        self.cmd = None
        self.params = {}

    def telemetry(self):
        tel = dict(rel_alt=40.0)
        if self.vn is not None:
            tel.update(vn=self.vn, ve=self.ve, vd=self.vd)
        return tel

    def position(self):
        return (37.9, 23.7)

    def attitude(self):
        return dict(yaw=math.radians(self.yaw),
                    pitch=math.radians(self.pitch),
                    roll=math.radians(self.roll))

    def guided_velocity(self, vn, ve, vd, yaw_deg=None):
        self.cmd = (float(vn), float(ve), float(vd))

    def set_param(self, key, value):
        self.params[key] = float(value)
        return True

    def guided_goto(self, *_args, **_kwargs):
        return None


def smooth_rows(rows, tau):
    """Average consecutive box centres. The flying law does not do this."""
    out = []
    prev = None
    prev_t = None
    for row in rows:
        copied = dict(row)
        if copied["mode"] not in ("GUIDED", ""):
            prev = None
            prev_t = None
        if tau > 0.0 and copied["box"]:
            ex, ey, t = copied["ex"], copied["ey"], copied["t"]
            fresh = (prev is None or prev_t is None or t <= prev_t
                     or t - prev_t > BOX_POS_GAP_S)
            if fresh:
                sx, sy = ex, ey
            else:
                dt = t - prev_t
                blend = dt / (tau + dt)
                sx = prev[0] + blend * (ex - prev[0])
                sy = prev[1] + blend * (ey - prev[1])
            prev, prev_t = (sx, sy), t
            copied["ex"], copied["ey"] = sx, sy
        out.append(copied)
    return out


def replay(rows):
    board = Board()
    guide = WifiTarget()
    guide.b = board
    guide.set_auto_engage("on")
    guide.set_lock_s(2.0)
    guide.set_hit_mps(35)
    guide.state = "FOLLOWING"
    seen = None
    yaw = pitch = roll = 0.0
    out = []
    for row in rows:
        guide.now = row["t"]
        if row["yaw"] is not None:
            yaw = row["yaw"]
        if row["pitch"] is not None:
            pitch = row["pitch"]
        if row["roll"] is not None:
            roll = row["roll"]
        board.yaw, board.pitch, board.roll = yaw, pitch, roll
        board.vn, board.ve, board.vd = row["vn"], row["ve"], row["vd"]
        pilot = row["mode"] not in ("GUIDED", "")
        lost = seen is None or guide.now - seen >= VISUAL_LOST_S
        if pilot or not row["box"]:
            if guide._lock_since is not None and (pilot or lost):
                guide._leave_visual()
                guide.state = "FOLLOWING"
            out.append(dict(t=row["t"], cmd=None, state=guide.state,
                            sex=None, sey=None))
            continue
        seen = guide.now
        board.cmd = None
        guide.set_sight(row["ex"], row["ey"], row["fw"], row["fh"],
                        row["bw"], row["bh"], t=guide.now)
        guide._guide_visual()
        sight = guide._sight_now()
        out.append(dict(
            t=row["t"], cmd=board.cmd, state=guide.state,
            sex=None if sight is None else sight[0],
            sey=None if sight is None else sight[1],
        ))
    return out


def pct(values, p):
    if not values:
        return None
    ordered = sorted(values)
    k = (len(ordered) - 1) * p / 100.0
    i = int(k)
    frac = k - i
    if i + 1 >= len(ordered):
        return ordered[-1]
    return ordered[i] * (1.0 - frac) + ordered[i + 1] * frac


def _ang(a, b):
    ha = math.hypot(a[0], a[1])
    hb = math.hypot(b[0], b[1])
    if ha < 3.0 or hb < 3.0:
        return None
    cos = (a[0] * b[0] + a[1] * b[1]) / (ha * hb)
    cos = max(-1.0, min(1.0, cos))
    return math.degrees(math.acos(cos))


def _rate(samples):
    """Size of the step in the velocity command, in m/s²."""
    rates = []
    prev = None
    for sample in samples:
        if sample["cmd"] is None:
            prev = None
            continue
        if prev is not None:
            dt = sample["t"] - prev["t"]
            if 0.005 <= dt <= 0.08:
                dn = (sample["cmd"][0] - prev["cmd"][0]) / dt
                de = (sample["cmd"][1] - prev["cmd"][1]) / dt
                dd = (sample["cmd"][2] - prev["cmd"][2]) / dt
                rates.append(math.sqrt(dn * dn + de * de + dd * dd))
        prev = sample
    return rates


def _first_engage(samples):
    for sample in samples:
        if sample["state"] == "ENGAGE" and sample["cmd"] is not None:
            return sample["t"]
    return None


def _fmt(value, digits=1):
    if value is None:
        return "—"
    return ("%." + str(digits) + "f") % value


def summarise(rows, off, on):
    angles, dvd, dsp = [], [], []
    both = 0
    for a, b in zip(off, on):
        if a["cmd"] is None or b["cmd"] is None:
            continue
        both += 1
        turn = _ang(a["cmd"], b["cmd"])
        if turn is not None:
            angles.append(turn)
        dvd.append(abs(a["cmd"][2] - b["cmd"][2]))
        dsp.append(abs(math.hypot(a["cmd"][0], a["cmd"][1])
                       - math.hypot(b["cmd"][0], b["cmd"][1])))
    boxes = sum(1 for row in rows if row["box"])
    moved = 0
    prev = None
    for row in rows:
        if not row["box"]:
            prev = None
            continue
        if prev is not None and math.hypot(row["ex"] - prev["ex"], row["ey"] - prev["ey"]) > 2.0:
            moved += 1
        prev = row
    return dict(
        rows=len(rows),
        boxes=boxes,
        moved=moved,
        both=both,
        engage_off=_first_engage(off),
        engage_on=_first_engage(on),
        ang_p50=pct(angles, 50),
        ang_p95=pct(angles, 95),
        ang_max=max(angles) if angles else None,
        vd_p95=pct(dvd, 95),
        sp_p95=pct(dsp, 95),
        whip_off=pct(_rate(off), 95),
        whip_on=pct(_rate(on), 95),
        whip_off_max=max(_rate(off) or [None]),
        whip_on_max=max(_rate(on) or [None]),
    )


def _unwrap(values):
    out, acc, prev = [], None, None
    for value in values:
        if value is None:
            out.append(None)
            continue
        if prev is None:
            acc = value
        else:
            acc += (value - prev + 540.0) % 360.0 - 180.0
        prev = value
        out.append(round(acc, 2))
    return out


def _heading(cmd):
    if cmd is None or math.hypot(cmd[0], cmd[1]) < 3.0:
        return None
    return math.degrees(math.atan2(cmd[1], cmd[0])) % 360.0


def series(rows, off, on):
    t, sp0, sp1, hd0, hd1, vd0, vd1, ex, ey, sx, sy = ([] for _ in range(11))
    prev_t = None
    for row, a, b in zip(rows, off, on):
        # Break the line across a dropout so a later chase does not draw across it.
        if prev_t is not None and row["t"] - prev_t > 0.25:
            for bucket in (sp0, sp1, hd0, hd1, vd0, vd1, ex, ey, sx, sy):
                bucket.append(None)
            t.append(round(row["t"], 3))
        prev_t = row["t"]
        t.append(round(row["t"], 3))

        def put(cmd, speeds, climbs):
            if cmd is None:
                speeds.append(None)
                climbs.append(None)
            else:
                speeds.append(round(math.hypot(cmd[0], cmd[1]), 2))
                climbs.append(round(cmd[2], 2))

        put(a["cmd"], sp0, vd0)
        put(b["cmd"], sp1, vd1)
        ex.append(None if not row["box"] else round(row["ex"], 1))
        ey.append(None if not row["box"] else round(row["ey"], 1))
        sx.append(None if b["sex"] is None else round(b["sex"], 1))
        sy.append(None if b["sey"] is None else round(b["sey"], 1))
        hd0.append(_heading(a["cmd"]))
        hd1.append(_heading(b["cmd"]))
    return dict(t=t, sp0=sp0, sp1=sp1, hd0=_unwrap(hd0), hd1=_unwrap(hd1),
                vd0=vd0, vd1=vd1, ex=ex, ey=ey, sx=sx, sy=sy)


def _flight_csv(number):
    folder = FLIGHTS / ("flight_%d" % number)
    found = sorted(folder.glob("control_*.csv"))
    if not found:
        raise SystemExit("no control csv in %s" % folder)
    return found[-1]


def main():
    flights = []
    print("box average %.0f ms, gap %.0f ms. Command replay, same recorded boxes."
          % (BOX_POS_TAU * 1000, 500))
    print("%-8s %6s %6s %6s %8s %8s %7s %7s %7s %7s"
          % ("flight", "rows", "boxes", "steps", "eng off", "eng on",
             "ang p50", "ang p95", "whip off", "whip on"))
    for number in range(1, 7):
        path = _flight_csv(number)
        rows = load_rows(path)
        off = replay(rows)
        on = replay(smooth_rows(rows, BOX_POS_TAU))
        stats = summarise(rows, off, on)
        stats["name"] = "flight %d" % number
        stats["file"] = path.name
        stats["series"] = series(rows, off, on)
        if number == 5:
            page = FLIGHTS / "flight_5" / "trajectory_smooth.html"
            page.write_text(render_flight5(rows, off, on))
            print("wrote %s" % page)
        flights.append(stats)
        print("%-8s %6d %6d %6d %8s %8s %7s %7s %7s %7s"
              % (stats["name"], stats["rows"], stats["boxes"], stats["moved"],
                 _fmt(stats["engage_off"], 2), _fmt(stats["engage_on"], 2),
                 _fmt(stats["ang_p50"], 2), _fmt(stats["ang_p95"], 2),
                 _fmt(stats["whip_off"], 2), _fmt(stats["whip_on"], 2)))
        print("         vd p95 %s m/s   speed p95 %s m/s   max turn %s deg   max whip %s -> %s"
              % (_fmt(stats["vd_p95"], 2), _fmt(stats["sp_p95"], 2),
                 _fmt(stats["ang_max"], 1),
                 _fmt(stats["whip_off_max"], 1), _fmt(stats["whip_on_max"], 1)))
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(render(flights))
    print("wrote %s" % OUT)


def _pack_cmd(cmd, north, east, down):
    if cmd is None:
        north.append(None)
        east.append(None)
        down.append(None)
        return
    north.append(round(cmd[0], 2))
    east.append(round(cmd[1], 2))
    down.append(round(cmd[2], 2))


def render_flight5(rows, off, on):
    """Camera trails of the measured box and the 80 ms average, flight 5."""
    smoothed = smooth_rows(rows, BOX_POS_TAU)
    payload = {key: [] for key in (
        "t", "box", "mode", "ex", "ey", "sx", "sy", "bw", "bh",
        "vn0", "ve0", "vd0", "vn1", "ve1", "vd1")}
    jump, best, prev = 0, -1.0, None
    for i, row in enumerate(rows):
        payload["t"].append(round(row["t"], 3))
        payload["box"].append(1 if row["box"] else 0)
        payload["mode"].append(
            0 if row["mode"] == "GUIDED" else (1 if row["mode"] == "ACRO" else 2))
        if row["box"]:
            payload["ex"].append(round(row["ex"], 1))
            payload["ey"].append(round(row["ey"], 1))
            payload["sx"].append(round(smoothed[i]["ex"], 1))
            payload["sy"].append(round(smoothed[i]["ey"], 1))
            payload["bw"].append(round(row["bw"], 1))
            payload["bh"].append(round(row["bh"], 1))
            if prev is not None:
                dt = row["t"] - prev[0]
                step = math.hypot(row["ex"] - prev[1], row["ey"] - prev[2])
                if 0.0 < dt < 0.2 and step > best:
                    best, jump = step, i
            prev = (row["t"], row["ex"], row["ey"])
        else:
            for key in ("ex", "ey", "sx", "sy", "bw", "bh"):
                payload[key].append(None)
            prev = None
        _pack_cmd(off[i]["cmd"], payload["vn0"], payload["ve0"], payload["vd0"])
        _pack_cmd(on[i]["cmd"], payload["vn1"], payload["ve1"], payload["vd1"])
    payload["jump"] = jump
    payload["step"] = round(best, 1) if best >= 0 else None
    if rows[jump]["box"]:
        lag = math.hypot(smoothed[jump]["ex"] - rows[jump]["ex"],
                         smoothed[jump]["ey"] - rows[jump]["ey"])
        print("flight 5 jump t=%.2f s  step=%.0f px  lag=%.0f px"
              % (rows[jump]["t"], best, lag))
    data = json.dumps(payload, separators=(",", ":"))
    return FLIGHT5.replace("/*F5*/", data)


def render(flights):
    payload = []
    for flight in flights:
        item = {key: flight[key] for key in (
            "name", "file", "rows", "boxes", "moved", "both",
            "engage_off", "engage_on", "ang_p50", "ang_p95", "ang_max",
            "vd_p95", "sp_p95", "whip_off", "whip_on",
            "whip_off_max", "whip_on_max")}
        item.update(flight["series"])
        payload.append(item)
    data = json.dumps(payload, separators=(",", ":"))
    return HTML.replace("/*DATA*/", data)


HTML = r"""<!DOCTYPE html>
<html lang="el">
<head>
<meta charset="utf-8">
<title>Φίλτρο κουτιού — 6 πτήσεις 14 Δεκ</title>
<style>
  body { margin: 0; background: #f4f5f7; color: #1c1e24;
         font: 15px/1.45 "Segoe UI", sans-serif; }
  header, main { max-width: 1100px; margin: 0 auto; padding: 20px 24px; }
  h1 { font-size: 22px; margin: 0 0 8px; }
  h2 { font-size: 18px; margin: 28px 0 8px; }
  p { margin: 8px 0; }
  table { border-collapse: collapse; width: 100%; background: white; }
  th, td { border-bottom: 1px solid #e2e4e8; padding: 6px 8px; text-align: right; }
  th:first-child, td:first-child { text-align: left; }
  .card { background: white; border-radius: 8px; padding: 12px 14px; margin: 12px 0; }
  canvas { width: 100%; height: 220px; display: block; }
  .legend { font-size: 13px; color: #444; }
  .off { color: #8b909a; } .on { color: #1a56db; } .raw { color: #c47b2b; }
</style>
</head>
<body>
<header>
  <h1>Φίλτρο κέντρου κουτιού στις 6 πτήσεις της 14ης Δεκεμβρίου</h1>
  <p>Η κάμερα είναι Sony IMX219, 1280×960 στα 30 καρέ. Το αρχείο γράφει το κουτί σε 640×640.</p>
  <p>Γκρι είναι η εντολή ταχύτητας όπως είναι ο νόμος σήμερα. Μπλε είναι η ίδια εντολή αν τα διαδοχικά κέντρα περνούσαν από μέσο όρο 0,08 s. Αυτός ο μέσος όρος δεν μπήκε στον κώδικα που πετάει: στις πτήσεις αυτές δεν ηρεμεί την εντολή και αργεί το κουτί. Και οι δύο περνάνε από τον σημερινό νόμο, πάνω στα κουτιά και στη στάση που γράφτηκαν. Η γραμμή του αεροσκάφους δεν ξαναπετάχτηκε: άλλη εντολή θα κουνούσε την κάμερα και θα άλλαζε τα κουτιά.</p>
  <p class="legend"><span class="off">■ χωρίς φίλτρο</span> &nbsp; <span class="on">■ με φίλτρο 0,08 s</span> &nbsp; <span class="raw">■ μετρούμενο κέντρο</span></p>
</header>
<main id="page"></main>
<script>
const flights = /*DATA*/;
const page = document.getElementById("page");

function n(v, d) {
  if (v === null || v === undefined || Number.isNaN(v)) return "—";
  return Number(v).toFixed(d);
}

const table = document.createElement("table");
table.innerHTML = "<tr><th>Πτήση</th><th>Κουτιά</th><th>Βήματα &gt;2 px</th><th>Στροφή p50</th><th>Στροφή p95</th><th>Τράνταγμα p95 χωρίς</th><th>Τράνταγμα p95 με</th><th>Engage χωρίς</th><th>Engage με</th></tr>";
flights.forEach(f => {
  const tr = document.createElement("tr");
  tr.innerHTML = "<td>" + f.name + "</td><td>" + f.boxes + "</td><td>" + f.moved
    + "</td><td>" + n(f.ang_p50, 2) + "°</td><td>" + n(f.ang_p95, 2) + "°</td><td>"
    + n(f.whip_off, 1) + "</td><td>" + n(f.whip_on, 1) + " m/s²</td><td>"
    + n(f.engage_off, 2) + " s</td><td>" + n(f.engage_on, 2) + " s</td>";
  table.appendChild(tr);
});
page.appendChild(table);

function chart(title, xs, series) {
  const card = document.createElement("div");
  card.className = "card";
  const h = document.createElement("div");
  h.textContent = title;
  card.appendChild(h);
  const canvas = document.createElement("canvas");
  canvas.width = 1040;
  canvas.height = 220;
  card.appendChild(canvas);
  draw(canvas, xs, series);
  return card;
}

function draw(canvas, xs, series) {
  const ctx = canvas.getContext("2d");
  const w = canvas.width, h = canvas.height;
  const pad = {l: 48, r: 12, t: 10, b: 26};
  ctx.clearRect(0, 0, w, h);
  let xmin = Infinity, xmax = -Infinity, ymin = Infinity, ymax = -Infinity;
  xs.forEach((x, i) => {
    if (x === null) return;
    series.forEach(s => {
      const y = s.values[i];
      if (y === null || y === undefined) return;
      xmin = Math.min(xmin, x); xmax = Math.max(xmax, x);
      ymin = Math.min(ymin, y); ymax = Math.max(ymax, y);
    });
  });
  if (!isFinite(xmin)) return;
  if (ymax - ymin < 1e-6) { ymin -= 1; ymax += 1; }
  const span = ymax - ymin;
  ymin -= span * 0.08; ymax += span * 0.08;
  const X = x => pad.l + (x - xmin) / Math.max(1e-6, xmax - xmin) * (w - pad.l - pad.r);
  const Y = y => pad.t + (ymax - y) / (ymax - ymin) * (h - pad.t - pad.b);
  ctx.strokeStyle = "#e2e4e8"; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(pad.l, pad.t); ctx.lineTo(pad.l, h - pad.b); ctx.lineTo(w - pad.r, h - pad.b); ctx.stroke();
  ctx.fillStyle = "#667"; ctx.font = "12px sans-serif";
  ctx.fillText(ymax.toFixed(0), 4, pad.t + 10);
  ctx.fillText(ymin.toFixed(0), 4, h - pad.b);
  ctx.fillText(xmin.toFixed(0) + "s", pad.l, h - 6);
  ctx.fillText(xmax.toFixed(0) + "s", w - 48, h - 6);
  series.forEach(s => {
    ctx.strokeStyle = s.color; ctx.lineWidth = s.width || 1.5;
    ctx.beginPath();
    let pen = false;
    s.values.forEach((y, i) => {
      const x = xs[i];
      if (x === null || y === null || y === undefined) { pen = false; return; }
      const px = X(x), py = Y(y);
      if (!pen) { ctx.moveTo(px, py); pen = true; } else ctx.lineTo(px, py);
    });
    ctx.stroke();
  });
}

flights.forEach(f => {
  const block = document.createElement("section");
  const h = document.createElement("h2");
  h.textContent = f.name + "  ·  " + f.file;
  block.appendChild(h);
  const note = document.createElement("p");
  note.textContent = "Κουτιά " + f.boxes + " από " + f.rows
    + " γραμμές. Βήματα θέσης πάνω από 2 px: " + f.moved
    + ". Η διαφορά κατεύθυνσης της εντολής είναι p50 " + n(f.ang_p50, 2)
    + "° και p95 " + n(f.ang_p95, 2) + "°. Το τράνταγμα της εντολής (p95) πάει από "
    + n(f.whip_off, 1) + " σε " + n(f.whip_on, 1) + " m/s².";
  block.appendChild(note);
  block.appendChild(chart("Οριζόντια ταχύτητα εντολής (m/s)", f.t, [
    {values: f.sp0, color: "#8b909a"}, {values: f.sp1, color: "#1a56db"}]));
  block.appendChild(chart("Κατεύθυνση εντολής (μοίρες, ξετυλιγμένη)", f.t, [
    {values: f.hd0, color: "#8b909a"}, {values: f.hd1, color: "#1a56db"}]));
  block.appendChild(chart("Κατακόρυφη ταχύτητα εντολής vd (m/s, κάτω θετικό)", f.t, [
    {values: f.vd0, color: "#8b909a"}, {values: f.vd1, color: "#1a56db"}]));
  block.appendChild(chart("Κέντρο κουτιού, δεξιά θετικό (px)", f.t, [
    {values: f.ex, color: "#c47b2b", width: 1}, {values: f.sx, color: "#1a56db"}]));
  page.appendChild(block);
});
</script>
</body>
</html>
"""


FLIGHT5 = r"""<!DOCTYPE html>
<html lang="el">
<head>
<meta charset="utf-8">
<title>Πτήση 5 — τροχιά ανίχνευσης</title>
<style>
  body { margin: 0; background: #f3f4f6; color: #1c1e24;
         font: 15px/1.45 "Segoe UI", sans-serif; }
  header, main { max-width: 1180px; margin: 0 auto; padding: 18px 22px; }
  h1 { font-size: 22px; margin: 0 0 6px; }
  p { margin: 6px 0; }
  .legend { font-size: 13px; }
  .raw { color: #c47b2b; } .sm { color: #1a56db; }
  .stage { display: grid; grid-template-columns: minmax(0, 1.35fr) minmax(280px, 0.85fr);
           gap: 16px; align-items: start; }
  .card { background: white; border-radius: 8px; padding: 12px; min-width: 0; }
  canvas { display: block; width: 100%; height: auto; background: white; }
  @media (max-width: 860px) { .stage { grid-template-columns: 1fr; } }
  .tools { display: flex; gap: 10px; align-items: center; flex-wrap: wrap; margin: 12px 0; }
  button, label.btn { background: #1c1e24; color: white; border: 0; border-radius: 6px;
                      padding: 7px 12px; cursor: pointer; font: inherit; }
  button.ghost { background: white; color: #1c1e24; border: 1px solid #cfd3da; }
  input[type="range"] { flex: 1; min-width: 180px; }
  #read { font-variant-numeric: tabular-nums; white-space: pre-line; }
  .big { font-size: 22px; font-weight: 650; margin: 8px 0 6px; white-space: pre-line; }
  #rose { background: #fafbfc; }
</style>
</head>
<body>
<header>
  <h1>Πτήση 5 — τροχιά του κουτιού</h1>
  <p>Πορτοκαλί είναι το κέντρο όπως το έγραψε η κάμερα. Μπλε είναι το ίδιο κέντρο με μέσο όρο 0,08 s. Η σελίδα ανοίγει στο μεγαλύτερο άλμα της πτήσης.</p>
  <p class="legend"><span class="raw">■ κανονική ανίχνευση</span> &nbsp; <span class="sm">■ φιλτραρισμένη</span> &nbsp; Η γραμμή ανάμεσά τους είναι πόσο πίσω μένει το φίλτρο.</p>
</header>
<main>
  <div class="stage">
    <div class="card">
      <div>Όλο το κάδρο, 640×640</div>
      <canvas id="full" width="640" height="640"></canvas>
    </div>
    <div class="card">
      <div>Μεγέθυνση στο τρέχον κουτί</div>
      <canvas id="zoom" width="420" height="420"></canvas>
      <p id="lag" class="big"></p>
      <canvas id="rose" width="420" height="210"></canvas>
      <p id="read"></p>
    </div>
  </div>
  <div class="tools">
    <button id="play" type="button">Αναπαραγωγή</button>
    <button id="jump" class="ghost" type="button">Στο άλμα</button>
    <label class="btn"><input id="fast" type="checkbox"> γρήγορα</label>
    <input id="slider" type="range" min="0" max="0" value="0">
    <span id="clock"></span>
  </div>
</main>
<script>
const data = /*F5*/;
const full = document.getElementById("full");
const zoom = document.getElementById("zoom");
const rose = document.getElementById("rose");
const fctx = full.getContext("2d");
const zctx = zoom.getContext("2d");
const rctx = rose.getContext("2d");
const slider = document.getElementById("slider");
const playBtn = document.getElementById("play");
slider.max = String(data.t.length - 1);
let index = data.jump || 0;
let playing = false;
let last = 0;
slider.value = String(index);

function n(v, d) {
  if (v === null || v === undefined || Number.isNaN(v)) return "—";
  return Number(v).toFixed(d);
}
function hypot(x, y) { return Math.hypot(x, y); }
function heading(vn, ve) {
  if (vn === null || ve === null) return null;
  if (Math.hypot(vn, ve) < 3) return null;
  let deg = Math.atan2(ve, vn) * 180 / Math.PI;
  if (deg < 0) deg += 360;
  return deg;
}
function wrap(d) { return (d + 540) % 360 - 180; }

function trails(until) {
  const pastR = [], futR = [], pastS = [], futS = [];
  let pr = null, ps = null, fr = null, fs = null, prevT = null, prevPast = null;
  function add(bucket, hold, pt) {
    if (hold.line === null) {
      hold.line = [pt];
      bucket.push(hold.line);
    } else hold.line.push(pt);
  }
  for (let k = 0; k < data.t.length; k++) {
    if (!data.box[k] || data.ex[k] === null) {
      pr = ps = fr = fs = null;
      prevT = null;
      continue;
    }
    const dt = prevT === null ? 0 : data.t[k] - prevT;
    if (prevT !== null && dt > 0.3) pr = ps = fr = fs = null;
    prevT = data.t[k];
    const raw = [data.ex[k], data.ey[k]];
    const sm = [data.sx[k], data.sy[k]];
    const past = data.t[k] <= until;
    if (past) {
      if (pr === null) { pr = {line: null}; add(pastR, pr, raw); }
      else pr.line.push(raw);
      if (ps === null) { ps = {line: null}; add(pastS, ps, sm); }
      else ps.line.push(sm);
      prevPast = {raw, sm};
      fr = fs = null;
    } else {
      if (fr === null) {
        fr = {line: null};
        if (prevPast) add(futR, fr, prevPast.raw);
        add(futR, fr, raw);
      } else fr.line.push(raw);
      if (fs === null) {
        fs = {line: null};
        if (prevPast) add(futS, fs, prevPast.sm);
        add(futS, fs, sm);
      } else fs.line.push(sm);
    }
  }
  return {pastR, futR, pastS, futS};
}

function stroke(ctx, lines, map, color, width) {
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.lineJoin = "round";
  ctx.lineCap = "round";
  lines.forEach(entry => {
    const line = entry.line || entry;
    if (!line || line.length < 2) return;
    ctx.beginPath();
    line.forEach((p, n) => {
      const xy = map(p[0], p[1]);
      if (n === 0) ctx.moveTo(xy[0], xy[1]);
      else ctx.lineTo(xy[0], xy[1]);
    });
    ctx.stroke();
  });
  ctx.restore();
}

function cross(ctx, map, arm) {
  const c = map(0, 0);
  ctx.save();
  ctx.strokeStyle = "#c5cad3";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(c[0] - arm, c[1]); ctx.lineTo(c[0] + arm, c[1]);
  ctx.moveTo(c[0], c[1] - arm); ctx.lineTo(c[0], c[1] + arm);
  ctx.stroke();
  ctx.restore();
}

function frameOf(map, px) {
  const a = map(-320, -320), b = map(320, 320);
  ctxBox(fctx, a, b);
  function ctxBox(ctx, p, q) {
    ctx.save();
    ctx.strokeStyle = "#e6e8ee";
    ctx.strokeRect(Math.min(p[0], q[0]), Math.min(p[1], q[1]),
                   Math.abs(q[0] - p[0]), Math.abs(q[1] - p[1]));
    ctx.restore();
  }
}

function boxRect(ctx, ex, ey, bw, bh, map, scale, color, dash) {
  const c = map(ex, ey);
  const w = bw * scale, h = bh * scale;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  if (dash) ctx.setLineDash([5, 4]);
  ctx.strokeRect(c[0] - w / 2, c[1] - h / 2, w, h);
  ctx.restore();
}

function dot(ctx, ex, ey, map, color) {
  const c = map(ex, ey);
  ctx.save();
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.arc(c[0], c[1], 4, 0, Math.PI * 2);
  ctx.fill();
  ctx.restore();
}

function link(ctx, ex, ey, sx, sy, map) {
  const a = map(ex, ey), b = map(sx, sy);
  ctx.save();
  ctx.strokeStyle = "#111";
  ctx.lineWidth = 1.5;
  ctx.setLineDash([3, 3]);
  ctx.beginPath();
  ctx.moveTo(a[0], a[1]);
  ctx.lineTo(b[0], b[1]);
  ctx.stroke();
  ctx.restore();
}

function currentBox() {
  for (let k = index; k >= 0; k--) if (data.box[k]) return k;
  for (let k = index; k < data.t.length; k++) if (data.box[k]) return k;
  return -1;
}

function drawFull(tr, k) {
  const S = full.width / 640;
  const map = (ex, ey) => [(320 + ex) * S, (320 + ey) * S];
  fctx.clearRect(0, 0, full.width, full.height);
  cross(fctx, map, 14);
  frameOf(map);
  stroke(fctx, tr.futR, map, "rgba(196,123,43,0.28)", 1.5);
  stroke(fctx, tr.futS, map, "rgba(26,86,219,0.28)", 1.5);
  stroke(fctx, tr.pastR, map, "#c47b2b", 2);
  stroke(fctx, tr.pastS, map, "#1a56db", 2);
  if (k < 0) return;
  link(fctx, data.ex[k], data.ey[k], data.sx[k], data.sy[k], map);
  boxRect(fctx, data.ex[k], data.ey[k], data.bw[k], data.bh[k], map, S, "#c47b2b", false);
  boxRect(fctx, data.sx[k], data.sy[k], data.bw[k], data.bh[k], map, S, "#1a56db", true);
  dot(fctx, data.ex[k], data.ey[k], map, "#c47b2b");
  dot(fctx, data.sx[k], data.sy[k], map, "#1a56db");
}

function drawZoom(k) {
  zctx.clearRect(0, 0, zoom.width, zoom.height);
  if (k < 0) return;
  const lag = hypot(data.sx[k] - data.ex[k], data.sy[k] - data.ey[k]);
  const half = Math.max(150, lag + Math.max(data.bw[k], data.bh[k]) * 0.7);
  const scale = zoom.width / (2 * half);
  const cx = data.ex[k], cy = data.ey[k];
  const map = (ex, ey) => [(ex - cx + half) * scale, (ey - cy + half) * scale];
  zctx.save();
  zctx.strokeStyle = "#eef0f4";
  for (let g = -320; g <= 320; g += 40) {
    const v = map(g, 0), h = map(0, g);
    zctx.beginPath(); zctx.moveTo(v[0], 0); zctx.lineTo(v[0], zoom.height); zctx.stroke();
    zctx.beginPath(); zctx.moveTo(0, h[1]); zctx.lineTo(zoom.width, h[1]); zctx.stroke();
  }
  zctx.restore();
  cross(zctx, map, 10);
  const until = data.t[index];
  const tr = trails(until);
  stroke(zctx, tr.pastR, map, "#c47b2b", 2);
  stroke(zctx, tr.pastS, map, "#1a56db", 2);
  link(zctx, data.ex[k], data.ey[k], data.sx[k], data.sy[k], map);
  boxRect(zctx, data.ex[k], data.ey[k], data.bw[k], data.bh[k], map, scale, "#c47b2b", false);
  boxRect(zctx, data.sx[k], data.sy[k], data.bw[k], data.bh[k], map, scale, "#1a56db", true);
  dot(zctx, data.ex[k], data.ey[k], map, "#c47b2b");
  dot(zctx, data.sx[k], data.sy[k], map, "#1a56db");
  return lag;
}

function drawRose() {
  const w = rose.width, h = rose.height;
  rctx.clearRect(0, 0, w, h);
  const cx = 118, cy = h / 2, R = 78;
  rctx.save();
  rctx.strokeStyle = "#e2e4e8";
  rctx.beginPath(); rctx.arc(cx, cy, R, 0, Math.PI * 2); rctx.stroke();
  rctx.fillStyle = "#98a"; rctx.font = "12px sans-serif";
  rctx.fillText("Β", cx - 4, cy - R - 4);
  rctx.fillText("Α", cx + R + 6, cy + 4);
  function arrow(vn, ve, color) {
    if (vn === null || ve === null) return;
    const sp = Math.hypot(vn, ve);
    const L = Math.max(8, Math.min(R, sp / 35 * R));
    const ang = Math.atan2(ve, vn);
    const x = cx + Math.sin(ang) * L;
    const y = cy - Math.cos(ang) * L;
    rctx.strokeStyle = color;
    rctx.fillStyle = color;
    rctx.lineWidth = 2.5;
    rctx.beginPath(); rctx.moveTo(cx, cy); rctx.lineTo(x, y); rctx.stroke();
    const back = ang + Math.PI;
    const a1 = back + 0.4, a2 = back - 0.4;
    rctx.beginPath();
    rctx.moveTo(x, y);
    rctx.lineTo(x + Math.sin(a1) * 10, y - Math.cos(a1) * 10);
    rctx.lineTo(x + Math.sin(a2) * 10, y - Math.cos(a2) * 10);
    rctx.closePath();
    rctx.fill();
  }
  arrow(data.vn0[index], data.ve0[index], "#8b909a");
  arrow(data.vn1[index], data.ve1[index], "#1a56db");
  rctx.restore();
  const h0 = heading(data.vn0[index], data.ve0[index]);
  const h1 = heading(data.vn1[index], data.ve1[index]);
  const mode = data.mode[index] === 1 ? "ACRO" : (data.mode[index] === 0 ? "GUIDED" : data.mode[index]);
  let text = mode + "  ·  t = " + n(data.t[index], 2) + " s";
  if (!data.box[index]) text += "\nΧωρίς κουτί σε αυτή τη γραμμή.";
  else text += "\nΚουτί " + n(data.bw[index], 0) + "×" + n(data.bh[index], 0)
    + " px   κέντρο " + n(data.ex[index], 0) + ", " + n(data.ey[index], 0)
    + "   φίλτρο " + n(data.sx[index], 0) + ", " + n(data.sy[index], 0);
  let turn = null;
  if (h0 === null && h1 === null) {
    text += "\nΚαμία εντολή ταχύτητας σε αυτή τη στιγμή.";
  } else {
    turn = (h0 !== null && h1 !== null) ? Math.abs(wrap(h1 - h0)) : null;
    const s0 = (data.vn0[index] === null) ? null : hypot(data.vn0[index], data.ve0[index]);
    const s1 = (data.vn1[index] === null) ? null : hypot(data.vn1[index], data.ve1[index]);
    text += "\nΕντολή χωρίς φίλτρο: " + n(s0, 1) + " m/s προς " + n(h0, 1) + "°";
    text += "\nΕντολή με φίλτρο: " + n(s1, 1) + " m/s προς " + n(h1, 1) + "°";
    text += "\nΔιαφορά κατεύθυνσης: " + n(turn, 1) + "°";
    text += "\nΚατακόρυφα: " + n(data.vd0[index], 2) + " έναντι " + n(data.vd1[index], 2) + " m/s";
  }
  document.getElementById("read").textContent = text;
  document.getElementById("clock").textContent = n(data.t[index], 2) + " s";
  return turn;
}

function draw() {
  slider.value = String(index);
  const k = currentBox();
  const tr = trails(data.t[index]);
  drawFull(tr, k);
  const lag = drawZoom(k);
  const turn = drawRose();
  const lagEl = document.getElementById("lag");
  if (lag === undefined) lagEl.textContent = "";
  else {
    let line = "Το μπλε κέντρο είναι " + lag.toFixed(0) + " px πίσω από το πορτοκαλί";
    if (turn !== null && turn !== undefined) {
      line += "\nΗ εντολή άλλαξε κατεύθυνση κατά " + turn.toFixed(1) + "°";
    }
    lagEl.textContent = line;
  }
}

playBtn.addEventListener("click", () => {
  playing = !playing;
  playBtn.textContent = playing ? "Παύση" : "Αναπαραγωγή";
  last = performance.now();
});
document.getElementById("jump").addEventListener("click", () => {
  index = data.jump || 0;
  draw();
});
slider.addEventListener("input", () => {
  index = Number(slider.value);
  draw();
});
document.addEventListener("keydown", ev => {
  if (ev.key !== "ArrowRight" && ev.key !== "ArrowLeft") return;
  const step = ev.shiftKey ? 10 : 1;
  index += ev.key === "ArrowRight" ? step : -step;
  if (index < 0) index = 0;
  if (index >= data.t.length) index = data.t.length - 1;
  draw();
});

function tick(now) {
  if (playing) {
    const rate = document.getElementById("fast").checked ? 4 : 1;
    let t = data.t[index] + (now - last) / 1000 * rate;
    last = now;
    while (index < data.t.length - 1 && data.t[index + 1] <= t) index++;
    if (index >= data.t.length - 1) {
      playing = false;
      playBtn.textContent = "Αναπαραγωγή";
    }
    draw();
  }
  requestAnimationFrame(tick);
}
draw();
requestAnimationFrame(tick);
</script>
</body>
</html>
"""


if __name__ == "__main__":
    main()
