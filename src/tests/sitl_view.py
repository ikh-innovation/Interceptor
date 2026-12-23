#!/usr/bin/env python3
"""3D pages for one Lucid simulation run.

The pages replay intercept.jsonl. They do not fly again, and they do not
start Gazebo. A run of sitl_intercept.py writes them into its own folder.
To rebuild them:

    python3 src/tests/sitl_view.py /tmp/interceptor-intercept/run-...
"""

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import flight_reconstruction as fr  # noqa: E402

SHELL = Path(__file__).resolve().parent / "view_shell.html"


def _shell():
    text = SHELL.read_text()
    if "__DATA__" not in text or "__TITLE__" not in text:
        raise RuntimeError(f"{SHELL} is missing the page markers")
    return text


def _points(rows):
    ranged = [i for i, row in enumerate(rows) if row.get("range_m") is not None]
    closest_i = min(ranged, key=lambda i: rows[i]["range_m"]) if ranged else 0
    kept = []
    last_t = -1.0
    for i, row in enumerate(rows):
        t = float(row.get("t") or 0.0)
        if i in (0, len(rows) - 1, closest_i) or t - last_t >= 0.1:
            kept.append(row)
            last_t = t
    points = []
    for row in kept:
        own = row.get("own") or [0.0, 0.0, 0.0]
        att = row.get("att_deg") or [0.0, 0.0, 0.0]
        box = row.get("box")
        tgt = row.get("tgt")
        sent = row.get("sent")
        flown = row.get("flown")
        points.append(dict(
            t=float(row.get("t") or 0.0),
            n=float(own[0]), e=float(own[1]), alt=float(own[2]),
            roll=float(att[0]), pitch=float(att[1]), yaw=float(att[2]),
            throttle=None,
            box=box is not None,
            ex=0.0 if not box else float(box[0]),
            ey=0.0 if not box else float(box[1]),
            bw=0.0 if not box else float(box[2]),
            bh=0.0 if not box else float(box[2]),
            fw=640, fh=480,
            phase=row.get("state") or "",
            mode=(row.get("mode") or "").upper(),
            tgt=None if not tgt else {
                "n": float(tgt[0]), "e": float(tgt[1]), "alt": float(tgt[2]),
            },
            rng=row.get("range_m"),
            cmd_vn=None if not sent else float(sent[0]),
            cmd_ve=None if not sent else float(sent[1]),
            cmd_vd=None if not sent else float(sent[2]),
            psc_vn=None if not flown else float(flown[0]),
            psc_ve=None if not flown else float(flown[1]),
            psc_vd=None if not flown else float(flown[2]),
        ))
    fr._fill_motion(points)
    fr._velocity_paths(points)
    for point, label in zip(points, fr.assign_labels(points)):
        point["label"] = label
    return points


def _closest(rows):
    ranged = [row for row in rows if row.get("range_m") is not None]
    if not ranged:
        return None
    return min(ranged, key=lambda row: row["range_m"])


def _slug(name):
    keep = [ch if ch.isalnum() else "-" for ch in name.lower()]
    slug = "".join(keep)
    while "--" in slug:
        slug = slug.replace("--", "-")
    return slug.strip("-") or "case"


def _payload(points):
    payload = []
    for point in points:
        payload.append(dict(
            t=round(point["t"], 3), e=round(point["e"], 2), n=round(point["n"], 2),
            alt=round(point["alt"], 2), roll=round(point["roll"], 1),
            pitch=round(point["pitch"], 1), yaw=round(point["yaw"], 1),
            throttle=None,
            box=bool(point["box"]),
            ex=round(point["ex"], 1), ey=round(point["ey"], 1),
            bw=round(point["bw"], 1), bh=round(point["bh"], 1),
            fw=int(point["fw"]), fh=int(point["fh"]),
            label=point.get("label"),
            phase=point.get("phase") or "",
            mode=point.get("mode") or "",
            lat=None, lon=None,
            speed=None if point.get("speed") is None else round(point["speed"], 2),
            climb=None if point.get("climb") is None else round(point["climb"], 2),
            vn=None if point.get("vn") is None else round(point["vn"], 2),
            ve=None if point.get("ve") is None else round(point["ve"], 2),
            aim_n=None, aim_e=None, aim_u=None, cmd=None, fix=None, sats=None,
            battery_v=None, battery_pct=None,
            range=None if point.get("rng") is None else round(point["rng"], 1),
            cn=None if point.get("cn") is None else round(point["cn"], 2),
            ce=None if point.get("ce") is None else round(point["ce"], 2),
            ca=None if point.get("ca") is None else round(point["ca"], 2),
            fn=None if point.get("fn") is None else round(point["fn"], 2),
            fe=None if point.get("fe") is None else round(point["fe"], 2),
            fa=None if point.get("fa") is None else round(point["fa"], 2),
            tgt=None if not point.get("tgt") else dict(
                e=round(point["tgt"]["e"], 2), n=round(point["tgt"]["n"], 2),
                alt=round(point["tgt"]["alt"], 2), lat=None, lon=None),
        ))
    return payload


def _write_page(shell, points, title, path):
    info = fr._summary(points)
    page = (shell.replace("__TITLE__", title)
            .replace("__DATA__", json.dumps(_payload(points)))
            .replace("__ROLL__", "%.0f" % info["roll"])
            .replace("__PITCH__", "%.0f" % info["pitch"])
            .replace("__YAW__", "%.0f" % info["yaw"])
            .replace("__BOXES__", str(info["boxes"])))
    path.write_text(page)


def _groups(jsonl):
    groups = {}
    order = []
    with Path(jsonl).open() as handle:
        for line in handle:
            if not line.strip():
                continue
            row = json.loads(line)
            name = row.get("case")
            if not name:
                continue
            if name not in groups:
                groups[name] = []
                order.append(name)
            groups[name].append(row)
    return order, groups


def write_run(run_dir):
    """Write index.html and one page per case. Returns the index path."""
    run_dir = Path(run_dir)
    jsonl = run_dir / "intercept.jsonl" if run_dir.is_dir() else run_dir
    if run_dir.is_file():
        run_dir = run_dir.parent
    if not jsonl.is_file():
        raise RuntimeError(f"no intercept.jsonl in {run_dir}")
    order, groups = _groups(jsonl)
    shell = _shell()
    cards = []
    for name in order:
        rows = groups[name]
        points = _points(rows)
        if len(points) < 2:
            continue
        near = _closest(rows)
        closest = None if near is None else near["range_m"]
        hit = closest is not None and closest <= 0.5
        slug = _slug(name)
        title = "%s — closest %s" % (
            name, "--" if closest is None else "%.2f m" % closest)
        _write_page(shell, points, title, run_dir / ("%s.html" % slug))
        own = (near or {}).get("own") or [None, None, None]
        cards.append(dict(name=name, slug=slug, closest=closest, hit=hit,
                          n=own[0], e=own[1], alt=own[2]))
    hits = sum(1 for card in cards if card["hit"])
    parts = [
        "<!DOCTYPE html>",
        "<html lang=\"en\"><head><meta charset=\"utf-8\">",
        "<title>Intercept simulation</title>",
        "<style>",
        "body { margin: 0; background: #f3f4f6; color: #14161c;",
        "  font: 15px/1.45 ui-sans-serif, system-ui, sans-serif; }",
        "main { max-width: 760px; margin: 0 auto; padding: 28px 20px 48px; }",
        "h1 { font-size: 22px; margin: 0 0 8px; }",
        "p { margin: 0 0 14px; color: #3c4450; }",
        "a { color: #1a5276; font-weight: 650; }",
        "li { margin: 0 0 10px; }",
        ".meta { color: #5e6872; font-size: 13px; }",
        "</style></head><body><main>",
        "<h1>Intercept simulation</h1>",
        "<p>%d flights. %d hits, %d misses. A hit is 0.5 m. "
        "Open a flight to orbit the path. Green is the start, on the ground. "
        "Red means the camera had a box. Blue is airborne with no box. "
        "Orange is the target. The dashed stub is the closest pass.</p>"
        % (len(cards), hits, len(cards) - hits),
        "<p class=\"meta\">Drag to orbit. Scroll to zoom.</p>",
        "<ul>",
    ]
    for card in cards:
        mark = "HIT" if card["hit"] else "MISS"
        dist = "--" if card["closest"] is None else "%.2f m" % card["closest"]
        parts.append(
            '<li><a href="%s.html">%s</a> — %s %s</li>'
            % (card["slug"], card["name"], dist, mark))
    parts.append("</ul></main></body></html>\n")
    index = run_dir / "index.html"
    index.write_text("\n".join(parts))
    return index


def main(argv):
    if len(argv) != 2:
        raise SystemExit("usage: python3 src/tests/sitl_view.py <run-folder>")
    index = write_run(argv[1])
    print(index)


if __name__ == "__main__":
    main(sys.argv)
