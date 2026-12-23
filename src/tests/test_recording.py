#!/usr/bin/env python3
import contextlib, io, os, sys, tempfile, time
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import cv2
import numpy as np
with contextlib.redirect_stdout(io.StringIO()):
    import tracker

FAILED = []


def check(label, ok, detail=""):

    if not ok:
        FAILED.append(label)


d = Path(tempfile.mkdtemp())
base = d / "20260926_120000.mp4"
t = tracker.DroneTracker.__new__(tracker.DroneTracker)
t._rec_fps = 30.0
fourcc = cv2.VideoWriter_fourcc(*"mp4v")
t._rec_base, t._rec_fourcc = base, fourcc
t._rec_size = (320, 320)
t._writer = cv2.VideoWriter(str(base), fourcc, 30.0, (320, 320))
t._rec_start_thread()
for i in range(100):
    f = np.full((320, 320, 3), i % 255, np.uint8)
    cv2.putText(f, str(i), (40, 160), 0, 2, (255, 255, 255), 3)
    t._rec_submit(f)
    time.sleep(0.004)
t._rec_finish()
t._writer.release()
files = sorted(d.glob("20260926_120000*.mp4"))
names = [p.name for p in files]
c = cv2.VideoCapture(str(base))
count = int(c.get(cv2.CAP_PROP_FRAME_COUNT))
c.release()

check("one flight is one file", names == ["20260926_120000.mp4"], str(names))
check("all 100 frames are in that file", count == 100, str(count))

if FAILED:

    for f in FAILED:
        pass
    sys.exit(1)
