# Seeker simulation

This branch is today's `seeker` plus the Lucid simulation and the `nav_2` law.
Checking it out does not switch the Jetson. The app still imports `WifiTarget`.
Only the simulator chooses the law.

The full page, with the scores and what `nav_2` changes, is [readme/nav_2.md](readme/nav_2.md).

Run one simulation at a time, from this directory. Ports 5760, 5762, 5501, 9002, and 8765 have to be free.

`nav_2`, the new module. A bare run does the same thing:

```bash
python3 src/tests/sitl_intercept.py --law nav_2
```

The law the aircraft flies on `seeker` today:

```bash
python3 src/tests/sitl_intercept.py --law seeker
```

While a run is in the air, the top-down view is http://127.0.0.1:8765.
Each run writes a folder under `/tmp/interceptor-intercept/`.
`TEAM_REPORT.txt` is the scores. `index.html` in that folder is the 3D replay of the same log.

Gazebo is a different aircraft. It is not how these runs are played. The steps for other suites are in [readme/nav_2.md](readme/nav_2.md).
