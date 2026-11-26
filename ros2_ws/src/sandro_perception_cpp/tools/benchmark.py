#!/usr/bin/env python3
"""The C++ core against the Python one, call by call, on one trace.

    python3 tools/benchmark.py [--seconds 20] [--replay PATH] [--keep FILE]

The robot drives 0.3 m/s past a plank and boxes with a pair of legs walking ahead of it,
fed as the node feeds the estimator: the state 50 times a second, a 424 x 240 16-bit image
15 times (then the follower), the local map with the fan five times. The Python core is
timed as it is fed (sandro_perception's harness renders the images), the trace is then
replayed by the C++ tool (src/replay.cpp), three times, the fastest run counting.
The numbers are those of the machine this runs on.
"""

import argparse
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "test"))
import perception_trace                                                     # noqa: E402
from perception_trace import Recorder                                       # noqa: E402
from test_height_profile import CX, CY, FX, FY, PLANK, STAND, Robot, render  # noqa: E402

RATES = {"state": 50.0, "depth": 15.0, "follow": 15.0, "local_map": 5.0, "clear_fan": 5.0, "pose": 25.0}


def record(seconds: float) -> Recorder:
    rec = Recorder(every=0, uint16=True, keep=False)
    scene = [PLANK, (3.0, 3.3, 0.5, 1.1, 0.30), (4.5, 4.6, -1.5, -0.4, 0.15), (5.5, 5.8, -0.2, 0.4, 0.05)]
    robot, rng = Robot(scene), np.random.default_rng(0)
    profile, speed = rec.profile, 0.3
    wheel = speed / robot.body.wheel_radius_m
    for step in range(int(seconds * 50)):
        t = step / 50.0
        robot.x += speed / 50.0
        origin, r, roll = robot.pose()
        profile.update_state(t, STAND, (wheel, wheel), robot.quaternion(roll), 0.0)
        if step % 10 in (0, 3, 7):          # 15 images a second
            legs = (robot.x + 0.9 + 0.2 * math.sin(0.7 * t), 0.15 * math.sin(0.5 * t))
            boxes = scene + [(legs[0] - 0.06, legs[0] + 0.06, legs[1] - 0.16, legs[1] - 0.04, 1.0),
                             (legs[0] - 0.06, legs[0] + 0.06, legs[1] + 0.04, legs[1] + 0.16, 1.0)]
            images = profile.images
            profile.add_depth(t, render(origin, r, profile.s.mount, boxes, 0.002, rng), FX, FY, CX, CY)
            if profile.images != images:
                rec.node_follow(t)
        if step % 10 == 9:
            rec.node_map()
    return rec


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--replay", default=perception_trace.replay_tool(), help="the C++ replay tool")
    parser.add_argument("--keep", help="write the trace here")
    parser.add_argument("--json", action="store_true", help="the table as JSON")
    args = parser.parse_args()
    if not args.replay:
        sys.exit("the replay tool is not built: colcon build --packages-select sandro_perception_cpp")
    rec = record(args.seconds)
    with tempfile.TemporaryDirectory() as directory:
        trace = Path(args.keep) if args.keep else Path(directory) / "trace.bin"
        trace.write_bytes(rec.trace)
        runs = [json.loads(subprocess.run([args.replay, str(trace)], capture_output=True, text=True,
                                          check=True).stdout) for _ in range(3)]
    rows, total = [], {"python": 0.0, "cpp": 0.0}
    for kind in ("state", "depth", "follow", "local_map", "clear_fan", "pose"):
        python = np.array(rec.times[kind]) * 1e6
        cpp = min(runs, key=lambda run: run[kind]["mean_us"])[kind]
        assert cpp["calls"] == len(python), (kind, cpp["calls"], len(python))
        rows.append({"call": kind, "calls": len(python), "python_mean_us": float(python.mean()),
                     "python_median_us": float(np.median(python)), "cpp_mean_us": cpp["mean_us"],
                     "cpp_median_us": cpp["median_us"], "ratio": float(python.mean() / cpp["mean_us"]),
                     "hz": RATES[kind]})
        total["python"] += python.mean() * RATES[kind] * 1e-4       # % of one core at the node's rates
        total["cpp"] += cpp["mean_us"] * RATES[kind] * 1e-4
    if args.json:
        print(json.dumps({"rows": rows, "core_pct": total}))
        return
    print(f"{'call':10s} {'calls':>6s} {'Python us':>20s} {'C++ us':>20s} {'ratio':>7s} {'at Hz':>6s}")
    print(f"{'':10s} {'':>6s} {'mean':>10s}{'median':>10s} {'mean':>10s}{'median':>10s}")
    for row in rows:
        print(f"{row['call']:10s} {row['calls']:6d} {row['python_mean_us']:10.1f}{row['python_median_us']:10.1f} "
              f"{row['cpp_mean_us']:10.2f}{row['cpp_median_us']:10.2f} {row['ratio']:6.0f}x {row['hz']:6.0f}")
    print(f"the core at the node's rates: Python {total['python']:.2f} % of one core, C++ {total['cpp']:.3f} %")


if __name__ == "__main__":
    main()
