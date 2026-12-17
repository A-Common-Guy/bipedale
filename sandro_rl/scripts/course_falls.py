"""Where the runs of ../recordings/sysid_2026-11-12/course_runs.py end (its CSVs in
/tmp/course_runs): per policy and plant, the axle's x and the time of each fall. The planks'
start at 0.95, 1.75, 2.55 and 3.35 m (1, 1.5, 2 and 2.5 cm; the axle is 7 cm before a face
when the tyre meets it), the hill is 1.6 m wide and centred at 5 m; the robot drives to 16 s,
turns on the spot from 18 to 20 s and drives again to 24 s. ok(yN): no fall, and how far to
the side it had drifted when it stopped.

    cd sandro_rl && uv run python scripts/course_falls.py agile_terrain_v6 agile_terrain_v7
    ... agile_terrain_v6_hold      the runs of course_runs.py --hold
"""
import csv
import sys
from collections import defaultdict
from pathlib import Path


PROFILES = ("nominal", "spi_slow", "mit")
END_S = 25.9     # a run of course_slow is 26 s long; a fall ends it


def main():
    for name in sys.argv[1:]:
        by = defaultdict(list)
        for path in sorted(Path("/tmp/course_runs").glob(f"{name}_*.csv")):
            if "_hold_" in path.name and not name.endswith("_hold"):
                continue
            rest = path.stem[len(name) + 1:]
            plant, seed = rest.split("_")[0], rest.rsplit("_", 1)[1]
            profile = next(p for p in PROFILES if f"_{p}_" in rest)
            rows = [r for r in csv.DictReader(open(path)) if r.get("stream", "diag") == "diag"]
            last = rows[-1]
            t = float(last["t_s"])
            ys = [abs(float(r["diag_truth_axle_y_m"])) for r in rows if float(r["t_s"]) < 16.0]
            by[plant].append(f"{profile[:3]}{seed}:" + (f"x={float(last['diag_truth_axle_x_m']):.2f},y={float(last['diag_truth_axle_y_m']):+.2f}@{t:.1f}s"
                                                    if t < END_S else f"ok(y{max(ys):.1f})"))
        for plant, cells in by.items():
            print(f"{name:26s} {plant:10s} " + " ".join(cells))


if __name__ == "__main__":
    main()
