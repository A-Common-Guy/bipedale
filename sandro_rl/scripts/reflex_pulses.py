"""Count the edge reflex's pulses (sandro_rl/reflex.py) in evaluator CSVs: with the roll stick
centred, the split reference leaves zero only when the reflex asks for a split. Per file set:
the runs with a pulse, the pulses, and where they started (the scenario's phase; on a course,
the axle's distance along it), so a pulse on a flat floor (a false one) can be told from one
at a plank.

    cd sandro_rl && uv run python scripts/reflex_pulses.py runs/fast_runs/agile_v10c_a_ck600_1.0_19.5_*.csv
    ... /tmp/course_runs/agile_v10c_a_ck600*_hold_*.csv
"""
import csv
import sys
from collections import Counter


def pulses(path):
    """[(time, phase, axle x)] of every pulse's start in one CSV."""
    out, on = [], False
    for r in csv.DictReader(open(path)):
        if r.get("stream", "diag") != "diag" or not r.get("diag_roll_reference_rad"):
            continue
        if float(r["cmd_roll"] or 0.0) != 0.0:
            on = True                        # the stick is off centre: this split, and its way
            continue                         # back to zero once it is released, are not the reflex's
        now = abs(float(r["diag_roll_reference_rad"])) > 1e-6
        if now and not on:
            out.append((float(r["t_s"]), int(r["phase"]), float(r["diag_truth_axle_x_m"])))
        on = now
    return out


def main():
    files = sys.argv[1:]
    found = {f: pulses(f) for f in files}
    total = sum(len(v) for v in found.values())
    print(f"{len(files)} runs, {sum(bool(v) for v in found.values())} with a pulse, {total} pulses")
    phases = Counter(p for v in found.values() for _, p, _ in v)
    print("    by phase: " + ", ".join(f"{k}: {n}" for k, n in sorted(phases.items())))
    where = Counter(round(x, 1) for v in found.values() for _, _, x in v)
    print("    by axle x, m: " + ", ".join(f"{k:g}: {n}" for k, n in sorted(where.items())))


if __name__ == "__main__":
    main()
