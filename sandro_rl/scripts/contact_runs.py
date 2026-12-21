"""The steered plank course and the steps course of docs/DESIGN.md 33, 36 and 37 under both
contact settings: MuJoCo's default multi-contact CCD, with which a tyre on a box's edge has
a horizontal contact normal, and single contacts (SANDRO_MULTICCD=0, terrain.single_contacts),
with which it has the geometry's. The runs are course_runs.py --hold 2's: three plants (the
MJCF, the fitted yaw plant, the same with leg rotors at 35 x) x three latency profiles x
three seeds, 27 per cell. Cells: upright at the end (both tyres over the last plank), the
runs with the axle past each plank, and from the traces of the runs that reached the last plank: the fastest wheel there, the time
the axle spent within 5 cm of its face, and the robot's top speed in the 0.7 m after it.

    cd sandro_rl && uv run python scripts/contact_runs.py CONDITION[,CONDITION] POLICY[:KEY=VALUE,...] ...

CONDITION: plank0.5, plank0.7 (the planks to 2.5 cm at that speed), steps (3 to 6 cm at 0.5
m/s). POLICY options are course_runs.py's (wheel_speed_limit=19.5, split=0.06) and
reflex=off (SANDRO_REFLEX=off for that policy). CPU only; the CSVs go to a temporary folder
that is removed, the table to runs/contact_runs/NAME.json when --out NAME is given first.
"""
import csv
import json
import os
import shutil
import sys
import tempfile
import warnings
from multiprocessing import Pool
from pathlib import Path

import numpy as np

warnings.filterwarnings("ignore")
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "recordings" / "sysid_2026-11-12"))
from compare_agile import FITTED  # noqa: E402

PLANTS = {"mjcf": {}, "fitted": FITTED, "heavy legs": {**FITTED, "leg_armature": "35"}}
PROFILES = ("nominal", "spi_slow", "mit")
SEEDS = (1, 2, 3)
CONDITIONS = {"plank0.5": ("planks", 0.5), "plank0.7": ("planks", 0.7), "steps": ("steps", 0.5)}
HALF_TRACK = 0.14


def one(job):
    from sandro_rl import evaluate as e
    folder, condition, single, spec, plant, profile, seed = job
    layout, speed = CONDITIONS[condition]
    policy, _, options = spec.partition(":")
    extra = dict(kv.split("=") for kv in options.split(",")) if options else {}
    split, reflex = extra.pop("split", None), extra.pop("reflex", None)
    os.environ["SANDRO_MULTICCD"] = "0" if single else "1"
    os.environ.pop("SANDRO_REFLEX", None)
    if reflex:
        os.environ["SANDRO_REFLEX"] = reflex
    sim = {**e.PROFILES[profile], **PLANTS[plant], **extra}
    if layout == "steps":
        name, phases = "steps", list(e.EXTRA_SCENARIOS["steps"])
    elif speed == 0.5:
        name, phases = "course_slow", list(e.EXTRA_SCENARIOS["course_slow"])
    else:                                                     # course_runs.py --speed
        name, phases = "course_slow", ["2,0,0", f"{5.5 / speed:.1f},{speed},0", "2,0,0", "2,0,2.5",
                                       f"{2.0 / speed:.1f},{speed},0", "2,0,0"]
    e.SCENARIOS[name] = [phases[0]] + [f"{ph},0,{split}" for ph in phases[1:]] if split else phases
    out = Path(folder) / f"{abs(hash(job))}.csv"
    code, path = e.run(Path(policy), name, sim, out, seed=seed, course=layout, heading_hold=2.0)
    rows = list(csv.DictReader(open(path)))
    out.unlink()
    drive = (1 if speed != 0.5 and layout == "planks" else 2)
    diag = [r for r in rows if r.get("stream", "diag") == "diag"]
    planks, _ = e.COURSES[layout]
    last, height = planks[-1]
    # course_runs.over: both tyres over the last plank before the turn.
    before = [r for r in diag if int(r["phase"]) <= drive]
    at = next((r for r in before if float(r["diag_truth_axle_x_m"]) >= last + 0.1), None)
    over = at is not None and abs(float(at["diag_truth_axle_y_m"])) < 0.6 - HALF_TRACK
    t = np.array([float(r["t_s"]) for r in diag])
    x = np.array([float(r["diag_truth_axle_x_m"]) for r in diag])
    v = np.array([float(r["diag_truth_forward_m_s"]) for r in diag])
    tilt = np.array([float(r["diag_truth_tilt_rad"]) for r in diag])
    joint = [r for r in rows if r.get("stream") == "joint"]
    tj = np.array([float(r["t_s"]) for r in joint])
    wheel = np.array([max(abs(float(r["vel_right_wheel"])), abs(float(r["vel_left_wheel"]))) for r in joint])
    face = last - 0.05                                        # the planks are 0.1 m deep
    reached = bool(np.any(x >= face - 0.07))                  # a tyre's reach at this height and less
    trace = {}
    if reached:
        first = t[np.argmax(x >= face - 0.07)]
        near = (np.abs(x - face) < 0.05) & (t >= first) & (t < first + 3.0)
        window = (tj >= first) & (tj < first + 1.5)
        after = (x >= face) & (x <= face + 0.7) & (t >= first) & (t < first + 3.0)
        trace = {"wheel_rad_s": float(wheel[window].max()) if window.any() else 0.0,
                 "dwell_s": float(np.sum(near) * np.median(np.diff(t))),
                 "surge_m_s": float(v[after].max()) if after.any() else 0.0}
    down = np.argmax(tilt > 0.8) if np.any(tilt > 0.8) else None
    # The axle past each plank at any time (the tyres over it), in the course's order.
    passed = [bool(np.any(x >= distance + 0.1)) for distance, _ in planks]
    return {"upright": code != 3, "over": bool(over), "reached": reached, "passed": passed, **trace,
            "fell_x": float(x[down]) if down is not None else None}


def cell(runs):
    got = [r for r in runs if r["reached"]]
    med = lambda key: round(float(np.median([r[key] for r in got])), 2) if got else None
    falls = [r["fell_x"] for r in runs if r["fell_x"] is not None]
    return {"upright": sum(r["upright"] for r in runs), "over": sum(r["over"] for r in runs),
            "over_and_upright": sum(r["over"] and r["upright"] for r in runs), "reached": len(got),
            "passed": [sum(r["passed"][k] for r in runs) for k in range(len(runs[0]["passed"]))] if runs else [],
            "wheel_rad_s": med("wheel_rad_s"), "dwell_s": med("dwell_s"), "surge_m_s": med("surge_m_s"),
            "fell_x_median": round(float(np.median(falls)), 2) if falls else None}


def main():
    args = sys.argv[1:]
    name = None
    if args[0] == "--out":
        name, args = args[1], args[2:]
    conditions, specs = args[0].split(","), args[1:]
    folder = tempfile.mkdtemp(prefix="contact_runs_")
    try:
        jobs = [(folder, c, single, spec, plant, profile, seed) for c in conditions for single in (False, True)
                for spec in specs for plant in PLANTS for profile in PROFILES for seed in SEEDS]
        with Pool(int(os.environ.get("CONTACT_RUNS_WORKERS", "14"))) as pool:
            results = dict(zip(jobs, pool.map(one, jobs, chunksize=1)))
    finally:
        shutil.rmtree(folder, ignore_errors=True)
    table = {}
    for c in conditions:
        print(f"\n{c}: upright of 27 (both tyres over the last plank) | fastest wheel rad/s, s at the face, top speed after it m/s")
        for spec in specs:
            row = {}
            for single in (False, True):
                row["single" if single else "default"] = cell([v for k, v in results.items()
                                                               if k[1] == c and k[2] == single and k[3] == spec])
            table[f"{c} {spec}"] = row
            short = Path(spec.partition(":")[0]).name + (":" + spec.partition(":")[2] if ":" in spec else "")
            text = lambda d: (f"{d['upright']:2d} ({d['over']:2d})  {d['wheel_rad_s']}, {d['dwell_s']}, {d['surge_m_s']}"
                              f"  falls at x {d['fell_x_median']}  past each plank {d['passed']}")
            print(f"  {short:58s} default {text(row['default'])}   | single {text(row['single'])}")
    if name:
        out = Path(__file__).resolve().parents[1] / "runs" / "contact_runs"
        out.mkdir(parents=True, exist_ok=True)
        (out / f"{name}.json").write_text(json.dumps(table, indent=1))


if __name__ == "__main__":
    main()
