"""The terrain courses (field.COURSES: one strip per terrain type and a mixed one, the
difficulty rising along it) at 0.5 m/s: two plants (the MJCF, the fitted yaw plant) x three
seeds at the nominal latency, an operator holding the heading (gain 2 rad/s per rad, as
course_runs.py --hold 2), 12 m asked for on a course that ends at 8 m. Per policy and course:
runs upright at the end, runs upright and past 8 m, how far the shortest run got, the feature
each run that fell was on (the course's marks) and the feature each run that stayed up short of
8 m stopped at. POLICY:split=0.06
holds the roll stick at that much split for a policy whose fourth command is the split
(agile_terrain_v9s); POLICY:KEY=VALUE any evaluator option. --speed V first: at V m/s.
--single-contacts first: MuJoCo's multi-contact CCD off (SANDRO_MULTICCD=0), with which a tyre
on a box's edge has the geometry's contact normal; the curbs, stairs, gaps, debris and the mixed
course depend on it (docs/DESIGN.md 37). --seeds N first: seeds 1 to N per plant instead of
three (2 N runs per cell). --oblique RAD first: the robot turns by RAD before it sets off and
the operator holds that heading, so every edge is met at an angle, one wheel first (0.1 rad:
the left tyre 2.7 cm before the right; the track is 3 m wide and the robot is 0.8 m to the left
at its end). CPU only.

    cd sandro_rl && uv run python scripts/terrain_runs.py policies/agile_terrain_v9 policies/agile_terrain_v9s:split=0.06
"""
import csv
import json
import sys
import warnings
from multiprocessing import Pool
from pathlib import Path

warnings.filterwarnings("ignore")

FITTED = {"wheel_lag": "0", "wheel_backlash": "0.000001", "rotor_inertia": "22", "gear_stiffness": "19",
          "gear_damping": "0.1", "tyre_torsion": "0.01", "wheel_friction": "0", "leg_armature": "22"}
PLANTS = {"mjcf": {}, "fitted": FITTED}
SEEDS = tuple(range(1, int(sys.argv[sys.argv.index("--seeds") + 1]) + 1)) if "--seeds" in sys.argv else (1, 2, 3)
OUT = Path(__file__).resolve().parents[1] / "runs" / "terrain_runs"
SPEED = float(sys.argv[sys.argv.index("--speed") + 1]) if "--speed" in sys.argv else 0.5
SINGLE = "--single-contacts" in sys.argv
OBLIQUE = float(sys.argv[sys.argv.index("--oblique") + 1]) if "--oblique" in sys.argv else 0.0
TAG = f"_o{OBLIQUE:g}" if OBLIQUE else ""
if SINGLE:
    import os
    os.environ["SANDRO_MULTICCD"] = "0"
FALLEN_RAD = 0.8


def one(job):
    from sandro_rl import evaluate as e, field
    spec, course, plant, seed = job
    policy, _, options = spec.partition(":")
    extra = dict(kv.split("=") for kv in options.split(",")) if options else {}
    split = extra.pop("split", None)
    sim = {**e.PROFILES["nominal"], **PLANTS[plant], **extra}
    phases = ["2,0,0", f"{12.0 / SPEED:.1f},{SPEED},0", "3,0,0"]
    if OBLIQUE:                                              # turn first; the operator holds that heading
        phases.insert(1, f"1,0,{OBLIQUE}")
    e.SCENARIOS["terrain"] = [phases[0]] + [f"{ph},0,{split}" for ph in phases[1:]] if split else phases
    OUT.mkdir(parents=True, exist_ok=True)
    out = OUT / f"{Path(policy).name}{options.replace('=', '')}_{course}_v{SPEED:g}{TAG}{'_single' if SINGLE else ''}_{plant}_{seed}.csv"
    code, path = e.run(Path(policy), "terrain", sim, out, seed=seed, course=course, heading_hold=2.0)
    rows = [r for r in csv.DictReader(open(path)) if r.get("stream", "diag") == "diag"]
    x = [float(r["diag_truth_axle_x_m"]) for r in rows]
    y = [float(r["diag_truth_axle_y_m"]) for r in rows]
    tilt = [float(r["diag_truth_tilt_rad"]) for r in rows]
    t = [float(r["t_s"]) for r in rows]
    down = next((i for i, v in enumerate(tilt) if v > FALLEN_RAD), None)
    fell = code == 3 or down is not None
    # Where it was 0.3 s before it went over, against the course's marks (where features end).
    last = down if down is not None else len(x) - 1
    at = x[next(i for i in range(last + 1) if t[i] >= t[last] - 0.3)] if fell else max(x)
    marks = field.COURSES[course]["marks"]
    where = next((name for name, end in marks if at <= end), "past the last feature")
    return {"fell": fell, "reached": max(x), "at": at, "where": where, "side": max(abs(v) for v in y),
            "done": max(x) >= field.COURSE_END_M}


def main():
    from sandro_rl import evaluate as e
    args = [a for a in sys.argv[1:] if a != "--single-contacts"]
    for flag in ("--speed", "--seeds", "--oblique"):
        if flag in args:
            del args[args.index(flag):args.index(flag) + 2]
    courses = e.TERRAIN_COURSES
    jobs = [(spec, course, plant, seed) for spec in args for course in courses for plant in PLANTS for seed in SEEDS]
    with Pool(12) as pool:
        results = dict(zip(jobs, pool.map(one, jobs, chunksize=1)))
    table = {}
    for spec in args:
        print(f"\n{spec} at {SPEED:g} m/s{f', {OBLIQUE:g} rad oblique' if OBLIQUE else ''}{', single contacts' if SINGLE else ''}: upright at the end of {len(PLANTS) * len(SEEDS)} runs (mjcf + fitted), "
              "upright past 8 m, the shortest run, where the falls were and where upright runs stopped")
        for course in courses:
            mine = {k: v for k, v in results.items() if k[0] == spec and k[1] == course}
            up = {plant: sum(not v["fell"] for k, v in mine.items() if k[2] == plant) for plant in PLANTS}
            falls = [f"{v['where']} ({k[2]}, x {v['at']:.1f} m)" for k, v in mine.items() if v["fell"]]
            stops = [f"{v['where']} ({k[2]}, x {v['at']:.1f} m)" for k, v in mine.items() if not v["fell"] and not v["done"]]
            short = min(v["reached"] for v in mine.values())
            done = sum(v["done"] and not v["fell"] for v in mine.values())
            table[f"{spec} {course}"] = {"upright": sum(up.values()), "upright_by_plant": up, "past_8m_upright": done,
                                         "shortest_m": round(short, 2), "falls": falls, "stops": stops,
                                         "largest_side_m": round(max(v["side"] for v in mine.values()), 2)}
            print(f"  {course:11s} {sum(up.values())}/{len(mine)} ({up['mjcf']}+{up['fitted']})  past 8 m {done}  "
                  f"shortest {short:4.1f} m  " + ("fell: " + "; ".join(falls) if falls else "")
                  + ("  stopped: " + "; ".join(stops) if stops else ""))
    name = "_".join(Path(a.partition(":")[0]).name + a.partition(":")[2].replace("=", "") for a in args)
    (OUT / f"summary_{name}_v{SPEED:g}{TAG}{'_single' if SINGLE else ''}{'' if len(SEEDS) == 3 else f'_seeds{len(SEEDS)}'}.json").write_text(json.dumps(table, indent=1))


if __name__ == "__main__":
    main()
