"""How often policies cross the planks-and-hill course at 0.5 m/s: three plants (the MJCF,
the fitted yaw plant, the same with leg rotors at 35 x) x three latency profiles x three seeds.
POLICY:HZ adds the differential wheel filter of the robot overrides, POLICY:KEY=VALUE[,KEY=VALUE] any
evaluator option (camera=0: a perceptive policy with its terrain profile unknown);
camera_mass=0: the robot without the D435's 99 g, the model of before 2026-11-18).
--steps first: the planks of 3, 4, 5 and 6 cm and the 6 cm curb instead (evaluate.py COURSES).
--hold GAIN first: an operator who steers back to the course's heading (evaluate.run's
heading_hold, rad/s per rad). Without it nobody steers, a policy that creeps in yaw leaves the
1.2 m wide planks to a side and the count says so little about planks (sandro_rl/docs/DESIGN.md
33); with it the count is followed by how many runs had both tyres over the 2.5 cm plank and
over the hill's top.

    cd sandro_rl && uv run python ../recordings/sysid_2026-11-12/course_runs.py policies/agile_terrain:3 policies/agile_terrain_v3
"""
import sys
import warnings
from multiprocessing import Pool
from pathlib import Path

warnings.filterwarnings("ignore")
sys.path.insert(0, str(Path(__file__).parent))
from compare_agile import FITTED  # noqa: E402

PLANTS = {"mjcf": {}, "fitted": FITTED, "heavy legs": {**FITTED, "leg_armature": "35"}}
PROFILES = ("nominal", "spi_slow", "mit")
SEEDS = (1, 2, 3)
STEPS = "--steps" in sys.argv
HOLD = float(sys.argv[sys.argv.index("--hold") + 1]) if "--hold" in sys.argv else 0.0
# --oblique RAD first (with --hold): the robot turns by RAD before it sets off and the operator holds
# that heading, so the planks are met at an angle, one wheel first (0.1 rad: the left tyre 2.7 cm
# before the right, and both still on the last plank).
OBLIQUE = float(sys.argv[sys.argv.index("--oblique") + 1]) if "--oblique" in sys.argv else 0.0
# --speed V first: the course driven at V m/s instead of 0.5, for as long as it takes to the hill.
SPEED = float(sys.argv[sys.argv.index("--speed") + 1]) if "--speed" in sys.argv else 0.0


def one(job):
    from sandro_rl import evaluate as e
    spec, plant, profile, seed = job
    policy, _, filt = spec.partition(":")
    extra = (dict(kv.split("=") for kv in filt.split(",")) if "=" in filt
             else ({"differential_filter": filt} if filt else {}))
    sim = {**e.PROFILES[profile], **PLANTS[plant], **extra}
    out = Path(f"/tmp/course_runs/{Path(policy).name}{filt}{'_steps' if STEPS else ''}{'_hold' if HOLD else ''}"
               f"{f'_v{SPEED:g}' if SPEED else ''}"
               f"_{plant.replace(' ', '')}_{profile}_{seed}.csv")
    for name in ("course_slow", "steps"):                                   # a worker runs many jobs
        e.SCENARIOS[name] = list(e.EXTRA_SCENARIOS[name])
    if SPEED:
        e.SCENARIOS["course_slow"] = ["2,0,0", f"{5.5 / SPEED:.1f},{SPEED},0", "2,0,0", "2,0,2.5", f"{2.0 / SPEED:.1f},{SPEED},0",
                                      "2,0,0"]
    if "split" in extra:
        # POLICY:split=0.04: the roll stick held at that much split (m, the right axle ahead) from
        # the first drive on, for a policy whose fourth command is the split (fun_stride,
        # agile_terrain_v9s). Not an evaluator option.
        split = sim.pop("split")
        name = "steps" if STEPS else "course_slow"
        phases = e.SCENARIOS[name] if name == "course_slow" else list(e.EXTRA_SCENARIOS[name])
        e.SCENARIOS[name] = [phases[0]] + [f"{ph},0,{split}" for ph in phases[1:]]
    if OBLIQUE:
        out = out.with_name(out.name.replace("_hold", f"_hold_o{OBLIQUE:g}"))
        phases = e.SCENARIOS["course_slow"]
        e.SCENARIOS["course_slow"] = [phases[0], f"1,0,{OBLIQUE}", *phases[1:]]
    code, path = e.run(Path(policy), *(("steps",) if STEPS else ("course_slow",)), sim, out, seed=seed,
                       course="steps" if STEPS else True, heading_hold=HOLD)
    return code != 3, over(path)


def over(path, half_track=0.14):
    """Both tyres over the last plank, and over the hill's top, before the turn: [bool, bool]."""
    import csv
    from sandro_rl import evaluate as e
    planks, hill = e.COURSES["steps" if STEPS else "planks"]
    marks = [(planks[-1][0] + 0.1, 0.6), (hill["distance_m"], 0.5 * hill["width_m"])]
    rows = [r for r in csv.DictReader(open(path)) if r.get("stream", "diag") == "diag"
            and int(r["phase"]) <= (1 if SPEED else 2) + (1 if OBLIQUE else 0)]
    done = []
    for x, half in marks:
        at = next((r for r in rows if float(r["diag_truth_axle_x_m"]) >= x), None)
        done.append(at is not None and abs(float(at["diag_truth_axle_y_m"])) < half - half_track)
    return done


def main():
    Path("/tmp/course_runs").mkdir(exist_ok=True)
    if STEPS:
        sys.argv.remove("--steps")
    for flag in ("--hold", "--speed", "--oblique"):
        if flag in sys.argv:
            del sys.argv[sys.argv.index(flag):sys.argv.index(flag) + 2]
    jobs = [(spec, plant, profile, seed) for spec in sys.argv[1:] for plant in PLANTS
            for profile in PROFILES for seed in SEEDS]
    with Pool(14) as pool:
        results = dict(zip(jobs, pool.map(one, jobs)))
    crossed = {k: v[0] for k, v in results.items()}
    for spec in sys.argv[1:]:
        cells = [f"{plant} {sum(crossed[spec, plant, p, s] for p in PROFILES for s in SEEDS)}/9" for plant in PLANTS]
        mine = [v for k, v in results.items() if k[0] == spec]
        met = (f"   over the last plank {sum(v[1][0] for v in mine)}, of them upright at the end "
               f"{sum(v[1][0] and v[0] for v in mine)}; over the hill {sum(v[1][1] for v in mine)}")
        print(f"{spec:36s} {sum(v for k, v in crossed.items() if k[0] == spec):2d} of 27   " + ", ".join(cells) + met)


if __name__ == "__main__":
    main()
