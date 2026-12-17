"""The standard scenarios of `evaluate --compare` on both plants: hardware, default and push (and
shove, agile and expressive, which --compare does not run) x the four latency profiles x the
MJCF and the fitted plant, the policy alone. Falls, and the largest tilt of each scenario.

    cd sandro_rl && uv run python scripts/standard_runs.py policies/agile_terrain_v9 [more policies]
"""
import csv
import sys
import warnings
from multiprocessing import Pool
from pathlib import Path

warnings.filterwarnings("ignore")

FITTED = {"wheel_lag": "0", "wheel_backlash": "0.000001", "rotor_inertia": "22", "gear_stiffness": "19",
          "gear_damping": "0.1", "tyre_torsion": "0.01", "wheel_friction": "0", "leg_armature": "22"}
OUT = Path(__file__).resolve().parents[1] / "runs" / "standard_runs"
SCENARIOS = ("hardware", "default", "push", "shove", "agile", "expressive")
PROFILES = ("nominal", "spi_slow", "worst", "mit")


def one(job):
    from sandro_rl import evaluate as e
    policy, scenario, profile, plant = job
    OUT.mkdir(parents=True, exist_ok=True)
    sim = {**e.PROFILES[profile], **(FITTED if plant == "fitted" else {})}
    code, path = e.run(Path(policy), scenario, sim, OUT / f"{Path(policy).name}_{scenario}_{profile}_{plant}.csv")
    tilt = max(abs(float(r["diag_truth_tilt_rad"] or 0)) for r in csv.DictReader(open(path)) if r["stream"] == "diag")
    return code == 3, tilt


def main():
    for policy in sys.argv[1:]:
        jobs = [(policy, s, p, plant) for s in SCENARIOS for p in PROFILES for plant in ("mjcf", "fitted")]
        with Pool(16) as pool:
            results = dict(zip(jobs, pool.map(one, jobs)))
        fell = [" ".join(k[1:]) for k, v in results.items() if v[0]]
        three = [v for k, v in results.items() if k[1] in SCENARIOS[:3]]
        print(f"{policy}: completed {sum(not v[0] for v in three)} of {len(three)} in hardware, default and push; "
              f"{sum(not v[0] for v in results.values())} of {len(results)} with shove, agile and expressive"
              + (f"; fell in: {', '.join(fell)}" if fell else ""))
        print("    largest tilt, rad: " + ", ".join(
            f"{s} {max(v[1] for k, v in results.items() if k[1] == s):.2f}" for s in SCENARIOS))


if __name__ == "__main__":
    main()
