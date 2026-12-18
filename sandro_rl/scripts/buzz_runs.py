"""The wheel effort of a policy on flat ground, as evaluate.py's lag sweep measures it (RMS, the
peak of its spectrum and the share of its power in 5-15 Hz, where lag-driven ringing sits), on
the MJCF and the fitted plant under the nominal, the slow SPI and the MIT latency profiles:
the `hardware` scenario (12 runs per policy), from 3 s on.

    cd sandro_rl && uv run python scripts/buzz_runs.py policies/agile_terrain_v6 policies/agile_terrain_v9
    ... POLICY:3         behind the 3 Hz differential wheel filter of the robot overrides

Per policy and plant, over the latency profiles: the larger wheel's effort RMS, the 5-15 Hz
share, the peak; then the tracking of the same runs (pitch RMS, yaw and speed error, means over
the phases) and the worst phase's wheel torque RMS, so that a quiet wheel bought with a slack
loop shows.
"""
import sys
import warnings
from multiprocessing import Pool
from pathlib import Path

import numpy as np

warnings.filterwarnings("ignore")

FITTED = {"wheel_lag": "0", "wheel_backlash": "0.000001", "rotor_inertia": "22", "gear_stiffness": "19",
          "gear_damping": "0.1", "tyre_torsion": "0.01", "wheel_friction": "0", "leg_armature": "22"}
OUT = Path(__file__).resolve().parents[1] / "runs" / "buzz_runs"
PROFILES = ("nominal", "spi_slow", "mit")
SCENARIO = "hardware"


def one(job):
    from sandro_rl import evaluate as e
    spec, plant, profile = job
    policy, _, filt = spec.partition(":")
    OUT.mkdir(parents=True, exist_ok=True)
    out = OUT / f"{Path(policy).name}{filt}_{plant}_{profile}.csv"
    sim = {**e.PROFILES[profile], **(FITTED if plant == "fitted" else {})}
    if filt:
        sim["differential_filter"] = filt
    code, path = e.run(Path(policy), SCENARIO, sim, out)
    ring = e.ringing(path)
    side = max(ring.values(), key=lambda r: r["rms"])
    phases = list(e.all_metrics(path, SCENARIO).values())
    mean = lambda k: float(np.nanmean([p[k] for p in phases]))
    result = {"fell": code == 3, "rms": side["rms"], "band": max(r["band"] for r in ring.values()),
              "peak": side["peak_hz"], "pitch": mean("truth_pitch_rms"), "yaw": mean("yaw_err_rms"),
              "speed": mean("truth_speed_err_rms"), "tau": max(p["wheel_tau_rms"] for p in phases)}
    path.unlink(missing_ok=True)
    return result


def main():
    specs = sys.argv[1:]
    jobs = [(spec, plant, profile) for spec in specs for plant in ("mjcf", "fitted") for profile in PROFILES]
    with Pool(12) as pool:
        results = dict(zip(jobs, pool.map(one, jobs)))
    for spec in specs:
        falls = [k[1:] for k, v in results.items() if k[0] == spec and v["fell"]]
        print(f"{spec}: falls {len(falls)} of {2 * len(PROFILES)}" + "".join(f" ({' '.join(k)})" for k in falls))
        for plant in ("mjcf", "fitted"):
            r = [results[spec, plant, p] for p in PROFILES]
            row = lambda k, fmt: " / ".join(fmt.format(v[k]) for v in r)
            print(f"    {plant}, {' / '.join(PROFILES)}: wheel effort RMS {row('rms', '{:.2f}')} Nm, "
                  f"5-15 Hz share {row('band', '{:.2f}')}, peak {row('peak', '{:.1f}')} Hz; "
                  f"worst phase's wheel torque RMS {row('tau', '{:.1f}')} Nm; pitch RMS {row('pitch', '{:.3f}')} rad, "
                  f"yaw error {row('yaw', '{:.3f}')} rad/s, speed error {row('speed', '{:.3f}')} m/s")


if __name__ == "__main__":
    main()
