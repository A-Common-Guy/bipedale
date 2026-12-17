"""The everyday manners of an agile policy on flat ground, the rows of docs/DESIGN.md 29's table
that no other script prints (section 33): how it stands (pitch, the wheels' fore-aft stagger),
how low it goes when asked, how it tracks in the hardware and default scenarios, and whether it
turns left as it turns right. On the MJCF and the fitted plant, three latency profiles (6 runs
per scenario, 30 per policy).

    cd sandro_rl && uv run python scripts/manners_runs.py policies/agile_terrain_v6 policies/agile_terrain_v8
    ... POLICY:3         behind the 3 Hz differential wheel filter of the robot overrides
    ... --json FILE      the numbers, per policy

Per policy: falls; the pitch standing (mean and deviation, MJCF nominal first, then the range
over the six runs); the stagger standing and moving (right axle ahead of the left, m); the
lowest height held in `default` and `expressive` (the mean of the last second of the phase that
asks for it; the height reference goes down to the command range's lower end); pitch RMS and
yaw error RMS on the fitted plant in `hardware` and `default` (means over the phases, range
over the profiles); the yaw rate kept turning left and right at 1.5 rad/s, standing and at
0.5 m/s, and the speed kept there; the yaw rate and the sideways drift driving straight for
8 s at 0.5 m/s with no one steering.
"""
import csv
import json
import math
import sys
import warnings
from multiprocessing import Pool
from pathlib import Path

import numpy as np

warnings.filterwarnings("ignore")

FITTED = {"wheel_lag": "0", "wheel_backlash": "0.000001", "rotor_inertia": "22", "gear_stiffness": "19",
          "gear_damping": "0.1", "tyre_torsion": "0.01", "wheel_friction": "0", "leg_armature": "22"}
OUT = Path(__file__).resolve().parents[1] / "runs" / "manners_runs"
PROFILES = ("nominal", "spi_slow", "mit")
# duration, forward, yaw: left and right alike, standing and driving.
TURNS = ["3,0,0", "3,0,1.5", "2,0,0", "3,0,-1.5", "2,0,0", "3,0.5,1.5", "2,0,0", "3,0.5,-1.5", "2,0,0"]
# Straight ahead on a flat floor for 4 m: nobody steers, so a yaw-rate offset shows as a curve.
STRAIGHT = ["2,0,0", "8,0.5,0", "2,0,0"]
SCENARIOS = ("hardware", "default", "expressive", "turns", "straight")
# The phases that ask for the lowest height: default's -0.05 m/s for 3 s is not enough to
# reach the range's end from the stand, expressive holds the stick down three times.
LOW_PHASES = {"default": (7, 8), "expressive": (8, 9, 10)}


def one(job):
    from sandro_rl import evaluate as e
    spec, plant, profile, scenario = job
    policy, _, filt = spec.partition(":")
    e.SCENARIOS["turns"] = TURNS
    e.SCENARIOS["straight"] = STRAIGHT
    OUT.mkdir(parents=True, exist_ok=True)
    out = OUT / f"{Path(policy).name}{filt}_{scenario}_{plant}_{profile}.csv"
    sim = {**e.PROFILES[profile], **(FITTED if plant == "fitted" else {})}
    if filt:
        sim["differential_filter"] = filt
    code, path = e.run(Path(policy), scenario, sim, out)
    rows = list(csv.DictReader(open(path)))
    rows = [r for r in rows if r["stream"] == "diag"] if "stream" in rows[0] else rows
    col = lambda k: np.array([float(r[k] or "nan") for r in rows])
    t, phase = col("t_s"), col("phase")
    pitch, height, split = col("diag_truth_pitch_rad"), col("diag_truth_height_m"), col("diag_truth_leg_split_m")
    yaw, speed = col("diag_truth_yaw_rate_rad_s"), col("diag_truth_forward_m_s")
    cmd_v, cmd_w = col("cmd_forward"), col("cmd_yaw")
    result = {"fell": code == 3}
    stand = (phase == 0) & (t > 1.0)
    result["stand_pitch"] = float(np.nanmean(pitch[stand]))
    result["stand_pitch_std"] = float(np.nanstd(pitch[stand]))
    result["stand_split"] = float(np.nanmean(split[stand]))
    result["stand_height"] = float(np.nanmean(height[stand]))
    moving = (np.abs(cmd_v) > 0.05) | (np.abs(cmd_w) > 0.05)
    if moving.any():
        result["move_split"] = [float(np.nanmin(split[moving])), float(np.nanmax(split[moving]))]
    if scenario in LOW_PHASES:
        lows = []
        for p in LOW_PHASES[scenario]:
            sel = phase == p
            if sel.any():
                lows.append(float(np.nanmean(height[sel & (t > t[sel][-1] - 1.0)])))
        result["low_height"] = min(lows) if lows else math.nan
        result["height_range"] = [float(np.nanmin(height)), float(np.nanmax(height))]
    if scenario in ("hardware", "default"):
        phases = list(e.all_metrics(path, scenario).values())
        mean = lambda k: float(np.nanmean([p[k] for p in phases]))
        result.update(pitch_rms=mean("truth_pitch_rms"), yaw_err=mean("yaw_err_rms"),
                      speed_err=mean("truth_speed_err_rms"), wheel_tau=max(p["wheel_tau_rms"] for p in phases))
    if scenario == "straight":
        sel = (phase == 1) & (t > t[phase == 1][0] + 1.0) if (phase == 1).any() else phase == 1
        x, y = col("diag_truth_axle_x_m"), col("diag_truth_axle_y_m")
        if sel.any() and not result["fell"]:
            drive = phase == 1
            dt = float(np.median(np.diff(t)))
            turned = np.nancumsum(yaw[drive]) * dt
            result["straight"] = {"yaw_rate": float(np.nanmean(yaw[sel])), "x": float(x[-1] - x[0]),
                                  "turned": float(turned[-1]), "turned_first_s": float(turned[int(1.0 / dt)]),
                                  "y": float(y[-1] - y[0]), "speed": float(np.nanmean(speed[sel]))}
    if scenario == "turns":
        kept = {}
        for p, name in ((1, "left"), (3, "right"), (5, "left_driving"), (7, "right_driving")):
            sel = (phase == p) & (t > t[phase == p][0] + 1.0) if (phase == p).any() else phase == p
            if sel.any():
                kept[name] = [float(np.nanmean(yaw[sel])), float(np.nanmean(speed[sel])),
                              float(np.nanmean(pitch[sel])), float(np.nanmean(col("diag_truth_roll_rad")[sel]))]
        result["turns"] = kept
    return result


def span(values, fmt="{:.3f}"):
    values = [v for v in values if v is not None and not (isinstance(v, float) and math.isnan(v))]
    if not values:
        return "-"
    lo, hi = min(values), max(values)
    return fmt.format(lo) if fmt.format(lo) == fmt.format(hi) else f"{fmt.format(lo)} .. {fmt.format(hi)}"


def main():
    args = sys.argv[1:]
    dump = None
    if "--json" in args:
        i = args.index("--json")
        dump = Path(args[i + 1])
        del args[i:i + 2]
    jobs = [(spec, plant, profile, scenario) for spec in args for plant in ("mjcf", "fitted")
            for profile in PROFILES for scenario in SCENARIOS]
    with Pool(16) as pool:
        results = dict(zip(jobs, pool.map(one, jobs)))
    everything = {}
    for spec in args:
        mine = {k[1:]: v for k, v in results.items() if k[0] == spec}
        falls = [k for k, v in mine.items() if v["fell"]]
        print(f"{spec}: falls {len(falls)} of {len(mine)}" + "".join(f" ({' '.join(k)})" for k in falls))
        nominal = mine["mjcf", "nominal", "default"]
        every = list(mine.values())
        print(f"    standing pitch {nominal['stand_pitch']:+.3f} rad, deviation {nominal['stand_pitch_std']:.4f} "
              f"(MJCF, nominal); over the runs {span([v['stand_pitch'] for v in every], '{:+.3f}')}, "
              f"deviation {span([v['stand_pitch_std'] for v in every], '{:.4f}')}")
        moves = [x for v in every for x in v.get("move_split", [])]
        print(f"    stagger standing {span([v['stand_split'] for v in every], '{:+.3f}')} m, "
              f"moving {min(moves):+.3f} .. {max(moves):+.3f} m; height standing "
              f"{span([v['stand_height'] for v in every])} m")
        for scenario in LOW_PHASES:
            runs = [v for k, v in mine.items() if k[2] == scenario]
            print(f"    {scenario}: lowest height held {span([v['low_height'] for v in runs])} m; "
                  f"range reached {min(v['height_range'][0] for v in runs):.3f} .. "
                  f"{max(v['height_range'][1] for v in runs):.3f} m")
        for plant in ("fitted", "mjcf"):
            runs = [v for k, v in mine.items() if k[0] == plant and k[2] in ("hardware", "default")]
            print(f"    {plant}, hardware and default: pitch RMS {span([v['pitch_rms'] for v in runs])} rad, "
                  f"yaw error {span([v['yaw_err'] for v in runs])} rad/s, speed error "
                  f"{span([v['speed_err'] for v in runs])} m/s, worst wheel torque RMS "
                  f"{span([v['wheel_tau'] for v in runs], '{:.1f}')} Nm")
        for plant in ("fitted", "mjcf"):
            turns = [v["turns"] for k, v in mine.items() if k[0] == plant and k[2] == "turns" and not v["fell"]]
            for a, b in (("left", "right"), ("left_driving", "right_driving")):
                la = [abs(x[a][0]) for x in turns if a in x and b in x]
                lb = [abs(x[b][0]) for x in turns if a in x and b in x]
                diff = [abs(p - q) for p, q in zip(la, lb)]
                extra = ""
                if "driving" in a:
                    extra = (f"; speed {span([x[a][1] for x in turns if a in x], '{:.2f}')} / "
                             f"{span([x[b][1] for x in turns if b in x], '{:.2f}')} m/s")
                print(f"    {plant}, turn at 1.5 rad/s{' and 0.5 m/s' if 'driving' in a else ', standing'}: left "
                      f"{span(la, '{:.2f}')}, right {span(lb, '{:.2f}')} rad/s, left against right up to "
                      f"{max(diff) if diff else math.nan:.2f}{extra}")
        straight = {k[0]: [] for k in mine}
        for k, v in mine.items():
            if "straight" in v:
                straight[k[0]].append(v["straight"])
        for plant, runs in straight.items():
            if runs:
                print(f"    straight at 0.5 m/s for 8 s, nobody steering, {plant}: yaw rate "
                      f"{span([r['yaw_rate'] for r in runs], '{:+.3f}')} rad/s, heading turned "
                      f"{span([r['turned'] for r in runs], '{:+.2f}')} rad ("
                      f"{span([r['turned_first_s'] for r in runs], '{:+.2f}')} in the first second), ends "
                      f"{span([r['x'] for r in runs], '{:.2f}')} m ahead and "
                      f"{span([r['y'] for r in runs], '{:+.2f}')} m to the left, at "
                      f"{span([r['speed'] for r in runs], '{:.2f}')} m/s")
        everything[spec] = {" ".join(k): v for k, v in mine.items()}
    if dump:
        dump.write_text(json.dumps(everything, indent=1))


if __name__ == "__main__":
    main()
