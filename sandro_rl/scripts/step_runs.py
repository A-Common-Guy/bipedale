"""What a stepping policy (commands.gait, configs/fun_step.yaml; docs/DESIGN.md 38) does, from
the simulation's contact forces. The MJCF and the fitted plant, three latency profiles, three
seeds (18 runs) per line.

    cd sandro_rl && uv run python scripts/step_runs.py runs/fun_step_a
    ... --rate 2 --lift 0.03      the step input held (cycles per second, m; default 2 and 0.03)
    ... --sweep                   every rate and lift of the table below instead of one
    ... --lock KD                 while stepping both wheels held at zero speed with KD Nm s/rad (walking?)
    ... --ledge                   single ledges of 3 to 8 cm, up and down, instead of the flat floor
    ... --steps                   the steps course (planks of 3, 4, 5, 6 cm and the 6 cm curb)
    ... --speed 0.4               the forward speed asked at a ledge or on the course (default 0.4)
    ... --over 0.03               at a ledge: the lift asked is the ledge's height plus this (m)
    ... --video                   one run's video per line into runs/step_videos/
    POLICY:KEY=VALUE[,KEY=VALUE]  per policy: split=0.08 (the roll stick held, m), rate=0 (no step
                                  input: a policy without a gait clock), reflex=off or reflex=JSON
                                  (SANDRO_REFLEX), step_reflex=JSON (SANDRO_STEP_REFLEX: the edge
                                  reflex's trigger holds the step input; ";" for "," inside the JSON),
                                  operator={} (SANDRO_STEP_OPERATOR: the step input held at a ledge as
                                  in training, with rate=0 for none elsewhere),
                                  stride=0.08;0.1 (SANDRO_STEP_STRIDE: a split of that many m asked with
                                  the clock, the command that many cycles ahead of it),
                                  lift=0.08, any evaluator option (wheel_speed_limit=19.5)

Flat floor, per phase (standing; 0.3 m/s; 0.5 m/s; turning at 1 rad/s; standing with shoves of
12 N fore and aft and 6 N from each side, 0.1 s each), over the time the step input is held:
  - falls;
  - the share of the time on one tyre alone (the other carrying under 1 N and 5 mm clear), on
    both, on none (a hop), and with any other part of the robot on the ground;
  - per swing window of the clock: the share of it the swinging tyre is really off the floor
    with the other loaded, the windows with none of it (a shuffle), the lift reached against
    the lift asked;
  - progress per cycle, sideways drift and heading change over the phase;
  - roll and pitch swing, the lowest knee hinge above the ground;
  - the drives: the leg drives' peak torque and speed, the wheel drives' peak speed (the
    rotor's where a gear is modelled), the largest force on a tyre (landings, and a ledge's
    face) against the robot's weight.
On a ledge or the course: runs with both tyres on top, down the far side, and standing at the
end (no fall, within 0.5 rad of upright and on the tyres alone for the last second).
A tyre that never unloads is a shuffle, both unloaded a hop, another part on the ground a prop.
"""
import json
import os
import sys
import warnings
from multiprocessing import Pool
from pathlib import Path

import numpy as np

warnings.filterwarnings("ignore")

FITTED = {"wheel_lag": "0", "wheel_backlash": "0.000001", "rotor_inertia": "22", "gear_stiffness": "19",
          "gear_damping": "0.1", "tyre_torsion": "0.01", "wheel_friction": "0", "leg_armature": "22"}
OUT = Path(__file__).resolve().parents[1] / "runs" / "step_runs"
VIDEOS = Path(__file__).resolve().parents[1] / "runs" / "step_videos"
FLAT = ("standing", "0.3 m/s", "0.5 m/s", "turning", "shoved")
SWEEP = [(1.0, 0.03), (1.5, 0.03), (2.0, 0.015), (2.0, 0.03), (2.0, 0.05), (2.5, 0.03), (3.0, 0.03)]
LEDGES_M = (0.03, 0.04, 0.05, 0.06, 0.07, 0.08)
LEDGE_AT, LEDGE_TOP = 1.0, 1.0          # the up face's distance from the start and the top's length, m
LOADED_N, UNLOADED_N, CLEAR_M = 5.0, 1.0, 0.005
WEIGHT_N = 48.3


def flat_scenario(rate, lift):
    hold = f"0,0,0,{rate},{lift}"       # height rate, roll, jump, step rate, step lift
    return (["2,0,0", f"6,0,0,{hold}", "1.5,0,0", f"6,0.3,0,{hold}", "1.5,0,0", f"6,0.5,0,{hold}", "1.5,0,0",
             f"6,0,1.0,{hold}", "1.5,0,0", f"8,0,0,{hold}", "2,0,0"],
            # During the last stepping phase (from 32 s): fore, aft, from the right, from the left.
            ["33,12,0.1", "34.5,-12,0.1", "36,0,0.1,6", "37.5,0,0.1,-6"])


def parse(spec):
    policy, _, rest = spec.partition(":")
    return policy, (dict(kv.split("=", 1) for kv in rest.split(",")) if rest else {})


def one(job):
    from sandro_rl import evaluate as e
    spec, plant, profile, seed, kind, rate, lift, speed, lock, video = job
    policy, extra = parse(spec)
    extra = dict(extra)
    split = extra.pop("split", "0")
    rate = float(extra.pop("rate", rate))
    lift = float(extra.pop("lift", lift))
    if "reflex" in extra:
        os.environ["SANDRO_REFLEX"] = extra.pop("reflex").replace(";", ",")
    else:
        os.environ.pop("SANDRO_REFLEX", None)
    if "operator" in extra:
        os.environ["SANDRO_STEP_OPERATOR"] = extra.pop("operator").replace(";", ",")
    else:
        os.environ.pop("SANDRO_STEP_OPERATOR", None)
    if "stride" in extra:
        os.environ["SANDRO_STEP_STRIDE"] = extra.pop("stride").replace(";", ",")
    else:
        os.environ.pop("SANDRO_STEP_STRIDE", None)
    if "step_reflex" in extra:
        os.environ["SANDRO_STEP_REFLEX"] = extra.pop("step_reflex").replace(";", ",")
    else:
        os.environ.pop("SANDRO_STEP_REFLEX", None)
    if lock:
        os.environ["SANDRO_WHEEL_LOCK"] = str(lock)
    else:
        os.environ.pop("SANDRO_WHEEL_LOCK", None)
    sim = {**e.PROFILES[profile], **(FITTED if plant else {}), **extra}
    hold = f"0,{split},0,{rate},{lift}"
    course, heading = False, 0.0
    if kind == "flat":
        e.SCENARIOS["step"], e.closed_loop.SCENARIO_PUSHES["step"] = flat_scenario(rate, lift)
    elif kind == "steps":
        e.SCENARIOS["step"] = ["2,0,0", f"{7.0 / speed:.1f},{speed},0,{hold}", "3,0,0"]
        e.closed_loop.SCENARIO_PUSHES["step"] = []
        course, heading = "steps", 2.0
    else:
        height = float(kind)
        name = f"ledge{round(1000 * height)}"
        e.COURSES[name] = ([], {"distance_m": LEDGE_AT + 0.5 * LEDGE_TOP, "height_m": height, "slope_deg": 85.0,
                                "plateau_m": LEDGE_TOP, "width_m": 1.6})
        e.SCENARIOS["step"] = ["2,0,0", f"{4.0 / speed:.1f},{speed},0,{hold}", "3,0,0"]
        e.closed_loop.SCENARIO_PUSHES["step"] = []
        course, heading = name, 2.0
    OUT.mkdir(parents=True, exist_ok=True)
    out = OUT / f"{Path(policy).name}_{os.getpid()}.csv"
    e.STEP_LOG = []
    code, path = e.run(Path(policy), "step", sim, out, seed=seed, course=course, heading_hold=heading,
                       video=Path(video) if video else None)
    Path(path).unlink(missing_ok=True)
    log = e.STEP_LOG
    e.STEP_LOG = None
    keys = [k for k in log[0] if k != "fallen"]
    data = {k: np.array([row[k] for row in log]) for k in keys}
    data["fell"] = code == 3
    return summarise(data, kind, rate, lift)


def contact_shares(d, mask):
    """Shares of the masked samples: one tyre alone, both, none, another part on the ground."""
    f, clear = d["force"][mask], d["clearance"][mask]
    loaded, off = f[:, :2] > LOADED_N, (f[:, :2] < UNLOADED_N) & (clear > CLEAR_M)
    single = (loaded[:, 0] & off[:, 1]) | (loaded[:, 1] & off[:, 0])
    return {"single": float(single.mean()), "both": float((loaded[:, 0] & loaded[:, 1]).mean()),
            "none": float((~loaded[:, 0] & ~loaded[:, 1]).mean()), "other": float((f[:, 2] > 0.5).mean())}


def swing_windows(d, mask, lift):
    """Per swing window of the clock inside the mask: (share of it really in single support,
    the lift reached / the lift asked)."""
    from sandro_rl import gait
    cfg = gait.settings({"rate_hz": [1, 3], "lift_m": [0.01, 0.05]})
    out = []
    for tyre in (0, 1):
        swing = np.array([gait.windows(p, cfg)[0][tyre] for p in d["gait_phase"]]) > 0
        swing &= mask & (d["gait_rate"] > 0)
        edges = np.flatnonzero(np.diff(np.concatenate([[0], swing.astype(int), [0]])))
        for a, b in zip(edges[::2], edges[1::2]):
            if b - a < 3:
                continue
            f, clear = d["force"][a:b], d["clearance"][a:b, tyre]
            real = (f[:, tyre] < UNLOADED_N) & (clear > CLEAR_M) & (f[:, 1 - tyre] > LOADED_N)
            out.append((float(real.mean()), float(clear.max()) / lift))
    return out


def summarise(d, kind, rate, lift):
    stepping = d["gait_rate"] > 0
    result = {"fell": bool(d["fell"]), "fell_phase": int(d["phase"][-1]) if d["fell"] else -1, "phases": {}}
    legs = [0, 1, 3, 4]
    wheels = [2, 5]
    if kind == "flat":
        phases = dict(zip((1, 3, 5, 7, 9), FLAT))
    else:
        phases = {1: "course"}
    for index, name in phases.items():
        mask = d["phase"] == index
        if mask.sum() < 30:
            continue
        on = mask & stepping if stepping.any() else mask
        t = d["t"][mask]
        seconds = t[-1] - t[0]
        heading = d["yaw"][mask][0]
        along = np.array([np.cos(heading), np.sin(heading)])
        travel = d["axle"][mask][:, :2] - d["axle"][mask][0, :2]
        yaw = np.unwrap(d["yaw"][mask])
        entry = {
            "seconds": float(seconds), **contact_shares(d, on),
            "windows": swing_windows(d, mask, lift) if stepping.any() else [],
            "forward_m": float(travel[-1] @ along), "sideways_m": float(travel[-1] @ np.array([-along[1], along[0]])),
            "yaw_rad": float(yaw[-1] - yaw[0]),
            "roll": float(np.abs(d["roll"][on]).max()), "roll_swing": float(np.ptp(d["roll"][on])),
            "pitch_swing": float(np.ptp(d["pitch"][on])),
            "knee": float(d["knee"][on].min()),
            "leg_torque": float(d["torque_peak"][on][:, legs].max()),
            "wheel_torque": float(d["torque_peak"][on][:, wheels].max()),
            "leg_speed": float(d["speed_peak"][on][:, legs].max()),
            "wheel_speed": float(d["speed_peak"][on][:, wheels].max()),
            "tyre_force": float(d["force_peak"][on][:, :2].max()),
            "cycles": float(rate * seconds),
        }
        result["phases"][name] = entry
    if kind != "flat":
        # Where each tyre got to, along the course (the start heading is +x).
        x = d["wheel_xy"][:, :, 0]
        # Standing at the end: no fall, within 0.5 rad of upright and on its tyres alone for
        # the last second (a robot leaning on a ledge is under the evaluator's fall angle).
        last = d["t"] > d["t"][-1] - 1.0
        upright = (not d["fell"]) and float(d["tilt"][last].max()) < 0.5 and float(d["force"][last][:, 2].max()) < 0.5
        if kind == "steps":
            from sandro_rl import evaluate as e
            planks, hill = e.COURSES["steps"]
            marks = [p[0] + 0.1 for p in planks] + [hill["distance_m"]]
            result["over"] = [bool(np.any(np.min(x, axis=1) > mark + 0.07)) for mark in marks]
        else:
            up, down = LEDGE_AT, LEDGE_AT + LEDGE_TOP
            result["up"] = bool(np.any((np.min(x, axis=1) > up + 0.08) & (np.max(d["clearance"], axis=1) < 0.03)
                                       & (np.min(d["axle_z"], axis=1) > float(kind) + 0.04)))
            result["over"] = [bool(np.any(np.min(x, axis=1) > down + 0.12))]
        result["upright"] = bool(upright)
        result["reflex"] = float(d["reflex"].max())
    return result


def spread(values, digits=2):
    values = sorted(values)
    if not values:
        return "-"
    return f"{values[0]:.{digits}f} .. {values[len(values) // 2]:.{digits}f} .. {values[-1]:.{digits}f}"


def report_flat(spec, rate, lift, results):
    falls = sum(r["fell"] for r in results)
    where = [FLAT[(r["fell_phase"] - 1) // 2] if r["fell_phase"] % 2 else "between" for r in results if r["fell"]]
    print(f"{spec}  rate {rate:g} Hz, lift {100 * lift:g} cm: falls {falls} of {len(results)}"
          + (f" ({', '.join(sorted(set(where)))})" if where else ""))
    summary = {"falls": falls, "runs": len(results), "phases": {}}
    for name in FLAT:
        rows = [r["phases"][name] for r in results if name in r["phases"] and r["phases"][name]["seconds"] > 3.0]
        if not rows:
            print(f"    {name:9s} no run got through it")
            continue
        mean = lambda k: float(np.mean([r[k] for r in rows]))
        peak = lambda k: float(np.max([r[k] for r in rows]))
        windows = [w for r in rows for w in r["windows"]]
        real = [w[0] for w in windows]
        reached = [w[1] for w in windows]
        shuffled = float(np.mean([w == 0.0 for w in real])) if real else float("nan")
        cycles = float(np.mean([r["cycles"] for r in rows]))
        line = {"single": mean("single"), "both": mean("both"), "none": mean("none"), "other": peak("other"),
                "window_single": float(np.median(real)) if real else float("nan"), "shuffled": shuffled,
                "lift_reached": float(np.median(reached)) if reached else float("nan"),
                "forward_per_cycle_m": mean("forward_m") / max(cycles, 1e-9),
                "sideways_m": float(np.max(np.abs([r["sideways_m"] for r in rows]))),
                "yaw_rad": float(np.max(np.abs([r["yaw_rad"] for r in rows]))),
                "roll": peak("roll"), "pitch_swing": peak("pitch_swing"), "knee": float(np.min([r["knee"] for r in rows])),
                "leg_torque": peak("leg_torque"), "leg_speed": peak("leg_speed"), "wheel_speed": peak("wheel_speed"),
                "wheel_torque": peak("wheel_torque"), "tyre_force": peak("tyre_force"), "runs": len(rows)}
        summary["phases"][name] = line
        print(f"    {name:9s} ({len(rows):2d} runs) one tyre {100 * line['single']:3.0f} %, both {100 * line['both']:3.0f} %, "
              f"none {100 * line['none']:3.0f} %, another part {100 * line['other']:.1f} % | per swing window: "
              f"single support {spread(real)} of it, none of it in {100 * shuffled:.0f} % of the windows, "
              f"lift reached / asked {spread(reached)}")
        print(f"              forward {100 * line['forward_per_cycle_m']:+.1f} cm per cycle, sideways up to "
              f"{line['sideways_m']:.2f} m, heading up to {line['yaw_rad']:.2f} rad | roll up to {line['roll']:.2f} rad, "
              f"pitch swing {line['pitch_swing']:.2f} rad, lowest knee {1000 * line['knee']:.0f} mm | legs "
              f"{line['leg_torque']:.1f} Nm, {line['leg_speed']:.1f} rad/s; wheels {line['wheel_torque']:.1f} Nm, "
              f"{line['wheel_speed']:.1f} rad/s; tyre force {line['tyre_force']:.0f} N "
              f"({line['tyre_force'] / WEIGHT_N:.1f} x the weight)")
    return summary


def report_course(spec, kind, results):
    upright = sum(r["upright"] for r in results)
    rows = [r["phases"]["course"] for r in results if "course" in r["phases"]]
    peak = lambda k: float(np.max([r[k] for r in rows])) if rows else float("nan")
    shares = {k: float(np.mean([r[k] for r in rows])) for k in ("single", "both", "none", "other")} if rows else {}
    if kind == "steps":
        marks = np.array([r["over"] for r in results])
        cells = ", ".join(f"{name} {int(marks[:, i].sum())}" for i, name in enumerate(("3 cm", "4 cm", "5 cm", "6 cm", "curb")))
        print(f"{spec:44s} steps course: standing at the end {upright:2d} of {len(results)}; both tyres over {cells}; "
              f"standing and over the 6 cm plank {sum(r['upright'] and r['over'][3] for r in results)}")
        return {"upright": upright, "over": marks.sum(axis=0).tolist(), **shares}
    up = sum(r["up"] for r in results)
    over = sum(r["over"][0] for r in results)
    both = sum(r["upright"] and r["over"][0] for r in results)
    print(f"{spec:44s} ledge {100 * float(kind):.0f} cm: both tyres on top {up:2d}, down the far side {over:2d}, "
          f"that and standing at the end {both:2d}, standing {upright:2d} of {len(results)} | one tyre "
          f"{100 * shares.get('single', 0):.0f} %, none {100 * shares.get('none', 0):.0f} %, another part "
          f"{100 * shares.get('other', 0):.1f} % | legs {peak('leg_torque'):.1f} Nm, wheels {peak('wheel_speed'):.1f} rad/s, "
          f"tyre force {peak('tyre_force'):.0f} N, lowest knee {1000 * float(np.min([r['knee'] for r in rows])) if rows else 0:.0f} mm")
    return {"up": up, "over": over, "over_upright": both, "upright": upright, **shares,
            "tyre_force": peak("tyre_force"), "leg_torque": peak("leg_torque")}


def main():
    args = sys.argv[1:]

    def take(flag, default, cast=float):
        if flag in args:
            i = args.index(flag)
            value = cast(args[i + 1])
            del args[i:i + 2]
            return value
        return default

    rate, lift = take("--rate", 2.0), take("--lift", 0.03)
    speed, lock = take("--speed", 0.4), take("--lock", 0.0)
    over = take("--over", None)
    save = take("--json", "", str)
    flags = {f: f in args for f in ("--sweep", "--ledge", "--steps", "--video")}
    args = [a for a in args if a not in flags]
    kinds = [f"{h:g}" for h in LEDGES_M] if flags["--ledge"] else ["steps"] if flags["--steps"] else ["flat"]
    table = SWEEP if flags["--sweep"] else [(rate, lift)]
    everything = {}
    for spec in args:
        for kind in kinds:
            for r, l in table:
                if over is not None and flags["--ledge"]:
                    l = float(kind) + over          # the lift asked: this much more than the ledge
                jobs = [(spec, plant, profile, seed, kind, r, l, speed, lock, "") for plant in (0, 1)
                        for profile in ("nominal", "spi_slow", "mit") for seed in (1, 2, 3)]
                if flags["--video"]:
                    VIDEOS.mkdir(parents=True, exist_ok=True)
                    name = f"{Path(parse(spec)[0]).name}_{kind}_{r:g}hz.mp4".replace("flat_", "")
                    jobs[9] = (*jobs[9][:-1], str(VIDEOS / name))       # the fitted plant, nominal, seed 1
                with Pool(14, maxtasksperchild=1) as pool:
                    results = pool.map(one, jobs, chunksize=1)
                key = f"{spec} {kind} {r:g} {l:g}"
                everything[key] = (report_flat(spec, r, l, results) if kind == "flat"
                                   else report_course(spec, kind, results))
    if save:
        Path(save).write_text(json.dumps(everything, indent=1))


if __name__ == "__main__":
    main()
