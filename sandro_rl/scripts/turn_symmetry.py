"""Does a policy turn left as it turns right? The same turn asked both ways (1.5 rad/s for 3 s,
standing and at 0.5 m/s), on the MJCF and the fitted plant, three latency profiles, and each
run made twice, once with the left turns first and once as its mirror image with the right
turns first (12 runs per policy), so that a left turn is laid in time over the right turn
that has the same history (docs/DESIGN.md 34).

    cd sandro_rl && uv run python scripts/turn_symmetry.py policies/agile_terrain_v6 policies/agile_terrain_v9

Per policy and plant, standing and driving: the yaw rate kept to the left and to the right (the
last 2 s); the RMS of the difference between the two mirrored turns' yaw rates over the whole 3 s, the start
included (0 for a mirror-symmetric robot under a mirror-symmetric policy); when each first reaches 90 % of the
rate asked; the forward speed and the roll kept each way; and the yaw rate standing with the
stick centred. The model is not mirror-symmetric (section 32), so a strictly equivariant policy
does not give zeros here: what is left is the model's share.
"""
import csv
import sys
import warnings
from multiprocessing import Pool
from pathlib import Path

import numpy as np

warnings.filterwarnings("ignore")
sys.path.insert(0, str(Path(__file__).parent))
from manners_runs import FITTED, PROFILES, TURNS  # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "runs" / "turn_symmetry"
RATE = 1.5


def one(job):
    from sandro_rl import evaluate as e
    policy, plant, profile, order = job
    flip = lambda ph: ",".join(v if i != 2 else str(-float(v)) for i, v in enumerate(ph.split(",")))
    e.SCENARIOS["turns"] = TURNS if order == "left" else [flip(ph) for ph in TURNS]
    OUT.mkdir(parents=True, exist_ok=True)
    sim = {**e.PROFILES[profile], **(FITTED if plant == "fitted" else {})}
    code, path = e.run(Path(policy), "turns", sim, OUT / f"{Path(policy).name}_{plant}_{profile}_{order}.csv")
    rows = [r for r in csv.DictReader(open(path)) if r["stream"] == "diag"]
    col = lambda k: np.array([float(r[k] or "nan") for r in rows])
    t, phase, yaw = col("t_s"), col("phase"), col("diag_truth_yaw_rate_rad_s")
    speed, roll = col("diag_truth_forward_m_s"), col("diag_truth_roll_rad")
    dt = float(np.median(np.diff(t)))
    n = int(3.0 / dt) - 1
    # Signs as if every turn were to the left: yaw rate and roll of a right turn negated.
    result = {"fell": code == 3, "creep": float(np.nanmean(yaw[(phase == 0) & (t > 1.0)])), "dt": dt}
    first = 1.0 if order == "left" else -1.0
    for slot, sign in ((1, first), (3, -first), (5, first), (7, -first)):
        sel = phase == slot
        if sel.sum() >= n:
            result[slot] = {"side": "left" if sign > 0 else "right", "yaw": sign * yaw[sel][:n],
                            "speed": speed[sel][:n], "roll": sign * roll[sel][:n]}
    return result


def pairs(a, b, slots):
    """The two mirrored runs' turns of the same place in the sequence, as (left, right)."""
    out = []
    for slot in slots:
        if slot in a and slot in b:
            out.append((a[slot], b[slot]) if a[slot]["side"] == "left" else (b[slot], a[slot]))
    return out


def span(values, fmt="{:.3f}"):
    lo, hi = np.nanmin(values), np.nanmax(values)
    return fmt.format(lo) if fmt.format(lo) == fmt.format(hi) else f"{fmt.format(lo)} .. {fmt.format(hi)}"


def main():
    policies = sys.argv[1:]
    jobs = [(p, plant, profile, order) for p in policies for plant in ("mjcf", "fitted") for profile in PROFILES
            for order in ("left", "right")]
    with Pool(16) as pool:
        results = dict(zip(jobs, pool.map(one, jobs)))
    for p in policies:
        print(f"{p}: falls {sum(results[k]['fell'] for k in jobs if k[0] == p)} of 12")
        for plant in ("fitted", "mjcf"):
            runs = [(results[p, plant, profile, "left"], results[p, plant, profile, "right"]) for profile in PROFILES]
            print(f"    {plant}: stick centred, standing {span([r['creep'] for pair in runs for r in pair], '{:+.4f}')} rad/s")
            for name, slots in (("standing", (1, 3)), ("driving", (5, 7))):
                ps = [(l, r, a["dt"]) for a, b in runs for l, r in pairs(a, b, slots)]
                if not ps:
                    continue
                tail = lambda x, dt: float(np.nanmean(x[int(1.0 / dt):]))
                reach = lambda w, dt: float(np.argmax(w >= 0.9 * RATE) * dt) if (w >= 0.9 * RATE).any() else float("nan")
                left, right = [tail(l["yaw"], dt) for l, r, dt in ps], [tail(r["yaw"], dt) for l, r, dt in ps]
                print(f"    {plant}, {name}: left {span(left, '{:.2f}')}, right {span(right, '{:.2f}')} rad/s, left minus right "
                      f"{span(np.array(left) - np.array(right), '{:+.3f}')}; RMS of the difference over the 3 s "
                      f"{span([np.sqrt(np.nanmean((l['yaw'] - r['yaw']) ** 2)) for l, r, dt in ps])} rad/s; 90 % after "
                      f"{span([reach(l['yaw'], dt) for l, r, dt in ps], '{:.2f}')} / {span([reach(r['yaw'], dt) for l, r, dt in ps], '{:.2f}')} s; "
                      f"speed {span([tail(l['speed'], dt) for l, r, dt in ps], '{:.2f}')} / {span([tail(r['speed'], dt) for l, r, dt in ps], '{:.2f}')} m/s; "
                      f"roll into the turn {span([tail(l['roll'], dt) for l, r, dt in ps], '{:+.3f}')} / {span([tail(r['roll'], dt) for l, r, dt in ps], '{:+.3f}')} rad")


if __name__ == "__main__":
    main()
