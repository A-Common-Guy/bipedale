"""What quantising a policy for the microcontroller (firmware/) costs, in closed loop.

    cd sandro_rl && .cache/eval-venv/bin/python scripts/quantization_study.py           # everything
    ... scripts/quantization_study.py --policy flat_level_real --seeds 2 --jobs 8      # a part

The policy files of sandro_controllers/policies (what the robot and the firmware load) run in
evaluate.py's CPU MuJoCo loop with the network replaced by an emulation of integer inference:

  wN      weights rounded to N bits, one scale per layer; activations stay float
  wNr     the same with one scale per output row
  wNaM    weights N bits and every layer's input M bits (saturating at the range seen in a
          calibration run): what an all-integer kernel computes, with the sums exact
          (a 32/64-bit accumulator), the biases at accumulator precision and the ELU exact
          before its output is rounded (a lookup table)

Every scheme runs the same scenarios, latency profiles and seeds as the float policy. The seeds
(the IMU noise) give the float policy's own run-to-run spread, the yardstick for a difference.
Besides the run metrics, each run records the error of the quantised action against the float
action on the observations it actually visited.

Writes runs/quantization/results.json and summary.md.
"""
import argparse
import json
import math
import struct
import sys
import tempfile
import warnings
from multiprocessing import Pool
from pathlib import Path

import numpy as np

warnings.filterwarnings("ignore")

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
BINARIES = ROOT.parent / "ros2_ws" / "src" / "sandro_controllers" / "policies"
OUT = ROOT / "runs" / "quantization"

# The plant fitted to the robot's drive trains (scripts/routine_runs.py).
FITTED = {"wheel_lag": "0", "wheel_backlash": "0.000001", "rotor_inertia": "22", "gear_stiffness": "19",
          "gear_damping": "0.1", "tyre_torsion": "0.01", "wheel_friction": "0", "leg_armature": "22"}
PROFILES = ("nominal", "worst", "fitted")
# Policy -> its scenarios (evaluate.SCENARIOS).
POLICIES = {
    "flat_level_real": ("hardware", "default", "push"),
    "agile_terrain_v8": ("agile", "expressive", "push"),
    "agile_step_v2": ("agile", "jump", "push"),
}
SCHEMES = ("float", "w16", "w12", "w10", "w8", "w8r", "w6", "w6r", "w4r",
           "w16a16", "w8a16", "w8ra16", "w8a8", "w8ra8")
CALIBRATION_SEED = 100
METRICS = ("truth_pitch_rms", "vel_err_rms", "yaw_err_rms", "wheel_tau_rms", "leg_eff_rms")


def load_binary(path: Path) -> dict:
    """A SNDRMLP1 file (sandro_rl/export_ros.py, MlpPolicy::load)."""
    data = path.read_bytes()
    assert data[:8] == b"SNDRMLP1", path
    activation, layers, inputs, obs_clip, action_clip = struct.unpack_from("<IIIff", data, 8)
    assert activation == 0, "only ELU policies are emulated"
    offset = 28
    mean = np.frombuffer(data, "<f4", inputs, offset)
    std = np.frombuffer(data, "<f4", inputs, offset + 4 * inputs)
    offset += 8 * inputs
    net = {"mean": mean, "std": std, "obs_clip": obs_clip, "action_clip": action_clip, "layers": []}
    for _ in range(layers):
        n_in, n_out = struct.unpack_from("<II", data, offset)
        weight = np.frombuffer(data, "<f4", n_in * n_out, offset + 8).reshape(n_in, n_out).T
        bias = np.frombuffer(data, "<f4", n_out, offset + 8 + 4 * n_in * n_out)
        net["layers"].append((weight, bias))
        offset += 8 + 4 * (n_in * n_out + n_out)
    assert offset == len(data), path
    return net


def parse_scheme(name: str) -> tuple[int, bool, int]:
    """(weight bits, a scale per row, activation bits); 0 bits: float."""
    if name == "float":
        return 0, False, 0
    weights, _, activations = name[1:].partition("a")
    per_row = weights.endswith("r")
    return int(weights.rstrip("r")), per_row, int(activations or 0)


def quantise_weight(weight: np.ndarray, bits: int, per_row: bool) -> np.ndarray:
    levels = 2 ** (bits - 1) - 1
    peak = np.abs(weight).max(axis=1, keepdims=True) if per_row else np.abs(weight).max()
    scale = np.where(peak > 0, peak, 1.0) / levels
    return np.round(weight / scale) * scale


def quantise_activation(x: np.ndarray, low: float, high: float, bits: int) -> np.ndarray:
    step = (high - low) / (2 ** bits - 1)
    return low + np.round((np.clip(x, low, high) - low) / step) * step


def elu(x):
    return np.where(x > 0, x, np.expm1(np.minimum(x, 0)))


class Policy:
    """The float network (float32, as deployed) and beside it the quantised one; returns the
    quantised action and keeps the statistics of the difference."""

    def __init__(self, net: dict, scheme: str, ranges: list | None):
        self.net = net
        self.w_bits, per_row, self.a_bits = parse_scheme(scheme)
        self.float32 = [(w.astype(np.float32), b.astype(np.float32)) for w, b in net["layers"]]
        self.quantised = [(quantise_weight(w.astype(np.float64), self.w_bits, per_row), b.astype(np.float64))
                          for w, b in net["layers"]] if self.w_bits else None
        self.ranges = ranges
        self.seen = [[math.inf, -math.inf] for _ in net["layers"]]  # of each layer's input
        self.errors = []
        self.actions = []
        self.saturated = 0
        self.values = 0

    def _float(self, x):
        for k, (w, b) in enumerate(self.float32):
            self.seen[k][0] = min(self.seen[k][0], float(x.min()))
            self.seen[k][1] = max(self.seen[k][1], float(x.max()))
            x = w @ x + b
            if k + 1 < len(self.float32):
                x = elu(x).astype(np.float32)
        return np.clip(x, -self.net["action_clip"], self.net["action_clip"])

    def _quantised(self, x):
        for k, (w, b) in enumerate(self.quantised):
            if self.a_bits:
                low, high = self.ranges[k]
                self.saturated += int(np.count_nonzero((x < low) | (x > high)))
                self.values += x.size
                x = quantise_activation(x, low, high, self.a_bits)
            x = w @ x + b
            if k + 1 < len(self.quantised):
                x = elu(x)
        return np.clip(x, -self.net["action_clip"], self.net["action_clip"])

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        net = self.net
        x = np.clip((obs.astype(np.float32) - net["mean"]) / net["std"], -net["obs_clip"], net["obs_clip"])
        reference = self._float(x).astype(float)
        if self.quantised is None:
            return reference
        action = self._quantised(x.astype(np.float64))
        self.errors.append(action - reference)
        self.actions.append(reference)
        return action

    def summary(self) -> dict:
        out = {"ranges": self.seen}
        if self.errors:
            error, action = np.array(self.errors), np.array(self.actions)
            out.update(action_err_rms=float(np.sqrt(np.mean(error ** 2))),
                       action_err_max=float(np.abs(error).max()),
                       action_rms=float(np.sqrt(np.mean(action ** 2))),
                       saturated=self.saturated / max(self.values, 1))
        return out


def one_run(job: dict) -> dict:
    """One evaluate.run with the network of `job`; the metrics averaged over the phases."""
    from sandro_rl import evaluate
    policy_holder = {}

    def make(_path):
        policy_holder["p"] = Policy(load_binary(BINARIES / f"{job['policy']}.bin"), job["scheme"],
                                    job.get("ranges"))
        return policy_holder["p"]

    evaluate.OnnxPolicy = make
    sim = FITTED if job["profile"] == "fitted" else evaluate.PROFILES[job["profile"]]
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "run.csv"
        code, _ = evaluate.run(ROOT / "policies" / job["policy"], job["scenario"], dict(sim), path,
                               seed=job["seed"])
        phases = evaluate.all_metrics(path, job["scenario"]) if code in (0, 3) else {}
        ringing = evaluate.ringing(path)
    result = {k: v for k, v in job.items() if k != "ranges"}
    result["fell"] = code == 3
    for key in METRICS:
        values = [m[key] for m in phases.values() if key in m and math.isfinite(m[key])]
        result[key] = float(np.mean(values)) if values else math.nan
    result["wheel_band"] = max(ringing["right"]["band"], ringing["left"]["band"])
    result.update(policy_holder["p"].summary())
    return result


def check_against_onnx(policy: str) -> float:
    """The emulation's float path against onnxruntime on the exported policy.onnx."""
    import onnxruntime as ort
    net = load_binary(BINARIES / f"{policy}.bin")
    session = ort.InferenceSession(str(ROOT / "policies" / policy / "policy.onnx"),
                                   providers=["CPUExecutionProvider"])
    mine = Policy(net, "float", None)
    rng = np.random.default_rng(0)
    worst = 0.0
    for _ in range(32):
        obs = (net["mean"] + net["std"] * rng.normal(size=net["mean"].size)).astype(np.float32)
        worst = max(worst, float(np.abs(mine(obs) - session.run(None, {"obs": obs[None]})[0][0]).max()))
    return worst


def table(results: list[dict], policies, schemes) -> str:
    lines = []
    for policy in policies:
        rows = [r for r in results if r["policy"] == policy]
        if not rows:
            continue
        lines += [f"\n### {policy}\n",
                  "Mean over the runs; in brackets the largest change against the float run of the same "
                  "scenario, profile and seed, in units of the float policy's spread over the seeds.\n",
                  "| scheme | falls | action error RMS (max) | pitch RMS (rad) | speed error (m/s) | "
                  "yaw error (rad/s) | wheel torque (Nm) | leg torque (Nm) | 5-15 Hz share |",
                  "|---|---|---|---|---|---|---|---|---|"]
        keys = (*METRICS, "wheel_band")
        reference = {(r["scenario"], r["profile"], r["seed"]): r for r in rows if r["scheme"] == "float"}
        spread = {}
        for (scenario, profile, _), _r in reference.items():
            group = [r for (s, p, _), r in reference.items() if (s, p) == (scenario, profile)]
            spread[scenario, profile] = {k: float(np.nanstd([g[k] for g in group])) for k in keys}
        for scheme in schemes:
            runs = [r for r in rows if r["scheme"] == scheme]
            if not runs:
                continue
            cells = [f"{sum(r['fell'] for r in runs)}/{len(runs)}"]
            if scheme == "float":
                cells.append("-")
            else:
                cells.append(f"{np.mean([r['action_err_rms'] for r in runs]):.1e} "
                             f"({max(r['action_err_max'] for r in runs):.1e})")
            for key in keys:
                mean = np.nanmean([r[key] for r in runs])
                if scheme == "float":
                    typical = np.mean([s[key] for s in spread.values()])
                    cells.append(f"{mean:.4f} (±{typical:.4f})")
                    continue
                shifts = []
                for r in runs:
                    base = reference.get((r["scenario"], r["profile"], r["seed"]))
                    sigma = spread[r["scenario"], r["profile"]][key]
                    if base and not r["fell"] and not base["fell"] and sigma > 0:
                        shifts.append(abs(r[key] - base[key]) / sigma)
                cells.append(f"{mean:.4f} ({max(shifts):.1f}σ)" if shifts else f"{mean:.4f}")
            lines.append(f"| {scheme} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--policy", nargs="*", default=list(POLICIES), choices=list(POLICIES))
    parser.add_argument("--scheme", nargs="*", default=list(SCHEMES))
    parser.add_argument("--seeds", type=int, default=4)
    parser.add_argument("--jobs", type=int, default=8,
                        help="processes; each takes about 1.2 GB")
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    for policy in args.policy:
        print(f"{policy}: float emulation against policy.onnx, max |difference| {check_against_onnx(policy):.1e}")

    cases = [(p, s, profile) for p in args.policy for s in POLICIES[p] for profile in PROFILES]
    with Pool(args.jobs, maxtasksperchild=20) as pool:
        calibration = pool.map(one_run, [dict(policy=p, scenario=s, profile=profile, seed=CALIBRATION_SEED,
                                              scheme="float") for p, s, profile in cases])
        ranges = {}
        for policy in args.policy:
            seen = np.array([r["ranges"] for r in calibration if r["policy"] == policy])
            ranges[policy] = [[float(seen[:, k, 0].min()), float(seen[:, k, 1].max())]
                              for k in range(seen.shape[1])]
            print(f"{policy}: layer input ranges {[[round(v, 2) for v in r] for r in ranges[policy]]}")
        jobs = [dict(policy=p, scenario=s, profile=profile, seed=seed, scheme=scheme, ranges=ranges[p])
                for p, s, profile in cases for seed in range(1, args.seeds + 1) for scheme in args.scheme]
        results = []
        for n, result in enumerate(pool.imap_unordered(one_run, jobs), 1):
            results.append(result)
            if n % 50 == 0 or n == len(jobs):
                print(f"{n}/{len(jobs)} runs", flush=True)
    for r in results:
        r.pop("ranges", None)
    (OUT / "results.json").write_text(json.dumps({"ranges": ranges, "runs": results}, indent=1))
    text = table(results, args.policy, args.scheme)
    (OUT / "summary.md").write_text(text + "\n")
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
