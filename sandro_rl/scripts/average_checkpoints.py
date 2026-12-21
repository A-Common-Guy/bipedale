"""The mean of a run's checkpoints as one policy (stochastic weight averaging, Izmailov et al.
2018, arXiv 1803.05407): every weight and bias averaged over the checkpoints given, the
observation normalisers as those of the checkpoints' data pooled. Tried in docs/DESIGN.md 37
against the differences between checkpoints 100 iterations apart.

    cd sandro_rl && uv run python scripts/average_checkpoints.py runs/agile_v11_a 300 400 500 600 --out runs/agile_v11_a_avg

Writes OUT/checkpoint.msgpack and OUT/meta.json (the run's, with "averaged": the iterations)
and exports it. Nothing is trained: the mean of networks is not the mean of their actions, so
the result is a new policy to be measured, not a summary of the others.
"""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def pooled(norms: list) -> dict:
    """Mean and variance of the checkpoints' data pooled with equal weights; the last count."""
    means = np.stack([np.asarray(n["mean"], np.float64) for n in norms])
    second = np.stack([np.asarray(n["var"], np.float64) for n in norms]) + means ** 2
    mean = means.mean(0)
    return {"mean": mean.astype(np.float32), "var": (second.mean(0) - mean ** 2).astype(np.float32),
            "count": np.asarray(norms[-1]["count"])}


def mean_tree(trees: list):
    if isinstance(trees[0], dict):
        return {k: mean_tree([t[k] for t in trees]) for k in trees[0]}
    return np.mean(np.stack([np.asarray(t, np.float64) for t in trees]), 0).astype(np.float32)


def average(payloads: list) -> dict:
    """One checkpoint payload from several of the same network."""
    return {**payloads[-1], "params": mean_tree([p["params"] for p in payloads]),
            **{k: pooled([p[k] for p in payloads]) for k in ("actor_norm", "critic_norm") if k in payloads[-1]}}


def main():
    from flax import serialization
    args = sys.argv[1:]
    out = ROOT / args[args.index("--out") + 1]
    del args[args.index("--out"):args.index("--out") + 2]
    run, iterations = ROOT / args[0], [int(a) for a in args[1:]]
    payloads = [serialization.msgpack_restore((run / f"checkpoint_{it:05d}.msgpack").read_bytes()) for it in iterations]
    out.mkdir(parents=True, exist_ok=True)
    (out / "checkpoint.msgpack").write_bytes(serialization.msgpack_serialize(average(payloads)))
    meta = json.loads((run / "meta.json").read_text())
    (out / "meta.json").write_text(json.dumps({**meta, "averaged": {"run": args[0], "iterations": iterations}}, indent=1))
    subprocess.run([sys.executable, "-m", "sandro_rl.export", str(out.relative_to(ROOT))], cwd=ROOT, check=True)


if __name__ == "__main__":
    main()
