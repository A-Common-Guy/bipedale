"""A strictly left-right equivariant actor (train.equivariant_actor).

The mirror loss (ppo.py, Mittal et al. 2024) asks the actor for
pi(M_o o) = M_a pi(o) and gets it approximately. Here it holds by
construction (Su et al. 2024, arXiv 2403.17320): with a network f and the
mirror maps M_o, M_a of env.py,

    a(o) = 1/2 (f(n(o)) + M_a f(M_o n(o))),

where n is the observation normaliser made symmetric: the statistics of the
data together with its mirror image, so that n(M_o o) = M_o n(o) and the
clip at +-10 commutes with the mirror. M_o and M_a are signed permutations
and involutions, so a(M_o o) = M_a a(o) to the last bit, whatever f is. In a
mirror-symmetric state (o = M_o o) the action is its own mirror image: no
yaw, no roll, no split.

The Gaussian's log-std is averaged over each mirrored pair of joints, so the
density is equivariant as well as the mean.

fold() writes a(o) as one plain MLP of twice the width behind one
normaliser, which is what export.build_onnx, export_ros.py and the C++
runtime read: nothing downstream knows the difference.
"""

from __future__ import annotations

import numpy as np


def mirror_maps(env) -> dict:
    """The environment's mirror as index and sign lists: (M_o o)_i = sign_i o_perm_i over the
    stacked actor observation, (M_a a)_j = a_perm_j."""
    frame = env.actor_layout.size
    perm = np.concatenate([np.asarray(env.actor_layout.perm) + k * frame for k in range(env.history)])
    sign = np.tile(np.asarray(env.actor_layout.sign), env.history)
    maps = {"obs_perm": [int(v) for v in perm], "obs_sign": [float(v) for v in sign],
            "action_perm": [int(v) for v in np.asarray(env.action_perm)]}
    check(maps)
    return maps


def check(maps: dict) -> None:
    """Raise unless the maps are involutions (what the exactness of the construction rests on)."""
    perm, sign, act = (np.asarray(maps[k]) for k in ("obs_perm", "obs_sign", "action_perm"))
    if not (np.array_equal(perm[perm], np.arange(perm.size)) and np.all(np.abs(sign) == 1.0)
            and np.all(sign * sign[perm] == 1.0) and np.array_equal(act[act], np.arange(act.size))):
        raise ValueError("the mirror maps are not involutions")


def symmetric_statistics(mean, var, perm, sign):
    """Mean and variance of the data together with its mirror image (numpy or jax arrays)."""
    second = var + mean ** 2
    sym_mean = 0.5 * (mean + sign * mean[perm])
    return sym_mean, 0.5 * (second + second[perm]) - sym_mean ** 2


def symmetric_log_std(log_std, action_perm):
    return 0.5 * (log_std + log_std[action_perm])


def fold(payload: dict, maps: dict) -> dict:
    """The checkpoint of an equivariant actor as that of a plain MLP computing the same
    function: the symmetric normaliser, and layers of twice the width whose two halves are
    the network on the observation and on its mirror image; the last layer averages them."""
    check(maps)
    perm, sign, act = (np.asarray(maps[k]) for k in ("obs_perm", "obs_sign", "action_perm"))
    norm = payload["actor_norm"]
    mean, var = symmetric_statistics(np.asarray(norm["mean"], np.float64), np.asarray(norm["var"], np.float64),
                                     perm, sign)
    layers = payload["params"]["actor"]["params"]
    names = sorted(layers, key=lambda n: int(n.split("_")[-1]))
    if len(names) < 2:
        raise ValueError("fold needs at least one hidden layer")
    folded = {}
    for i, name in enumerate(names):
        kernel, bias = np.asarray(layers[name]["kernel"], np.float32), np.asarray(layers[name]["bias"], np.float32)
        if i == 0:
            # (M x) W = x (M^T W): row j of M^T W is sign_j W[perm_j].
            kernel = np.concatenate([kernel, kernel[perm] * sign[:, None].astype(np.float32)], axis=1)
            bias = np.concatenate([bias, bias])
        elif i < len(names) - 1:
            zero = np.zeros_like(kernel)
            kernel = np.block([[kernel, zero], [zero, kernel]])
            bias = np.concatenate([bias, bias])
        else:
            kernel = 0.5 * np.concatenate([kernel, kernel[:, act]], axis=0)
            bias = 0.5 * (bias + bias[act])
        folded[name] = {"kernel": kernel.astype(np.float32), "bias": bias.astype(np.float32)}
    out = {**payload, "params": {**payload["params"], "actor": {**payload["params"]["actor"], "params": folded}},
           "actor_norm": {**norm, "mean": mean.astype(np.float32), "var": var.astype(np.float32)}}
    if "log_std" in payload["params"]:
        out["params"]["log_std"] = symmetric_log_std(np.asarray(payload["params"]["log_std"]), act)
    return out


def folded_payload(payload: dict, meta: dict) -> dict:
    """payload as export reads it: folded when the checkpoint's config has train.equivariant_actor."""
    if not meta["config"]["train"].get("equivariant_actor", False):
        return payload
    if "mirror" not in meta:
        raise ValueError("an equivariant actor's meta.json must hold its mirror maps (train.py writes them)")
    return fold(payload, meta["mirror"])
