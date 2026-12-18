"""A Lipschitz-constrained policy: a gradient penalty on the actor (Chen et al. 2024,
"Learning Smooth Humanoid Locomotion", arXiv 2410.11825), as a term of the PPO loss.

The paper penalises E ||grad_o log pi(a|o)||^2 over the rollout. For a Gaussian with a
state-independent deviation that gradient is J(o)^T (a - mu) / sigma^2, with J the Jacobian
of the action mean: the penalty is ||J^T z||^2 / sigma^2 with z = (a - mu) / sigma a
standard normal draw, i.e. a one-sample (Hutchinson) estimate of the Jacobian's squared
Frobenius norm, divided by sigma^2. Here the 1 / sigma^2 is left out:

    penalty = E_batch  sum_j  w_j (d (z . mu(o)) / d o_j)^2,    E_z = sum_j w_j sum_a J_aj^2

so that the weight does not move with the action noise (0.06-0.12 in the fine-tunes, set by
train.resume_log_std) and the deviation itself is not pushed up by the term. z is the
rollout's own noise, (action - stored mean) / stored deviation: no random key in the loss.

The gradient is taken with respect to

  - `space: raw` (default): the observation as the robot's controller hands it over and as
    policy.onnx takes it, so a channel the normaliser divides by a small deviation counts
    with that gain, as sensor noise on it would;
  - `space: normalised`: the normaliser's output, every channel in units of its own spread.

`weights` scales w_j per observation component (env.actor_layout's names, every stacked
frame alike; `default` for those not named): {default: 0, gyro: 1, leg_vel: 1, wheel_vel: 1}
penalises the rate channels only. One vector-Jacobian product per sample; `samples` > 0
takes that many rows of each minibatch instead of all of them.

train.lipschitz.coef > 0 switches it on (ppo.py); 0, the default, leaves the loss as it was.
"""

from __future__ import annotations

import jax
import jax.numpy as jp
import numpy as np

SPACES = ("raw", "normalised")


def channel_weights(env, weights: dict | None) -> np.ndarray:
    """w_j over the whole actor observation from weights per component name."""
    weights = dict(weights or {})
    default = float(weights.pop("default", 1.0))
    layout = env.actor_layout
    unknown = set(weights) - set(layout.names)
    if unknown:
        raise ValueError(f"train.lipschitz.weights: no actor observation component {sorted(unknown)}; "
                         f"there are {list(layout.names)}")
    frame = np.concatenate([np.full(size, float(weights.get(name, default)), np.float32)
                            for name, size in zip(layout.names, layout.sizes)])
    if np.any(frame < 0):
        raise ValueError("train.lipschitz.weights must not be negative")
    return np.tile(frame, env.history)


def probe_gradient(fn, x, probe):
    """d (probe . fn(x)) / d x per row: J(x)^T probe. fn: [n, in] -> [n, out], rows independent."""
    return jax.grad(lambda v: jp.sum(fn(v) * probe))(x)


def penalty(fn, x, probe, weight):
    """mean over the rows of sum_j weight_j (J^T probe)_j^2."""
    g = probe_gradient(fn, x, probe)
    return jp.mean(jp.sum(weight * g ** 2, -1))


class Lipschitz:
    """The term and its constants for one environment (train.lipschitz)."""

    def __init__(self, env, cfg: dict):
        self.coef = float(cfg.get("coef", 0.0))
        self.space = cfg.get("space", "raw")
        if self.space not in SPACES:
            raise ValueError(f"train.lipschitz.space is one of {SPACES}, not {self.space!r}")
        self.samples = int(cfg.get("samples", 0))
        self.weight = jp.asarray(channel_weights(env, cfg.get("weights")))

    def __call__(self, mean_of_raw, mean_of_normalised, actor_norm, mb):
        """mean_of_raw: raw observations -> action mean; mean_of_normalised: the normaliser's
        output -> action mean; mb: the minibatch (actor_obs, action, mean, log_std_old)."""
        obs, probe = mb["actor_obs"], (mb["action"] - mb["mean"]) / jp.exp(mb["log_std_old"])
        if self.samples > 0:
            obs, probe = obs[: self.samples], probe[: self.samples]   # the minibatch is a random draw already
        probe = jax.lax.stop_gradient(probe)
        if self.space == "raw":
            return penalty(mean_of_raw, obs, probe, self.weight)
        return penalty(mean_of_normalised, actor_norm(obs), probe, self.weight)
