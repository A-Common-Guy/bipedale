"""PPO for the batched Sandro environment, in JAX.

The rsl_rl recipe (Rudin et al. 2021): GAE, clipped surrogate and value
loss, an adaptive learning rate from the KL divergence, a state-independent
Gaussian. Additions:
  - asymmetric actor-critic: the actor sees obs["actor"] (robot sensors),
    the critic obs["critic"] (privileged);
  - Constraints as Terminations (Chane-Sane et al. 2024): the environment
    reports a termination probability delta per step and the return is
    discounted by gamma * (1 - delta);
  - a mirror loss on the actor mean (Mittal et al. 2024) using the robot's
    left-right symmetry;
  - optionally (train.loop_margin) a penalty on the actor's yaw loop gain
    against the robot's measured yaw response (loop_margin.py);
  - optionally (train.lipschitz) a gradient penalty on the actor mean with
    respect to its observations (lipschitz.py; Chen et al. 2024).
One iteration (rollout plus update) is a single jitted function. A policy
class other than the Gaussian (fpo.py) overrides init, act, sample,
make_update and exploration.
"""

from __future__ import annotations

from typing import Any

import jax
import jax.numpy as jp
import optax
from flax import struct

from . import equivariant
from .lipschitz import Lipschitz
from .loop_margin import make_loop
from .networks import MLP, Normalizer


@struct.dataclass
class TrainState:
    params: Any              # {"actor", "critic", "log_std"}
    opt_state: Any
    actor_norm: Normalizer
    critic_norm: Normalizer
    learning_rate: jax.Array


@struct.dataclass
class Runner:
    state: Any               # batched env.State
    ep_return: jax.Array
    ep_length: jax.Array
    rng: jax.Array


@struct.dataclass
class Batch:
    actor_obs: jax.Array
    critic_obs: jax.Array
    action: jax.Array
    policy: dict             # what the update needs of each action (sample()): log_prob, mean
    value: jax.Array
    reward: jax.Array
    discount: jax.Array      # gamma * (1 - delta) * (1 - done) for the step


def gaussian_log_prob(x, mean, log_std):
    return jp.sum(-0.5 * ((x - mean) / jp.exp(log_std)) ** 2 - log_std - 0.5 * jp.log(2 * jp.pi), -1)


class PPO:
    def __init__(self, env, config: dict):
        self.env = env
        self.cfg = config["train"]
        t = self.cfg
        self.actor_net = MLP(tuple(t["actor_hidden"]), env.n_actions, t["activation"], out_scale=0.01)
        self.critic_net = MLP(tuple(t["critic_hidden"]), 1, t["activation"], out_scale=1.0)
        self.optimizer = optax.chain(
            optax.clip_by_global_norm(t["max_grad_norm"]),
            optax.inject_hyperparams(optax.adam)(learning_rate=t["learning_rate"]),
        )
        margin = t.get("loop_margin") or {}
        self.loop_margin_coef = float(margin.get("coef", 0.0))
        self.loop_margin_samples = int(margin.get("samples", 64))
        self.yaw_loop = make_loop(env, margin) if self.loop_margin_coef > 0 else None
        # A strictly left-right equivariant actor (equivariant.py); off: the plain network.
        self.equivariant = bool(t.get("equivariant_actor", False))
        self.mirror = equivariant.mirror_maps(env) if self.equivariant else None
        lip = t.get("lipschitz") or {}
        self.lipschitz = Lipschitz(env, lip) if float(lip.get("coef", 0.0)) > 0 else None

    def mean(self, params, actor_norm, actor_obs):
        """The action mean of raw actor observations."""
        return self.mean_of_normalised(params, self.normaliser(actor_norm)(actor_obs))

    def normaliser(self, actor_norm):
        """The normaliser the actor reads through: the stored one, made mirror-symmetric
        for an equivariant actor."""
        if not self.equivariant:
            return actor_norm
        perm, sign = jp.asarray(self.mirror["obs_perm"]), jp.asarray(self.mirror["obs_sign"], jp.float32)
        mean, var = equivariant.symmetric_statistics(actor_norm.mean, actor_norm.var, perm, sign)
        return actor_norm.replace(mean=mean, var=var)

    def mean_of_normalised(self, params, x):
        """The action mean of normalised actor observations."""
        if not self.equivariant:
            return self.actor_net.apply(params["actor"], x)
        env = self.env
        # The symmetric normaliser commutes with the mirror, so x is mirrored, not actor_obs.
        return 0.5 * (self.actor_net.apply(params["actor"], x)
                      + env.mirror_action(self.actor_net.apply(params["actor"], env.mirror_actor_obs(x))))

    def log_std(self, params):
        if not self.equivariant:
            return params["log_std"]
        return equivariant.symmetric_log_std(params["log_std"], jp.asarray(self.mirror["action_perm"]))

    def init(self, rng) -> TrainState:
        k1, k2 = jax.random.split(rng)
        env = self.env
        params = {
            "actor": self.actor_net.init(k1, jp.zeros((1, env.actor_obs_size))),
            "critic": self.critic_net.init(k2, jp.zeros((1, env.critic_obs_size))),
            "log_std": jp.full(env.n_actions, self.cfg["init_log_std"], dtype=jp.float32),
        }
        return TrainState(params=params, opt_state=self.optimizer.init(params),
                          actor_norm=Normalizer.create(env.actor_obs_size),
                          critic_norm=Normalizer.create(env.critic_obs_size),
                          learning_rate=jp.float32(self.cfg["learning_rate"]))

    def act(self, ts: TrainState, actor_obs):
        """Deterministic action (the exported policy)."""
        return self.mean(ts.params, ts.actor_norm, actor_obs)

    def sample(self, ts: TrainState, actor_obs, key):
        """Exploration action and what the update needs of it."""
        p = ts.params
        mean, log_std = self.mean(p, ts.actor_norm, actor_obs), self.log_std(p)
        action = mean + jp.exp(log_std) * jax.random.normal(key, mean.shape)
        return action, {"log_prob": gaussian_log_prob(action, mean, log_std), "mean": mean}

    def exploration(self, ts: TrainState, batch: Batch):
        """Action noise for the training log (action_std)."""
        return jp.mean(jp.exp(self.log_std(ts.params)))

    # ------------------------------------------------------------ environment
    def make_env_fns(self, model, in_axes, model_params):
        env = self.env
        if getattr(env, "field_curriculum", None):
            return self._field_env_fns(model, in_axes, model_params)
        v_step = jax.vmap(env.step, in_axes=(in_axes, 0, 0, 0))
        v_reset = jax.vmap(env.reset, in_axes=(in_axes, 0, 0))

        def reset(rng):
            n = model_params.shape[0]
            return v_reset(model, jax.random.split(rng, n), model_params)

        def autoreset_step(state, action, key):
            nxt = v_step(model, state, action, model_params)
            fresh = v_reset(model, jax.random.split(key, action.shape[0]), model_params)
            done = nxt.done > 0

            def pick(a, b):
                if a.ndim == 0 or a.shape[0] != done.shape[0]:
                    return b   # unbatched (e.g. empty) fields
                d = done.reshape(done.shape + (1,) * (a.ndim - 1))
                return jp.where(d, a, b)

            return nxt.replace(data=jax.tree.map(pick, fresh.data, nxt.data),
                               obs=jax.tree.map(pick, fresh.obs, nxt.obs),
                               info=jax.tree.map(pick, fresh.info, nxt.info))

        return reset, autoreset_step

    def _field_env_fns(self, model, in_axes, model_params):
        """make_env_fns for a terrain field with the level curriculum (field.py): a world
        keeps its type row (worlds are dealt over the rows in turn) and its level moves with
        how its episodes end."""
        env = self.env
        field = env.terrain
        n = model_params.shape[0]
        rows = jp.arange(n) % field.n_rows
        v_step = jax.vmap(env.step, in_axes=(in_axes, 0, 0, 0))
        v_reset = jax.vmap(lambda m, k, p, tile: env.reset(m, k, p, True, tile), in_axes=(in_axes, 0, 0, 0))

        def reset(rng):
            k_env, k_level = jax.random.split(rng)
            tiles = {"row": rows, "level": field.start_levels(k_level, n)}
            return v_reset(model, jax.random.split(k_env, n), model_params, tiles)

        def autoreset_step(state, action, key):
            nxt = v_step(model, state, action, model_params)
            k_env, k_level = jax.random.split(key)
            levels = jax.vmap(field.next_level)(nxt.info["tile_level"], nxt.info["tile_asked"], nxt.info["tile_covered"],
                                                nxt.terminated, jax.random.split(k_level, n))
            fresh = v_reset(model, jax.random.split(k_env, n), model_params, {"row": rows, "level": levels})
            done = nxt.done > 0

            def pick(a, b):
                if a.ndim == 0 or a.shape[0] != done.shape[0]:
                    return b   # unbatched (e.g. empty) fields
                d = done.reshape(done.shape + (1,) * (a.ndim - 1))
                return jp.where(d, a, b)

            return nxt.replace(data=jax.tree.map(pick, fresh.data, nxt.data),
                               obs=jax.tree.map(pick, fresh.obs, nxt.obs),
                               info=jax.tree.map(pick, fresh.info, nxt.info))

        return reset, autoreset_step

    def init_runner(self, reset, rng) -> Runner:
        k1, k2 = jax.random.split(rng)
        state = reset(k1)
        n = state.reward.shape[0]
        return Runner(state=state, ep_return=jp.zeros(n), ep_length=jp.zeros(n), rng=k2)

    # ------------------------------------------------------------ iteration
    def make_iteration(self, autoreset_step):
        t = self.cfg
        gamma, lam = t["gamma"], t["lam"]

        def rollout(ts: TrainState, runner: Runner):
            def one(carry, key):
                state, ep_ret, ep_len = carry
                k_act, k_reset = jax.random.split(key)
                p = ts.params
                action, policy = self.sample(ts, state.obs["actor"], k_act)
                value = self.critic_net.apply(p["critic"], ts.critic_norm(state.obs["critic"]))[:, 0]
                nxt = autoreset_step(state, action, k_reset)
                timeout = ((nxt.done > 0) & (nxt.terminated == 0)).astype(jp.float32)
                # Time-outs bootstrap from the value of the last state (rsl_rl).
                reward = nxt.reward + gamma * value * timeout
                discount = gamma * (1.0 - nxt.cat_delta) * (1.0 - nxt.done)
                ep_ret = ep_ret + nxt.reward
                ep_len = ep_len + 1
                finished = nxt.done > 0
                stats = {"return_sum": jp.sum(jp.where(finished, ep_ret, 0.0)),
                         "length_sum": jp.sum(jp.where(finished, ep_len, 0.0)),
                         "episodes": jp.sum(finished.astype(jp.float32)),
                         "falls": jp.sum(nxt.terminated),
                         **{f"m/{k}": jp.mean(v) for k, v in nxt.metrics.items()}}
                batch = Batch(state.obs["actor"], state.obs["critic"], action, policy, value, reward, discount)
                return (nxt, jp.where(finished, 0.0, ep_ret), jp.where(finished, 0.0, ep_len)), (batch, stats)

            rng, key = jax.random.split(runner.rng)
            keys = jax.random.split(key, t["steps_per_env"])
            (state, ep_ret, ep_len), (batch, stats) = jax.lax.scan(
                one, (runner.state, runner.ep_return, runner.ep_length), keys)
            last_value = self.critic_net.apply(ts.params["critic"], ts.critic_norm(state.obs["critic"]))[:, 0]
            return Runner(state, ep_ret, ep_len, rng), batch, stats, last_value

        def gae(batch: Batch, last_value):
            def back(carry, x):
                adv, next_value = carry
                reward, discount, value = x
                delta = reward + discount * next_value - value
                adv = delta + discount * lam * adv
                return (adv, value), adv

            _, adv = jax.lax.scan(back, (jp.zeros_like(last_value), last_value),
                                  (batch.reward, batch.discount, batch.value), reverse=True)
            return adv, adv + batch.value

        update = self.make_update()

        def iteration(ts: TrainState, runner: Runner):
            runner, batch, stats, last_value = rollout(ts, runner)
            adv, ret = gae(batch, last_value)
            rng, key = jax.random.split(runner.rng)
            ts, info = update(ts, batch, adv, ret, key)
            # The normalisers move between iterations only, so the stored log
            # probabilities stay consistent within one update.
            ts = ts.replace(actor_norm=ts.actor_norm.update(batch.actor_obs),
                            critic_norm=ts.critic_norm.update(batch.critic_obs))
            summary = {k: jp.sum(v) for k, v in stats.items() if not k.startswith("m/")}
            summary.update({k: jp.mean(v) for k, v in stats.items() if k.startswith("m/")})
            summary.update(info)
            summary["learning_rate"] = ts.learning_rate
            summary["action_std"] = self.exploration(ts, batch)
            summary["reward_per_step"] = jp.mean(batch.reward)
            return ts, runner.replace(rng=rng), summary

        return jax.jit(iteration, donate_argnums=(1,))

    @staticmethod
    def flatten(batch: Batch, adv, ret) -> dict:
        """The rollout as one sample axis."""
        n = adv.size
        flat = {"actor_obs": batch.actor_obs.reshape(n, -1), "critic_obs": batch.critic_obs.reshape(n, -1),
                "action": batch.action.reshape(n, -1), "value": batch.value.reshape(n),
                "adv": adv.reshape(n), "ret": ret.reshape(n)}
        flat.update({k: v.reshape((n,) + v.shape[2:]) for k, v in batch.policy.items()})
        return flat

    def value_loss(self, params, ts: TrainState, mb, clip):
        value = self.critic_net.apply(params["critic"], ts.critic_norm(mb["critic_obs"]))[:, 0]
        v_clipped = mb["value"] + jp.clip(value - mb["value"], -clip, clip)
        return jp.mean(jp.maximum((value - mb["ret"]) ** 2, (v_clipped - mb["ret"]) ** 2))

    def make_update(self):
        """update(ts, batch, adv, ret, rng) -> (ts, info): epochs of minibatch steps on one rollout."""
        env = self.env
        t = self.cfg

        def loss_fn(params, ts: TrainState, mb):
            mean = self.mean(params, ts.actor_norm, mb["actor_obs"])
            log_std = self.log_std(params)
            log_prob = gaussian_log_prob(mb["action"], mean, log_std)
            ratio = jp.exp(log_prob - mb["log_prob"])
            adv = mb["adv"]
            adv = (adv - adv.mean()) / (adv.std() + 1e-8)
            surrogate = -jp.mean(jp.minimum(ratio * adv, jp.clip(ratio, 1 - t["clip"], 1 + t["clip"]) * adv))
            value_loss = self.value_loss(params, ts, mb, t["clip"])
            entropy = jp.sum(log_std + 0.5 * jp.log(2 * jp.pi * jp.e))
            loss = surrogate + t["value_coef"] * value_loss - t["entropy_coef"] * entropy
            sym = jp.float32(0.0)
            # An equivariant actor's mirror loss is zero by construction: not computed.
            if t.get("symmetry_coef", 0.0) > 0 and not self.equivariant:
                mirrored = self.actor_net.apply(params["actor"], ts.actor_norm(env.mirror_actor_obs(mb["actor_obs"])))
                sym = jp.mean(jp.sum((mirrored - env.mirror_action(mean)) ** 2, -1))
                loss = loss + t["symmetry_coef"] * sym
            margin = {"loop_margin": jp.float32(0.0), "loop_re": jp.float32(0.0), "loop_rolloff": jp.float32(0.0)}
            if self.yaw_loop is not None:
                # The minibatch is a random draw already: its first rows.
                mean_fn = lambda o: self.mean(params, ts.actor_norm, o)
                margin["loop_margin"], extra = self.yaw_loop.penalty(
                    mean_fn, mb["actor_obs"][: self.loop_margin_samples])
                margin.update(extra)
                loss = loss + self.loop_margin_coef * margin["loop_margin"]
            lip = jp.float32(0.0)
            if self.lipschitz is not None:
                lip = self.lipschitz(lambda o: self.mean(params, ts.actor_norm, o),
                                     lambda x: self.mean_of_normalised(params, x),
                                     self.normaliser(ts.actor_norm), mb)
                loss = loss + self.lipschitz.coef * lip
            old_std, new_std = jp.exp(mb["log_std_old"]), jp.exp(log_std)
            kl = jp.mean(jp.sum(log_std - mb["log_std_old"]
                                + (old_std ** 2 + (mb["mean"] - mean) ** 2) / (2 * new_std ** 2) - 0.5, -1))
            return loss, {"surrogate": surrogate, "value_loss": value_loss, "entropy": entropy,
                          "symmetry": sym, "kl": kl, **margin, "lipschitz": lip}

        def update(ts: TrainState, batch: Batch, adv, ret, rng):
            n = adv.size
            flat = self.flatten(batch, adv, ret)
            mb_size = n // t["minibatches"]
            log_std_old = self.log_std(ts.params)

            def epoch(carry, key):
                ts = carry
                perm = jax.random.permutation(key, n)[: mb_size * t["minibatches"]]
                perm = perm.reshape(t["minibatches"], mb_size)

                def minibatch(ts, idx):
                    mb = jax.tree.map(lambda x: x[idx], flat)
                    mb["log_std_old"] = log_std_old
                    (_, info), grads = jax.value_and_grad(loss_fn, has_aux=True)(ts.params, ts, mb)
                    # Adaptive learning rate from the KL of this minibatch (rsl_rl).
                    lr = ts.learning_rate
                    lr = jp.where(info["kl"] > 2.0 * t["desired_kl"], jp.maximum(1e-5, lr / 1.5), lr)
                    lr = jp.where(info["kl"] < 0.5 * t["desired_kl"], jp.minimum(1e-2, lr * 1.5), lr)
                    opt_state = ts.opt_state
                    opt_state[1].hyperparams["learning_rate"] = lr
                    updates, opt_state = self.optimizer.update(grads, opt_state, ts.params)
                    params = optax.apply_updates(ts.params, updates)
                    return ts.replace(params=params, opt_state=opt_state, learning_rate=lr), info

                ts, info = jax.lax.scan(minibatch, ts, perm)
                return ts, info

            ts, info = jax.lax.scan(epoch, ts, jax.random.split(rng, t["epochs"]))
            return ts, jax.tree.map(jp.mean, info)

        return update
