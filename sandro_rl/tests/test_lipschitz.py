"""The gradient penalty of a Lipschitz-constrained policy (lipschitz.py, train.lipschitz):
its value against finite differences and against the Jacobian, the two spaces it can be
taken in, the weights per observation component, and that the PPO update is what it was,
to the bit, with the option off."""

from types import SimpleNamespace

import jax
import jax.numpy as jp
import numpy as np
import pytest

from sandro_rl import config as config_mod, lipschitz
from sandro_rl.networks import MLP, Normalizer
from sandro_rl.ppo import PPO, Batch

NAMES, SIZES, HISTORY, ACTIONS = ("gravity", "gyro", "leg_vel", "last_action", "command"), (3, 3, 4, 6, 2), 2, 6
FRAME = sum(SIZES)
OBS = FRAME * HISTORY


def fake_env():
    """What PPO and lipschitz.py read of an environment, without MuJoCo."""
    return SimpleNamespace(
        actor_layout=SimpleNamespace(names=list(NAMES), sizes=list(SIZES), size=FRAME), history=HISTORY,
        n_actions=ACTIONS, actor_obs_size=OBS, critic_obs_size=OBS + 5,
        mirror_actor_obs=lambda o: -o[..., ::-1], mirror_action=lambda a: a[..., ::-1])


def train_cfg(**lip):
    t = dict(config_mod.load("base.yaml")["train"])
    t.update(actor_hidden=[32, 24], critic_hidden=[32], minibatches=1, epochs=1, learning_rate=1e-3)
    t["loop_margin"] = {"coef": 0.0}
    if lip:
        t["lipschitz"] = lip
    else:
        t.pop("lipschitz", None)
    return {"train": t}


def network(rng, sizes=(OBS, 32, 24, ACTIONS)):
    net = MLP(tuple(sizes[1:-1]), sizes[-1], "elu")
    params = net.init(jax.random.key(0), jp.zeros((1, sizes[0])))
    params = jax.tree.map(lambda v: v + 0.2 * jp.asarray(rng.normal(size=v.shape), jp.float32), params)
    return net, params


def test_the_probe_gradient_is_the_finite_difference_and_the_jacobian():
    rng = np.random.default_rng(0)
    net, params = network(rng)
    fn = lambda x: net.apply(params, x)
    x = jp.asarray(rng.normal(size=(16, OBS)), jp.float32)
    z = jp.asarray(rng.normal(size=(16, ACTIONS)), jp.float32)
    g = np.asarray(lipschitz.probe_gradient(fn, x, z))
    # Central differences of the scalar z . f(x), one input at a time, in float64.
    layers = [(np.asarray(params["params"][f"Dense_{i}"]["kernel"], np.float64),
               np.asarray(params["params"][f"Dense_{i}"]["bias"], np.float64)) for i in range(3)]

    def forward(v):
        for i, (kernel, bias) in enumerate(layers):
            v = v @ kernel + bias
            if i < 2:
                v = np.where(v > 0, v, np.expm1(v))
        return v

    x64, z64 = np.asarray(x, np.float64), np.asarray(z, np.float64)
    np.testing.assert_allclose(np.asarray(fn(x)), forward(x64), atol=1e-4)
    fd = np.zeros((16, OBS))
    for j in range(OBS):
        step = np.zeros(OBS)
        step[j] = 1e-5
        fd[:, j] = np.sum((forward(x64 + step) - forward(x64 - step)) * z64, -1) / 2e-5
    np.testing.assert_allclose(g, fd, rtol=2e-4, atol=2e-5)
    # The same from the Jacobian, and the penalty from it.
    jac = np.asarray(jax.vmap(jax.jacfwd(lambda v: net.apply(params, v[None])[0]))(x))     # [n, action, obs]
    np.testing.assert_allclose(g, np.einsum("nao,na->no", jac, np.asarray(z)), rtol=1e-4, atol=1e-5)
    w = rng.uniform(0.0, 2.0, OBS).astype(np.float32)
    want = np.mean(np.sum(w * np.einsum("nao,na->no", jac, np.asarray(z)) ** 2, -1))
    assert float(lipschitz.penalty(fn, x, z, jp.asarray(w))) == pytest.approx(want, rel=1e-4)


def test_over_the_noise_it_is_the_weighted_frobenius_norm_of_the_jacobian():
    rng = np.random.default_rng(1)
    net, params = network(rng)
    fn = lambda x: net.apply(params, x)
    x = jp.asarray(np.repeat(rng.normal(size=(1, OBS)), 20000, 0), jp.float32)
    z = jp.asarray(rng.normal(size=(20000, ACTIONS)), jp.float32)
    w = rng.uniform(0.0, 2.0, OBS).astype(np.float32)
    jac = np.asarray(jax.jacfwd(lambda v: net.apply(params, v[None])[0])(x[0]))
    assert float(lipschitz.penalty(fn, x, z, jp.asarray(w))) == pytest.approx(np.sum(w * jac ** 2), rel=0.03)


def test_a_linear_policy_and_the_two_spaces():
    """mean = W x: the gradient in normalised space is W^T z, in raw space that over the
    normaliser's deviation, and nothing where the normaliser clips."""
    rng = np.random.default_rng(2)
    env = fake_env()
    weight = rng.normal(size=(OBS, ACTIONS)).astype(np.float32)
    norm = Normalizer(jp.asarray(rng.normal(size=OBS), jp.float32), jp.asarray(rng.uniform(0.01, 4.0, OBS), jp.float32),
                      jp.float32(1e6))
    of_normalised = lambda x: x @ weight
    of_raw = lambda o: of_normalised(norm(o))
    std = np.sqrt(np.asarray(norm.var) + 1e-8)
    obs = np.asarray(norm.mean) + std * rng.normal(size=(64, OBS)).astype(np.float32)
    obs[0, 3] = float(norm.mean[3]) + 50.0 * std[3]                    # clipped at 10 deviations
    mean_old = rng.normal(size=(64, ACTIONS)).astype(np.float32)
    log_std = np.full(ACTIONS, -2.0, np.float32)
    z = rng.normal(size=(64, ACTIONS)).astype(np.float32)
    mb = {"actor_obs": jp.asarray(obs), "mean": jp.asarray(mean_old), "log_std_old": jp.asarray(log_std),
          "action": jp.asarray(mean_old + np.exp(log_std) * z)}
    g = z @ weight.T
    raw = lipschitz.Lipschitz(env, {"coef": 1.0})
    assert raw.space == "raw"
    g_raw = g / std
    g_raw[0, 3] = 0.0
    assert float(raw(of_raw, of_normalised, norm, mb)) == pytest.approx(np.mean(np.sum(g_raw ** 2, -1)), rel=2e-3)
    normalised = lipschitz.Lipschitz(env, {"coef": 1.0, "space": "normalised"})
    assert float(normalised(of_raw, of_normalised, norm, mb)) == pytest.approx(np.mean(np.sum(g ** 2, -1)), rel=2e-3)
    # The rate channels alone, in every stacked frame; a subsample is the first rows.
    rates = lipschitz.Lipschitz(env, {"coef": 1.0, "space": "normalised", "samples": 16,
                                      "weights": {"default": 0.0, "gyro": 1.0, "leg_vel": 0.5}})
    w = np.tile(np.concatenate([np.zeros(3), np.ones(3), np.full(4, 0.5), np.zeros(8)]), HISTORY)
    np.testing.assert_array_equal(np.asarray(rates.weight), w.astype(np.float32))
    assert float(rates(of_raw, of_normalised, norm, mb)) == pytest.approx(np.mean(np.sum(w * g[:16] ** 2, -1)), rel=2e-3)
    with pytest.raises(ValueError):
        lipschitz.Lipschitz(env, {"coef": 1.0, "weights": {"gyros": 1.0}})
    with pytest.raises(ValueError):
        lipschitz.Lipschitz(env, {"coef": 1.0, "space": "log"})


def rollout(agent, ts, rng, steps=6, envs=32):
    actor_obs = jp.asarray(rng.normal(size=(steps, envs, OBS)), jp.float32)
    critic_obs = jp.asarray(rng.normal(size=(steps, envs, OBS + 5)), jp.float32)
    action, policy = agent.sample(ts, actor_obs, jax.random.key(5))
    batch = Batch(actor_obs, critic_obs, action, policy, jp.asarray(rng.normal(size=(steps, envs)), jp.float32),
                  jp.asarray(rng.normal(size=(steps, envs)), jp.float32), jp.full((steps, envs), 0.99))
    adv = jp.asarray(rng.normal(size=(steps, envs)), jp.float32)
    return batch, adv, adv + batch.value


def updated(cfg, seed=0):
    agent = PPO(fake_env(), cfg)
    ts = agent.init(jax.random.key(1))
    rng = np.random.default_rng(seed)
    # Larger output weights than the initial 0.01 and a normaliser that is not the identity.
    params = dict(ts.params)
    params["actor"] = jax.tree.map(lambda v: v + 0.1 * jp.asarray(rng.normal(size=v.shape), jp.float32), params["actor"])
    ts = ts.replace(params=params, actor_norm=Normalizer(
        jp.asarray(0.3 * rng.normal(size=OBS), jp.float32), jp.asarray(rng.uniform(0.2, 3.0, OBS), jp.float32), jp.float32(1e6)))
    batch, adv, ret = rollout(agent, ts, rng)
    new, info = jax.jit(agent.make_update())(ts, batch, adv, ret, jax.random.key(7))
    leaves = np.concatenate([np.ravel(v) for v in jax.tree.leaves(jax.device_get(new.params))])
    return agent, ts, batch, leaves, jax.device_get(info)


def test_off_the_update_is_what_it_was_to_the_bit():
    base = config_mod.load("base.yaml")["train"]["lipschitz"]
    assert base["coef"] == 0.0 and base["space"] == "raw" and base["weights"] == {"default": 1.0}
    assert "lipschitz" not in config_mod.load("agile_terrain_v9.yaml").get("env", {})
    agent, _, _, without, info = updated(train_cfg())                     # no train.lipschitz at all
    assert agent.lipschitz is None and float(info["lipschitz"]) == 0.0
    for off in ({"coef": 0.0}, {"coef": 0.0, "space": "normalised", "weights": {"default": 0.0, "gyro": 3.0}}):
        agent, _, _, leaves, info = updated(train_cfg(**off))
        assert agent.lipschitz is None and float(info["lipschitz"]) == 0.0
        np.testing.assert_array_equal(leaves, without)
    _, _, _, on, _ = updated(train_cfg(coef=0.1))
    assert np.abs(on - without).max() > 1e-5


@pytest.mark.parametrize("space", ["raw", "normalised"])
def test_the_update_reports_the_penalty_of_the_rollout(space):
    """One epoch of one minibatch: the logged value is the term at the parameters the
    rollout was made with, computed here from the Jacobian of agent.mean."""
    weights = {"default": 0.25, "gyro": 1.0, "last_action": 0.0}
    agent, ts, batch, _, info = updated(train_cfg(coef=0.05, space=space, weights=weights))
    obs = batch.actor_obs.reshape(-1, OBS)
    z = np.asarray((batch.action - batch.policy["mean"]).reshape(-1, ACTIONS)) / np.exp(np.asarray(ts.params["log_std"]))
    jac = np.asarray(jax.vmap(jax.jacfwd(lambda o: agent.mean(ts.params, ts.actor_norm, o[None])[0]))(obs))
    if space == "normalised":
        jac = jac * np.sqrt(np.asarray(ts.actor_norm.var) + 1e-8)
    w = np.tile(np.concatenate([np.full(3, 0.25), np.ones(3), np.full(4, 0.25), np.zeros(6), np.full(2, 0.25)]), HISTORY)
    want = np.mean(np.sum(w * np.einsum("nao,na->no", jac, z) ** 2, -1))
    assert want > 1e-3
    assert float(info["lipschitz"]) == pytest.approx(want, rel=2e-3)


def test_descending_it_flattens_the_actor():
    cfg = train_cfg(coef=50.0)
    cfg["train"].update(epochs=5, minibatches=2, desired_kl=1e9, learning_rate=3e-3)
    agent = PPO(fake_env(), cfg)
    rng = np.random.default_rng(3)
    ts = agent.init(jax.random.key(1))
    params = dict(ts.params)
    params["actor"] = jax.tree.map(lambda v: v + 0.1 * jp.asarray(rng.normal(size=v.shape), jp.float32), params["actor"])
    ts = ts.replace(params=params)
    update = jax.jit(agent.make_update())
    norm = lambda ts, obs: float(jp.mean(jp.sum(jax.vmap(jax.jacfwd(
        lambda o: agent.mean(ts.params, ts.actor_norm, o[None])[0]))(obs) ** 2, (1, 2))))
    probe = jp.asarray(rng.normal(size=(256, OBS)), jp.float32)
    before = norm(ts, probe)
    for i in range(20):
        batch, adv, ret = rollout(agent, ts, rng)
        ts, info = update(ts, batch, adv, ret, jax.random.key(i))
    assert norm(ts, probe) < 0.25 * before


def test_a_flow_policy_refuses_it():
    from sandro_rl.train import make_agent
    cfg = train_cfg(coef=0.1)
    cfg["train"]["algorithm"] = "fpo"
    with pytest.raises(ValueError, match="lipschitz"):
        make_agent(fake_env(), cfg)
