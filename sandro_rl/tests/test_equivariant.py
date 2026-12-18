"""The strictly equivariant actor (equivariant.py, train.equivariant_actor): the folded
MLP against the definition, the exported graph's equivariance, what export_ros.py reads of
it, and that nothing changes for a policy trained without the flag."""

from pathlib import Path

import numpy as np
import onnx
import pytest
from onnx import numpy_helper

from sandro_rl import checkpoint, config as config_mod, equivariant, export, export_ros

ROOT = Path(__file__).resolve().parents[1]


def random_maps(rng, obs=20, act=6):
    """A signed involution of the observation and a pair-swapping one of the action."""
    perm = np.arange(obs)
    pairs = rng.permutation(obs)[:12].reshape(6, 2)
    perm[pairs[:, 0]], perm[pairs[:, 1]] = pairs[:, 1], pairs[:, 0]
    sign = rng.choice([-1.0, 1.0], obs)
    sign[pairs[:, 1]] = sign[pairs[:, 0]]
    return {"obs_perm": perm.tolist(), "obs_sign": sign.tolist(), "action_perm": [3, 4, 5, 0, 1, 2][:act]}


def random_payload(rng, obs=20, act=6, hidden=(16, 12)):
    sizes = (obs, *hidden, act)
    layers = {f"Dense_{i}": {"kernel": rng.normal(0, 0.4, (a, b)).astype(np.float32),
                             "bias": rng.normal(0, 0.2, b).astype(np.float32)}
              for i, (a, b) in enumerate(zip(sizes[:-1], sizes[1:]))}
    return {"params": {"actor": {"params": layers}, "log_std": rng.normal(size=act).astype(np.float32)},
            "actor_norm": {"mean": rng.normal(size=obs).astype(np.float32),
                           "var": rng.uniform(0.2, 3.0, obs).astype(np.float32), "count": np.float32(1e6)}}


def run_onnx(model, obs, tmp_path):
    import onnxruntime as ort
    path = tmp_path / "policy.onnx"
    onnx.save(model, path)
    return ort.InferenceSession(str(path), providers=["CPUExecutionProvider"]).run(None, {"obs": obs})[0], path


def test_the_fold_is_the_symmetrised_network(tmp_path):
    rng = np.random.default_rng(0)
    maps, payload = random_maps(rng), random_payload(rng)
    perm, sign, act = (np.asarray(maps[k]) for k in ("obs_perm", "obs_sign", "action_perm"))
    obs = rng.normal(0, 2.0, (64, 20))
    # The definition, in float64: the network on the symmetric normaliser's output and on its mirror.
    mean, var = equivariant.symmetric_statistics(payload["actor_norm"]["mean"].astype(np.float64),
                                                 payload["actor_norm"]["var"].astype(np.float64), perm, sign)
    x = np.clip((obs - mean) / np.sqrt(var + 1e-8), -10, 10)
    unit = {**payload, "actor_norm": {"mean": np.zeros(20), "var": np.ones(20) - 1e-8}}
    f = lambda v: export.reference_forward(unit, "elu", v, clip_action=np.inf)
    want = 0.5 * (f(x) + f(x[:, perm] * sign)[:, act])
    folded = equivariant.fold(payload, maps)
    got = export.reference_forward(folded, "elu", obs, clip_action=np.inf)
    np.testing.assert_allclose(got, want, atol=2e-6)
    # The symmetric normaliser is that of the data with its mirror image.
    data = rng.normal(size=(4000, 20)) * np.sqrt(payload["actor_norm"]["var"]) + payload["actor_norm"]["mean"]
    both = np.concatenate([data, data[:, perm] * sign])
    m, v = equivariant.symmetric_statistics(data.mean(0), data.var(0), perm, sign)
    np.testing.assert_allclose(m, both.mean(0), atol=1e-12)
    np.testing.assert_allclose(v, both.var(0), atol=1e-12)
    np.testing.assert_array_equal(folded["params"]["log_std"], folded["params"]["log_std"][act])


def test_the_exported_graph_is_equivariant_and_a_plain_mlp(tmp_path):
    rng = np.random.default_rng(1)
    maps, payload = random_maps(rng), random_payload(rng)
    perm, sign, act = (np.asarray(maps[k]) for k in ("obs_perm", "obs_sign", "action_perm"))
    model = export.build_onnx(equivariant.fold(payload, maps), "elu", 10.0, 1.0)
    obs = rng.normal(0, 3.0, (256, 20)).astype(np.float32)
    both, path = run_onnx(model, np.concatenate([obs, obs[:, perm] * sign.astype(np.float32)]), tmp_path)
    a, mirrored = both[:256], both[256:]
    assert np.abs(a).max() > 0.1 and np.abs(a - a[:, act]).max() > 0.05      # not a trivial network
    np.testing.assert_allclose(mirrored, a[:, act], atol=2e-6)
    # A mirror-symmetric observation gets a mirror-symmetric action.
    sym = 0.5 * (obs + obs[:, perm] * sign.astype(np.float32))
    s = run_onnx(model, sym, tmp_path)[0]
    np.testing.assert_allclose(s, s[:, act], atol=2e-6)
    # export_ros.py reads it as it reads every MLP, and its numbers give the same actions.
    actor = export_ros.read_actor(path)
    x = np.clip((obs - actor["mean"]) / actor["std"], -actor["obs_clip"], actor["obs_clip"])
    for i, (kernel, bias) in enumerate(actor["layers"]):
        x = x @ kernel + bias
        if i < len(actor["layers"]) - 1:
            x = np.where(x > 0, x, np.expm1(x))
    np.testing.assert_allclose(np.clip(x, -actor["act_clip"], actor["act_clip"]), a, atol=1e-5)


def test_maps_that_are_not_involutions_are_refused():
    maps = random_maps(np.random.default_rng(2))
    bad = {**maps, "obs_sign": [-s if i == maps["obs_perm"][i] else (s if i < maps["obs_perm"][i] else -s)
                                for i, s in enumerate(maps["obs_sign"])]}
    with pytest.raises(ValueError):
        equivariant.check(bad)
    with pytest.raises(ValueError):
        equivariant.check({**maps, "action_perm": [1, 2, 0, 3, 4, 5]})


@pytest.mark.parametrize("name", ["agile_terrain_v9", "agile_terrain_v7", "flat_level_real"])
def test_a_policy_without_the_flag_exports_as_before(name):
    """The committed policy.onnx of policies trained before the flag existed, built again."""
    directory = ROOT / "policies" / name
    if not (directory / "policy.onnx").exists():
        pytest.skip("no exported policy")
    payload, meta = checkpoint.load(directory)
    assert equivariant.folded_payload(payload, meta) is payload
    cfg = meta["config"]
    model = export.build_onnx(payload, cfg["train"]["activation"], 10.0, float(cfg["env"]["action"]["clip"]))
    old = onnx.load(str(directory / "policy.onnx"))
    assert [n.op_type for n in model.graph.node] == [n.op_type for n in old.graph.node]
    for a, b in zip(model.graph.initializer, old.graph.initializer):
        assert a.name == b.name
        assert numpy_helper.to_array(a).tobytes() == numpy_helper.to_array(b).tobytes()


@pytest.fixture(scope="module")
def agents():
    import jax
    from sandro_rl.env import SandroEnv
    from sandro_rl.ppo import PPO

    cfg = config_mod.load("agile_terrain_v10e.yaml")
    env = SandroEnv(cfg)
    plain_cfg = config_mod.load("agile_terrain_v9.yaml")
    assert "equivariant_actor" not in plain_cfg["train"]
    return env, PPO(env, cfg), PPO(env, plain_cfg), cfg, jax


@pytest.mark.gpu
def test_the_actor_is_equivariant_to_the_bit_and_exports_as_itself(agents, tmp_path):
    env, agent, plain, cfg, jax = agents
    import jax.numpy as jp
    from sandro_rl.networks import Normalizer

    maps = agent.mirror
    perm, sign = np.asarray(maps["obs_perm"]), np.asarray(maps["obs_sign"], np.float32)
    assert len(perm) == env.actor_obs_size == env.actor_layout.size * env.history
    rng = np.random.default_rng(3)
    ts = agent.init(jax.random.key(0))
    # Larger output weights than the initial 0.01, an asymmetric normaliser and log-std.
    params = jax.tree.map(lambda v: v + 0.03 * jp.asarray(rng.normal(size=v.shape), jp.float32), ts.params)
    norm = Normalizer(jp.asarray(rng.normal(size=env.actor_obs_size), jp.float32),
                      jp.asarray(rng.uniform(0.3, 2.0, env.actor_obs_size), jp.float32), jp.float32(1e6))
    ts = ts.replace(params=params, actor_norm=norm)
    obs = rng.normal(0, 2.0, (512, env.actor_obs_size)).astype(np.float32)
    mirrored_obs = np.asarray(env.mirror_actor_obs(jp.asarray(obs)))
    np.testing.assert_array_equal(mirrored_obs, obs[:, perm] * sign)
    a, b = np.asarray(agent.act(ts, jp.asarray(obs))), np.asarray(agent.act(ts, jp.asarray(mirrored_obs)))
    assert np.abs(a - a[:, env.action_perm]).max() > 0.05
    np.testing.assert_array_equal(b, np.asarray(env.mirror_action(jp.asarray(a))))
    # The density: the same noise mirrored gives the mirrored action and the same log-probability.
    log_std = np.asarray(agent.log_std(ts.params))
    np.testing.assert_array_equal(log_std, log_std[np.asarray(env.action_perm)])
    assert np.asarray(agent.exploration(ts, None)) == pytest.approx(np.exp(log_std).mean())
    # The exported graph is the same function.
    payload = {"params": jax.tree.map(np.asarray, jax.device_get(ts.params)),
               "actor_norm": {"mean": np.asarray(norm.mean), "var": np.asarray(norm.var), "count": np.float32(1e6)}}
    meta = {"config": cfg, "mirror": maps}
    model = export.build_onnx(equivariant.folded_payload(payload, meta), cfg["train"]["activation"], 10.0, 1e9)
    got = run_onnx(model, np.concatenate([obs, mirrored_obs]), tmp_path)[0]
    np.testing.assert_allclose(got[:512], a, rtol=1e-5, atol=3e-5)
    np.testing.assert_allclose(got[512:], got[:512][:, env.action_perm], rtol=1e-5, atol=3e-5)
    # Without the flag the agent is the plain network on the stored normaliser, to the bit.
    assert plain.mirror is None and plain.log_std(ts.params) is ts.params["log_std"]
    direct = plain.actor_net.apply(ts.params["actor"], ts.actor_norm(jp.asarray(obs)))
    np.testing.assert_array_equal(np.asarray(plain.act(ts, jp.asarray(obs))), np.asarray(direct))
    with pytest.raises(ValueError):
        from sandro_rl.train import make_agent
        make_agent(env, {**cfg, "train": {**cfg["train"], "algorithm": "fpo"}})
