"""The gait clock of the stepping policy (configs/fun_step.yaml: commands.gait, gait.py).

The environment runs on the CPU through MJX's JAX backend.
"""

import math
from pathlib import Path

import jax
import jax.numpy as jp
import mujoco
import numpy as np
import pytest

from sandro_rl import config as config_mod, gait, terrain
from sandro_rl.interface import PolicyInterface
from sandro_rl.robot import RobotSpec

OVERRIDES = ["env.impl=jax", "env.graph_mode=null"]
CFG = {"rate_hz": [1.0, 3.0], "lift_m": [0.015, 0.05]}
PARENT = Path(__file__).resolve().parents[1] / "policies" / "agile_terrain_v9s"


@pytest.fixture(scope="module")
def spec():
    return RobotSpec.load()


@pytest.fixture(scope="module")
def cfg():
    return config_mod.load("fun_step.yaml", OVERRIDES + ["env.rewards.weights.gait_impact=-20.0"])


@pytest.fixture(scope="module")
def env(cfg):
    from sandro_rl.env import SandroEnv
    return SandroEnv(cfg)


@pytest.fixture(scope="module")
def fns(env):
    step = jax.jit(lambda s, a: env.step(env.mjx_model, s, a, jp.zeros(8)))
    state = jax.jit(lambda k: env.reset(env.mjx_model, k, jp.zeros(8), False))(jax.random.key(1))
    return step, state


def _at(env, fns, rate, phase, lift=0.03, raise_m=0.0, steps=1):
    """The state `steps` policy steps on from a stand (settled first), the clock set to arrive
    at `phase` (cycles) with this rate, the whole robot raised by raise_m before the last step."""
    step, state = fns
    hold = {"command_timer": jp.float32(50.0), "push_timer": jp.float32(50.0),
            "command": state.info["command"].at[0:2].set(0.0)}
    state = state.replace(info={**state.info, **hold, "gait": jp.array([0.0, 0.0, 0.0])})
    for _ in range(15):                                    # the reset's tilt settles onto both tyres
        state = step(state, jp.zeros(6))
    start = 2.0 * math.pi * phase - 2.0 * math.pi * rate * env.dt * steps
    info = {**state.info, "gait": jp.array([rate, lift, 0.0]), "gait_phase": jp.float32(start % (2.0 * math.pi))}
    data = state.data.replace(qpos=state.data.qpos.at[2].add(raise_m))
    state = state.replace(data=data, info=info)
    for _ in range(steps):
        state = step(state, jp.zeros(6))
    return state


# ---------------------------------------------------------------- the clock

def test_the_windows_of_a_cycle():
    """The right tyre swings about a quarter of the cycle and the left about three quarters;
    one tyre is always asked on the floor, and at the cycle's start and middle both are."""
    c = gait.settings(CFG)
    for u in np.linspace(0.0, 1.0, 201):
        swing, stance = gait.windows(2.0 * math.pi * u, c)
        assert swing.sum() <= 1.0 and stance.sum() >= 1.0
        assert not np.any((swing > 0) & (stance > 0))
    assert gait.windows(2.0 * math.pi * 0.25, c)[0].tolist() == [1.0, 0.0]
    assert gait.windows(2.0 * math.pi * 0.75, c)[0].tolist() == [0.0, 1.0]
    for u in (0.0, 0.5):
        assert gait.windows(2.0 * math.pi * u, c)[1].tolist() == [1.0, 1.0]
    half = 0.5 * c["swing_fraction"]
    assert gait.windows(2.0 * math.pi * (0.25 + half + 0.5 * c["margin_fraction"]), c)[1][0] == 0.0   # the margin


def test_half_a_cycle_on_is_the_other_wheels_step():
    """The windows at phase + pi are those at phase with the tyres swapped, and the clock's
    inputs change sign in sin and cos only: the mirror map of the observation."""
    c = gait.settings(CFG)
    for u in np.linspace(0.0, 1.0, 97):
        phase = 2.0 * math.pi * u
        swing, stance = gait.windows(phase, c)
        other_swing, other_stance = gait.windows(phase + math.pi, c)
        np.testing.assert_array_equal(swing[::-1], other_swing)
        np.testing.assert_array_equal(stance[::-1], other_stance)
        np.testing.assert_allclose(gait.observation(phase + math.pi, 2.0, 0.03, c),
                                   gait.observation(phase, 2.0, 0.03, c) * [-1, -1, 1, 1], atol=1e-12)


def test_rate_zero_is_rolling():
    """No rate: the four inputs are zero whatever the phase and the lift, and the clock rests."""
    c = gait.settings(CFG)
    assert gait.observation(1.3, 0.0, 0.04, c).tolist() == [0.0] * 4
    assert float(gait.advance(2.0, 0.0, 0.0, 0.01)) == 0.0
    assert float(gait.advance(0.0, 2.0, 0.0, 0.01)) == pytest.approx(2.0 * math.pi * 2.0 * 0.01)
    assert float(gait.advance(2.0 * math.pi - 0.01, 2.0, 0.0, 0.01)) < 0.2      # it wraps


def test_the_swing_windows_leave_a_tyre_on_the_floor():
    with pytest.raises(ValueError, match="half a cycle"):
        gait.settings({**CFG, "swing_fraction": 0.5})
    with pytest.raises(ValueError, match="unknown"):
        gait.settings({**CFG, "swing": 0.3})
    assert gait.settings(None) is None and gait.settings({}) is None


# ---------------------------------------------------------------- off by default

def test_without_the_option_nothing_changes(spec):
    """A config without commands.gait: no clock input, no tyre force in the critic, and the
    flat model is the description's own object (no sensor added)."""
    from sandro_rl.env import SandroEnv
    parent = SandroEnv(config_mod.load("agile_terrain_v9s.yaml", OVERRIDES))
    assert not parent.has_gait and "gait" not in parent.actor_layout.names
    assert "tyre_force" not in parent.critic_layout.names
    assert parent.actor_obs_size == 26 * 4
    assert parent.mj_model.nsensor == spec.model.nsensor
    assert terrain.build(spec, {}) is spec.model
    assert PolicyInterface(config_mod.load("agile_terrain_v9s.yaml"), spec).frame(
        [1, 0, 0, 0], np.zeros(3), np.zeros(3), spec.stand_q, np.zeros(6), np.zeros(6), [0, 0, 0.15, 0]).shape == (26,)


def test_the_touch_sensors_come_after_the_models_own(spec):
    m = terrain.build(spec, {}, tyre_touch=True)
    assert m.nsensor == spec.model.nsensor + 2
    np.testing.assert_array_equal(m.sensor_adr[: spec.model.nsensor], spec.model.sensor_adr)
    assert [m.sensor(spec.model.nsensor + k).name.split("_")[0] for k in range(2)] == ["right", "left"]
    np.testing.assert_array_equal(m.geom_friction[: spec.model.ngeom], spec.model.geom_friction)
    assert m.nq == spec.model.nq and m.ngeom == spec.model.ngeom


# ---------------------------------------------------------------- observation and mirror

def test_layout_and_mirror(env):
    assert env.actor_layout.names[-1] == "gait" and env.actor_layout.size == 30
    assert env.critic_layout.names[-1] == "tyre_force"
    rng = np.random.default_rng(0)
    obs = rng.normal(size=env.actor_obs_size)
    assert np.allclose(env.mirror_actor_obs(env.mirror_actor_obs(obs)), obs)
    critic = rng.normal(size=env.critic_obs_size)
    assert np.allclose(env.mirror_critic_obs(env.mirror_critic_obs(critic)), critic)
    from sandro_rl import equivariant
    equivariant.mirror_maps(env)        # raises unless the maps are involutions


def test_the_mirror_sends_the_phase_half_a_cycle_on(env, fns):
    """The mirrored actor observation holds, in every stacked frame, the clock of the phase
    plus half a cycle; the critic's tyre forces swap."""
    state = _at(env, fns, rate=2.0, phase=0.2, steps=5)
    frames = np.asarray(env.mirror_actor_obs(state.obs["actor"])).reshape(env.history, -1)
    phase = float(state.info["gait_phase"])
    for k in range(env.history):
        want = gait.observation(phase - k * 2.0 * math.pi * 2.0 * env.dt + math.pi, 2.0, 0.03, env.gait)
        np.testing.assert_allclose(frames[k, -4:], want, atol=1e-5)
    critic = np.asarray(state.obs["critic"])
    np.testing.assert_allclose(np.asarray(env.mirror_critic_obs(state.obs["critic"]))[-2:], critic[-2:][::-1])


def test_interface_matches_environment(env, cfg, spec):
    iface = PolicyInterface(cfg, spec)
    rng = np.random.default_rng(1)
    for rate in (0.0, 1.7):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        sensed = np.concatenate([q, rng.normal(size=3), rng.normal(size=3) * 9.81,
                                 spec.stand_q + rng.normal(size=6) * 0.2, rng.normal(size=6) * 5])
        last_action, ref = rng.uniform(-1, 1, 6), np.array([0.2, -0.5, 0.15, 0.03])
        info = {"params": {"mount": jp.eye(3), "gyro_bias": jp.zeros(3), "vel_gain": jp.ones(6)},
                "command_ref": jp.asarray(ref), "last_action": jp.asarray(last_action),
                "gait": jp.array([rate, 0.04, 0.0]), "gait_phase": jp.float32(2.1)}
        want, _ = env._actor_frame(jp.asarray(sensed, dtype=jp.float32), info)
        got = iface.frame(sensed[0:4], sensed[4:7], sensed[7:10], sensed[10:16], sensed[16:22], last_action, ref,
                          gait=gait.observation(2.1, rate, 0.04, iface.gait))
        np.testing.assert_allclose(got, np.asarray(want), rtol=1e-5, atol=1e-5)
        assert (np.abs(got[-4:]).sum() == 0.0) == (rate == 0.0)


# ---------------------------------------------------------------- the reward

def test_standing_the_tyres_carry_the_weight(env, fns):
    state = _at(env, fns, rate=0.0, phase=0.0, steps=30)
    force = np.asarray(state.obs["critic"])[-2:] * env.weight_n
    assert force.sum() == pytest.approx(env.weight_n, rel=0.08)
    assert abs(force[0] - force[1]) < 0.2 * env.weight_n


def test_rolling_pays_nothing_of_the_schedule(env, fns):
    state = _at(env, fns, rate=0.0, phase=0.0)
    for name in ("gait_swing", "gait_swing_force", "gait_stance_air", "gait_overshoot", "gait_on", "gait_single"):
        assert float(state.metrics[name]) == 0.0


def test_a_shuffle_costs_and_earns_nothing(env, fns):
    """Both tyres on the floor in the right tyre's swing window: no swing pay, and the weight
    on that tyre costs. In the double-stance part of the cycle nothing does."""
    w = env.cfg["rewards"]["weights"]
    state = _at(env, fns, rate=2.0, phase=0.25)
    assert float(state.metrics["gait_swing"]) == 0.0
    share = float(np.asarray(state.obs["critic"])[-2])
    assert 0.3 < share < 0.7
    assert float(state.metrics["gait_swing_force"]) == pytest.approx(w["gait_swing_force"] * env.dt * share, rel=1e-3)
    assert float(state.metrics["gait_stance_air"]) == 0.0
    assert float(state.metrics["gait_single"]) == 0.0
    both = _at(env, fns, rate=2.0, phase=0.5)
    assert float(both.metrics["gait_swing_force"]) == 0.0 and float(both.metrics["gait_stance_air"]) == 0.0


def test_a_hop_costs(env, fns):
    """Both tyres 4 cm off the floor in the right tyre's swing window: the left one is in its
    stance window and off the floor, which costs; the right one is paid its clearance, which
    is less than the hop costs."""
    w = env.cfg["rewards"]["weights"]
    state = _at(env, fns, rate=2.0, phase=0.25, lift=0.03, raise_m=0.04)
    assert float(state.metrics["gait_stance_air"]) == pytest.approx(w["gait_stance_air"] * env.dt)
    assert float(state.metrics["gait_flight"]) == 1.0 and float(state.metrics["gait_single"]) == 0.0
    assert 0.0 < float(state.metrics["gait_swing"]) <= w["gait_swing"] * env.dt * 1.0001
    # In the double-stance part of the cycle a hop costs twice and earns nothing.
    both = _at(env, fns, rate=2.0, phase=0.5, raise_m=0.04)
    assert float(both.metrics["gait_stance_air"]) == pytest.approx(2.0 * w["gait_stance_air"] * env.dt)
    assert float(both.metrics["gait_swing"]) == 0.0


def test_a_hard_landing_costs(env, fns):
    """Dropped from 4 cm onto both tyres while stepping: the force's peak over the physics
    steps is several weights and costs; standing costs nothing."""
    state = _at(env, fns, rate=2.0, phase=0.5, raise_m=0.04, steps=12)
    assert float(state.metrics["gait_impact"]) == 0.0           # settled again
    step, _ = fns
    state = _at(env, fns, rate=2.0, phase=0.4, raise_m=0.04, steps=1)
    worst = 0.0
    for _ in range(12):
        state = step(state, jp.zeros(6))
        worst = min(worst, float(state.metrics["gait_impact"]))
    assert worst < 0.0
    assert float(_at(env, fns, rate=2.0, phase=0.5).metrics["gait_impact"]) == 0.0


def test_the_wheel_lift_constraint_waits_out_a_step(env, fns):
    """A wheel 4 cm up is a constraint violation while rolling and none while stepping."""
    rolling = _at(env, fns, rate=0.0, phase=0.0, raise_m=0.06)
    stepping = _at(env, fns, rate=2.0, phase=0.25, raise_m=0.06)
    assert float(rolling.cat_delta) > 0.05
    assert float(stepping.cat_delta) < 0.5 * float(rolling.cat_delta)


def test_a_stepping_command_is_slower(env):
    command = jp.array([1.0, -2.0, 0.15, 0.05])
    slow = env.gait["speed_fraction"]
    np.testing.assert_allclose(env._gait_command(command, jp.array([2.0, 0.03, 0.0])), [slow, -2.0 * slow, 0.15, 0.05])
    np.testing.assert_allclose(env._gait_command(command, jp.array([0.0, 0.0, 0.0])), command)
    draws = np.asarray(jax.vmap(env._sample_gait)(jax.random.split(jax.random.key(0), 2000)))
    on = draws[:, 0] > 0
    assert abs(on.mean() - env.gait["probability"]) < 0.05
    assert draws[on, 0].min() >= env.gait["rate_hz"][0] and draws[on, 0].max() <= env.gait["rate_hz"][1]
    assert np.all(draws[~on, 1] == 0.0)
    assert sorted(set(np.round(draws[:, 2].astype(float), 3).tolist())) == [0.0, 3.142]     # either wheel first


# ---------------------------------------------------------------- resuming a policy without the clock

@pytest.mark.skipif(not (PARENT / "checkpoint.msgpack").exists(), reason="policies/agile_terrain_v9s not present")
def test_a_resumed_policy_starts_as_its_parent(env):
    """agile_terrain_v9s widened for the clock: zero weights on the new inputs, so with any
    clock it acts as v9s does on the same observation without it."""
    from sandro_rl import checkpoint, export, train
    payload, meta = checkpoint.load(PARENT)
    wide = train.widen_for_profile(payload, env)
    assert np.asarray(wide["actor_norm"]["mean"]).size == env.actor_obs_size
    assert np.asarray(wide["critic_norm"]["mean"]).size == env.critic_obs_size
    keep, _ = env.blind_indices()
    rng = np.random.default_rng(3)
    obs = rng.normal(size=(16, env.actor_obs_size)) * np.sqrt(np.asarray(wide["actor_norm"]["var"])) \
        + np.asarray(wide["actor_norm"]["mean"])
    activation = meta["config"]["train"]["activation"]
    want = export.reference_forward(payload, activation, obs[:, keep])
    got = export.reference_forward(wide, activation, obs)
    np.testing.assert_allclose(got, want, atol=1e-5)
    # Rolling, the new inputs are zero and normalise to zero.
    gait_inputs = np.setdiff1d(np.arange(env.actor_obs_size), keep)
    assert len(gait_inputs) == 4 * env.history
    np.testing.assert_array_equal(np.asarray(wide["actor_norm"]["mean"])[gait_inputs], 0.0)


# ---------------------------------------------------------------- the evaluator's controller

def test_the_controller_runs_the_clock_while_a_rate_is_asked(cfg, spec):
    from sandro_rl.evaluate import PolicyController
    iface = PolicyInterface(cfg, spec)
    seen = []
    controller = PolicyController(iface, lambda obs: seen.append(obs.copy()) or np.zeros(6), fall_angle_rad=1.0)
    quat = np.array([1.0, 0.0, 0.0, 0.0])
    args = (quat, np.zeros(3), np.zeros(3), spec.stand_q, np.zeros(6))
    controller.reset(*args, 0.17)
    rolling, stepping = [0.0] * 7, [0.0, 0.0, 0.0, 0.0, 0.0, 2.0, 0.03]
    for _ in range(3 * 5):
        controller.update(*args, rolling, 1 / 300)
    assert np.all(seen[-1].reshape(iface.history, -1)[:, -4:] == 0.0) and controller.gait_phase == 0.0
    for _ in range(3 * 10):
        controller.update(*args, stepping, 1 / 300)
    assert controller.gait_phase == pytest.approx(10 * 2.0 * math.pi * 2.0 * iface.dt)
    newest = seen[-1].reshape(iface.history, -1)[0, -4:]
    np.testing.assert_allclose(newest, gait.observation(controller.gait_phase, 2.0, 0.03, iface.gait))
    # A rate beyond the trained range is clipped; letting go stops and rests the clock.
    controller.update(*args, [0.0, 0.0, 0.0, 0.0, 0.0, 9.0, 0.5], 1 / 300)
    controller.update(*args, [0.0, 0.0, 0.0, 0.0, 0.0, 9.0, 0.5], 1 / 300)
    controller.update(*args, [0.0, 0.0, 0.0, 0.0, 0.0, 9.0, 0.5], 1 / 300)
    assert controller.gait_rate == iface.gait["rate_hz"][1] and controller.gait_lift == iface.gait["lift_m"][1]
    for _ in range(3):
        controller.update(*args, rolling, 1 / 300)
    assert controller.gait_phase == 0.0 and np.all(seen[-1].reshape(iface.history, -1)[0, -4:] == 0.0)


def test_the_wheel_lock_holds_both_wheels_while_stepping(cfg, spec):
    from sandro_rl.evaluate import PolicyController
    iface = PolicyInterface(cfg, spec)
    controller = PolicyController(iface, lambda obs: np.full(6, 0.5), fall_angle_rad=1.0)
    assert controller.wheel_lock_kd == 0.0
    controller.wheel_lock_kd = 4.0
    quat = np.array([1.0, 0.0, 0.0, 0.0])
    args = (quat, np.zeros(3), np.zeros(3), spec.stand_q, np.zeros(6))
    controller.reset(*args, 0.17)
    free = iface.frames(np.full(6, 0.5))
    for _ in range(6):
        frames = controller.update(*args, [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.03], 1 / 300).copy()
    for wheel in iface.wheel_idx:
        assert frames[:, wheel].tolist() == [0.0, 0.0, 0.0, 4.0, 0.0]
    np.testing.assert_array_equal(frames[:, iface.leg_idx], free[:, iface.leg_idx])
    for _ in range(6):                                     # rolling: the wheels are the policy's
        frames = controller.update(*args, [0.0] * 7, 1 / 300)
    np.testing.assert_array_equal(frames, free)


def test_the_wheel_lock_in_training_is_the_same_frames(cfg):
    from sandro_rl.env import SandroEnv
    locked = SandroEnv(config_mod.load("fun_step.yaml", OVERRIDES + ["env.commands.gait.wheel_lock_kd=4.0"]))
    step = jax.jit(lambda s, a: locked.step(locked.mjx_model, s, a, jp.zeros(8)))
    state = jax.jit(lambda k: locked.reset(locked.mjx_model, k, jp.zeros(8), False))(jax.random.key(1))
    hold = {"command_timer": jp.float32(50.0), "push_timer": jp.float32(50.0)}
    wheels = np.asarray(locked.wheel_idx)
    stepping = step(state.replace(info={**state.info, **hold, "gait": jp.array([2.0, 0.03, 0.0])}), jp.full(6, 0.5))
    np.testing.assert_allclose(np.asarray(stepping.info["frame"])[:, wheels], [[0, 0], [0, 0], [0, 0], [4, 4], [0, 0]])
    rolling = step(state.replace(info={**state.info, **hold, "gait": jp.array([0.0, 0.0, 0.0])}), jp.full(6, 0.5))
    assert np.all(np.asarray(rolling.info["frame"])[1, wheels] != 0.0)
    assert np.all(np.asarray(rolling.info["frame"])[3, wheels] == locked.cfg["action"]["wheels"]["kd_nm_s_rad"])


def test_ground_forces_of_a_standing_robot(spec):
    """The evaluator's contact forces: the two tyres carry the robot's weight, nothing else does."""
    from sandro_rl import evaluate
    m = mujoco.MjModel.from_xml_path(str(spec.scene))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "stand"))
    for _ in range(40):
        mujoco.mj_step(m, d)
    force = evaluate.ground_forces(m, d, evaluate.tyre_ids(spec, m))
    weight = 9.81 * float(m.body_subtreemass[spec.torso_body])
    assert force[2] == 0.0
    assert force[:2].sum() == pytest.approx(weight, rel=0.35)      # limp, 33 ms in: settling
    assert force[0] > 5.0 and force[1] > 5.0


def test_the_edge_reflex_can_hold_the_step_input(cfg, spec):
    """Evaluation only (SANDRO_STEP_REFLEX): tyres held by an edge (rim speed ahead of the
    forward reference, the body pitching on) start the clock with the rate and lift given, for
    the reflex's hold; nothing starts it on a flat floor."""
    from sandro_rl import reflex
    from sandro_rl.evaluate import PolicyController
    iface = PolicyInterface(cfg, spec)
    controller = PolicyController(iface, lambda obs: np.zeros(6), fall_angle_rad=1.0)
    controller.step_reflex = {"rate_hz": 2.0, "lift_m": 0.04, "reflex": reflex.settings({"split_m": 0.0})}
    quat = np.array([1.0, 0.0, 0.0, 0.0])
    still = (quat, np.zeros(3), np.zeros(3), spec.stand_q, np.zeros(6))
    controller.reset(*still, 0.17)
    drive = [0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    rolling = np.zeros(6)
    rolling[iface.wheel_idx] = 0.5 / iface.wheel_radius
    for _ in range(3 * 150):                               # up to speed, wheels at the reference
        controller.update(quat, np.zeros(3), np.zeros(3), spec.stand_q, rolling, drive, 1 / 300)
    assert controller.gait_rate == 0.0 and controller.reflex_fired == 0
    held = np.zeros(6)
    held[iface.wheel_idx] = 1.2 / iface.wheel_radius        # slipping on the edge
    for _ in range(3 * 4):
        controller.update(quat, np.array([0.0, 1.0, 0.0]), np.zeros(3), spec.stand_q, held, drive, 1 / 300)
    assert controller.gait_rate == 2.0 and controller.gait_lift == 0.04 and controller.reflex_fired == 1
    for _ in range(3 * 150):                               # 1.5 s on: the hold (0.8 s) has run out
        controller.update(quat, np.zeros(3), np.zeros(3), spec.stand_q, rolling, drive, 1 / 300)
    assert controller.gait_rate == 0.0 and controller.gait_phase == 0.0


# ---------------------------------------------------------------- the operator at a ledge

@pytest.fixture(scope="module")
def ledge_env():
    from sandro_rl.env import SandroEnv
    return SandroEnv(config_mod.load("fun_step_ledge.yaml", OVERRIDES))


def _before_a_plank(env, gap, height, forward):
    """One step from a stand with the first plank square across the heading, its face `gap` m
    ahead of the tyres' fronts and `height` m tall, the forward reference at `forward`."""
    step = jax.jit(lambda s, a: env.step(env.mjx_model, s, a, jp.zeros(8)))
    state = jax.jit(lambda k: env.reset(env.mjx_model, k, jp.zeros(8), False))(jax.random.key(2))
    data = state.data
    r = np.asarray(data.site_xmat[env.spec.imu_site]).reshape(3, 3) @ np.asarray(env.body_from_imu)
    heading = np.array([r[0, 0], r[1, 0], 0.0])
    heading /= np.linalg.norm(heading)
    yaw = math.atan2(heading[1], heading[0])
    axle = np.asarray(data.xanchor[env.spec.wheel_joint_ids]).mean(axis=0)
    half_depth = env.terrain.items[0]["geoms"][0]["size"][0]
    centre = axle + (env.wheel_radius + gap + half_depth) * heading
    idx = int(env.terrain.mocap_ids[0])
    parked = np.asarray(data.mocap_pos).copy()
    parked[:, 2] = -5.0                                     # every other obstacle out of the way
    parked[idx] = [centre[0], centre[1], height]
    quat = np.asarray(data.mocap_quat).copy()
    quat[idx] = [math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)]
    data = data.replace(mocap_pos=jp.asarray(parked), mocap_quat=jp.asarray(quat))
    ref = state.info["command_ref"].at[0].set(forward)
    command = state.info["command"].at[0].set(1.0).at[1].set(0.0)
    info = {**state.info, "command_ref": ref, "command": command, "command_timer": jp.float32(50.0),
            "push_timer": jp.float32(50.0), "gait": jp.zeros(3), "gait_base": jp.zeros(3)}
    return step(state.replace(data=data, info=info), jp.zeros(6)), step


def test_the_step_input_is_held_at_a_ledge(ledge_env):
    """Driving at a 5 cm face 3 cm ahead of the tyres: the step input is held with a lift of
    the height plus the margin and a rate from the range, and the forward command is the
    operator's ledge speed. Standing in front of it, or with the face far ahead, nothing is."""
    env = ledge_env
    e = env.gait["at_edges"]
    state, step = _before_a_plank(env, gap=0.03, height=0.05, forward=0.3)
    assert float(state.info["gait_edge_timer"]) == pytest.approx(e["hold_s"])
    rate, lift, _ = np.asarray(state.info["gait"])
    assert e["rate_hz"][0] <= rate <= e["rate_hz"][1]
    assert lift == pytest.approx(0.05 + e["margin_m"], abs=2e-3)
    assert float(state.metrics["gait_edge"]) == 1.0 and float(state.metrics["gait_on"]) == 1.0
    assert float(state.info["gait_rise"]) == pytest.approx(0.05, abs=2e-3)
    assert np.asarray(state.obs["actor"]).reshape(env.history, -1)[0, -2] > 0.0      # the policy is told
    for _ in range(15):                                    # asked for 1 m/s: it gets the ledge speed
        state = step(state, jp.zeros(6))
    assert float(state.info["command_ref"][0]) == pytest.approx(e["speed_m_s"], abs=1e-5)
    standing, _ = _before_a_plank(env, gap=0.03, height=0.05, forward=0.0)
    assert float(standing.info["gait_edge_timer"]) < 0.0 and float(standing.info["gait"][0]) == 0.0
    far, _ = _before_a_plank(env, gap=0.30, height=0.05, forward=0.3)
    assert float(far.info["gait_edge_timer"]) < 0.0
    wall, _ = _before_a_plank(env, gap=0.03, height=0.085, forward=0.3)      # the plank's full height: within reach
    assert float(wall.info["gait_edge_timer"]) > 0.0 and float(wall.info["gait"][1]) == pytest.approx(0.10, abs=1e-6)


def test_the_hold_runs_out_and_the_sampled_input_returns():
    c = gait.edge_settings({})
    seen, timer = gait.edge_hold(-1.0, 0.05, 0.3, c, 0.01)
    assert seen and timer == c["hold_s"]
    for _ in range(int(c["hold_s"] / 0.01) - 1):
        seen, timer = gait.edge_hold(timer, 0.0, 0.3, c, 0.01)
        assert not seen and timer > 0.0
    for _ in range(3):
        _, timer = gait.edge_hold(timer, 0.0, 0.3, c, 0.01)
    assert timer <= 0.0
    assert not gait.edge_hold(-1.0, 0.2, 0.3, c, 0.01)[0]           # too tall to step onto
    assert not gait.edge_hold(-1.0, 0.01, 0.3, c, 0.01)[0]          # a door sill: rolled over
    with pytest.raises(ValueError, match="unknown"):
        gait.edge_settings({"look": 1})


def test_reaching_over_a_face_is_paid(ledge_env):
    """At a ledge with the right tyre swinging and off the floor: nothing while the axles are
    level, more the further the swinging axle is ahead, all of it at reach_m."""
    env = ledge_env
    state, _ = _before_a_plank(env, gap=0.03, height=0.05, forward=0.3)
    truth = env._truth(state.data, state.info)
    info = {**state.info, "gait_phase": jp.float32(2.0 * math.pi * 0.25)}
    w = env.cfg["rewards"]["weights"]["gait_reach"] * env.dt
    paid = []
    for lead in (0.0, 0.04, 0.08, 0.12):
        t = {**truth, "tyre_force": jp.array([0.0, 40.0]), "clearance": jp.array([0.06, 0.0]),
             "wheel_along": jp.array([lead, 0.0]), "tyre_force_peak": jp.array([0.0, 40.0])}
        _, terms = env._reward(t, info, jp.zeros(6), jp.zeros(6), jp.zeros(6), jp.zeros((env.decimation, 6)), jp.float32(0.0))
        paid.append(float(terms["gait_reach"]) / w)
    np.testing.assert_allclose(paid, [0.0, 0.5, 1.0, 1.0], atol=1e-5)
    # The left tyre on the ledge already: the right one level with it is paid in full.
    t = {**truth, "tyre_force": jp.array([0.0, 40.0]), "clearance": jp.array([0.06, 0.0]), "wheel_along": jp.zeros(2),
         "wheel_ground": jp.array([0.0, 0.05]), "tyre_force_peak": jp.array([0.0, 40.0])}
    info_up = {**info, "gait_floor": jp.float32(0.0), "gait_rise": jp.float32(0.05)}
    _, terms = env._reward(t, info_up, jp.zeros(6), jp.zeros(6), jp.zeros(6), jp.zeros((env.decimation, 6)), jp.float32(0.0))
    assert float(terms["gait_reach"]) / w == pytest.approx(1.0)
    assert float(terms["gait_up"]) == pytest.approx(env.cfg["rewards"]["weights"]["gait_up"] * env.dt)


def test_the_stride_puts_the_swinging_wheel_ahead_as_it_lands():
    """gait.stride: the right axle is asked furthest ahead where its swing window ends (0.4 of
    the cycle), the left one half a cycle on; nothing while rolling; the mirror reverses it."""
    for u in np.linspace(0.0, 1.0, 41):
        phase = 2.0 * math.pi * u
        assert float(gait.stride(phase + math.pi, 2.0, 0.08, 0.0)) == pytest.approx(-float(gait.stride(phase, 2.0, 0.08, 0.0)), abs=1e-9)
    assert float(gait.stride(2.0 * math.pi * 0.4, 2.0, 0.08, 0.0)) == pytest.approx(0.08)
    assert float(gait.stride(2.0 * math.pi * 0.9, 2.0, 0.08, 0.0)) == pytest.approx(-0.08)
    assert float(gait.stride(2.0 * math.pi * 0.3, 2.0, 0.08, 0.1)) == pytest.approx(0.08)       # a tenth of a cycle early
    assert float(gait.stride(1.0, 0.0, 0.08, 0.0)) == 0.0


def test_at_a_ledge_the_split_asked_strides_with_the_clock(ledge_env):
    """With the step input held at a ledge the split reference moves with the clock, at the
    roll channel's rate limit; standing in front of the ledge it stays where it was."""
    env = ledge_env
    assert env.gait["at_edges"]["stride_m"] > 0.0
    state, step = _before_a_plank(env, gap=0.03, height=0.05, forward=0.3)
    split = []
    for _ in range(60):
        state = step(state.replace(info={**state.info, "command": state.info["command"].at[3].set(0.0)}), jp.zeros(6))
        split.append(float(state.info["command_ref"][3]))
    assert max(split) > 0.03 and min(split) < -0.03
    assert max(abs(b - a) for a, b in zip(split, split[1:])) <= env.roll_rate * env.dt + 1e-6
    standing, step = _before_a_plank(env, gap=0.03, height=0.05, forward=0.0)
    start = float(standing.info["command_ref"][3])
    for _ in range(20):
        standing = step(standing.replace(info={**standing.info, "command": standing.info["command"].at[3].set(start).at[0].set(0.0)}), jp.zeros(6))
    assert float(standing.info["command_ref"][3]) == pytest.approx(start, abs=1e-6)
