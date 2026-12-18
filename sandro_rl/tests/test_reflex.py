"""The edge reflex (sandro_rl/reflex.py, commands.split.reflex): its latch, the same numbers
from numpy and jax.numpy, and its place in the training environment and in the evaluator's
controller. On the CPU through MJX's JAX backend.
"""

import jax
import jax.numpy as jp
import numpy as np
import pytest

from sandro_rl import config as config_mod
from sandro_rl import reflex

OVERRIDES = ["env.impl=jax", "env.graph_mode=null"]
CFG = reflex.settings({"split_m": 0.08, "hold_s": 0.5, "rest_s": 0.3, "frames": 2})
RADIUS, DT = 0.067, 0.01
HELD = (np.array([18.0, 18.0]), 1.5, 0.5)        # wheels at 1.2 m/s for 0.5 asked, pitching on
ROLLING = (np.array([7.5, 7.5]), 0.0, 0.5)


def run(sequence, side=1.0, xp=np):
    state, out = reflex.initial(xp), []
    for wheel, rate, v_ref in sequence:
        state, pulse = reflex.step(state, xp.asarray(wheel), rate, v_ref, CFG, DT, RADIUS, side, xp)
        out.append(float(pulse))
    return np.array(out)


def test_no_reflex_without_the_key():
    assert reflex.settings(None) is None and reflex.settings({}) is None
    assert reflex.settings({"enabled": False, "split_m": 0.1}) is None
    with pytest.raises(ValueError):
        reflex.settings({"splitm": 0.1})


def test_a_pulse_needs_the_signature_for_two_steps_then_holds_and_rests():
    pulse = run([ROLLING] * 5 + [HELD, ROLLING, HELD, HELD] + [ROLLING] * 51 + [HELD] * 40 + [ROLLING] * 60)
    assert not pulse[:8].any()                    # one step with the signature is not enough
    start = 8
    assert pulse[start] == pytest.approx(0.08)
    held = int(round(CFG["hold_s"] / DT))
    assert np.allclose(pulse[start:start + held - 1], 0.08) and pulse[start + held + 1] == 0.0
    # Held by an edge again right after it: the next pulse waits for the rest to pass.
    again = start + int(round((CFG["hold_s"] + CFG["rest_s"]) / DT))
    assert not pulse[start + held + 1:again - 1].any()
    assert pulse[again + 2] == pytest.approx(0.08)


def test_a_pulse_runs_on_while_the_wheels_are_still_held():
    """And from an edge met while it runs: 0.5 s from the last step with the signature."""
    pulse = run([HELD] * 30 + [ROLLING] * 30 + [HELD] * 3 + [ROLLING] * 80)
    assert np.allclose(pulse[1:30 + 30 + 3 + 48], 0.08)
    assert not pulse[30 + 30 + 3 + 52:].any()


def test_the_side_is_the_one_given_when_the_pulse_starts():
    pulse = run([HELD] * 10, side=-1.0)
    assert pulse[-1] == pytest.approx(-0.08)


def test_nothing_standing_rolling_or_pitching_back():
    standing = (np.array([18.0, 18.0]), 1.5, 0.0)
    braking = (np.array([18.0, 18.0]), -1.5, 0.5)     # a shove from the front: the body pitches back
    for case in (standing, ROLLING, braking):
        assert not run([case] * 20).any()


def test_backwards_is_the_mirror_of_forwards():
    wheel, rate, v_ref = HELD
    assert run([(-wheel, -rate, -v_ref)] * 10)[-1] == pytest.approx(0.08)
    assert not run([(wheel, rate, -v_ref)] * 10).any()


def test_numpy_and_jax_agree():
    rng = np.random.default_rng(0)
    sequence = []
    for _ in range(40):                              # stretches of 0.1 s, some of them held
        wheel, rate, v_ref = rng.uniform(-25, 25, 2), rng.normal() * 2.0, rng.uniform(-1, 1)
        sequence += [(wheel + rng.normal(size=2), rate, v_ref) for _ in range(10)]
    a = run(sequence)
    assert np.abs(a).max() > 0.0
    np.testing.assert_allclose(run(sequence, xp=jp), a, atol=1e-7)


@pytest.fixture(scope="module")
def env():
    from sandro_rl.env import SandroEnv
    return SandroEnv(config_mod.load("agile_terrain_v10c.yaml", OVERRIDES + ["env.terrain.type=flat"]))


def test_the_parent_config_has_no_reflex():
    """agile_terrain_v9s and every config before it: no reflex, no state for one."""
    cfg = config_mod.load("agile_terrain_v9s.yaml", OVERRIDES)
    assert reflex.settings(cfg["env"]["commands"]["split"].get("reflex")) is None


def test_a_pulse_reaches_the_command_reference_at_the_sticks_rate(env):
    """In training the pulse is added to the split command and shaped as the stick is; the
    observation layout is agile_terrain_v9s's."""
    assert env.reflex is not None and "reflex" in env.metric_names()
    assert env.actor_layout.names == ["gravity", "gyro", "leg_pos", "leg_vel", "wheel_vel", "last_action", "command"]
    step = jax.jit(lambda s, a: env.step(env.mjx_model, s, a, jp.zeros(8)))
    state = jax.jit(lambda k: env.reset(env.mjx_model, k, jp.zeros(8), False))(jax.random.key(1))
    assert np.allclose(state.info["reflex"], 0.0)
    command = state.info["command"].at[0].set(0.0).at[3].set(0.0)
    quiet = state.replace(info={**state.info, "command": command, "command_timer": jp.float32(10.0)})
    after = step(quiet, jp.zeros(6))
    assert float(after.info["command_ref"][3]) == 0.0 and float(after.metrics["reflex"]) == 0.0
    # A pulse with 0.2 s left, the left axle ahead.
    pulsing = quiet.replace(info={**quiet.info, "reflex": jp.array([0.0, 0.2, 0.8, -1.0])})
    refs = []
    for _ in range(30):
        pulsing = step(pulsing, jp.zeros(6))
        refs.append(float(pulsing.info["command_ref"][3]))
    rate = env.roll_rate * env.dt
    # At the height it stands at the stick's own clip (a roll's, in RlPolicyController) binds.
    reach = float(env.feasible_roll(0.08, pulsing.info["command_ref"][2]))
    assert 0.05 < reach <= 0.08
    assert refs[0] == pytest.approx(-rate, abs=1e-6) and min(refs) == pytest.approx(-reach, abs=1e-6)
    assert np.max(np.abs(np.diff(refs))) <= rate + 1e-6
    assert refs[-1] > min(refs)                       # released: on its way back to the centre
    off = quiet.replace(info={**quiet.info, "reflex": jp.array([0.0, 0.2, 0.8, -1.0]), "reflex_on": jp.float32(0.0)})
    assert float(step(off, jp.zeros(6)).info["command_ref"][3]) == 0.0


def test_the_evaluators_controller_adds_the_same_pulse(env):
    """evaluate.PolicyController is the reference for RlPolicyController: wheels at the
    limiter for half the speed asked and the body pitching on give the split reference
    the pulse, with the stick centred; the same without the reflex gives none."""
    from sandro_rl import evaluate
    from sandro_rl.interface import PolicyInterface
    from sandro_rl.robot import RobotSpec
    spec = RobotSpec.load()
    for with_reflex in (True, False):
        iface = PolicyInterface(env.config, spec)
        if not with_reflex:
            iface.reflex = None
        controller = evaluate.PolicyController(iface, lambda obs: np.zeros(6), 1.0)
        q, v = np.asarray(spec.stand_q, float), np.zeros(6)
        quat = np.array([1.0, 0.0, 0.0, 0.0])
        controller.reset(quat, np.zeros(3), np.zeros(3), q, v, 0.15)
        refs = []
        for cycle in range(3 * 60):
            held = cycle >= 3 * 30                    # 0.3 s to reach 0.5 m/s, then the edge
            if held:
                v[iface.wheel_idx] = 18.0
            controller.update(quat, np.array([0.0, 1.5 if held else 0.0, 0.0]), np.zeros(3), q, v,
                              [0.5, 0.0, 0.0, 0.0], 1.0 / 300.0)
            refs.append(controller.ref[3])
        if with_reflex:
            assert controller.reflex_fired == 1
            assert max(refs) == pytest.approx(iface.feasible_roll(0.08, controller.ref[2]), abs=1e-6)
            assert not np.any(refs[: 3 * 31])
        else:
            assert not np.any(refs)


def test_the_wheel_spin_penalty_is_paid_for_spinning_tyres_only():
    """rewards.weights.wheel_slip (agile_terrain_v10cw.yaml): nothing standing, the capped
    cost when the wheels spin at 20 rad/s under a robot that stands; no such term without
    the weight."""
    from sandro_rl.env import SandroEnv
    env = SandroEnv(config_mod.load("agile_terrain_v10cw.yaml", OVERRIDES + ["env.terrain.type=flat"]))
    assert "wheel_slip" not in SandroEnv(
        config_mod.load("agile_terrain_v10c.yaml", OVERRIDES + ["env.terrain.type=flat"])).metric_names()
    step = jax.jit(lambda s, a: env.step(env.mjx_model, s, a, jp.zeros(8)))
    state = jax.jit(lambda k: env.reset(env.mjx_model, k, jp.zeros(8), False))(jax.random.key(2))
    weight = env.cfg["rewards"]["weights"]["wheel_slip"] * env.dt
    standing = step(state, jp.zeros(6))
    assert float(standing.metrics["wheel_slip"]) == pytest.approx(0.0, abs=1e-6)
    wheels = np.asarray(env.dadr)[np.asarray(env.wheel_idx)]
    spinning = state.replace(data=state.data.replace(qvel=state.data.qvel.at[wheels].set(20.0)))
    action = jp.zeros(6).at[np.asarray(env.wheel_idx)].set(0.8)          # and kept spinning
    paid = float(step(spinning, action).metrics["wheel_slip"])
    assert weight <= paid < 0.3 * weight


def test_the_wheel_cap_holds_the_targets_only_while_a_pulse_runs():
    """wheel_cap_m_s: in the commanded direction the wheels' speed targets stop at the
    forward reference plus the cap; the other direction, and no pulse or no cap, are open."""
    cfg = {**CFG, "wheel_cap_m_s": 0.3}
    running, idle = np.array([0.0, 0.4, 0.6, 1.0], np.float32), reflex.initial()
    low, high = reflex.wheel_limits(running, 0.5, cfg, RADIUS)
    assert high == pytest.approx(0.8 / RADIUS) and low < -1e5
    low, high = reflex.wheel_limits(running, -0.5, cfg, RADIUS)
    assert low == pytest.approx(-0.8 / RADIUS) and high > 1e5
    for state, c in ((idle, cfg), (running, CFG)):
        low, high = reflex.wheel_limits(state, 0.5, c, RADIUS)
        assert low < -1e5 and high > 1e5
    jl, jh = reflex.wheel_limits(jp.asarray(running), jp.float32(0.5), cfg, RADIUS, jp)
    assert float(jh) == pytest.approx(0.8 / RADIUS) and float(jl) < -1e5


def test_the_cap_reaches_the_drives_in_training_and_in_the_evaluator():
    from sandro_rl import evaluate
    from sandro_rl.env import SandroEnv
    from sandro_rl.interface import PolicyInterface
    from sandro_rl.robot import RobotSpec
    env = SandroEnv(config_mod.load("agile_terrain_v10c.yaml", OVERRIDES + [
        "env.terrain.type=flat", "env.commands.split.reflex.wheel_cap_m_s=0.3"]))
    step = jax.jit(lambda s, a: env.step(env.mjx_model, s, a, jp.zeros(8)))
    state = jax.jit(lambda k: env.reset(env.mjx_model, k, jp.zeros(8), False))(jax.random.key(1))
    wheels = np.asarray(env.wheel_idx)
    ref = state.info["command_ref"].at[0].set(0.5)
    full = jp.zeros(6).at[wheels].set(1.0)                        # 25 rad/s asked of both wheels
    scale = env.cfg["action"]["wheels"]["scale_rad_s"]
    for running, want in ((0.4, 0.8 / env.wheel_radius), (0.0, scale)):
        s = state.replace(info={**state.info, "command_ref": ref, "command": ref,
                                "command_timer": jp.float32(10.0),
                                "reflex": jp.array([0.0, running, 0.6, 1.0])})
        after = step(s, full)
        np.testing.assert_allclose(np.asarray(after.info["frame"])[1, wheels], want, rtol=1e-5)
        np.testing.assert_allclose(np.asarray(after.info["last_action"])[wheels], 1.0)   # the policy's own
    iface = PolicyInterface(env.config, RobotSpec.load())
    controller = evaluate.PolicyController(iface, lambda obs: np.full(6, 1.0) * np.isin(np.arange(6), iface.wheel_idx), 1.0)
    q, v, quat = np.asarray(iface.stand_q, float), np.zeros(6), np.array([1.0, 0.0, 0.0, 0.0])
    controller.reset(quat, np.zeros(3), np.zeros(3), q, v, 0.15)
    controller.ref[0] = 0.5
    controller.reflex_state = np.array([0.0, 0.4, 0.6, 1.0], np.float32)
    frames = controller.update(quat, np.zeros(3), np.zeros(3), q, v, [0.5, 0.0, 0.0, 0.0], 1.0 / 300.0)
    np.testing.assert_allclose(frames[1, iface.wheel_idx], (controller.ref[0] + 0.3) / iface.wheel_radius, rtol=1e-6)
