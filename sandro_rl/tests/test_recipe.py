"""Experiment 4 (docs/DESIGN.md 37): the configs that combine the edge reflex, the equivariant
actor and the gradient penalty, what the mirror does to the reflex's pulse, and
scripts/recipe_screen.py's reading of the tools it runs."""

import importlib.util
from pathlib import Path

import numpy as np
import pytest

from sandro_rl import config as config_mod, equivariant, reflex

ROOT = Path(__file__).resolve().parents[1]
OVERRIDES = ["env.impl=jax", "env.graph_mode=null", "env.terrain.type=flat"]

def script(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "scripts" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


recipe_screen, average_checkpoints = script("recipe_screen"), script("average_checkpoints")


def parts(name):
    cfg = config_mod.load(name)
    train = cfg["train"]
    return (reflex.settings(cfg["env"]["commands"]["split"].get("reflex")) is not None,
            bool(train.get("equivariant_actor", False)), float(train.get("lipschitz", {}).get("coef", 0.0)))


def test_each_config_adds_what_it_says_and_nothing_else():
    assert parts("agile_terrain_v9s.yaml") == (False, False, 0.0)
    assert parts("agile_terrain_v10cs.yaml") == (True, False, 0.0)
    assert parts("agile_terrain_v11e.yaml") == (True, True, 0.0)
    assert parts("agile_terrain_v11l.yaml") == (True, False, 0.003)
    assert parts("agile_terrain_v11.yaml") == (True, True, 0.003)
    assert parts("agile_terrain_v11c.yaml") == (True, True, 0.001)
    assert parts("agile_terrain_v11ls.yaml") == (True, False, 0.003)
    base = config_mod.load("agile_terrain_v10cs.yaml")
    strong, plain = config_mod.load("agile_terrain_v11ls.yaml"), config_mod.load("agile_terrain_v11l.yaml")
    assert base["train"]["symmetry_coef"] == 0.5 and strong["train"]["symmetry_coef"] == 4.0
    assert strong["env"] == plain["env"]
    assert {**strong["train"], "symmetry_coef": 0.5} == plain["train"]
    for name in ("agile_terrain_v11e.yaml", "agile_terrain_v11l.yaml", "agile_terrain_v11.yaml",
                 "agile_terrain_v11c.yaml"):
        cfg = config_mod.load(name)
        assert cfg["env"] == base["env"]                      # the same task, planks and reflex
        rest = {k: v for k, v in cfg["train"].items() if k not in ("equivariant_actor", "lipschitz")}
        assert rest == {k: v for k, v in base["train"].items() if k not in ("equivariant_actor", "lipschitz")}
        if cfg["train"]["lipschitz"]["coef"] > 0:             # the rate channels only, as in section 35
            assert cfg["train"]["lipschitz"]["weights"] == {"default": 0.0, "gyro": 1.0, "leg_vel": 1.0, "wheel_vel": 1.0}


def test_the_mirror_turns_a_pulse_to_one_side_into_a_pulse_to_the_other():
    """What lets a strictly equivariant actor lead with one axle at a square edge: the split
    command, pulse included, is odd under the mirror in every stacked frame, the other
    commands and the signature's channels (wheel speeds swapped, pitch rate kept) are not, so
    the mirrored observation is that of the reflex with the other side."""
    from sandro_rl.env import SandroEnv
    env = SandroEnv(config_mod.load("agile_terrain_v11.yaml", OVERRIDES))
    assert env.reflex is not None and env.reflex["side"] == 0.0 and not env.has_lean
    maps = equivariant.mirror_maps(env)
    layout, frame = env.actor_layout, env.actor_layout.size
    start = dict(zip(layout.names, np.cumsum([0, *layout.sizes[:-1]])))
    perm, sign = np.asarray(maps["obs_perm"]), np.asarray(maps["obs_sign"])
    for k in range(env.history):
        c, g, w = (k * frame + start[n] for n in ("command", "gyro", "wheel_vel"))
        assert list(perm[c:c + 4]) == list(range(c, c + 4)) and list(sign[c:c + 4]) == [1, -1, 1, -1]
        assert perm[g + 1] == g + 1 and sign[g + 1] == 1                         # the pitch rate
        assert list(perm[w:w + 2]) == [w + 1, w] and list(sign[w:w + 2]) == [1, 1]
    # The same held wheels, mirrored (the two wheels swapped), with the other side drawn.
    cfg, wheels = env.reflex, np.array([19.0, 17.0])
    a, b = reflex.initial(), reflex.initial()
    for _ in range(5):
        a, right = reflex.step(a, wheels, 1.5, 0.5, cfg, env.dt, env.wheel_radius, 1.0)
        b, left = reflex.step(b, wheels[::-1], 1.5, 0.5, cfg, env.dt, env.wheel_radius, -1.0)
    assert right == pytest.approx(cfg["split_m"]) and left == -right


COURSE = ("runs/x_ck600:wheel_speed_limit=19.5 27 of 27   mjcf 9/9, fitted 9/9, heavy legs 9/9   "
          "over the last plank 26, of them upright at the end 26; over the hill 0\n")
SHOVES = ("runs/x_ck600, asked 1 m/s, limiter 19.5 rad/s: falls 2 of 18\n"
          "    cruise 0.74 .. 0.75 .. 0.76 m/s; after the shoves 0.74 .. 0.75 .. 0.75 m/s\n"
          "    fastest wheel 19.6 rad/s, within 1 rad/s of the limit for up to 1 % of a run; tilt up to 0.21 rad\n")
GATE = """yaw loop on the measured plant, 3-32 Hz

x_ck600 (100 Hz)
  standing         yaw-rate gain at 9 Hz 0.46 Nm per rad/s   phase crossing 12.2 Hz |L| 0.12

worst standing |L| at a phase crossing (above 1 it oscillates; aim for 0.5 or less):
  x_ck600          0.14  ok

the whole left-against-right loop (wheels, rear and front leg motors) on the measured 3-input plant, 3-37 Hz

x_ck600 (100 Hz)
  standing       max Re 0.30 at 28.7 Hz   all: no crossing   wheels alone: no crossing   legs alone: 25.3 Hz 0.37
  standing low   max Re 0.27 at 22.9 Hz   all: 25.5 Hz 0.36   wheels alone: no crossing   legs alone: 25.1 Hz 0.34

worst standing crossing of the whole loop (rl_flat_level_sysid rings on the robot at 0.8-0.9: aim for 0.5 or less):
  x_ck600          0.36  ok
"""


def test_the_tools_output_is_read():
    assert recipe_screen.parse_course(COURSE) == {"upright": 27, "cells": [9, 9, 9], "plank": 26}
    assert recipe_screen.parse_course("nothing") == {"upright": None, "plank": None}
    assert recipe_screen.parse_shoves(SHOVES) == {"falls": 2, "cruise": 0.75, "tilt": 0.21}
    gate = recipe_screen.parse_gate(GATE)
    assert gate == {"yaw_table": 0.14, "whole_loop": 0.36, "crossings": ["standing low: 25.5 Hz 0.36"]}


def numbers(**changes):
    r = {"course_0.5": {"upright": 27, "plank": 27}, "course_0.7": {"upright": 27, "plank": 27},
         "shoves": {"falls": 0, "cruise": 0.75, "tilt": 0.2}, "shoves_17.5": {"falls": 18, "cruise": 0.75, "tilt": 0.2},
         "gate_16": {"yaw_table": 0.22, "whole_loop": 0.0, "crossings": []},
         "gate_12": {"yaw_table": 0.25, "whole_loop": 0.0, "crossings": []},
         "gate_3hz": {"yaw_table": 0.4, "whole_loop": 0.4, "crossings": ["standing: 4 Hz 0.4"]},
         "creep": [0.010, -0.004, 0.0]}
    return {**r, **changes}


def test_the_verdict_is_all_four_and_only_those():
    """The limit at 17.5 rad/s and the loop behind the 3 Hz filter are printed, not judged."""
    assert recipe_screen.verdict(numbers()) == {"course": True, "shoves": True, "gate": True, "creep": True, "all": True}
    cases = {"course": {"course_0.7": {"upright": 26, "plank": 27}},
             "shoves": {"shoves": {"falls": 1, "cruise": 0.8, "tilt": 0.3}},
             "gate": {"gate_16": {"yaw_table": 0.20, "whole_loop": 0.31, "crossings": ["standing: 14 Hz 0.31"]}},
             "creep": {"creep": [0.0, -0.011, 0.0]}}
    for failed, change in cases.items():
        v = recipe_screen.verdict(numbers(**change))
        assert not v["all"] and [k for k in cases if not v[k]] == [failed]
    # Upright in front of the plank is not a crossing.
    assert not recipe_screen.verdict(numbers(**{"course_0.5": {"upright": 27, "plank": 0}}))["course"]
    assert recipe_screen.verdict(numbers(**{"course_0.5": {"upright": 27, "plank": 25}}))["all"]
    assert not recipe_screen.verdict(numbers(gate_12={"yaw_table": 0.26, "whole_loop": 0.0, "crossings": []}))["all"]
    unmeasured = recipe_screen.verdict(numbers(creep=[]))
    assert unmeasured["creep"] is None and not unmeasured["all"]
    assert "PASS" in recipe_screen.line("x", {**numbers(), "verdict": recipe_screen.verdict(numbers())})


def test_the_reflex_is_turned_with_the_policys_own_numbers(tmp_path, monkeypatch):
    import json
    monkeypatch.setattr(recipe_screen, "ROOT", tmp_path)
    for name, split in (("with", {"reflex": {"split_m": 0.06, "min_speed_m_s": 0.35, "side": 0, "probability": 0.5}}),
                        ("without", {"max_m": 0.16}), ("off", {"reflex": {"enabled": False}})):
        (tmp_path / name).mkdir()
        (tmp_path / name / "meta.json").write_text(json.dumps({"config": {"env": {"commands": {"split": split}}}}))
    turned = json.loads(recipe_screen.turned_reflex("with"))
    assert turned == {"split_m": 0.06, "min_speed_m_s": 0.35, "side": -1}
    assert reflex.settings(turned)["side"] == -1.0 and reflex.settings(turned)["split_m"] == 0.06
    assert recipe_screen.turned_reflex("without") is None and recipe_screen.turned_reflex("off") is None
    shown = {**numbers(), "other_0.5": {"upright": 27, "plank": 27}, "other_0.7": {"upright": 13, "plank": 24}}
    text = recipe_screen.line("x", {**shown, "verdict": recipe_screen.verdict(shown)})
    assert "left axle ahead 0.5: 27, 0.7: 13" in text and "PASS" in text                # printed, not judged


def test_a_folder_followed_by_iterations_is_a_run():
    assert recipe_screen.targets(["runs/a", "300", "400", "policies/b", "runs/c/", "600"]) == [
        ("runs/a", 300), ("runs/a", 400), ("policies/b", None), ("runs/c", 600)]


def test_the_mean_of_checkpoints_is_the_mean_of_weights_and_the_pooled_normaliser():
    rng = np.random.default_rng(0)
    data = [rng.normal(m, s, (20000, 3)) for m, s in ((0.0, 1.0), (1.0, 2.0), (-0.5, 0.5))]
    payloads = [{"params": {"actor": {"params": {"Dense_0": {"kernel": rng.normal(size=(3, 4)).astype(np.float32),
                                                             "bias": rng.normal(size=4).astype(np.float32)}}},
                            "log_std": rng.normal(size=6).astype(np.float32)},
                 "actor_norm": {"mean": d.mean(0).astype(np.float32), "var": d.var(0).astype(np.float32),
                                "count": np.float32(100 * (i + 1))}}
                for i, d in enumerate(data)]
    out = average_checkpoints.average(payloads)
    kernels = [p["params"]["actor"]["params"]["Dense_0"]["kernel"] for p in payloads]
    np.testing.assert_allclose(out["params"]["actor"]["params"]["Dense_0"]["kernel"], np.mean(kernels, 0), rtol=1e-6)
    np.testing.assert_allclose(out["params"]["log_std"], np.mean([p["params"]["log_std"] for p in payloads], 0), rtol=1e-6)
    everything = np.concatenate(data)
    np.testing.assert_allclose(out["actor_norm"]["mean"], everything.mean(0), atol=1e-5)
    np.testing.assert_allclose(out["actor_norm"]["var"], everything.var(0), rtol=1e-5)
    assert out["actor_norm"]["count"] == 300 and "critic_norm" not in out
    assert out["params"]["log_std"].dtype == np.float32
    # One checkpoint averaged is itself.
    same = average_checkpoints.average(payloads[:1])
    np.testing.assert_array_equal(same["params"]["log_std"], payloads[0]["params"]["log_std"])
    np.testing.assert_allclose(same["actor_norm"]["var"], payloads[0]["actor_norm"]["var"], rtol=1e-6)
