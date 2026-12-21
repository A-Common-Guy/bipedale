"""The gait clock of a stepping policy (commands.gait; docs/DESIGN.md 38).

After Siekmann et al. 2021 (arXiv 2011.01387): the policy is shown a clock (sin and cos of a
phase), the step rate and the lift asked for, and the reward pays each tyre for being off the
floor in its swing window of the cycle and loaded in its stance window. Here the feet are
wheels: the stance wheel rolls to balance the pitch, so nothing is asked of a stance foot's
speed. Rate 0 is ordinary rolling: the clock's four inputs are then zero.

One cycle is one swing of each wheel: the right wheel's swing window is centred a quarter of
the way through the cycle, the left one's three quarters. The left-right mirror therefore
sends the phase to the phase plus half a cycle (sin and cos change sign).

For numpy (the evaluator, and what a controller would run every policy step) and jax.numpy
(the training environment) alike.
"""

from __future__ import annotations

import math

import numpy as np

DEFAULTS = {
    "swing_fraction": 0.3,       # share of the cycle each tyre is asked off the floor
    "margin_fraction": 0.04,     # either side of a swing window nothing is asked of that tyre
    "probability": 0.6,          # training: the share of the commands that step
    "speed_fraction": 0.5,       # training: forward and yaw commands are this much smaller while stepping
    "loaded_n": 5.0,             # a tyre carries weight above this normal force
    "unloaded_n": 1.0,           # and is off the floor below this one
    # "Is there anything like walking": while stepping, both wheels are commanded to zero
    # speed with this much damping (Nm s/rad) instead of the policy's wheel actions, so the
    # tyres are round feet. 0: the wheels are the policy's. SANDRO_WHEEL_LOCK sets it in the
    # evaluator for any policy with a clock.
    "wheel_lock_kd": 0.0,
}
# commands.gait.at_edges: the operator's step input at a ledge. While the robot drives forward
# and the ground rises just ahead of a tyre, the step input is held with a lift of the rise plus
# a margin, and for hold_s after the rise was last seen (the second wheel's turn).
EDGE_DEFAULTS = {
    "lookahead_m": (0.01, 0.08),   # ahead of the tyre's front
    "min_rise_m": 0.015,
    "max_rise_m": 0.09,            # taller: nothing to step onto
    "margin_m": 0.03,              # the lift asked is the rise plus this
    "hold_s": 2.0,
    "min_speed_m_s": 0.1,          # the forward reference at least this: driving at it
    "speed_m_s": 0.4,              # training: the forward command is held to this while the input is held
    "rate_hz": (1.5, 2.5),         # training: the rate held (the evaluator's operator: their middle)
    # While the input is held the roll channel asks for a stride with the clock (stride()): this
    # much split either way, the command this many cycles ahead of the clock. 0: none.
    "stride_m": 0.0,
    "stride_lead": 0.1,
}
SWING_CENTRES = (0.25, 0.75)     # right, left: where in the cycle each swing window is centred
SIZE = 4                         # the actor's inputs: sin, cos, rate / max, lift / max


def settings(cfg: dict | None) -> dict | None:
    """commands.gait with the defaults filled in; None without a gait clock."""
    if not cfg or not cfg.get("enabled", True):
        return None
    unknown = set(cfg) - set(DEFAULTS) - {"enabled", "rate_hz", "lift_m", "lift_scale_m", "relax", "at_edges"}
    if unknown:
        raise ValueError(f"commands.gait: unknown keys {sorted(unknown)}")
    rate, lift = cfg["rate_hz"], cfg["lift_m"]
    out = {**DEFAULTS, **{k: float(v) for k, v in cfg.items() if k in DEFAULTS},
           "rate_hz": (float(rate[0]), float(rate[1])), "lift_m": (float(lift[0]), float(lift[1])),
           # What the lift input is divided by: the largest lift unless a later stage widens
           # the range and keeps the input's meaning.
           "lift_scale_m": float(cfg.get("lift_scale_m", lift[1])),
           # Factors on reward terms while stepping (the body rocks from tyre to tyre).
           "relax": {str(k): float(v) for k, v in (cfg.get("relax") or {}).items()},
           "at_edges": edge_settings(cfg.get("at_edges"))}
    if not 0.0 < out["swing_fraction"] + 2.0 * out["margin_fraction"] < 0.5:
        raise ValueError("commands.gait: swing_fraction + 2 margin_fraction must stay under half a cycle "
                         "(one tyre is always asked on the floor)")
    return out


def edge_settings(cfg: dict | None) -> dict | None:
    """commands.gait.at_edges with the defaults filled in ({}: all defaults); None without it."""
    if cfg is None:
        return None
    unknown = set(cfg) - set(EDGE_DEFAULTS) - {"relax"}
    if unknown:
        raise ValueError(f"commands.gait.at_edges: unknown keys {sorted(unknown)}")
    pair = lambda v: (float(v[0]), float(v[1]))
    out = {k: (pair(cfg.get(k, v)) if isinstance(v, tuple) else float(cfg.get(k, v))) for k, v in EDGE_DEFAULTS.items()}
    # Factors on reward terms while the step input is held at a ledge (the swinging leg reaches).
    out["relax"] = {str(k): float(v) for k, v in (cfg.get("relax") or {}).items()}
    return out


def edge_hold(timer, rise, v_ref, cfg, dt, xp=np):
    """(seen, timer): whether a ledge to step onto is just ahead (`rise`: the tallest rise of the
    ground within lookahead_m of either tyre's front, m) while driving at it, and the seconds
    the step input stays held, one policy step on."""
    seen = (rise > cfg["min_rise_m"]) & (rise <= cfg["max_rise_m"]) & (v_ref >= cfg["min_speed_m_s"])
    return seen, xp.where(seen, cfg["hold_s"], xp.maximum(timer - dt, -1.0))


def stride(phase, rate_hz, stride_m, lead, xp=np):
    """The split to ask for with the clock (m, the right axle ahead positive), so that the
    stepping is a stride: each wheel comes forward while it swings and is furthest ahead as it
    lands, the other one then behind it. `lead` (cycles) puts the command ahead of the clock by
    the legs' lag in following it. 0 while the rate is 0."""
    return xp.where(rate_hz > 0.0, stride_m * xp.sin(phase + 2.0 * math.pi * (lead - 0.15)), 0.0)


def advance(phase, rate_hz, start, dt, xp=np):
    """The clock one policy step on. It rests at `start` (0, or half a cycle for the left
    wheel first) while the rate is 0 and runs from there when a rate is asked."""
    running = rate_hz > 0.0
    return xp.where(running, xp.mod(phase + 2.0 * math.pi * rate_hz * dt, 2.0 * math.pi), start)


def observation(phase, rate_hz, lift_m, cfg, xp=np):
    """[sin, cos, rate / its maximum, lift / lift_scale_m]; zeros while the rate is 0."""
    on = (rate_hz > 0.0) * 1.0
    return on * xp.stack([xp.sin(phase), xp.cos(phase), rate_hz / cfg["rate_hz"][1] + 0.0 * phase,
                          lift_m / cfg["lift_scale_m"] + 0.0 * phase])


def windows(phase, cfg, xp=np):
    """(swing [right, left], stance [right, left]) as 0/1: where in the cycle each tyre is asked
    off the floor, and where it is asked to carry weight. Between the two (margin_fraction)
    nothing is asked of it."""
    u = phase / (2.0 * math.pi)
    centres = xp.asarray(SWING_CENTRES)
    away = xp.abs(xp.mod(u - centres + 0.5, 1.0) - 0.5)       # distance to the window's centre, in cycles
    half = 0.5 * cfg["swing_fraction"]
    return (away < half) * 1.0, (away > half + cfg["margin_fraction"]) * 1.0
