"""The edge reflex of a split-commanded policy (commands.split.reflex; docs/DESIGN.md 36).

After CTBC (Li et al. 2025, arXiv 2509.02986): a wheel meeting an edge triggers a leg motion
that is given to the policy, here as a pulse on the command channel that already asks for the
legs' fore-aft split (commands.split), so the policy that scissors on the stick scissors by
itself at an edge. CTBC thresholds the horizontal contact force on a wheel over three frames;
the robot has no such measurement, so the trigger here is what the observation shows of a tyre
held by an edge: the wheels' rim speed runs ahead of the forward reference (they slip on the
edge, or the body pitches on over them) while the body pitches the way it drives.

One step of it, for numpy (the evaluator, and what RlPolicyController would run every policy
step from its own observation) and jax.numpy (the training environment) alike:

    state, split = step(state, wheel_vel, pitch_rate, v_ref, cfg, dt, radius, side, xp)

state: [frames in a row with the signature, seconds left of the pulse, seconds until the next
pulse may start, the pulse's side]. split: metres to add to the split command (the right axle
ahead is positive) before the command is shaped.
"""

from __future__ import annotations

import numpy as np

DEFAULTS = {
    "slip_m_s": 0.35,            # rim speed ahead of the forward reference by this much
    "pitch_rate_rad_s": 0.5,     # while the body pitches on by at least this
    "min_speed_m_s": 0.15,       # no reflex standing: the forward reference at least this
    "frames": 2,                 # policy steps in a row
    "split_m": 0.08,             # the pulse: this much split asked for
    "hold_s": 0.8,               # for this long after the signature was last seen
    "rest_s": 0.2,               # and no new pulse for this long after it (the legs come together)
    # Optional, while a pulse runs: the wheels' speed targets are held to the forward reference
    # plus this much at the rim (m/s), so tyres that slip on the edge do not spin up to the
    # drives' limit and throw the robot on when they grip. 0: no cap.
    "wheel_cap_m_s": 0.0,
}


def settings(cfg: dict | None) -> dict | None:
    """The reflex's numbers with the defaults filled in; None without a reflex."""
    if not cfg or not cfg.get("enabled", True):
        return None
    unknown = set(cfg) - set(DEFAULTS) - {"enabled", "side", "probability"}
    if unknown:
        raise ValueError(f"commands.split.reflex: unknown keys {sorted(unknown)}")
    return {**DEFAULTS, **{k: float(v) for k, v in cfg.items() if k in DEFAULTS},
            # +1: the right axle goes ahead, -1 the left; 0: either (drawn per pulse in training,
            # the right one in the evaluator).
            "side": float(cfg.get("side", 0.0)),
            # Training only: the share of the episodes with the reflex wired.
            "probability": float(cfg.get("probability", 1.0))}


def initial(xp=np):
    return xp.zeros(4, dtype=xp.float32)


def slip(wheel_vel, pitch_rate, v_ref, radius, xp=np):
    """(rim speed ahead of the forward reference, the pitch rate), both along the commanded
    direction. wheel_vel: [right, left] rad/s relative to the body, forward positive."""
    direction = xp.sign(v_ref)
    rim = radius * (0.5 * (wheel_vel[0] + wheel_vel[1]) + pitch_rate)
    return direction * rim - xp.abs(v_ref), direction * pitch_rate


def step(state, wheel_vel, pitch_rate, v_ref, cfg, dt, radius, side, xp=np):
    """One policy step. `side` (+1 or -1) is taken when a pulse starts."""
    count, timer, rest, sign = state[0], state[1], state[2], state[3]
    ahead, pitching = slip(wheel_vel, pitch_rate, v_ref, radius, xp)
    hit = ((xp.abs(v_ref) >= cfg["min_speed_m_s"]) & (ahead > cfg["slip_m_s"])
           & (pitching > cfg["pitch_rate_rad_s"]))
    count = xp.where(hit, count + 1.0, 0.0)
    seen = count >= cfg["frames"]
    fire = seen & (timer <= 0.0) & (rest <= 0.0)
    # Still held, or held again (the next edge), while a pulse runs: it runs on from here.
    again = seen & (timer > 0.0)
    timer = xp.where(fire | again, cfg["hold_s"], timer - dt)
    rest = xp.where(fire | again, cfg["hold_s"] + cfg["rest_s"], rest - dt)
    sign = xp.where(fire, side, sign)
    # The timers stop a little below zero, so a long run keeps float32's steps.
    state = xp.stack([count, xp.maximum(timer, -1.0), xp.maximum(rest, -1.0), sign]).astype(xp.float32)
    return state, xp.where(timer > 0.0, sign * cfg["split_m"], 0.0)


def wheel_limits(state, v_ref, cfg, radius, xp=np):
    """(lowest, highest) wheel speed target, rad/s, for the action about to be applied: open
    unless a pulse runs and wheel_cap_m_s is set, then capped in the commanded direction."""
    far = 1.0e6
    top = (xp.abs(v_ref) + cfg["wheel_cap_m_s"]) / radius
    capped = (state[1] > 0.0) & (cfg["wheel_cap_m_s"] > 0.0)
    return (xp.where(capped & (v_ref < 0.0), -top, -far), xp.where(capped & (v_ref >= 0.0), top, far))
