"""Pictures of the terrain courses (field.COURSES) and of a training field's tiles, to look at.

    cd sandro_rl && uv run python scripts/terrain_stills.py OUT_DIR [CONFIG]

Drawn from the compiled models by ray casts, so a picture shows what collides, without
OpenGL (and so without the GPU): per course a relief seen from above (friction patches
outlined) and the ground under each wheel's track with the tyre to scale; with a field
config (default configs/agile_terrain_v12t.yaml) the whole height field and, per terrain
type, a world on the type's hardest tile with its kit of boxes laid out.
"""
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import LightSource  # noqa: E402

TYRE_R, HALF_TRACK = 0.0672, 0.14


def ground(m, d, xs, ys, frame=None):
    """Ground height [len(ys), len(xs)] by rays from above; frame (origin, heading, left) maps
    the course's (x, y) into the world."""
    origin, heading, left = frame or (np.zeros(2), np.array([1.0, 0.0]), np.array([0.0, 1.0]))
    out = np.zeros((len(ys), len(xs)))
    # Off the height field's nodes: a ray through a node can pass between its triangles.
    origin = origin + 0.0037
    geom = np.zeros(1, np.int32)
    down = np.array([0.0, 0.0, -1.0])
    for j, y in enumerate(ys):
        for i, x in enumerate(xs):
            p = origin + x * heading + y * left
            out[j, i] = 5.0 - mujoco.mj_ray(m, d, np.array([p[0], p[1], 5.0]), down, None, 1, -1, geom)
    return out


def relief(ax, z, extent, title):
    shade = LightSource(azdeg=315, altdeg=35).hillshade(z, vert_exag=6.0, dx=1.0, dy=1.0)
    ax.imshow(shade, extent=extent, origin="lower", cmap="gray", vmin=0.0, vmax=1.0)
    im = ax.imshow(100.0 * z, extent=extent, origin="lower", cmap="terrain", alpha=0.55)
    ax.set_title(title, fontsize=10)
    ax.set_aspect("equal")
    return im


def patches(ax, m, d, to_course=None):
    """Outlines of the geoms that set the contact's friction (priority 1)."""
    for g in range(m.ngeom):
        if m.geom_priority[g] < 1 or d.geom_xpos[g][2] < -1.0:
            continue
        hx, hy = m.geom_size[g][:2]
        corners = np.array([[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy], [hx, hy]])
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_ELLIPSOID:      # a patch's dome: its rim
            turn = np.linspace(0.0, 2.0 * np.pi, 49)
            corners = hx * np.c_[np.cos(turn), np.sin(turn)]
        world = d.geom_xpos[g][:2] + corners @ d.geom_xmat[g].reshape(3, 3)[:2, :2].T
        xy = world if to_course is None else to_course(world)
        ax.plot(xy[:, 0], xy[:, 1], color="tab:blue", lw=1.2)
        ax.text(*xy[:-1].mean(axis=0), f"mu {m.geom_friction[g][0]:g}", color="tab:blue", fontsize=7, ha="center")


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    from sandro_rl import config as config_mod, field, terrain
    from sandro_rl.robot import RobotSpec
    spec = RobotSpec.load()
    stand = mujoco.mj_name2id(spec.model, mujoco.mjtObj.mjOBJ_KEY, "stand")
    xs, ys = np.arange(-0.5, 8.6, 0.01), np.arange(-1.5, 1.5001, 0.02)
    for name, course in field.COURSES.items():
        m = field.course_model(spec, name)
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, stand)
        mujoco.mj_forward(m, d)
        r = d.site_xmat[spec.imu_site].reshape(3, 3)
        yaw = math.atan2(r[1, 0], r[0, 0])
        heading, left = np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])
        start = d.xanchor[spec.wheel_joint_ids].mean(axis=0)[:2]
        d.qpos[2] += 50.0                    # the robot out of the rays' way
        mujoco.mj_forward(m, d)
        z = ground(m, d, xs, ys, (start, heading, left))
        fig, (top, low) = plt.subplots(2, 1, figsize=(15, 7.5), gridspec_kw={"height_ratios": [1.3, 1]})
        im = relief(top, z, (xs[0], xs[-1], ys[0], ys[-1]), f"course `{name}`: seen from above, the start at x = 0 heading right")
        fig.colorbar(im, ax=top, label="height, cm", fraction=0.02, pad=0.01)
        patches(top, m, d, lambda w: np.c_[(w - start) @ heading, (w - start) @ left])
        for sign, colour in ((1, "tab:red"), (-1, "tab:orange")):
            top.axhline(sign * HALF_TRACK, color=colour, lw=0.6, ls="--")
            row = int(np.argmin(np.abs(ys - sign * HALF_TRACK)))
            low.plot(xs, 100.0 * z[row], color=colour, lw=1.2, label=f"under the {'left' if sign > 0 else 'right'} wheel")
        for label, x in course["marks"]:
            top.axvline(x, color="k", lw=0.5, ls=":")
            low.axvline(x, color="k", lw=0.5, ls=":")
            low.text(x, max(100.0 * z.max() + 2.0, 15.0), f" {label}", fontsize=7, rotation=90, va="top", ha="right")
        from matplotlib.patches import Ellipse
        row = int(np.argmin(np.abs(ys - HALF_TRACK)))
        low.add_patch(Ellipse((0.0, 100.0 * (z[row, np.argmin(np.abs(xs))] + TYRE_R)), 2 * TYRE_R, 200.0 * TYRE_R,
                              fill=False, color="k"))
        low.set_xlim(xs[0], xs[-1])
        low.set_ylim(100.0 * z.min() - 1.0, max(100.0 * z.max() + 2.0, 15.0))
        low.set_xlabel("x, m (heights are stretched; the ellipse is the tyre at the start, in the same scales)")
        low.set_ylabel("height, cm")
        low.legend(fontsize=8, loc="upper left")
        low.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(out / f"course_{name}.png", dpi=110)
        plt.close(fig)
        print(out / f"course_{name}.png")

    import jax
    import jax.numpy as jp
    cfg = config_mod.load(sys.argv[2] if len(sys.argv) > 2 else "agile_terrain_v12t.yaml")["env"]["terrain"]
    m = terrain.build(spec, cfg)
    f = field.Field(RobotSpec.load(spec.scene, model=m), cfg)
    g = f.grid
    whole = np.asarray(f.h)
    fig, ax = plt.subplots(figsize=(13, 13 * g.half[1] / g.half[0] * 0.9 + 1))
    im = relief(ax, whole[::2, ::2], (-g.half[0], g.half[0], -g.half[1], g.half[1]),
                "the height field: levels left to right, one row per type (the kit's boxes are per world, not in it)")
    fig.colorbar(im, ax=ax, label="height, cm", fraction=0.03)
    for row, kind in enumerate(f.fs["types"]):
        ax.text(-g.half[0] + 0.2, g.origin(0, row)[1], kind, fontsize=9, va="center")
        for level in range(g.levels):
            o = g.origin(level, row)
            ax.add_patch(plt.Rectangle(o - 0.5 * g.tile, g.tile, g.tile, fill=False, lw=0.4, color="k"))
    fig.tight_layout()
    fig.savefig(out / "field_overview.png", dpi=100)
    plt.close(fig)
    print(out / "field_overview.png")
    top = f.levels - 1
    span = np.arange(-0.5 * g.tile, 0.5 * g.tile + 1e-9, 0.02)
    fig, axes = plt.subplots(3, 4, figsize=(20, 15))
    for ax in axes.flat:
        ax.axis("off")
    for (row, kind), ax in zip(enumerate(f.fs["types"]), axes.flat):
        tile = f.state(jax.random.key(0), {"row": jp.int32(row), "level": jp.int32(top)})
        pos, quat = f.layout(jax.random.key(row + 1), tile)
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, stand)
        d.qpos[2] += 50.0
        if len(f.mocap_ids):
            d.mocap_pos[f.mocap_ids], d.mocap_quat[f.mocap_ids] = np.asarray(pos), np.asarray(quat)
        mujoco.mj_forward(m, d)
        origin = np.asarray(tile["origin"])
        z = ground(m, d, span, span, (origin, np.array([1.0, 0.0]), np.array([0.0, 1.0])))
        ax.axis("on")
        im = relief(ax, z, (span[0], span[-1], span[0], span[-1]), f"{kind}, level {top} of 0..{top}")
        fig.colorbar(im, ax=ax, label="cm", fraction=0.04)
        patches(ax, m, d, lambda w: w - origin)
        ax.add_patch(plt.Circle((0.0, 0.0), 0.3, fill=False, color="tab:red", lw=1.0))
    fig.suptitle("one world per terrain type on its hardest tile, the kit as one reset laid it out; the robot starts in the red circle",
                 fontsize=12)
    fig.tight_layout()
    fig.savefig(out / "field_types_top_level.png", dpi=90)
    plt.close(fig)
    print(out / "field_types_top_level.png")


if __name__ == "__main__":
    main()
