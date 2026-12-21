"""The terrain field in MuJoCo Warp through the environment: what tests/test_field.py runs on
Warp's CPU device in a subprocess (no GPU) and, marked gpu, on the GPU in process.

    CUDA_VISIBLE_DEVICES= JAX_PLATFORMS=cpu python tests/field_checks.py   # prints the JSON
"""
import json
import sys

SETTLE_STEPS = 15      # policy steps of 10 ms with a zero action


def run(overrides=()):
    import jax
    import jax.numpy as jp
    import numpy as np

    from sandro_rl import config as config_mod, field, train

    cfg = config_mod.load("agile_terrain_v12t.yaml", ["train.num_envs=22", *overrides])
    env, agent, reset, autoreset_step, _, key = train.build(cfg)
    f = env.terrain
    n, rows, top = 22, f.n_rows, f.levels - 1
    radius = env.wheel_radius
    wheels = env.spec.wheel_joint_ids

    def clearance(data):
        """[worlds, 2]: each tyre's gap to the ground (field.Field.tyre_clearance)."""
        def one(anchors, xmat, mocap_pos, mocap_quat):
            class Placed:
                pass
            Placed.mocap_pos, Placed.mocap_quat = mocap_pos, mocap_quat
            r_body = xmat.reshape(3, 3) @ env.body_from_imu
            heading = jp.array([r_body[0, 0], r_body[1, 0], 0.0])
            return f.tyre_clearance(anchors, heading / jp.linalg.norm(heading), radius, Placed)
        return jax.vmap(one)(data.xanchor[:, wheels], data.site_xmat[:, env.spec.imu_site], data.mocap_pos,
                             data.mocap_quat)

    out = {"types": list(f.fs["types"]), "critic_last": env.critic_layout.names[-1]}
    # Every type's hardest tile, twice (two layouts of the kit): the robot set on it and
    # left 0.15 s with a zero action (the legs hold the stand pose, the wheels zero speed).
    tiles = {"row": jp.arange(n) % rows, "level": jp.full(n, top)}
    v_reset = jax.jit(jax.vmap(lambda k, t: env.reset(env.mjx_model, k, jp.zeros(8), False, t)))
    v_step = jax.jit(jax.vmap(lambda s, a: env.step(env.mjx_model, s, a, jp.zeros(8))))
    state = v_reset(jax.random.split(jax.random.key(5), n), tiles)
    start = np.asarray(state.data.qpos[:, :3])
    axle = lambda data: np.asarray(data.xanchor[:, wheels]).mean(axis=1)[:, :2] - np.asarray(env.stand_axle[:2])
    out["origin_error_m"] = float(np.max(np.abs(axle(state.data) - np.asarray(f.grid.origin(
        np.full(n, top), np.arange(n) % rows)))))
    for _ in range(SETTLE_STEPS):
        state = v_step(state, jp.zeros((n, 6)))
    out["clearance_m"] = np.asarray(clearance(state.data)).tolist()
    out["wheel_clearance_obs"] = np.asarray(state.obs["critic"][:, list(
        np.cumsum([0] + env.critic_layout.sizes)[[env.critic_layout.names.index("wheel_clearance")]])]).ravel().tolist()
    out["sank_m"] = (start[:, 2] - np.asarray(state.data.qpos[:, 2])).tolist()
    out["terminated"] = np.asarray(state.terminated).tolist()
    out["scan_abs_max"] = float(np.max(np.abs(np.asarray(state.obs["critic"][:, -env.n_scan:]))))
    out["finite"] = bool(np.all(np.isfinite(np.asarray(state.obs["critic"]))) and np.all(np.isfinite(np.asarray(state.obs["actor"]))))

    # The curriculum through the agent's auto-reset: all worlds at the end of an episode,
    # the first half having covered what was asked, the second half a quarter of it.
    state = jax.jit(reset)(key)
    out["rows"] = np.asarray(state.info["tile_row"]).tolist()
    before = np.asarray(state.info["tile_level"])
    out["start_levels"] = before.tolist()
    covered = jp.where(jp.arange(n) < n // 2, 3.0, 0.75)
    info = {**state.info, "step": jp.full(n, env.episode_steps - 1), "tile_asked": jp.full(n, 3.0), "tile_covered": covered}
    after = jax.jit(autoreset_step)(state.replace(info=info), jp.zeros((n, 6)), jax.random.key(9))
    out["levels_before"], out["levels_after"] = before.tolist(), np.asarray(after.info["tile_level"]).tolist()
    out["rows_after"] = np.asarray(after.info["tile_row"]).tolist()
    out["restarted"] = bool(np.all(np.asarray(after.info["step"]) == 0))
    moved = axle(after.data) - np.asarray(f.grid.origin(np.asarray(after.info["tile_level"]),
                                                                          np.asarray(after.info["tile_row"])))
    out["origin_error_after_m"] = float(np.max(np.abs(moved)))
    out["metric_level"] = float(np.mean(np.asarray(after.metrics["terrain_level"])))
    return out


def face_checks():
    """field.face with field.face_drive through the environment's reset: every episode faced
    (face 1), on the curbs' top tile. The first command, its timer, and where the curbs'
    platform lies from the robot's heading."""
    import jax
    import jax.numpy as jp
    import numpy as np

    from sandro_rl import config as config_mod, train

    n = 16
    cfg = config_mod.load("agile_terrain_v12t.yaml", [f"train.num_envs={n}", "env.graph_mode=null", "env.terrain.field.face=1.0",
                                                      "env.terrain.field.face_drive=[0.4,0.6]"])
    env, *_ = train.build(cfg)
    f = env.terrain
    tiles = {"row": jp.full(n, f.fs["types"].index("curbs")), "level": jp.full(n, f.levels - 1)}
    state = jax.jit(jax.vmap(lambda k, t: env.reset(env.mjx_model, k, jp.zeros(8), False, t)))(
        jax.random.split(jax.random.key(11), n), tiles)
    xmat = np.asarray(state.data.site_xmat[:, env.spec.imu_site]).reshape(n, 3, 3) @ np.asarray(env.body_from_imu)
    heading = np.arctan2(xmat[:, 1, 0], xmat[:, 0, 0])
    big = int(f.index["step"][0])
    rel = np.asarray(state.data.mocap_pos[:, big, :2]) - np.asarray(f.grid.origin(np.full(n, f.levels - 1), np.asarray(tiles["row"])))
    ahead = np.linalg.norm(rel, axis=1) > 0.1                 # not under the start
    off = np.abs((np.arctan2(rel[:, 1], rel[:, 0]) - heading + np.pi) % (2 * np.pi) - np.pi)
    return {"forward": np.asarray(state.info["command"][:, 0]).tolist(), "yaw": np.asarray(state.info["command"][:, 1]).tolist(),
            "timer": np.asarray(state.info["command_timer"]).tolist(), "ahead": int(ahead.sum()),
            "bearing_off_rad": float(off[ahead].max()) if ahead.any() else 0.0}


def edge_model(multiccd: bool, height: float = 0.025):
    """The robot's scene with a box 2.5 cm high whose face is at x = 0, and where the stand
    pose's base has to be for the tyres to be 2 mm into its top edge with the axle half way
    between touching the face on the floor and standing over the edge."""
    import mujoco
    import numpy as np

    from sandro_rl import field, terrain
    from sandro_rl.robot import RobotSpec

    spec = RobotSpec.load()
    mj_spec = mujoco.MjSpec.from_file(str(spec.scene))
    terrain.add_bodies(mj_spec, [field._box("edge", "edge", 0.4, 1.0, height + 0.05)], 0.8, mocap=False,
                       poses=[([0.4, 0.0, height], [1.0, 0.0, 0.0, 0.0])])
    m = terrain.single_contacts(mj_spec.compile(), multiccd)
    spec = RobotSpec.load(spec.scene, model=m)
    radius = float(m.geom_size[spec.tyre_geoms[0]][0])
    back = 0.03                                             # the axle 3 cm before the face
    d = mujoco.MjData(m)
    d.qpos[:] = spec.stand_qpos
    mujoco.mj_kinematics(m, d)
    axle = d.xanchor[spec.wheel_joint_ids].mean(axis=0)
    qpos = spec.stand_qpos.copy()
    qpos[0] += -back - axle[0]
    qpos[2] += height + np.sqrt(radius ** 2 - back ** 2) - 0.002 - axle[2]
    expected = np.array([back, 0.0, -np.sqrt(radius ** 2 - back ** 2)]) / radius     # from the axle at the edge
    return spec, m, qpos, expected


def edge_normals():
    """The contact normals (tyre to box) of a tyre on a box's top edge in MuJoCo Warp, with
    MuJoCo's multi-contact CCD on and off: {"on": [...], "off": [...], "expected": [...]}."""
    import mujoco
    import numpy as np
    from mujoco.mjx.third_party import mujoco_warp as mjw

    out = {}
    for label, multiccd in (("on", True), ("off", False)):
        spec, m, qpos, expected = edge_model(multiccd)
        d = mujoco.MjData(m)
        d.qpos[:] = qpos
        mujoco.mj_forward(m, d)
        wm = mjw.put_model(m)
        wd = mjw.put_data(m, d, nworld=1, nconmax=64, njmax=256)
        mjw.forward(wm, wd)
        n = int(wd.nacon.numpy()[0])
        box = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "obstacle_edge_0")
        geoms, frames = wd.contact.geom.numpy()[:n], wd.contact.frame.numpy()[:n]
        out[label] = [np.round(frames[i][0], 3).tolist() for i in range(n) if box in geoms[i]]
        out["expected"] = np.round(expected, 3).tolist()
    return out


if __name__ == "__main__":
    print("FIELD_CHECKS " + json.dumps({**run(["env.graph_mode=null"]), "edge": edge_normals(), "face": face_checks()}))
    sys.exit(0)
