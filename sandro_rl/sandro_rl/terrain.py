"""Terrain added around the generated robot model, never inside it.

`flat` uses scene_ros2.xml as generated. `field` is field.py's: a height field of
tiles and a kit of boxes per world. `obstacles` adds planks and hills
(an up ramp, a plateau and a down ramp), and pillars taller than the robot
(posts and short walls, to drive around), as mocap bodies through MjSpec at
load time; the robot, its contacts and the floor are untouched, so the
consistency check of the robot still applies.

Obstacles are mocap bodies because MuJoCo (CPU and Warp alike) only
collides static world geoms where they were compiled: moving a world geom
through `geom_pos` afterwards moves its drawing, not its collisions. Mocap
poses live in mjData, so every episode places each obstacle anew, and an
obstacle's height is set by sinking it into the floor. Shapes (plank
footprints, hill slopes) are fixed per model, spread over the configured
ranges with a fixed seed.
"""

from __future__ import annotations

import math

import jax
import jax.numpy as jp
import mujoco
import numpy as np

OBSTACLE_PREFIX = "obstacle_"
PARK_Z = -5.0          # where unused obstacles wait, below the floor
SHAPE_SEED = 12345
KIND_CONFIG = {"plank": "planks", "hill": "hills", "pillar": "pillars"}
FAR = 10.0             # clearance reported when there is no pillar, m


def _spread(rng, lo_hi, n):
    """n values covering [lo, hi] evenly, in a fixed shuffled order."""
    lo, hi = float(lo_hi[0]), float(lo_hi[1])
    values = lo + (hi - lo) * (np.arange(n) + 0.5) / max(n, 1)
    return rng.permutation(values)


def boxes(cfg: dict) -> list[dict]:
    """The obstacle bodies of a terrain config: name, kind, max height, geoms in the body frame."""
    if cfg.get("type", "flat") == "flat":
        return []
    if cfg["type"] == "field":
        from . import field
        return field.kit(cfg)
    rng = np.random.default_rng(SHAPE_SEED)
    out = []
    planks = cfg.get("planks") or {}
    n = int(planks.get("count", 0))
    if n:
        top = float(planks["height_m"][1])
        for i, (depth, width) in enumerate(zip(_spread(rng, planks["depth_m"], n), _spread(rng, planks["width_m"], n))):
            out.append({"name": f"{OBSTACLE_PREFIX}plank{i}", "kind": "plank", "top": top,
                        "geoms": [{"pos": [0.0, 0.0, -0.5 * top], "euler_y": 0.0,
                                   "size": [0.5 * depth, 0.5 * width, 0.5 * top]}]})
    hills = cfg.get("hills") or {}
    n = int(hills.get("count", 0))
    if n:
        top = float(hills["height_m"][1])
        thickness = 0.05
        for i, (slope, plateau, width) in enumerate(zip(_spread(rng, hills["slope_deg"], n),
                                                        _spread(rng, hills["plateau_m"], n),
                                                        _spread(rng, hills["width_m"], n))):
            a = math.radians(slope)
            run = top / math.tan(a)                       # horizontal length of one ramp at full height
            extra = 0.02                                  # past the foot, below the floor
            half_len = 0.5 * (run / math.cos(a) + extra)
            geoms = [{"pos": [0.0, 0.0, -0.5 * top], "euler_y": 0.0,
                      "size": [0.5 * plateau, 0.5 * width, 0.5 * top]}]
            for side in (-1.0, 1.0):
                # Top face from the foot (x = side*(plateau/2 + run), z = -top) to the
                # plateau edge (x = side*plateau/2, z = 0), in the body frame (top at z = 0).
                mid_x = side * (0.5 * plateau + 0.5 * run)
                mid_z = -0.5 * top
                normal = np.array([side * math.sin(a), 0.0, math.cos(a)])
                downhill = np.array([side * math.cos(a), 0.0, -math.sin(a)])
                centre = np.array([mid_x, 0.0, mid_z]) - thickness * normal + 0.5 * extra * downhill
                geoms.append({"pos": centre.tolist(), "euler_y": side * a,
                              "size": [half_len, 0.5 * width, thickness]})
            out.append({"name": f"{OBSTACLE_PREFIX}hill{i}", "kind": "hill", "top": top,
                        "footprint": 0.5 * plateau + run, "geoms": geoms})
    # Drawn after the planks and hills, so their shapes stay those of the
    # configs trained before pillars existed.
    pillars = cfg.get("pillars") or {}
    n = int(pillars.get("count", 0))
    if n:
        top = float(pillars["height_m"][1])
        for i, (depth, width) in enumerate(zip(_spread(rng, pillars["depth_m"], n),
                                               _spread(rng, pillars["width_m"], n))):
            out.append({"name": f"{OBSTACLE_PREFIX}pillar{i}", "kind": "pillar", "top": top,
                        "geoms": [{"pos": [0.0, 0.0, -0.5 * top], "euler_y": 0.0,
                                   "size": [0.5 * depth, 0.5 * width, 0.5 * top]}]})
    return out


def _quat_y(angle):
    return [math.cos(0.5 * angle), 0.0, math.sin(0.5 * angle), 0.0]


def add_bodies(mj_spec, items, friction, mocap: bool, poses=None):
    for k, item in enumerate(items):
        pos, quat = ([0.0, 0.0, PARK_Z], [1.0, 0.0, 0.0, 0.0]) if poses is None else poses[k]
        body = mj_spec.worldbody.add_body(name=item["name"], mocap=mocap, pos=pos, quat=quat)
        for j, g in enumerate(item["geoms"]):
            # contype 2 / conaffinity 1: they touch the robot (1/1) but not each
            # other; MuJoCo Warp does not drop static-static pairs as the CPU does.
            body.add_geom(name=f"{item['name']}_{j}", type=g.get("type", mujoco.mjtGeom.mjGEOM_BOX), size=g["size"],
                          pos=g["pos"], quat=_quat_y(g["euler_y"]), contype=2, conaffinity=1,
                          friction=[item.get("friction", friction), item.get("torsional", 0.005), 0.0001],
                          priority=item.get("priority", 0), condim=item.get("condim", 3),
                          rgba=item.get("rgba", [0.55, 0.45, 0.35, 1.0]))
        mj_spec.add_exclude(bodyname1="world", bodyname2=item["name"])


def _scene(spec, leg_boxes: bool, leg_hulls: int | None = None) -> mujoco.MjSpec:
    if leg_boxes:
        from . import collision
        return collision.build_spec(spec, hulls=leg_hulls)
    return mujoco.MjSpec.from_file(str(spec.scene))


TOUCH_SUFFIX = "_touch"


def add_tyre_touch(mj_spec, spec) -> None:
    """A touch sensor per tyre (right, left; named <tyre geom>_touch): the normal force of
    everything the wheel body touches, for the gait clock's contact schedule (commands.gait).
    The sensors come after the model's own, so those keep their addresses."""
    for g in spec.tyre_geoms:
        name = spec.model.geom(int(g)).name
        body = mj_spec.body(spec.model.body(int(spec.model.geom_bodyid[g])).name)
        body.add_site(name=name + TOUCH_SUFFIX, type=mujoco.mjtGeom.mjGEOM_SPHERE,
                      size=[1.5 * float(spec.model.geom_size[g][0]), 0.0, 0.0], pos=mj_spec.geom(name).pos,
                      rgba=[0.0, 0.0, 0.0, 0.0])
        mj_spec.add_sensor(name=name + TOUCH_SUFFIX, type=mujoco.mjtSensor.mjSENS_TOUCH,
                           objtype=mujoco.mjtObj.mjOBJ_SITE, objname=name + TOUCH_SUFFIX)


def build(spec, cfg: dict, leg_boxes: bool = False, leg_hulls: int | None = None,
          tyre_touch: bool = False) -> mujoco.MjModel:
    """`leg_boxes`: collide the leg links too (collision.py); `leg_hulls`: with them, the links'
    and the torso parts' hulls of that many vertices on the floor (0: whole), flat terrain only.
    `tyre_touch`: a touch sensor per tyre (add_tyre_touch)."""
    if leg_hulls is not None and (not leg_boxes or cfg.get("type", "flat") != "flat"):
        raise ValueError("leg_hulls needs leg_boxes and flat terrain")
    kind = cfg.get("type", "flat")
    if kind not in ("flat", "obstacles", "field"):
        raise ValueError(f"unknown terrain type {kind}")
    if kind == "flat" and not leg_boxes and not tyre_touch:
        return spec.model
    mj_spec = _scene(spec, leg_boxes, leg_hulls)
    if tyre_touch:
        add_tyre_touch(mj_spec, spec)
    if kind == "obstacles":
        add_bodies(mj_spec, boxes(cfg), float(cfg.get("friction", 0.8)), mocap=True)
    if kind == "field":
        from . import field
        field.add_to_spec(mj_spec, cfg)
    return single_contacts(mj_spec.compile(), cfg.get("multiccd", True))


def single_contacts(m: mujoco.MjModel, multiccd: bool = False) -> mujoco.MjModel:
    """`terrain.multiccd: false`: MuJoCo's multi-contact CCD off in this model.

    MuJoCo 3.16 has it on by default, and with it a tyre cylinder against the top edge of a
    box gets a horizontal contact normal, on the CPU and in MuJoCo Warp alike: the edge is a
    wall to the tyre until the axle is over it. Without it the normal points from the edge
    at the axle, as the geometry has it (tests/test_field.py, docs/DESIGN.md 37). Height
    fields are not affected: their contacts are single ones per prism either way."""
    if not multiccd:
        m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_MULTICCD)
    return m


def static_course(spec, items, poses, friction=0.8, leg_boxes: bool = False) -> mujoco.MjModel:
    """A fixed course for the CPU evaluation: the same shapes, compiled in place."""
    mj_spec = _scene(spec, leg_boxes)
    add_bodies(mj_spec, items, friction, mocap=False, poses=poses)
    return mj_spec.compile()


def _quat_to_mat(q):
    w, x, y, z = q[0], q[1], q[2], q[3]
    return jp.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class Terrain:
    def __init__(self, spec, cfg: dict):
        self.kind = cfg.get("type", "flat")
        self.cfg = cfg
        self.items = boxes(cfg)
        m = spec.model
        self.body_ids = np.array([mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, it["name"]) for it in self.items],
                                 dtype=int)
        self.mocap_ids = np.array([m.body_mocapid[b] for b in self.body_ids], dtype=int)
        # Every obstacle geom in its body frame, for the analytic ground height.
        owner, centres, rots, sizes = [], [], [], []
        for k, item in enumerate(self.items):
            for g in item["geoms"]:
                owner.append(k)
                centres.append(g["pos"])
                a = g["euler_y"]
                rots.append([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
                sizes.append(g["size"])
        self.geom_owner = jp.asarray(np.array(owner, dtype=int))
        self.geom_centre = jp.asarray(np.array(centres, dtype=np.float32).reshape(-1, 3))
        self.geom_rot = jp.asarray(np.array(rots, dtype=np.float32).reshape(-1, 3, 3))
        self.geom_size = jp.asarray(np.array(sizes, dtype=np.float32).reshape(-1, 3))
        self.tops = np.array([it["top"] for it in self.items], dtype=np.float32)
        self.kinds = [it["kind"] for it in self.items]
        # A pillar is one geom, so pillar geoms and pillar items share an order.
        self.pillar_items = np.array([k for k, kind in enumerate(self.kinds) if kind == "pillar"], dtype=int)
        self.pillar_geoms = np.array([g for g, k in enumerate(owner) if self.kinds[k] == "pillar"], dtype=int)

    @property
    def active(self) -> bool:
        return len(self.items) > 0

    def layout(self, rng):
        """Per-episode mocap poses (pos [n, 3], quat [n, 4]) of all obstacles."""
        n = len(self.items)
        if n == 0:
            return jp.zeros((0, 3)), jp.zeros((0, 4))
        keys = jax.random.split(rng, 4)
        lo = np.zeros(n, np.float32)
        hi = np.zeros(n, np.float32)
        r_lo = np.zeros(n, np.float32)
        r_hi = np.zeros(n, np.float32)
        for k, item in enumerate(self.items):
            c = self.cfg[KIND_CONFIG[item["kind"]]]
            lo[k], hi[k] = c["height_m"]
            r_lo[k], r_hi[k] = c["radius_m"]
            r_lo[k] += item.get("footprint", 0.0)
        height = jax.random.uniform(keys[0], (n,), minval=lo, maxval=hi)
        radius = jax.random.uniform(keys[1], (n,), minval=r_lo, maxval=jp.maximum(r_hi, r_lo + 0.1))
        angle = jax.random.uniform(keys[2], (n,), minval=-math.pi, maxval=math.pi)
        yaw = jax.random.uniform(keys[3], (n,), minval=-math.pi, maxval=math.pi)
        # planks.square: {fraction, jitter_rad}: the first `fraction` of the planks lie square to
        # the line from the start, so a robot driving straight out meets their face with both
        # wheels at once, as on the evaluator's course (a plank at a random yaw is met at an
        # angle, one wheel first). The others keep their draw.
        square = (self.cfg.get("planks") or {}).get("square") or {}
        if float(square.get("fraction", 0.0)) > 0.0:
            planks = [k for k, kind in enumerate(self.kinds) if kind == "plank"]
            chosen = np.zeros(n, bool)
            chosen[planks[:int(round(float(square["fraction"]) * len(planks)))]] = True
            yaw = jp.where(jp.asarray(chosen), angle + float(square.get("jitter_rad", 0.0)) * yaw / math.pi, yaw)
        pos = jp.stack([radius * jp.cos(angle), radius * jp.sin(angle), height], -1)
        quat = jp.stack([jp.cos(0.5 * yaw), jp.zeros(n), jp.zeros(n), jp.sin(0.5 * yaw)], -1)
        return pos, quat

    def apply(self, data, pos, quat):
        if not self.active:
            return data
        idx = jp.asarray(self.mocap_ids)
        return data.replace(mocap_pos=data.mocap_pos.at[idx].set(pos), mocap_quat=data.mocap_quat.at[idx].set(quat))

    def _world_geoms(self, data):
        """Centre [g, 3] and rotation [g, 3, 3] of every obstacle geom in the world."""
        idx = jp.asarray(self.mocap_ids)
        body_pos = data.mocap_pos[idx][self.geom_owner]
        body_rot = jax.vmap(_quat_to_mat)(data.mocap_quat[idx])[self.geom_owner]
        centre = body_pos + jp.einsum("gij,gj->gi", body_rot, self.geom_centre)
        return centre, body_rot @ self.geom_rot

    def ground_height(self, points, data):
        """Terrain height under each point (x, y): the highest box top face covering it, or the floor."""
        if not self.active:
            return jp.zeros(points.shape[0])
        centre, rot = self._world_geoms(data)
        normal = rot[:, :, 2]

        def one(p):
            dx, dy = p[0] - centre[:, 0], p[1] - centre[:, 1]
            z = centre[:, 2] + (self.geom_size[:, 2] - dx * normal[:, 0] - dy * normal[:, 1]) / normal[:, 2]
            rel = jp.stack([dx, dy, z - centre[:, 2]], -1)
            local = jp.einsum("gji,gj->gi", rot, rel)
            inside = (jp.abs(local[:, 0]) <= self.geom_size[:, 0]) & (jp.abs(local[:, 1]) <= self.geom_size[:, 1])
            return jp.maximum(jp.max(jp.where(inside, z, 0.0)), 0.0)

        return jax.vmap(one)(points)

    def ray_distance(self, origin, directions, data, max_range):
        """Distance from origin along each unit direction [n, 3] to the first
        obstacle face or the floor (z = 0), capped at max_range: mj_ray on the
        world geoms, as a slab test against the boxes."""
        down = -directions[:, 2]
        dist = jp.where(down > 1e-6, origin[2] / jp.maximum(down, 1e-6), max_range)
        dist = jp.clip(dist, 0.0, max_range)
        if not self.active:
            return dist
        centre, rot = self._world_geoms(data)
        o = jp.einsum("gji,gj->gi", rot, origin[None] - centre)          # [g, 3] origin in each box frame
        d = jp.einsum("gji,nj->ngi", rot, directions)                    # [n, g, 3]
        d = jp.where(jp.abs(d) < 1e-9, 1e-9, d)
        t1 = (-self.geom_size - o) / d
        t2 = (self.geom_size - o) / d
        near = jp.max(jp.minimum(t1, t2), -1)
        far = jp.min(jp.maximum(t1, t2), -1)
        t = jp.where(far >= jp.maximum(near, 0.0), jp.maximum(near, 0.0), max_range)
        return jp.minimum(dist, jp.min(t, -1))

    def pillar_gaps(self, centre, heading, half, data):
        """Gap (m) in the ground plane between a box footprint (centre xy,
        unit heading xy, half extents) and each pillar's footprint, item
        order [pillars]; negative when they overlap (by the overlap depth)."""
        if len(self.pillar_items) == 0:
            return jp.zeros(0)
        g_centre, rot = self._world_geoms(data)
        g = jp.asarray(self.pillar_geoms)
        c2 = g_centre[g, :2]
        # Pillars turn about z only, so their local x and y axes stay horizontal.
        a2, b2 = rot[g, :2, 0], rot[g, :2, 1]
        h2 = self.geom_size[g, :2]
        a1 = heading / jp.maximum(jp.linalg.norm(heading), 1e-9)
        b1 = jp.array([-a1[1], a1[0]])
        h1 = jp.asarray(half)

        def one(c, a, b, h):
            rel = c - centre
            axes = jp.stack([a1, b1, a, b])
            r1 = h1[0] * jp.abs(axes @ a1) + h1[1] * jp.abs(axes @ b1)
            r2 = h[0] * jp.abs(axes @ a) + h[1] * jp.abs(axes @ b)
            separation = jp.abs(axes @ rel) - r1 - r2
            corners = jp.array([[1, 1], [1, -1], [-1, 1], [-1, -1]], dtype=jp.float32)

            def point_box(p, cb, ab, bb, hb):
                local = jp.array([(p - cb) @ ab, (p - cb) @ bb])
                return jp.linalg.norm(jp.maximum(jp.abs(local) - hb, 0.0))

            own = centre + corners[:, :1] * h1[0] * a1 + corners[:, 1:] * h1[1] * b1
            theirs = c + corners[:, :1] * h[0] * a + corners[:, 1:] * h[1] * b
            # Two disjoint convex polygons are closest at a corner of one of them.
            gap = jp.minimum(jp.min(jax.vmap(lambda p: point_box(p, c, a, b, h))(own)),
                             jp.min(jax.vmap(lambda p: point_box(p, centre, a1, b1, h1))(theirs)))
            return jp.where(jp.max(separation) > 0.0, gap, jp.max(separation))

        gaps = jax.vmap(one)(c2, a2, b2, h2)
        # A pillar parked below the floor is out of the way.
        tops = data.mocap_pos[jp.asarray(self.mocap_ids[self.pillar_items]), 2]
        return jp.where(tops > 0.0, gaps, FAR)

    def clearance(self, centre, heading, half, data):
        """Smallest pillar_gaps (FAR without pillars)."""
        gaps = self.pillar_gaps(centre, heading, half, data)
        return jp.min(gaps) if gaps.shape[0] else jp.float32(FAR)
