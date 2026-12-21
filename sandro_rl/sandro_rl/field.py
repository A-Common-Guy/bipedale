"""A terrain field (`env.terrain.type: field`): tiles of terrain types at rising difficulty.

Two mechanisms, because they collide differently (docs/DESIGN.md, the terrain field):

- **A height field**, one for all worlds, compiled into the model: the smooth types
  (rough ground, slopes, valleys, humps). Its tiles are laid out as in legged_gym (Rudin
  et al. 2021): one row of tiles per terrain type (along y), one tile per difficulty level
  (along x), every tile zero along its edge so neighbours join. A world lives on one tile:
  its robot starts at the tile's centre. MuJoCo and MuJoCo Warp collide the tyre cylinders
  with it prism by prism under the tyre's bounding box, so the cell size is the cost; an
  edge in it is a ramp one cell long, which is why the sharp types are not in it.
- **A kit of boxes per world**, mocap bodies as terrain.py's planks: the sharp types
  (curbs, stairs, gaps between deck slabs, debris). The kit is the same in every world;
  the tile's type and level decide at every reset which boxes come out of the floor, where
  and how high. A box has vertical faces at any height. The kit's friction patches are
  not boxes but domes, flat ellipsoids 6 mm high in the middle that meet the ground at
  their rim without an edge: an edge of ice is an obstacle of its own (DESIGN.md 37).

The floor plane does not collide in a field: the height field is the ground, at z = 0 where
it is flat.

Difficulty is one number per tile, d = level / (levels - 1), and every type maps it onto its
own range (DEFAULTS; `field.params.<type>` overrides). `field.curriculum` moves a world up
or down its type's levels by how much of the commanded distance its robot covered
(next_level); without it the level is drawn from `field.level` at every reset.

The evaluator's courses (COURSES, course_model) are strips of the same shapes compiled in
place for CPU MuJoCo, one per type and a mixed one.
"""

from __future__ import annotations

import copy
import math

import jax
import jax.numpy as jp
import mujoco
import numpy as np

from . import terrain
from .terrain import OBSTACLE_PREFIX, PARK_Z

TYPES = ("flat", "rough", "slope", "valley", "humps", "curbs", "stairs", "gaps", "debris", "friction", "mixed")
SMOOTH = ("rough", "slope", "valley", "humps", "mixed")      # types with heights in the field
HFIELD_NAME = "terrain_field"
BASE_M = 0.5                 # the height field's thickness below its lowest point
PATCH_TORSION_M = 0.07 / 0.8  # a patch's torsional friction per unit of its sliding friction: the
                             # tyres' 0.07 m at their 0.8, so the scrub falls with the grip
PATCH_TOP_M = 0.006          # a friction patch's height in its middle, over the ground (a tyre
                             # landing from 2 cm goes 4 mm into the ground: lower, it would reach
                             # through); within 8 % of its rim it is under 2.4 mm and the ground
                             # under it takes part again
N_STEPS, N_SLABS, N_DEBRIS = 4, 5, 8
STEP_HALF_M = [1.6, 1.3, 1.0, 0.7]      # nested squares: a 0.3 m tread
SLAB_HALF_M = [0.25, 1.2]

# Ranges are [easiest, hardest] at d = 0 and 1. Scaled to a robot on 6.7 cm tyres: what a
# rolling policy can be asked to cross. A stepping policy widens curbs and stairs.
DEFAULTS = {
    "tile_m": 6.0, "cell_m": 0.05, "levels": 6, "border_m": 3.0, "seed": 7,
    "types": ["flat", "rough", "slope", "valley", "humps", "curbs", "stairs", "gaps", "debris", "friction",
              "mixed"],
    "level": None,           # [lo, hi] drawn at a reset without the curriculum; None: all levels
    # The share of the episodes whose kit is laid out along the robot's start heading (within
    # face_spread_rad): a curb's face ahead of it and square to it, the stairs square to it,
    # the gaps across its way. 0: the kit's bearing is drawn apart from the heading, and an
    # edge is met square by chance only (DESIGN.md 40).
    "face": 0.0, "face_spread_rad": 0.2,
    # face_drive [lo, hi] m/s: a faced episode starts with a command straight ahead at a speed
    # drawn from it, held face_drive_s at least (on every type), so the edge is met at speed
    # and square. None: the task's own commands, 7.5 % of which are straight ahead.
    "face_drive": None, "face_drive_s": 5.0,
    "params": {
        "rough": {"amplitude_m": [0.003, 0.02], "fine_m": [0.001, 0.005], "wavelength_m": 0.4},
        "slope": {"deg": [3.0, 15.0], "platform_m": 1.2},
        "valley": {"deg": [3.0, 15.0], "platform_m": 1.2},
        "humps": {"height_m": [0.01, 0.05], "width_m": [0.4, 0.2], "spacing_m": 0.9, "first_m": 0.8},
        "curbs": {"height_m": [0.008, 0.05]},
        "stairs": {"rise_m": [0.008, 0.04]},
        "gaps": {"width_m": [0.01, 0.07], "deck_m": 0.015},
        "debris": {"height_m": [0.004, 0.03], "depth_m": [0.04, 0.2], "width_m": [0.04, 0.3]},
        "friction": {"mu": [1.5, 0.35, 0.2, 0.1], "size_m": 1.5},
        "mixed": {"scale": 0.6},          # rough ground and one hump at this share, debris and a curb
    },
}


def settings(cfg: dict) -> dict:
    """`env.terrain.field` over DEFAULTS (params merged per type)."""
    user = copy.deepcopy(cfg.get("field") or {})
    out = copy.deepcopy(DEFAULTS)
    params = user.pop("params", None) or {}
    out.update(user)
    for kind, values in params.items():
        out["params"].setdefault(kind, {}).update(values)
    unknown = [t for t in out["types"] if t not in TYPES]
    if unknown:
        raise ValueError(f"unknown terrain field types {unknown}; known: {TYPES}")
    out["levels"] = int(out["levels"])
    out["hfield"] = bool(out.get("hfield", True))
    if not out["hfield"] and any(t in SMOOTH for t in out["types"]):
        raise ValueError("field.hfield false leaves the flat floor: only the types without heights "
                         f"({[t for t in TYPES if t not in SMOOTH]})")
    return out


def _lerp(lo_hi, d):
    return lo_hi[0] + (lo_hi[1] - lo_hi[0]) * d


def difficulty(fs: dict, level):
    return level / max(fs["levels"] - 1, 1)


# ---------------------------------------------------------------- heights

def _upsample(coarse: np.ndarray, n: int) -> np.ndarray:
    """A [m, m] grid stretched over [n, n] nodes, bilinear."""
    m = coarse.shape[0]
    at = np.linspace(0.0, m - 1.0, n)
    rows = np.stack([np.interp(at, np.arange(m), row) for row in coarse])            # [m, n]
    return np.stack([np.interp(at, np.arange(m), col) for col in rows.T], axis=1)    # [n, n]


def rough(rng, x, y, amplitude, fine, wavelength):
    """Noise at two scales on the nodes (x, y: [ny, nx] grids): `amplitude` peak at
    `wavelength`, `fine` peak from node to node."""
    span = max(float(np.ptp(x)), float(np.ptp(y)))
    m = max(int(round(span / wavelength)) + 1, 2)
    n = max(x.shape)
    coarse = _upsample(rng.uniform(-1.0, 1.0, (m, m)), n)[: x.shape[0], : x.shape[1]]
    return amplitude * coarse + fine * rng.uniform(-1.0, 1.0, x.shape)


def hump(distance, height, width):
    """A speed hump's profile: a raised cosine `width` long across `distance` = 0."""
    return np.where(np.abs(distance) < 0.5 * width, height * np.cos(math.pi * distance / width) ** 2, 0.0)


def tile_heights(kind: str, d: float, x, y, tile: float, p: dict, rng) -> np.ndarray:
    """Heights (m) of one tile at its nodes (x, y from the tile's centre), zero along its edge."""
    edge = 0.5 * tile - np.maximum(np.abs(x), np.abs(y))             # distance to the tile's edge
    window = np.clip(edge / 0.3, 0.0, 1.0)
    z = np.zeros_like(x)
    if kind in ("rough", "mixed"):
        q, scale = p["rough"], (p["mixed"]["scale"] if kind == "mixed" else 1.0)
        z = z + window * rough(rng, x, y, scale * _lerp(q["amplitude_m"], d), scale * _lerp(q["fine_m"], d),
                               q["wavelength_m"])
    if kind in ("slope", "valley"):
        q = p[kind]
        rise = math.tan(math.radians(_lerp(q["deg"], d))) * np.clip(edge, 0.0, 0.5 * (tile - q["platform_m"]))
        z = z + (rise if kind == "slope" else -rise)
    if kind in ("humps", "mixed"):
        q, scale = p["humps"], (p["mixed"]["scale"] if kind == "mixed" else 1.0)
        r = np.hypot(x, y)
        rings = np.arange(q["first_m"] if kind == "humps" else 2.0, 0.5 * tile - 0.5, q["spacing_m"])
        if kind == "mixed":
            rings = rings[:1]
        for ring in rings:
            z = z + hump(r - ring, scale * _lerp(q["height_m"], d), _lerp(q["width_m"], d))
    return z


class Grid:
    """Where the tiles are: levels along x, the types' rows along y, a flat border around."""

    def __init__(self, fs: dict):
        self.cell = float(fs["cell_m"])
        self.per_tile = int(round(fs["tile_m"] / self.cell))
        self.tile = self.per_tile * self.cell
        self.border = int(round(fs["border_m"] / self.cell))
        self.levels, self.rows = fs["levels"], len(fs["types"])
        self.ncol = 2 * self.border + self.levels * self.per_tile + 1         # nodes along x
        self.nrow = 2 * self.border + self.rows * self.per_tile + 1           # nodes along y
        self.half = np.array([0.5 * (self.ncol - 1) * self.cell, 0.5 * (self.nrow - 1) * self.cell])

    def origin(self, level, row, xp=np):
        """The centre (x, y) of the tile of `level` in the type row `row`."""
        start = self.border * self.cell
        return xp.stack([-self.half[0] + start + (level + 0.5) * self.tile,
                         -self.half[1] + start + (row + 0.5) * self.tile], -1)


def heights(fs: dict) -> np.ndarray:
    """The whole field's heights [nrow (y), ncol (x)], float32."""
    g = Grid(fs)
    out = np.zeros((g.nrow, g.ncol), np.float32)
    local = (np.arange(g.per_tile + 1) - 0.5 * g.per_tile) * g.cell
    x, y = np.meshgrid(local, local)
    for row, kind in enumerate(fs["types"]):
        for level in range(g.levels):
            rng = np.random.default_rng([int(fs["seed"]), row, level])
            z = tile_heights(kind, difficulty(fs, level), x, y, g.tile, fs["params"], rng)
            i, j = g.border + row * g.per_tile, g.border + level * g.per_tile
            out[i:i + g.per_tile + 1, j:j + g.per_tile + 1] = z
    return out


def add_hfield(mj_spec, name: str, h: np.ndarray, cell: float, centre=(0.0, 0.0), yaw: float = 0.0,
               friction: float = 0.8):
    """A height field geom of heights h [nrow (y), ncol (x)] with z = 0 where h is 0, and
    the floor plane out of collision and below it. MuJoCo normalises the data to 0..1: the geom is set
    down by the lowest height and scaled by the range."""
    low, high = float(h.min()), float(h.max())
    span = max(high - low, 1e-3)
    nrow, ncol = h.shape
    mj_spec.add_hfield(name=name, nrow=nrow, ncol=ncol,
                       size=[0.5 * (ncol - 1) * cell, 0.5 * (nrow - 1) * cell, span, BASE_M],
                       userdata=((h.astype(np.float64) - low) / span).reshape(-1))
    # contype 2 / conaffinity 1 as the obstacle boxes: it touches the robot, not the kit.
    mj_spec.worldbody.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_HFIELD, hfieldname=name,
                               pos=[centre[0], centre[1], low], quat=[math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)],
                               contype=2, conaffinity=1, friction=[friction, 0.005, 0.0001],
                               rgba=[0.45, 0.5, 0.42, 1.0])
    for geom in mj_spec.geoms:
        if geom.type == mujoco.mjtGeom.mjGEOM_PLANE:
            # Out of collision and under the field: rays (the evaluator's ground height) still
            # hit a plane that does not collide.
            geom.contype, geom.conaffinity = 0, 0
            geom.pos = [geom.pos[0], geom.pos[1], low - 0.5 * BASE_M]


def height_at(h, cell, half, x, y, xp=np):
    """Height of a field of nodes h at (x, y) from its centre, on MuJoCo's triangles (each cell
    cut from its (x0, y0) corner to its (x1, y1) corner); the edge's value outside."""
    u = xp.clip((x + half[0]) / cell, 0.0, h.shape[1] - 1.0)
    v = xp.clip((y + half[1]) / cell, 0.0, h.shape[0] - 1.0)
    i = xp.clip(xp.floor(u), 0, h.shape[1] - 2).astype(int)
    j = xp.clip(xp.floor(v), 0, h.shape[0] - 2).astype(int)
    fx, fy = u - i, v - j
    z00, z10, z01, z11 = h[j, i], h[j, i + 1], h[j + 1, i], h[j + 1, i + 1]
    return xp.where(fx >= fy, z00 + fx * (z10 - z00) + fy * (z11 - z10), z00 + fy * (z01 - z00) + fx * (z11 - z01))


# ---------------------------------------------------------------- the kit

def _box(name, kind, half_x, half_y, top, **extra):
    return {"name": f"{OBSTACLE_PREFIX}{name}", "kind": kind, "top": top,
            "geoms": [{"pos": [0.0, 0.0, -0.5 * top], "euler_y": 0.0, "size": [half_x, half_y, 0.5 * top]}], **extra}


def kit(cfg: dict) -> list[dict]:
    """The bodies every world of a field has (terrain.add_bodies items): stair squares (also
    the curbs' platforms), deck slabs, debris, and the friction patches' domes. Only what
    the field's types use is built."""
    fs = settings(cfg)
    p, kinds = fs["params"], set(fs["types"])
    out = []
    if kinds & {"curbs", "stairs", "mixed"}:
        top = max(N_STEPS * p["stairs"]["rise_m"][1] if "stairs" in kinds else 0.0, p["curbs"]["height_m"][1])
        out += [_box(f"step{k}", "step", half, half, top) for k, half in enumerate(STEP_HALF_M)]
    if "gaps" in kinds:
        out += [_box(f"slab{k}", "slab", *SLAB_HALF_M, float(p["gaps"]["deck_m"])) for k in range(N_SLABS)]
    if kinds & {"debris", "mixed"}:
        rng = np.random.default_rng(terrain.SHAPE_SEED)
        q = p["debris"]
        out += [_box(f"debris{k}", "debris", 0.5 * depth, 0.5 * width, float(q["height_m"][1]))
                for k, (depth, width) in enumerate(zip(terrain._spread(rng, q["depth_m"], N_DEBRIS),
                                                       terrain._spread(rng, q["width_m"], N_DEBRIS)))]
    if "friction" in kinds:
        q = p["friction"]
        size = [0.5 * q["size_m"], 0.5 * q["size_m"], PATCH_TOP_M]
        out += [{"name": f"{OBSTACLE_PREFIX}patch{k}", "kind": "patch", "top": PATCH_TOP_M, **patch(float(mu)),
                 "geoms": [{"pos": [0.0, 0.0, 0.0], "euler_y": 0.0, "size": size, "type": mujoco.mjtGeom.mjGEOM_ELLIPSOID}]}
                for k, mu in enumerate(q["mu"])]
    return out


def patch(mu: float) -> dict:
    """What makes a box a friction patch. priority 1: its friction is the contact's, whatever
    the tyre's (a contact otherwise takes the larger of the two, so a slippery floor alone
    changes nothing). With the priority go its contact dimension and torsional friction too:
    4 as the tyres', and the tyres' own scaled by the grip."""
    return {"friction": mu, "torsional": PATCH_TORSION_M * mu, "condim": 4, "priority": 1,
            "rgba": [0.55, 0.75, 0.9, 1.0] if mu < 0.6 else [0.6, 0.35, 0.3, 1.0]}


def add_to_spec(mj_spec, cfg: dict) -> None:
    """The field's height field and its kit of mocap boxes into a scene."""
    fs = settings(cfg)
    if fs["hfield"]:
        add_hfield(mj_spec, HFIELD_NAME, heights(fs), Grid(fs).cell, friction=float(cfg.get("friction", 0.8)))
    terrain.add_bodies(mj_spec, kit(cfg), float(cfg.get("friction", 0.8)), mocap=True)


class Field(terrain.Terrain):
    """terrain.Terrain for `type: field`: the kit's layout by tile, the ground height of
    the height field and the boxes, and the level curriculum."""

    def __init__(self, spec, cfg: dict):
        super().__init__(spec, cfg)
        self.fs = settings(cfg)
        self.grid = Grid(self.fs)
        self.h = jp.asarray(heights(self.fs)) if self.fs["hfield"] else jp.zeros((self.grid.nrow, self.grid.ncol))
        self.row_types = jp.asarray([TYPES.index(t) for t in self.fs["types"]])
        self.n_rows, self.levels = self.grid.rows, self.grid.levels
        self.curriculum = self.fs.get("curriculum") or None
        level = self.fs["level"] or [0, self.levels - 1]
        self.level_range = (int(level[0]), int(level[1]))
        self.index = {kind: np.array([k for k, it in enumerate(self.items) if it["kind"] == kind], dtype=int)
                      for kind in ("step", "slab", "debris", "patch")}
        # The patches' domes are not boxes: their own term in ground_height.
        self.is_box = jp.asarray(np.array([self.kinds[int(k)] != "patch" for k in np.asarray(self.geom_owner)], dtype=bool))
        self.domes = np.array([g for g, k in enumerate(np.asarray(self.geom_owner)) if self.kinds[int(k)] == "patch"], dtype=int)
        # How far from the field's centre a robot may get: half a border from its edge.
        self.bound = jp.asarray(self.grid.half - 0.5 * self.fs["border_m"], dtype=jp.float32)

    # -------------------------------------------------------- tiles
    def state(self, rng, given=None):
        """One world's tile: {row, level, type, d, origin}. `given` {row, level} (the
        curriculum's); without it a type row and a level of field.level are drawn."""
        if given is None:
            k = jax.random.split(rng)
            row = jax.random.randint(k[0], (), 0, self.n_rows)
            level = jax.random.randint(k[1], (), self.level_range[0], self.level_range[1] + 1)
        else:
            row, level = given["row"], given["level"]
        return {"row": row, "level": level, "type": self.row_types[row],
                "d": difficulty(self.fs, level.astype(jp.float32)),
                "origin": self.grid.origin(level.astype(jp.float32), row.astype(jp.float32), jp)}

    def layout(self, rng, state, heading=None):
        """Per-episode mocap poses (pos [n, 3], quat [n, 4]) of the kit on the world's tile.
        `heading`: the yaw the robot starts with, for field.face."""
        n = len(self.items)
        if n == 0:
            return jp.zeros((0, 3)), jp.zeros((0, 4))
        p = self.fs["params"]
        kind, d, origin = state["type"], state["d"], state["origin"]
        is_ = lambda name: kind == TYPES.index(name)
        mixed = is_("mixed")
        scale = jp.where(mixed, p["mixed"]["scale"], 1.0)
        k = jax.random.split(rng, 16)
        u = lambda key, lo, hi, shape=(): jax.random.uniform(key, shape, minval=lo, maxval=hi)
        polar = lambda r, a: jp.stack([r * jp.cos(a), r * jp.sin(a)], -1)
        xy = jp.zeros((n, 2))
        z = jp.full(n, PARK_Z)
        yaw = jp.zeros(n)
        bearing = u(k[0], -math.pi, math.pi)
        stairs_yaw = u(k[6], -math.pi, math.pi)
        if heading is not None and float(self.fs["face"]) > 0.0:
            spread = float(self.fs["face_spread_rad"])
            faced = self.faced(rng)
            bearing = jp.where(faced, heading + u(jax.random.fold_in(rng, 22), -spread, spread), bearing)
            stairs_yaw = jp.where(faced, bearing, stairs_yaw)

        steps = self.index["step"]
        if len(steps):
            # Stairs: the squares nested, each a rise above the next; the robot starts on
            # top (down first) or 0.9 m from the lowest tread's nearest point.
            rise = u(k[1], 0.6, 1.0) * _lerp(p["stairs"]["rise_m"], d)
            on_top = u(k[2], 0.0, 1.0) < 0.5
            centre = polar(jp.where(on_top, 0.0, STEP_HALF_M[0] + 0.9), bearing)
            stairs_z = (jp.arange(N_STEPS) + 1.0) * rise
            # Curbs: the largest square as a platform under the robot or ahead of it, the
            # smallest one behind it at its own height. Mixed: the small one alone.
            curb = u(k[3], 0.5, 1.0, (2,)) * _lerp(p["curbs"]["height_m"], d) * scale
            under = u(k[4], 0.0, 1.0) < 0.4
            big = polar(jp.where(under, 0.0, STEP_HALF_M[0] + 0.9), bearing)
            small = polar(jp.where(under, STEP_HALF_M[0] + STEP_HALF_M[3] + 0.4, STEP_HALF_M[3] + 0.9),
                          bearing + math.pi + u(k[5], -0.8, 0.8))
            curbs_xy = jp.zeros((N_STEPS, 2)).at[0].set(big).at[N_STEPS - 1].set(small)
            curbs_z = jp.full(N_STEPS, PARK_Z).at[0].set(jp.where(mixed, PARK_Z, curb[0])).at[N_STEPS - 1].set(curb[1])
            stairs = is_("stairs")
            used = stairs | is_("curbs") | mixed
            xy = xy.at[steps].set(jp.where(stairs, centre[None], curbs_xy))
            z = z.at[steps].set(jp.where(used, jp.where(stairs, stairs_z, curbs_z), PARK_Z))
            yaw = yaw.at[steps].set(jp.where(stairs, stairs_yaw, bearing))

        slabs = self.index["slab"]
        if len(slabs):
            # A deck of slabs with a gap between neighbours; the robot starts on the middle one.
            gap = u(k[7], 0.6, 1.0) * _lerp(p["gaps"]["width_m"], d)
            along = (jp.arange(N_SLABS) - N_SLABS // 2) * (2 * SLAB_HALF_M[0] + gap) + u(k[8], -0.12, 0.12)
            xy = xy.at[slabs].set(along[:, None] * polar(1.0, bearing)[None])
            z = z.at[slabs].set(jp.where(is_("gaps"), float(p["gaps"]["deck_m"]), PARK_Z))
            yaw = yaw.at[slabs].set(bearing)

        debris = self.index["debris"]
        if len(debris):
            m = len(debris)
            height = u(k[9], 0.4, 1.0, (m,)) * _lerp(p["debris"]["height_m"], d) * scale
            xy = xy.at[debris].set(polar(u(k[10], 0.35, 2.8, (m,)), u(k[11], -math.pi, math.pi, (m,))))
            z = z.at[debris].set(jp.where(is_("debris") | mixed, height, PARK_Z))
            yaw = yaw.at[debris].set(u(k[12], -math.pi, math.pi, (m,)))

        patches = self.index["patch"]
        if len(patches):
            # Patches around the start, the grippy one and the mildest ice first; more and
            # icier with the level, and at the higher levels the iciest one out may lie
            # under the start. A dome's centre is on the ground.
            m = len(patches)
            count = jp.minimum(2 + (d >= 0.3) + (d >= 0.7), m)
            around = bearing + jp.arange(m) * (2 * math.pi / m) + u(k[13], -0.3, 0.3, (m,))
            place = polar(u(k[14], 1.3, 1.9, (m,)), around)
            start = (u(k[15], 0.0, 1.0) < 0.4 * d) & (jp.arange(m) == count - 1)
            place = jp.where(start[:, None], 0.0, place)
            out = (jp.arange(m) < count) & is_("friction")
            xy = xy.at[patches].set(place)
            z = z.at[patches].set(jp.where(out, 0.0, PARK_Z))
            yaw = yaw.at[patches].set(around)

        pos = jp.concatenate([origin[None] + xy, z[:, None]], -1)
        quat = jp.stack([jp.cos(0.5 * yaw), jp.zeros(n), jp.zeros(n), jp.sin(0.5 * yaw)], -1)
        return pos, quat

    def faced(self, rng):
        """Whether the episode whose layout is drawn with `rng` is a faced one (field.face)."""
        return jax.random.uniform(jax.random.fold_in(rng, 21)) < float(self.fs["face"])

    # -------------------------------------------------------- heights
    def field_height(self, x, y):
        return height_at(self.h, self.grid.cell, self.grid.half, x, y, jp)

    def ground_height(self, points, data):
        """Terrain height under each point: the height field or the highest box top over it."""
        ground = self.field_height(points[:, 0], points[:, 1])
        if not self.active:
            return ground
        centre, rot = self._world_geoms(data)
        normal = rot[:, :, 2]

        def one(p, floor):
            dx, dy = p[0] - centre[:, 0], p[1] - centre[:, 1]
            z = centre[:, 2] + (self.geom_size[:, 2] - dx * normal[:, 0] - dy * normal[:, 1]) / normal[:, 2]
            rel = jp.stack([dx, dy, z - centre[:, 2]], -1)
            local = jp.einsum("gji,gj->gi", rot, rel)
            inside = (jp.abs(local[:, 0]) <= self.geom_size[:, 0]) & (jp.abs(local[:, 1]) <= self.geom_size[:, 1])
            top = jp.maximum(jp.max(jp.where(inside & self.is_box, z, -jp.inf)), floor)
            if len(self.domes):
                # A patch lies level and turns about z only: its top is the ellipsoid's.
                g = jp.asarray(self.domes)
                share = (dx[g] ** 2 + dy[g] ** 2) / self.geom_size[g, 0] ** 2
                dome = centre[g, 2] + self.geom_size[g, 2] * jp.sqrt(jp.clip(1.0 - share, 0.0, 1.0))
                top = jp.maximum(top, jp.max(jp.where(share < 1.0, dome, -jp.inf)))
            return top

        return jax.vmap(one)(points, ground)

    def tyre_clearance(self, anchors, heading, radius, data):
        """Each tyre's gap to the ground, [wheels]: the least over points along the tyre's
        arc, so a tyre on an edge or a hump is on the ground (the ground height under the
        axle alone reads a tyre on a step's edge as lifted by the step)."""
        along = jp.asarray([-0.9, -0.6, -0.3, 0.0, 0.3, 0.6, 0.9]) * radius
        points = anchors[:, None, :] + along[None, :, None] * heading[None, None, :]
        ground = self.ground_height(points.reshape(-1, 3), data).reshape(anchors.shape[0], -1)
        return jp.min(anchors[:, 2:3] - jp.sqrt(radius ** 2 - along[None] ** 2) - ground, axis=1)

    def ray_distance(self, origin, directions, data, max_range):
        raise NotImplementedError("the range scanner does not see a terrain field")

    def outside(self, xy):
        return jp.any(jp.abs(xy) > self.bound)

    # -------------------------------------------------------- curriculum
    def start_levels(self, rng, n):
        """The levels the worlds of a run start at (curriculum.start_level: one or [lo, hi])."""
        start = (self.curriculum or {}).get("start_level", 0)
        lo, hi = (start, start) if not isinstance(start, (list, tuple)) else start
        return jax.random.randint(rng, (n,), int(lo), int(hi) + 1)

    def next_level(self, level, commanded, covered, terminated, rng):
        """The level of a world's next episode from the one that ended (Rudin et al. 2021,
        for speed commands): up when the robot stayed up and covered `promote` of the
        distance its command asked for, down when it fell or covered less than `demote`;
        episodes that asked for less than min_command_m count only when they end in a
        fall. Past the top level the world goes to a level drawn at random, so the lower
        levels keep being visited."""
        c = self.curriculum or {}
        asked = commanded >= float(c.get("min_command_m", 2.0))
        share = covered / jp.maximum(commanded, 1e-6)
        fell = terminated > 0
        up = asked & ~fell & (share >= float(c.get("promote", 0.7)))
        down = fell | (asked & (share < float(c.get("demote", 0.35))))
        moved = jp.maximum(level + up.astype(jp.int32) - down.astype(jp.int32), 0)
        return jp.where(moved >= self.levels, jax.random.randint(rng, (), 0, self.levels), moved)


# ---------------------------------------------------------------- evaluation courses
# Strips for the CPU evaluator along the start heading, x m ahead of the start and y m to
# its left, one per terrain type with the difficulty rising along x, and a mixed one. A
# course is {"heights": f(x, y) -> z, "boxes": [(x, y, depth, width, height, yaw deg,
# friction or None)], "marks": [(name, x)]}; `marks` are where each feature ends, so a run
# can be told how far it got. The strip is flat from x = -2 to 0.6 and from 8 m to its end at 14 m.
COURSE_CELL_M = 0.025
COURSE_X = (-2.0, 14.0)
COURSE_Y = (-2.0, 2.0)
COURSE_END_M = 8.0


def _ramp(x, start, run, rise):
    """0 before `start`, `rise` after start + run, linear between."""
    return rise * np.clip((x - start) / run, 0.0, 1.0)


def _hill(x, start, deg, run, top):
    """Up a ramp of `deg` over `run`, `top` m level, down the same ramp."""
    rise = run * math.tan(math.radians(deg))
    return _ramp(x, start, run, rise) - _ramp(x, start + run + top, run, rise)


def _course_rough(x, y):
    rng = np.random.default_rng(11)
    z = np.zeros_like(x)
    for start, amplitude, fine in ((1.0, 0.004, 0.001), (2.7, 0.008, 0.002), (4.4, 0.014, 0.0035), (6.1, 0.02, 0.005)):
        inside = np.clip((x - start) / 0.2, 0.0, 1.0) * np.clip((start + 1.7 - x) / 0.2, 0.0, 1.0)
        z = z + inside * rough(rng, x, y, amplitude, fine, 0.4)
    return z


def _course_slope(x, y):
    return _hill(x, 1.0, 5.0, 0.8, 0.5) + _hill(x, 3.3, 10.0, 0.8, 0.5) + _hill(x, 5.6, 15.0, 0.8, 0.5)


def _course_side_slope(x, y):
    """The track tilted about its centre line: 5, 10 and 15 degrees, alternating sides."""
    z = np.zeros_like(x)
    for start, deg in ((1.0, 5.0), (3.3, -10.0), (5.6, 15.0)):
        tilt = _ramp(x, start, 0.5, 1.0) - _ramp(x, start + 1.6, 0.5, 1.0)
        z = z + tilt * math.tan(math.radians(deg)) * y
    return z


def _course_humps(x, y):
    return sum(hump(x - at, height, width) for at, height, width in
               ((1.2, 0.01, 0.4), (2.4, 0.02, 0.35), (3.6, 0.03, 0.3), (4.8, 0.04, 0.25), (6.0, 0.05, 0.2), (7.2, 0.05, 0.2)))


def _debris_boxes(seed=5):
    rng = np.random.default_rng(seed)
    out = []
    for k in range(16):
        height = 0.005 + 0.025 * k / 15.0
        out.append((1.0 + 0.42 * k, float(rng.choice([-1.0, 1.0]) * rng.uniform(0.06, 0.22)),
                    float(rng.uniform(0.04, 0.2)), float(rng.uniform(0.06, 0.25)), height,
                    float(rng.uniform(-60.0, 60.0)), None))
    return out


_FLAT = lambda x, y: np.zeros_like(x)
_WIDE = 3.0
# The friction course's mats (x, y, depth, width, friction), let into the ground: their tops
# are level with it, so the course is about grip and not about a mat's edge.
_MATS = [(1.6, 0.0, 1.0, _WIDE, 0.35), (3.0, 0.0, 1.0, _WIDE, 0.2), (4.4, 0.0, 1.0, _WIDE, 0.1),
         (5.8, 0.75, 1.0, 1.5, 0.1), (7.1, -0.75, 1.0, 1.5, 0.1)]
_MAT_BED_M = 0.06


def _beds(mats, x, y):
    """A bed under each mat, a cell in from its edge so the bed's sides are under the mat."""
    z = np.zeros_like(x)
    for mx, my, depth, width, _ in mats:
        inside = ((np.abs(x - mx) < 0.5 * depth - COURSE_CELL_M + 1e-9)
                  & (np.abs(y - my) < 0.5 * width - COURSE_CELL_M + 1e-9))
        z = np.where(inside, -_MAT_BED_M, z)
    return z


def _course_friction(x, y):
    return _beds(_MATS, x, y)


_MIXED_MAT = (3.7, 0.0, 0.9, _WIDE, 0.2)


def _course_mixed(x, y):
    rng = np.random.default_rng(12)
    inside = np.clip((x - 0.8) / 0.2, 0.0, 1.0) * np.clip((7.8 - x) / 0.2, 0.0, 1.0)
    z = inside * rough(rng, x, y, 0.006, 0.002, 0.4) + hump(x - 1.5, 0.025, 0.3) + _hill(x, 4.6, 8.0, 0.7, 0.5)
    # Level for a cell around the ice mat, and its bed under it.
    mx, my, depth, width, _ = _MIXED_MAT
    z = np.where((np.abs(x - mx) < 0.5 * depth + COURSE_CELL_M + 1e-9) & (np.abs(y - my) < 0.5 * width + COURSE_CELL_M + 1e-9), 0.0, z)
    return z + _beds([_MIXED_MAT], x, y)


COURSES = {
    "rough": {"heights": _course_rough, "boxes": [],
              "marks": [("4 mm", 2.7), ("8 mm", 4.4), ("14 mm", 6.1), ("20 mm", 7.8)]},
    "slope": {"heights": _course_slope, "boxes": [],
              "marks": [("5 deg", 3.1), ("10 deg", 5.4), ("15 deg", 7.7)]},
    "side_slope": {"heights": _course_side_slope, "boxes": [],
                   "marks": [("5 deg", 3.1), ("10 deg", 5.4), ("15 deg", 7.7)]},
    "humps": {"heights": _course_humps, "boxes": [],
              "marks": [("1 cm", 1.5), ("2 cm", 2.7), ("3 cm", 3.9), ("4 cm", 5.1), ("5 cm", 6.3), ("5 cm again", 7.5)]},
    # Platforms 0.8 m long: a ledge up and, 0.8 m on, the same ledge down.
    "curbs": {"heights": _FLAT,
              "boxes": [(1.4 + 1.7 * k, 0.0, 0.8, _WIDE, height, 0.0, None) for k, height in enumerate((0.01, 0.02, 0.03, 0.04))],
              "marks": [("1 cm", 1.9), ("2 cm", 3.6), ("3 cm", 5.3), ("4 cm", 7.0)]},
    # Three steps up and down again, 0.3 m treads: rises of 1, 2 and 3 cm.
    "stairs": {"heights": _FLAT,
               "boxes": [(start + 0.75, 0.0, 1.5 - 0.6 * k, _WIDE, rise * (k + 1), 0.0, None)
                         for start, rise in ((1.0, 0.01), (3.3, 0.02), (5.6, 0.03)) for k in range(3)],
               "marks": [("1 cm", 2.6), ("2 cm", 4.9), ("3 cm", 7.2)]},
    # A deck 1.5 cm high from behind the start to 6.2 m, its slabs 2, 3, 4, 6 and 8 cm
    # apart (all square to the track); a 1.5 cm ledge down at the end.
    "gaps": {"heights": _FLAT,
             "boxes": [(-0.26, 0.0, 2.5, _WIDE, 0.015, 0.0, None), (1.5, 0.0, 0.98, _WIDE, 0.015, 0.0, None),
                       (2.515, 0.0, 0.99, _WIDE, 0.015, 0.0, None), (3.535, 0.0, 0.99, _WIDE, 0.015, 0.0, None),
                       (4.565, 0.0, 0.99, _WIDE, 0.015, 0.0, None), (5.69, 0.0, 1.1, _WIDE, 0.015, 0.0, None)],
             "marks": [("2 cm", 1.1), ("3 cm", 2.1), ("4 cm", 3.1), ("6 cm", 4.2), ("8 cm", 5.2), ("ledge down", 6.4)]},
    "debris": {"heights": _FLAT, "boxes": _debris_boxes(),
               "marks": [("to 1 cm", 2.3), ("to 2 cm", 4.8), ("to 3 cm", 7.5)]},
    # Mats level with the ground: ice of 0.35, 0.2 and 0.1 across the track, then ice of 0.1
    # under the left wheel alone, then under the right one.
    "friction": {"heights": _course_friction,
                 "boxes": [(mx, my, depth, width, 0.0, 0.0, mu) for mx, my, depth, width, mu in _MATS],
                 "marks": [("mu 0.35", 2.2), ("mu 0.2", 3.6), ("mu 0.1", 5.0), ("left on 0.1", 6.4), ("right on 0.1", 7.7)]},
    # Rough ground of 6 mm with a 2.5 cm hump, a 2 cm curb, ice of 0.2 level with the
    # ground, an 8 degree hill and debris to 2 cm.
    "mixed": {"heights": _course_mixed,
              "boxes": [(2.6, 0.0, 0.8, _WIDE, 0.02, 0.0, None), (*_MIXED_MAT[:4], 0.0, 0.0, _MIXED_MAT[4]),
                        (6.9, 0.12, 0.1, 0.2, 0.015, 30.0, None), (7.3, -0.15, 0.08, 0.15, 0.02, -20.0, None)],
              "marks": [("hump", 1.8), ("curb", 3.1), ("ice", 4.3), ("hill", 6.6), ("debris", 7.6)]},
}


def course_model(spec, name: str, leg_boxes: bool = False) -> mujoco.MjModel:
    """A course of COURSES compiled in place along the stand pose's heading."""
    course = COURSES[name]
    d = mujoco.MjData(spec.model)
    mujoco.mj_resetDataKeyframe(spec.model, d, mujoco.mj_name2id(spec.model, mujoco.mjtObj.mjOBJ_KEY, "stand"))
    mujoco.mj_forward(spec.model, d)
    r = d.site_xmat[spec.imu_site].reshape(3, 3)
    yaw = math.atan2(r[1, 0], r[0, 0])
    heading, left = np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])
    start = d.xanchor[spec.wheel_joint_ids].mean(axis=0)[:2]
    xs = np.arange(COURSE_X[0], COURSE_X[1] + 1e-9, COURSE_CELL_M)
    ys = np.arange(COURSE_Y[0], COURSE_Y[1] + 1e-9, COURSE_CELL_M)
    x, y = np.meshgrid(xs, ys)
    h = np.asarray(course["heights"](x, y), dtype=np.float64)
    mj_spec = terrain._scene(spec, leg_boxes)
    middle = start + 0.5 * (COURSE_X[0] + COURSE_X[1]) * heading + 0.5 * (COURSE_Y[0] + COURSE_Y[1]) * left
    add_hfield(mj_spec, HFIELD_NAME, h, COURSE_CELL_M, centre=middle, yaw=yaw)
    items, poses = [], []
    for k, (bx, by, depth, width, height, turn, mu) in enumerate(course["boxes"]):
        extra = {} if mu is None else patch(mu)
        # 5 cm deeper than its height: into the ground, or into a mat's bed.
        items.append(_box(f"course_{name}{k}", "course", 0.5 * depth, 0.5 * width, height + 0.05, **extra))
        at = start + bx * heading + by * left
        angle = yaw + math.radians(turn)
        poses.append(([at[0], at[1], height], [math.cos(0.5 * angle), 0.0, 0.0, math.sin(0.5 * angle)]))
    terrain.add_bodies(mj_spec, items, 0.8, mocap=False, poses=poses)
    return mj_spec.compile()
