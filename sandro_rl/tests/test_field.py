"""The terrain field (field.py): what it is made of collides where it is drawn.

docs/DESIGN.md 8 records planks that were drawn and did not collide. So for every terrain
type, in the training field and in the evaluator's courses, a robot is put down on it in
CPU MuJoCo and its tyres must come to rest on the ground the code says is there; the
analytic ground height is held against ray casts; and the same field is stepped in MuJoCo
Warp through the environment, on Warp's CPU device in a subprocess (the same kernels as on
the GPU, compiled for the CPU) and, marked gpu, on the GPU.
"""

import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

import jax
import jax.numpy as jp
import mujoco
import numpy as np
import pytest

from sandro_rl import config as config_mod, evaluate, field, sources, terrain
from sandro_rl.robot import RobotSpec

CFG = {"type": "field", "friction": 0.8, "field": {"levels": 3, "tile_m": 6.0}}
RADIUS = 0.0672
ARC = np.array([-0.9, -0.6, -0.3, 0.0, 0.3, 0.6, 0.9]) * RADIUS
ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def world():
    spec = RobotSpec.load()
    m = terrain.build(spec, CFG)
    spec = RobotSpec.load(spec.scene, model=m)        # the tyres' geom ids are this model's
    return spec, m, field.Field(spec, CFG)


def _ray_ground(m, d, x, y):
    geom = np.zeros(1, np.int32)
    return 5.0 - mujoco.mj_ray(m, d, np.array([x + 1.7e-4, y + 1.3e-4, 5.0]), np.array([0.0, 0.0, -1.0]), None, 1, -1, geom)


def _tyre_clearance(spec, m, d):
    """Each tyre's gap to the ground under its arc, by rays from above against the terrain's
    geoms one by one (the robot stands in the way of a ray against the whole model)."""
    r = d.site_xmat[spec.imu_site].reshape(3, 3)
    heading = np.array([r[0, 0], r[1, 0]]) / np.hypot(r[0, 0], r[1, 0])
    gaps = []
    for anchor in d.xanchor[spec.wheel_joint_ids]:
        best = np.inf
        for a in ARC:
            p = anchor[:2] + a * heading
            ground = -np.inf
            origin = np.array([p[0] + 1.7e-4, p[1] + 1.3e-4, 5.0])
            for g in range(m.ngeom):
                name = m.geom(g).name or ""
                if name == field.HFIELD_NAME:
                    dist = mujoco.mj_rayHfield(m, d, g, origin, np.array([0.0, 0.0, -1.0]))
                elif name.startswith(terrain.OBSTACLE_PREFIX):
                    dist = mujoco.mju_rayGeom(d.geom_xpos[g], d.geom_xmat[g], m.geom_size[g], origin,
                                              np.array([0.0, 0.0, -1.0]), m.geom_type[g])
                else:
                    continue
                if dist >= 0:
                    ground = max(ground, 5.0 - dist)
            best = min(best, anchor[2] - np.sqrt(RADIUS ** 2 - a ** 2) - ground)
        gaps.append(best)
    return np.array(gaps)


def _drop(spec, m, qpos, mocap=None, steps=300, height=0.02):
    """The robot let go 2 cm above where qpos has it, unpowered, for 0.25 s: its legs fold
    and it starts to tip, and its tyres are on the ground it was let go over."""
    d = mujoco.MjData(m)
    d.qpos[:] = qpos
    d.qpos[2] += height
    if mocap is not None:
        d.mocap_pos[:], d.mocap_quat[:] = mocap
    for _ in range(steps):
        mujoco.mj_step(m, d)
    return d


def _touching(spec, m, d):
    tyres = set(int(g) for g in spec.tyre_geoms)
    names = set()
    for c in d.contact[:d.ncon]:
        pair = {int(c.geom1), int(c.geom2)}
        if pair & tyres:
            names |= {m.geom(g).name for g in pair - tyres}
    return names


class _Placed:
    def __init__(self, pos, quat):
        self.mocap_pos, self.mocap_quat = jp.asarray(pos), jp.asarray(quat)


# ---------------------------------------------------------------- the height field

def test_tiles_join_and_harden_with_the_level():
    fs = field.settings({"field": {"levels": 4, "tile_m": 4.0}})
    g = field.Grid(fs)
    h = field.heights(fs)
    assert h.shape == (g.nrow, g.ncol) and h.dtype == np.float32
    assert np.array_equal(h, field.heights(fs)), "the field is not the same twice"
    span = lambda row, level: h[g.border + row * g.per_tile: g.border + (row + 1) * g.per_tile + 1,
                                g.border + level * g.per_tile: g.border + (level + 1) * g.per_tile + 1]
    for row, kind in enumerate(fs["types"]):
        ranges = []
        for level in range(g.levels):
            tile = span(row, level)
            edge = np.concatenate([tile[0], tile[-1], tile[:, 0], tile[:, -1]])
            assert np.all(edge == 0.0), f"{kind} level {level} is not zero along its edge"
            ranges.append(float(np.ptp(tile)))
        if kind in field.SMOOTH:
            assert all(b > a for a, b in zip(ranges, ranges[1:])), f"{kind} does not grow with the level: {ranges}"
        else:
            assert max(ranges) == 0.0, f"{kind} has heights in the field"
    # The border is flat.
    assert np.all(h[: g.border] == 0.0) and np.all(h[:, : g.border] == 0.0)


def test_ranges_are_those_of_the_settings():
    fs = field.settings({"field": {"levels": 6}})
    g = field.Grid(fs)
    h = field.heights(fs)
    top = lambda kind: h[g.border + fs["types"].index(kind) * g.per_tile:][: g.per_tile + 1, -g.border - g.per_tile - 1: -g.border]
    p = fs["params"]
    plateau = np.tan(np.radians(p["slope"]["deg"][1])) * 0.5 * (g.tile - p["slope"]["platform_m"])
    assert top("slope").max() == pytest.approx(plateau, rel=1e-3) and top("valley").min() == pytest.approx(-plateau, rel=1e-3)
    assert top("humps").max() == pytest.approx(p["humps"]["height_m"][1], rel=0.02) and top("humps").min() >= 0.0
    assert np.abs(top("rough")).max() <= p["rough"]["amplitude_m"][1] + p["rough"]["fine_m"][1] + 1e-6
    assert np.abs(top("rough")).max() > 0.5 * p["rough"]["amplitude_m"][1]
    # The steepest facet of the hardest slope is its slope, not a cliff.
    dz = np.abs(np.diff(top("slope"), axis=1)).max() / g.cell
    assert dz == pytest.approx(np.tan(np.radians(p["slope"]["deg"][1])), rel=1e-3)


def test_unknown_types_and_heights_without_a_field_are_refused():
    with pytest.raises(ValueError, match="unknown terrain field types"):
        field.settings({"field": {"types": ["flat", "lava"]}})
    with pytest.raises(ValueError, match="hfield false"):
        field.settings({"field": {"types": ["flat", "rough"], "hfield": False}})
    assert field.settings({"field": {"types": ["curbs", "debris"], "hfield": False}})["hfield"] is False


def test_the_field_is_the_ground_and_the_floor_is_out_of_the_way(world):
    spec, m, f = world
    floor = spec.floor_geom
    assert m.geom_type[floor] == mujoco.mjtGeom.mjGEOM_PLANE
    assert m.geom_contype[floor] == 0 and m.geom_conaffinity[floor] == 0
    assert m.geom_pos[floor][2] < float(np.asarray(f.h).min())
    hf = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, field.HFIELD_NAME)
    assert m.geom_type[hf] == mujoco.mjtGeom.mjGEOM_HFIELD and m.geom_conaffinity[hf] == 1
    assert m.nmocap == len(f.items) == field.N_STEPS + field.N_SLABS + field.N_DEBRIS + 4
    # The kit touches the robot and nothing else, as the planks do.
    kit = [g for g in range(m.ngeom) if (m.geom(g).name or "").startswith(terrain.OBSTACLE_PREFIX)]
    assert all(m.geom_contype[g] == 2 and m.geom_conaffinity[g] == 1 for g in kit)


def test_ground_height_matches_ray_casts_with_the_kit_out(world):
    spec, m, f = world
    rng = np.random.default_rng(0)
    seen = 0.0
    for row, kind in enumerate(f.fs["types"]):
        for level in (0, f.levels - 1):
            tile = f.state(jax.random.key(0), {"row": jp.int32(row), "level": jp.int32(level)})
            pos, quat = f.layout(jax.random.key(10 * row + level), tile)
            d = mujoco.MjData(m)
            d.qpos[2] += 50.0
            d.mocap_pos[:], d.mocap_quat[:] = np.asarray(pos), np.asarray(quat)
            mujoco.mj_forward(m, d)
            points = np.asarray(tile["origin"]) + rng.uniform(-3.0, 3.0, (150, 2))
            heights = np.asarray(f.ground_height(jp.asarray(np.c_[points, np.zeros(len(points))]), _Placed(pos, quat)))
            rays = np.array([_ray_ground(m, d, x - 1.7e-4, y - 1.3e-4) for x, y in points])
            assert np.abs(rays - heights).max() < 2e-5, f"{kind} level {level}"
            seen = max(seen, float(np.abs(heights).max()))
    assert seen > 0.3


def test_the_kit_comes_out_by_type_and_rises_with_the_level(world):
    _, m, f = world
    names = [it["name"].removeprefix(terrain.OBSTACLE_PREFIX) for it in f.items]
    out = {}
    for row, kind in enumerate(f.fs["types"]):
        for level in range(f.levels):
            tile = f.state(jax.random.key(0), {"row": jp.int32(row), "level": jp.int32(level)})
            tops = []
            for seed in range(6):
                pos, _ = f.layout(jax.random.key(seed), tile)
                pos = np.asarray(pos)
                up = pos[:, 2] > 0.5 * terrain.PARK_Z            # a patch's dome is out at z = 0
                tops.append(pos[up, 2].max() if up.any() else 0.0)
                kinds = {names[k].rstrip("0123456789") for k in np.nonzero(up)[0]}
                assert np.all(pos[~up, 2] == terrain.PARK_Z)
                assert np.all(np.abs(pos[up, :2] - np.asarray(tile["origin"])) < 3.0), f"{kind}: a box off its tile"
                expected = {"curbs": {"step"}, "stairs": {"step"}, "gaps": {"slab"}, "debris": {"debris"},
                            "friction": {"patch"}, "mixed": {"step", "debris"}}.get(kind, set())
                assert kinds == expected, f"{kind}: {kinds}"
            out[kind, level] = float(np.mean(tops))
    for kind in ("curbs", "stairs", "debris"):
        assert out[kind, f.levels - 1] > 2.0 * out[kind, 0]
    p = f.fs["params"]
    assert out["stairs", f.levels - 1] <= field.N_STEPS * p["stairs"]["rise_m"][1] + 1e-6
    # A gap is as wide as the level says: the slabs' spacing.
    tile = f.state(jax.random.key(0), {"row": jp.int32(f.fs["types"].index("gaps")), "level": jp.int32(f.levels - 1)})
    pos = np.asarray(f.layout(jax.random.key(3), tile)[0])[f.index["slab"]]
    gap = np.linalg.norm(np.diff(pos[:, :2], axis=0), axis=1) - 2 * field.SLAB_HALF_M[0]
    assert np.all(gap > 0.6 * p["gaps"]["width_m"][1] - 1e-6) and np.all(gap <= p["gaps"]["width_m"][1] + 1e-6)


def test_face_lays_the_kit_out_along_the_start_heading(world):
    """field.face: the curbs' platform ahead of the robot and square to it within the spread,
    the stairs square to it, the slabs one after the other along its way. Off (the default)
    the layout is the same whatever the heading."""
    spec, _, f = world
    faced = field.Field(spec, {**CFG, "field": {**CFG["field"], "face": 1.0, "face_spread_rad": 0.2}})
    row = lambda kind: jp.int32(f.fs["types"].index(kind))
    angle = lambda quat: 2.0 * np.arctan2(quat[:, 3], quat[:, 0])
    off = lambda a, b: np.abs((np.asarray(a) - b + np.pi) % (2 * np.pi) - np.pi)
    for seed in range(8):
        key, heading = jax.random.key(seed), -3.0 + 0.8 * seed
        for kind in ("curbs", "stairs", "gaps"):
            tile = f.state(key, {"row": row(kind), "level": jp.int32(f.levels - 1)})
            plain = [np.asarray(x) for x in f.layout(key, tile)]
            same = [np.asarray(x) for x in f.layout(key, tile, heading)]
            assert all(np.array_equal(a, b) for a, b in zip(plain, same)), "face off: the heading changed the layout"
            pos, quat = (np.asarray(x) for x in faced.layout(key, tile, heading))
            rel = pos[:, :2] - np.asarray(tile["origin"])
            if kind == "curbs":
                big = f.index["step"][0]
                assert off(angle(quat[[big]]), heading)[0] <= 0.2 + 1e-5
                if np.linalg.norm(rel[big]) > 0.1:                  # not under the start: ahead of it
                    assert off(np.arctan2(rel[big, 1], rel[big, 0]), heading) <= 0.2 + 1e-5
            elif kind == "stairs":
                assert np.all(off(angle(quat[f.index["step"]]), heading) <= 0.2 + 1e-5)
            else:
                slabs = rel[f.index["slab"]]
                along = slabs[-1] - slabs[0]
                assert off(np.arctan2(along[1], along[0]), heading) <= 0.2 + 1e-5


@pytest.mark.parametrize("kind", field.TYPES)
def test_a_robot_put_down_on_each_type_rests_on_it(world, kind):
    """CPU MuJoCo: on the type's hardest tile, at the start and 1.5 m from it, the tyres
    come to rest on the ground under them, on the geoms that should carry them."""
    spec, m, f = world
    row, level = f.fs["types"].index(kind), f.levels - 1
    tile = f.state(jax.random.key(0), {"row": jp.int32(row), "level": jp.int32(level)})
    origin = np.asarray(tile["origin"])
    carriers = set()
    for seed, offset in ((1, (0.0, 0.0)), (2, (1.5, 0.3)), (3, (0.0, 0.0)), (4, (-0.4, 1.2))):
        pos, quat = f.layout(jax.random.key(seed), tile)
        at = origin + np.array(offset)
        qpos = spec.stand_qpos.copy()
        qpos[:2] += at
        d0 = mujoco.MjData(m)
        d0.qpos[:] = qpos
        mujoco.mj_kinematics(m, d0)
        anchors = d0.xanchor[spec.wheel_joint_ids]
        under = np.concatenate([anchors + [a, 0.0, 0.0] for a in ARC])
        qpos[2] += float(np.max(np.asarray(f.ground_height(jp.asarray(under), _Placed(pos, quat)))))
        d = _drop(spec, m, qpos, (np.asarray(pos), np.asarray(quat)))
        gaps = _tyre_clearance(spec, m, d)
        assert np.all(np.abs(gaps) < 0.006), f"{kind} at {offset}: tyres {gaps} from the ground"
        # The environment's own measure agrees with the rays.
        r = d.site_xmat[spec.imu_site].reshape(3, 3)
        heading = jp.asarray([r[0, 0], r[1, 0], 0.0]) / np.hypot(r[0, 0], r[1, 0])
        analytic = np.asarray(f.tyre_clearance(jp.asarray(d.xanchor[spec.wheel_joint_ids]), heading, RADIUS,
                                               _Placed(d.mocap_pos, d.mocap_quat)))
        assert np.abs(analytic - gaps).max() < 0.002
        carriers |= _touching(spec, m, d)
    assert carriers, f"{kind}: nothing touched the tyres"
    wanted = {"curbs": "step", "stairs": "step", "gaps": "slab", "friction": "patch"}.get(kind)
    if wanted:
        assert any(wanted in name for name in carriers), f"{kind}: the tyres never stood on a {wanted} ({carriers})"
    else:
        assert field.HFIELD_NAME in carriers


def test_a_patch_sets_the_contacts_friction(world):
    """A tyre of friction 0.8 on ice of 0.1: the contact has 0.1 (priority), where the
    larger of the two would have left the ice without effect. A patch is a dome without an
    edge: 6 mm high in its middle, the ground's height at its rim."""
    spec, m, f = world
    dome = f.items[f.index["patch"][0]]["geoms"][0]
    assert dome["type"] == mujoco.mjtGeom.mjGEOM_ELLIPSOID and dome["size"][2] == field.PATCH_TOP_M
    placed = _Placed(np.array([[0.0, 0.0, 0.0 if k == f.index["patch"][0] else terrain.PARK_Z] for k in range(len(f.items))]),
                     np.tile([1.0, 0.0, 0.0, 0.0], (len(f.items), 1)))
    across = np.asarray(f.ground_height(jp.asarray([[0.0, 0.0, 0.0], [0.375, 0.0, 0.0], [0.749, 0.0, 0.0], [0.76, 0.0, 0.0]]), placed))
    assert across[0] == pytest.approx(0.006) and across[1] == pytest.approx(0.006 * np.sqrt(0.75), rel=1e-4)
    assert 0.0 < across[2] < 0.0004 and across[3] == 0.0
    row = f.fs["types"].index("friction")
    tile = f.state(jax.random.key(0), {"row": jp.int32(row), "level": jp.int32(f.levels - 1)})
    pos, quat = (np.asarray(x).copy() for x in f.layout(jax.random.key(0), tile))
    patches = f.index["patch"]
    mus = f.fs["params"]["friction"]["mu"]
    for k, mu in zip(patches, mus):
        pos[:, 2] = terrain.PARK_Z
        pos[k] = [*np.asarray(tile["origin"]), 0.0]
        qpos = spec.stand_qpos.copy()
        qpos[:2] += np.asarray(tile["origin"])
        qpos[2] += field.PATCH_TOP_M
        d = _drop(spec, m, qpos, (pos, quat), steps=60, height=0.0)
        tyres = set(int(g) for g in spec.tyre_geoms)
        contacts = [(c.friction[0], c.friction[2], c.dim) for c in d.contact[:d.ncon] if {int(c.geom1), int(c.geom2)} & tyres]
        assert contacts and all(friction == mu for friction, _, _ in contacts), f"patch of {mu}: contacts of {contacts}"
        # The tyres' torsional friction with their grip, in a contact of their dimension.
        assert all(dim == 4 and torsion == pytest.approx(0.07 * mu / 0.8) for _, torsion, dim in contacts)


def _edge_contacts(multiccd):
    sys.path.insert(0, str(Path(__file__).parent))
    import field_checks
    spec, m, qpos, expected = field_checks.edge_model(multiccd)
    d = mujoco.MjData(m)
    d.qpos[:] = qpos
    mujoco.mj_forward(m, d)
    box = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "obstacle_edge_0")
    return [(c.frame[:3].copy(), c.dist) for c in d.contact[:d.ncon] if box in (c.geom1, c.geom2)], expected


def test_a_tyre_on_an_edge_has_the_geometrys_normal_with_single_contacts_only():
    """What `terrain.multiccd: false` is for. A tyre 2 mm into the top edge of a 2.5 cm box,
    its axle 3 cm before the face: the contact normal points from the axle at the edge
    (0.45, 0, -0.89). With MuJoCo 3.16's default multi-contact CCD it is horizontal, so the
    edge holds the tyre back and does not carry it. If this test fails on a newer MuJoCo
    because the default has become right, the option can go."""
    single, expected = _edge_contacts(False)
    assert single and all(np.allclose(normal, expected, atol=0.02) for normal, _ in single)
    assert all(dist == pytest.approx(-0.002, abs=3e-4) for _, dist in single)
    default, _ = _edge_contacts(True)
    assert default and all(np.allclose(normal, [1.0, 0.0, 0.0], atol=0.02) for normal, _ in default)


def test_multiccd_is_left_alone_unless_the_terrain_says_so():
    spec = RobotSpec.load()
    off = int(mujoco.mjtDisableBit.mjDSBL_MULTICCD)
    plain = config_mod.load("agile_terrain_v9.yaml")["env"]["terrain"]
    assert not terrain.build(spec, plain).opt.disableflags & off
    assert not spec.model.opt.disableflags & off
    assert terrain.build(spec, {**plain, "multiccd": False}).opt.disableflags & off
    assert terrain.build(spec, config_mod.load("agile_terrain_v12t.yaml")["env"]["terrain"]).opt.disableflags & off
    assert not terrain.build(spec, CFG).opt.disableflags & off


# ---------------------------------------------------------------- the curriculum

def test_levels_move_with_the_distance_covered(world):
    _, _, f = world
    f.curriculum = {"promote": 0.8, "demote": 0.4, "min_command_m": 2.0}
    key = jax.random.key(0)
    nxt = lambda level, asked, covered, fell: int(f.next_level(jp.int32(level), jp.float32(asked), jp.float32(covered),
                                                               jp.float32(fell), key))
    assert nxt(1, 5.0, 4.5, 0) == 2            # covered 90 %
    assert nxt(1, 5.0, 3.0, 0) == 1            # 60 %: stays
    assert nxt(1, 5.0, 1.0, 0) == 0            # 20 %: down
    assert nxt(1, 5.0, 4.9, 1) == 0            # fell: down whatever it covered
    assert nxt(1, 0.5, 0.5, 0) == 1            # asked for too little to tell
    assert nxt(1, 0.5, 0.0, 1) == 0            # ... unless it fell
    assert nxt(0, 5.0, 0.0, 1) == 0            # not below the first level
    # Past the top: a level drawn at random, all of them over many keys.
    drawn = {int(f.next_level(jp.int32(f.levels - 1), jp.float32(5.0), jp.float32(5.0), jp.float32(0.0), jax.random.key(s)))
             for s in range(40)}
    assert drawn == set(range(f.levels))
    f.curriculum = {"start_level": [1, 2]}
    assert set(np.asarray(f.start_levels(key, 64)).tolist()) == {1, 2}
    f.curriculum = None
    assert np.all(np.asarray(f.start_levels(key, 8)) == 0)


def test_a_tile_drawn_without_the_curriculum_is_in_the_level_range():
    cfg = {"type": "field", "field": {"levels": 5, "tile_m": 4.0, "types": ["flat", "curbs"], "level": [1, 3],
                                      "hfield": False}}
    spec = RobotSpec.load()
    m = terrain.build(spec, cfg)
    f = field.Field(RobotSpec.load(spec.scene, model=m), cfg)
    assert f.curriculum is None and m.nhfield == 0
    assert m.geom_contype[spec.floor_geom] == 1, "without the height field the floor is the ground"
    tiles = [f.state(jax.random.key(s)) for s in range(40)]
    assert {int(t["level"]) for t in tiles} == {1, 2, 3} and {int(t["row"]) for t in tiles} == {0, 1}
    g = f.grid
    for t in tiles[:5]:
        expect = [-g.half[0] + g.border * g.cell + (int(t["level"]) + 0.5) * g.tile,
                  -g.half[1] + g.border * g.cell + (int(t["row"]) + 0.5) * g.tile]
        assert np.allclose(np.asarray(t["origin"]), expect, atol=1e-5)
    assert not bool(f.outside(jp.asarray(tiles[0]["origin"])))
    assert bool(f.outside(jp.asarray(g.half)))


# ---------------------------------------------------------------- the environment

def _field_checks_cpu():
    env = {**os.environ, "CUDA_VISIBLE_DEVICES": "", "JAX_PLATFORMS": "cpu",
           "PYTHONPATH": os.pathsep.join([str(ROOT), os.environ.get("PYTHONPATH", "")])}
    done = subprocess.run([sys.executable, str(Path(__file__).with_name("field_checks.py"))], env=env, cwd=ROOT,
                          capture_output=True, text=True, timeout=1500)
    lines = [line for line in done.stdout.splitlines() if line.startswith("FIELD_CHECKS ")]
    assert lines, f"field_checks.py failed:\n{done.stdout[-2000:]}\n{done.stderr[-4000:]}"
    return json.loads(lines[-1].removeprefix("FIELD_CHECKS "))


def _assert_field_checks(out):
    """`out`: field_checks.run() and, under "edge", field_checks.edge_normals()."""
    kinds = out["types"]
    n = len(out["sank_m"])
    assert out["finite"] and out["critic_last"] == "terrain_scan"
    assert out["origin_error_m"] <= 0.3 + 1e-4, "robots do not start on their tiles"
    for i in range(n):
        kind = kinds[i % len(kinds)]
        gaps = out["clearance_m"][i]
        # Held by the legs for 0.15 s on the hardest tile: the tyres on the ground, the robot
        # neither through it nor thrown off it.
        assert max(abs(g) for g in gaps) < 0.012, f"world {i} ({kind}): tyres {gaps} from the ground"
        assert min(gaps) > -0.006, f"world {i} ({kind}): a tyre {min(gaps)} into the ground"
        assert abs(out["sank_m"][i]) < 0.08, f"world {i} ({kind}): moved {out['sank_m'][i]} m in height"
        assert out["terminated"][i] == 0.0
    assert out["scan_abs_max"] > 0.1, "the critic's scan saw no terrain on the hardest tiles"
    # The curriculum through the auto-reset.
    assert out["rows"] == [i % len(kinds) for i in range(n)] == out["rows_after"]
    assert set(out["start_levels"]) <= {0, 1, 2, 3}
    top = 5
    for i, (before, after) in enumerate(zip(out["levels_before"], out["levels_after"])):
        if i < n // 2:
            assert after == before + 1 or (before == top and 0 <= after <= top), f"world {i} was not promoted"
        else:
            assert after == max(before - 1, 0), f"world {i} was not demoted"
    assert out["restarted"] and out["origin_error_after_m"] <= 0.3 + 1e-4
    # The tyre on a box's edge (test_a_tyre_on_an_edge_...), in Warp as on the CPU.
    edge = out["edge"]
    assert edge["off"] and all(np.allclose(normal, edge["expected"], atol=0.02) for normal in edge["off"])
    assert edge["on"] and all(np.allclose(normal, [1.0, 0.0, 0.0], atol=0.02) for normal in edge["on"])
    # field.face and face_drive (field_checks.face_checks): a faced episode starts straight
    # ahead at a speed of the range, held 5 s, with the curbs' platform ahead of the robot.
    face = out["face"]
    assert all(0.4 <= v <= 0.6 for v in face["forward"]) and all(w == 0.0 for w in face["yaw"])
    assert all(t >= 5.0 for t in face["timer"]) and face["ahead"] >= 4 and face["bearing_off_rad"] <= 0.2 + 1e-4


def test_the_field_carries_the_tyres_in_warp_on_the_cpu_device():
    """MuJoCo Warp's kernels compiled for the CPU, through MJX and the environment as in
    training: every type's hardest tile carries the tyres, and the level curriculum moves
    the worlds. In a subprocess, so the GPU is not touched. The GPU's own run is the test
    below."""
    _assert_field_checks(_field_checks_cpu())


@pytest.mark.gpu
def test_the_field_carries_the_tyres_in_warp_on_the_gpu():
    sys.path.insert(0, str(Path(__file__).parent))
    import field_checks
    _assert_field_checks({**field_checks.run(), "edge": field_checks.edge_normals(), "face": field_checks.face_checks()})


def test_critic_scan_is_the_critics_alone_and_resumes_from_a_blind_checkpoint():
    """On any terrain (here v9's planks, MJX's JAX backend): the scan is the critic's last
    component, mirrors by swapping the tracks, reads the ground ahead of each wheel, and a
    checkpoint trained without it resumes with zero weights on it."""
    from sandro_rl import checkpoint, train
    from sandro_rl.env import SandroEnv
    ahead = [-0.15, 0.07, 0.25]
    base = ["env.impl=jax", "env.graph_mode=null"]
    plain = SandroEnv(config_mod.load("agile_terrain_v9.yaml", base))
    env = SandroEnv(config_mod.load("agile_terrain_v9.yaml", base + [f"env.observation.critic_scan={{ahead_m: {ahead}}}"]))
    assert plain.n_scan == 0 and "terrain_scan" not in plain.critic_layout.names
    assert env.actor_layout.names == plain.actor_layout.names and env.actor_obs_size == plain.actor_obs_size
    assert env.critic_layout.names == plain.critic_layout.names + ["terrain_scan"]
    assert env.critic_obs_size == plain.critic_obs_size + 6
    critic = np.random.default_rng(0).normal(size=env.critic_obs_size)
    mirrored = env.mirror_critic_obs(critic)
    assert np.allclose(env.mirror_critic_obs(mirrored), critic)
    assert np.allclose(mirrored[-6:], np.concatenate([critic[-3:], critic[-6:-3]]))
    state = jax.jit(lambda k: env.reset(env.mjx_model, k, jp.zeros(8)))(jax.random.key(4))
    heights = np.asarray(env._profile_heights(state.data, 0.0, env.scan))
    assert np.allclose(np.asarray(state.obs["critic"][-6:]), np.clip(heights, -0.1, 0.1) * 20.0, atol=1e-5)
    payload, _ = checkpoint.load(ROOT / "policies" / "agile_terrain_v9")
    wide = train.widen_for_profile(payload, env)
    kernel = np.asarray(wide["params"]["critic"]["params"]["Dense_0"]["kernel"])
    old = np.asarray(payload["params"]["critic"]["params"]["Dense_0"]["kernel"])
    assert kernel.shape[0] == env.critic_obs_size and np.all(kernel[-6:] == 0.0) and np.array_equal(kernel[:-6], old)
    assert np.allclose(np.asarray(wide["critic_norm"]["var"])[-6:], 0.16)
    assert np.array_equal(np.asarray(wide["params"]["actor"]["params"]["Dense_0"]["kernel"]),
                          np.asarray(payload["params"]["actor"]["params"]["Dense_0"]["kernel"]))


def test_a_field_is_refused_on_the_jax_backend():
    from sandro_rl.env import SandroEnv
    with pytest.raises(ValueError, match="terrain field needs env.impl warp"):
        SandroEnv(config_mod.load("agile_terrain_v12t.yaml", ["env.impl=jax", "env.graph_mode=null"]))


# ---------------------------------------------------------------- off by default

def _model_hash(m):
    buffer = np.empty(mujoco.mj_sizeModel(m), np.uint8)
    mujoco.mj_saveModel(m, None, buffer)
    return hashlib.sha256(buffer.tobytes()).hexdigest()


def test_configs_without_a_field_are_untouched():
    """No config but the proposed agile_terrain_v12t* has a field; without one the model is
    the scene's own or the planks' as before (no height field, the floor colliding), the
    environment has no field state, and the agent takes its usual auto-reset."""
    from sandro_rl.env import SandroEnv
    from sandro_rl.ppo import PPO
    fields = sorted(p.stem for p in config_mod.CONFIG_DIR.glob("*.yaml")
                    if config_mod.load(p)["env"].get("terrain", {}).get("type") == "field")
    assert fields == ["agile_terrain_v12t", "agile_terrain_v12tc", "agile_terrain_v12tf", "agile_terrain_v12tfd",
                      "agile_terrain_v12tfdle", "agile_terrain_v12tl", "agile_terrain_v12ts"]
    spec = RobotSpec.load()
    assert terrain.build(spec, {}) is spec.model
    cfg = config_mod.load("agile_terrain_v9.yaml", ["env.impl=jax", "env.graph_mode=null"])
    m = terrain.build(spec, cfg["env"]["terrain"])
    assert m.nhfield == 0 and m.geom_contype[spec.floor_geom] == 1 and m.nmocap == 16
    assert np.all(m.geom_priority == 0)
    env = SandroEnv(cfg)
    assert not env.is_field and env.field_curriculum is None and type(env.terrain) is terrain.Terrain
    assert "terrain_level" not in env.metric_names() and "terrain_scan" not in env.critic_layout.names
    state = jax.jit(lambda k: env.reset(env.mjx_model, k, jp.zeros(8)))(jax.random.key(1))
    assert not any(key.startswith("tile_") for key in state.info)
    assert "_field_env_fns" in PPO.make_env_fns.__code__.co_names       # the branch exists ...
    called = []
    agent = PPO.__new__(PPO)
    agent.env = env
    agent._field_env_fns = lambda *a: called.append(a)
    agent.make_env_fns(env.mjx_model, jax.tree_util.tree_map(lambda _: None, env.mjx_model), jp.zeros((2, 8)))
    assert not called                                                    # ... and is not taken


def test_the_proposed_configs_build_at_the_stage_they_train_at():
    """agile_terrain_v12t*: with the parents' curriculum stages applied as train.py applies
    them (they set plank and hill heights the field does not have), the terrain is the
    field with its 21 boxes, single contacts, and the critic's scan."""
    from sandro_rl import train
    spec = RobotSpec.load()
    for name in ("agile_terrain_v12t", "agile_terrain_v12ts", "agile_terrain_v12tl", "agile_terrain_v12tc",
                 "agile_terrain_v12tf", "agile_terrain_v12tfd", "agile_terrain_v12tfdle"):
        cfg = config_mod.load(f"{name}.yaml")
        staged, _ = train.config_at(cfg, train.curriculum_stages(cfg), 1 + int(cfg["train"].get("curriculum_offset", 0)))
        t = staged["env"]["terrain"]
        m = terrain.build(spec, t)
        f = field.Field(RobotSpec.load(spec.scene, model=m), t)
        assert m.nhfield == 1 and m.nmocap == 21 and f.levels == 6 and f.n_rows == len(t["field"]["types"])
        assert f.curriculum["start_level"] == [0, 3] and m.opt.disableflags & int(mujoco.mjtDisableBit.mjDSBL_MULTICCD)
        assert staged["env"]["observation"]["critic_scan"]["ahead_m"] and staged["env"]["episode_s"] == 10.0
        assert (m.hfield_nrow[0], m.hfield_ncol[0]) == (f.grid.nrow, f.grid.ncol)
    reflex = config_mod.load("agile_terrain_v12tc.yaml")["env"]["commands"]["split"]["reflex"]
    assert reflex["split_m"] == 0.08
    assert config_mod.load("agile_terrain_v12tl.yaml")["train"]["lipschitz"]["coef"] == 0.001
    # The runs of docs/DESIGN.md 40: the kit along the start heading, the faced episodes driven.
    faced = config_mod.load("agile_terrain_v12tfdle.yaml")
    assert faced["env"]["terrain"]["field"]["face"] == 0.33 and faced["env"]["terrain"]["field"]["face_drive"] == [0.3, 0.8]
    assert faced["train"]["equivariant_actor"] and faced["train"]["lipschitz"]["coef"] == 0.001
    assert config_mod.load("agile_terrain_v12tf.yaml")["env"]["terrain"]["field"]["face"] == 0.5
    assert "face_drive" not in config_mod.load("agile_terrain_v12tf.yaml")["env"]["terrain"]["field"]
    assert field.DEFAULTS["face"] == 0.0 and field.DEFAULTS["face_drive"] is None


def test_the_fingerprint_does_not_know_the_terrain():
    """The checkpoint fingerprint is of the robot's files (sources.fingerprint: the MJCF and
    its meshes, the controllers' parameters, the launch file); a terrain is built at load
    time by the training package, which is in none of them."""
    now = sources.fingerprint()
    package = "sandro_rl/"
    assert now["files"] and not any(name.startswith(package) for name in now["files"])
    # What a stored fingerprint differs by is the robot's files, never the training package.
    for name in ("agile_terrain_v9", "agile_terrain_v9s"):
        meta = json.loads((ROOT / "policies" / name / "meta.json").read_text())
        assert set(meta["fingerprint"]["files"]) == set(now["files"])
        assert not any(changed.startswith(package) for changed in sources.compare_fingerprints(meta["fingerprint"], now))


# ---------------------------------------------------------------- the evaluator's courses

@pytest.fixture(scope="module")
def courses():
    spec = RobotSpec.load()
    # Single contacts: with MuJoCo's default a tyre let go on a box's edge goes through
    # its corner (test_a_tyre_on_an_edge_...), which is not what the drop test is about.
    models = {name: terrain.single_contacts(evaluate.course_model(spec, name)) for name in evaluate.TERRAIN_COURSES}
    return spec, {name: (RobotSpec.load(spec.scene, model=m), m) for name, m in models.items()}


def test_there_is_a_course_per_type_and_they_are_the_same_twice(courses):
    spec, models = courses
    assert set(evaluate.TERRAIN_COURSES) == set(field.COURSES)
    assert {"rough", "slope", "side_slope", "humps", "curbs", "stairs", "gaps", "debris", "friction", "mixed"} == set(models)
    assert not set(evaluate.TERRAIN_COURSES) & (set(evaluate.COURSES) | set(evaluate.AVOID_COURSES))
    for name, (_, m) in models.items():
        assert _model_hash(m) == _model_hash(terrain.single_contacts(evaluate.course_model(spec, name))), \
            f"{name} differs between two builds"
        marks = [x for _, x in field.COURSES[name]["marks"]]
        assert marks == sorted(marks) and marks[-1] <= field.COURSE_END_M
    assert evaluate.SCENARIOS["terrain"][1].split(",")[1:] == ["0.5", "0"]


@pytest.mark.parametrize("name", evaluate.TERRAIN_COURSES)
def test_a_robot_put_down_along_each_course_rests_on_it(courses, name):
    """Every 0.25 m from the start to past the last feature: the tyres come to rest on the
    ground the rays see, never in it. On the gaps the tyres span them; on the slopes the
    unpowered robot rolls and still stays on the ground."""
    spec, m = courses[1][name]
    d0 = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d0, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "stand"))
    mujoco.mj_forward(m, d0)
    r = d0.site_xmat[spec.imu_site].reshape(3, 3)
    heading = np.array([r[0, 0], r[1, 0]]) / np.hypot(r[0, 0], r[1, 0])
    carriers, highest = set(), 0.0
    for x in np.arange(0.0, field.COURSE_END_M + 0.3, 0.25):
        qpos = spec.stand_qpos.copy()
        qpos[:2] += x * heading
        d = mujoco.MjData(m)
        d.qpos[:] = qpos
        mujoco.mj_forward(m, d)
        lift = -_tyre_clearance(spec, m, d).min()
        qpos[2] += lift
        highest = max(highest, lift)
        d = _drop(spec, m, qpos)
        gaps = _tyre_clearance(spec, m, d)
        assert np.all(gaps > -0.006), f"{name} at {x} m: a tyre {gaps.min()} m into the ground"
        assert gaps.min() < 0.006, f"{name} at {x} m: no tyre on the ground ({gaps})"
        # Both, unless the ground under one is higher (a side slope, a block under one wheel).
        assert np.all(gaps < 0.012) or name in ("side_slope", "debris", "friction", "mixed"), \
            f"{name} at {x} m: tyres {gaps} above the ground"
        carriers |= _touching(spec, m, d)
    assert field.HFIELD_NAME in carriers or name == "gaps"
    if field.COURSES[name]["boxes"]:
        assert any(f"course_{name}" in c for c in carriers), f"{name}: the tyres never stood on a box"
    # The friction course is level: its mats are let into the ground.
    assert highest > {"rough": 0.004, "friction": -1.0, "gaps": 0.01}.get(name, 0.02), f"{name} is flat"
    assert highest < 0.002 or name != "friction"


def test_the_friction_course_has_its_ice(courses):
    _, m = courses[1]["friction"]
    mats = [g for g in range(m.ngeom) if "course_friction" in (m.geom(g).name or "")]
    assert sorted(float(m.geom_friction[g][0]) for g in mats) == [0.1, 0.1, 0.1, 0.2, 0.35]
    assert all(m.geom_priority[g] == 1 and m.geom_condim[g] == 4 for g in mats)


def test_a_policy_drives_a_course_in_the_evaluator(tmp_path):
    """agile_terrain_v9 for 4 s on the rough course: the evaluator runs on a height field."""
    evaluate.SCENARIOS["terrain_short"] = ["1,0,0", "3,0.5,0"]
    try:
        code, path = evaluate.run(ROOT / "policies" / "agile_terrain_v9", "terrain_short", dict(evaluate.PROFILES["nominal"]),
                                  tmp_path / "rough.csv", course="rough", heading_hold=2.0)
    finally:
        del evaluate.SCENARIOS["terrain_short"]
    import csv
    rows = [r for r in csv.DictReader(open(path)) if r["stream"] == "diag"]
    assert code == 0 and float(rows[-1]["diag_truth_axle_x_m"]) > 0.8
    # On rough ground the wheel's height above the ground under its axle is not the flat floor's zero.
    assert max(abs(float(r["diag_truth_wheel_clearance_m"])) for r in rows) < 0.03


def test_contact_runs_counts_a_run_under_either_contact_setting(tmp_path):
    """scripts/contact_runs.py: one run of the steered plank course per contact setting, the
    setting reaching the evaluator through SANDRO_MULTICCD, and no CSV left behind. With
    its wheels side by side under the limiter agile_terrain_v9 meets the 2.5 cm plank, and
    the tyres are lifted onto it within the time at its face only with single contacts
    (the fitted plant, nominal latency, seed 1)."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import contact_runs
    before = dict(os.environ)
    try:
        spec = f"{ROOT / 'policies' / 'agile_terrain_v9'}:wheel_speed_limit=19.5"
        runs = {single: contact_runs.one((str(tmp_path), "plank0.5", single, spec, "fitted", "nominal", 1))
                for single in (False, True)}
    finally:
        os.environ.clear()
        os.environ.update(before)
    assert not list(tmp_path.iterdir())
    for run in runs.values():
        assert run["reached"] and {"upright", "over", "wheel_rad_s", "dwell_s", "surge_m_s", "fell_x"} <= set(run)
        assert run["passed"][:3] == [True, True, True] and run["passed"][3] == run["over"]
        assert 17.0 < run["wheel_rad_s"] < 20.5                  # the tyres spin up to the limiter at the face
    assert not runs[False]["over"] and runs[True]["over"]
    table = contact_runs.cell(list(runs.values()))
    assert table["reached"] == 2 and table["over"] == 1
