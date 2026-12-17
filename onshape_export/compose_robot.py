"""Compose an articulated robot from onshape-to-robot exports.

onshape-to-robot only reads dof_ mates from the top-level assembly, so the
full-robot export comes out as one rigid body. This script substitutes the
rigid sub-assembly instances with their articulated exports:

  1. (optional --export) re-run onshape-to-robot for every export dir
  2. query the Onshape API for the assembly definitions: every part
     occurrence carries its path (= which sub-assembly instance it belongs
     to) and its world transform, giving an exact per-instance, per-link
     pose -- including the joint angles the assembly is posed at
  3. rebuild: torso body = robot geoms that are not sub-assembly parts. Its
     parts carry no material in Onshape, so the weighed hub masses
     (sim_identified.yaml) are spread over their volumes (set_hub_inertials);
     only the outer shell keeps collision geoms (TORSO_COLLIDERS); the IMU
     frame comes from the BNO085 board part (imu_mount.py), the D435 frames
     from the camera part (camera_mount.py). Parts not fastened in the
     Onshape assembly come out as free bodies and are dropped
  4. mjSpec.attach() each sub-assembly model at its base-link frame (joints,
     actuators, sites, equalities are prefixed automatically with the
     Onshape instance name) and store the recovered assembly joint angles
     as a keyframe "assembly". A leg export is first completed where its
     Onshape assembly leaves the joint at the wheel axis open: the loop
     closure, a loose bearing, a wheel without material (load_leg; each
     prints a WARNING, and each is something to mend in the CAD)
  5. the floating model with the "stand" keyframe: the axle at
     stand_pose.STAND_AXLE_M from the right leg's motors, the left leg
     matched to it, the centre of mass over the axle
  6. self-check: recompile at the assembly keyframe and verify every geom
     lands where the rigid export had it

Usage:
    python compose_robot.py [--export] [--sub leg --sub leg_left]
"""
from __future__ import annotations

import argparse
import re
import shutil
import subprocess
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np
from dotenv import load_dotenv, find_dotenv

load_dotenv(find_dotenv(usecwd=True))

from onshape_to_robot.config import Config
from onshape_to_robot.onshape_api.client import Client

import stand_pose
from camera_mount import D435_KG, add_camera, camera_from_part, find_d435
from imu_mount import IMU_BOARD_PATTERN, imu_from_board

HERE = Path(__file__).parent
POS_TOL = 1e-3  # m, matching exported geoms <-> API occurrences

# The IMU frame comes from the BNO085 board part on the torso (imu_mount.py).
# Fallback when the CAD has no board part: the pre-2026-11 roof mount that
# SandroControl/tools/imu_frame.py derived from the roof plate.
IMU_MOUNT_POS = (-0.052683638, 0.1446357, -0.28703048)
IMU_MOUNT_QUAT = (0.548848255, -0.548848255, -0.445831351, 0.445831351)
# Torso parts that collide: the outer shell and what sticks out of it. The
# electronics and brackets inside keep their visual geom only; hundreds of
# convex-hull colliders would swamp the contact pipeline (GPU training too).
TORSO_COLLIDERS = r"^(body_lower|robot_roof|handle|rpi_holder|pcb__rpi4modelb__cornerradius)$"
# The body parts carry no material in Onshape, so the hub's weighed masses
# (sim_identified.yaml masses) are spread uniformly over the volume of their
# parts: the Raspberry Pi and its holder in a jointless child body, the
# central body (shell, roof, handle, power box, IMU) and the cables on the
# torso itself. The D435 and its bracket are the jointless camera body, the
# camera at its datasheet mass and the bracket at the rest of camera_kg.
IDENTIFIED_YAML = HERE.parent / "ros2_ws" / "src" / "sandro_description" / "config" / "sim_identified.yaml"
RPI_BODY = "raspberry_pi"
RPI_PARTS = r"rpi4modelb|^rpi_holder$"
CAMERA_BODY = "camera"
CAMERA_BRACKET_PARTS = r"^realsense_holder$"

# ---------------------------------------------------------------------------
# Hardware constants -- verify against the datasheets before trusting results.
# GIM6010-8 (SteadyWin, 8:1 planetary, 24 V / 252 W):
GIM6010_8 = dict(
    mass=0.388,             # kg (motor+gearbox; add driver PCB mass if stacked)
    gear=8.0,               # planetary reduction
    rotor_inertia=2.63e-6,  # kg m^2 (26.3 g cm^2, motor side)
    peak_torque=11.0,       # N m at the output (stall, short bursts only)
    rated_torque=5.0,       # N m at the output (continuous)
    max_speed=44.0,         # rad/s at the output (~420 rpm)
    radius=0.030,           # m, for the added-mass cylinder approximation
    height=0.030,           # m
)
# reflected rotor inertia seen by the joint: J_rotor * gear^2
GIM6010_8["armature"] = GIM6010_8["rotor_inertia"] * GIM6010_8["gear"] ** 2

# joints driven by a GIM6010-8 (names after the _r/_l suffix strip)
MOTOR_JOINTS = ("motor_inner", "motor_outer", "wheel")
# mesh name of the motor part in the exports
MOTOR_MESH_PREFIX = "motor_2"

# BNO085 IMU: 1-sigma noise, first-pass values -- refine from the datasheet.
# Only active when <flag sensornoise="enable"/> is set in the scene.
BNO085 = dict(
    quat_noise=0.017,   # rad (~1 deg dynamic orientation error)
    gyro_noise=0.002,   # rad/s
    accel_noise=0.02,   # m/s^2
)
# ---------------------------------------------------------------------------


def pose44(pos, quat=None, R=None):
    T = np.eye(4)
    if R is None:
        R = np.empty(9)
        mujoco.mju_quat2Mat(R, np.asarray(quat, dtype=float))
        R = R.reshape(3, 3)
    T[:3, :3], T[:3, 3] = R, pos
    return T


def mat2quat(R):
    q = np.empty(4)
    mujoco.mju_mat2Quat(q, np.asarray(R).ravel())
    return q


def authored_geoms(spec: mujoco.MjSpec, model: mujoco.MjModel):
    """(meshname, authored world pos, authored world R, body id) per mesh geom.

    Uses the spec (XML) poses, not the compiled ones: the compiler re-centers
    meshes, so compiled geom poses differ from CAD coordinates.
    """
    body_pose = {}
    out = []
    for body in spec.bodies:
        if body.name == "world":
            body_pose[body.name] = np.eye(4)
        else:
            parent = spec.body(body.name).parent
            body_pose[body.name] = body_pose[parent.name] @ pose44(body.pos, body.quat)
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY,
                                body.name if body.name != "world" else "world")
        seen = set()
        for g in body.geoms:
            if g.type != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            T = body_pose[body.name] @ pose44(g.pos, g.quat)
            key = (g.meshname, tuple(np.round(T[:3, 3], 5)), tuple(np.round(T[:3, :3].ravel(), 4)))
            if key in seen:
                continue
            seen.add(key)
            out.append((g.meshname, T[:3, 3], T[:3, :3], bid))
    return out


def compiled_geoms(model: mujoco.MjModel, data):
    """(meshname, compiled world pos) per mesh geom -- for the self-check only."""
    out = []
    for g in range(model.ngeom):
        if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mesh = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, model.geom_dataid[g])
        out.append((mesh, data.geom_xpos[g].copy()))
    return out


def assembly_occurrences(client: Client, cfg: Config):
    """{path tuple: world transform 4x4} for an assembly, plus its raw instances."""
    wid = cfg.version_id or cfg.workspace_id
    if not wid:
        wid = client.get_document(cfg.document_id)["defaultWorkspace"]["id"]
    data = client.get_assembly(
        cfg.document_id, wid, cfg.element_id,
        wmv="v" if cfg.version_id else "w",
        configuration=cfg.configuration,
    )
    occ = {tuple(o["path"]): np.array(o["transform"]).reshape(4, 4)
           for o in data["rootAssembly"]["occurrences"]}
    return occ, data["rootAssembly"]["instances"]


def side_prefix(instance_name: str) -> str:
    name = re.sub(r"<[^>]*>", "", instance_name).strip().lower()
    for side in ("right", "left"):
        if side in name:
            return side
    return re.sub(r"[^a-z0-9]+", "_", name).strip("_") or "sub"


def inertia_about_origin(mass, com, I_com):
    c = np.asarray(com)
    return I_com + mass * (np.dot(c, c) * np.eye(3) - np.outer(c, c))


def load_hub_masses():
    """(torso kg, Raspberry Pi kg, camera kg) from sim_identified.yaml masses."""
    import yaml

    masses = (yaml.safe_load(IDENTIFIED_YAML.read_text()) or {}).get("masses") or {}
    rpi = float(masses["raspberry_pi_kg"])
    return float(masses["central_hub_kg"]) - rpi, rpi, float(masses.get("camera_kg", 0.0))


def solid_properties(verts, faces):
    """Volume, centroid and inertia about the centroid of a closed mesh at unit density."""
    a, b, c = verts[faces[:, 0]], verts[faces[:, 1]], verts[faces[:, 2]]
    v = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0
    s = a + b + c
    covariance = sum(np.einsum("i,ij,ik->jk", v, p, p) for p in (a, b, c, s)) / 20.0
    volume = v.sum()
    if volume < 0:  # inward-facing triangles
        volume, v, covariance = -volume, -v, -covariance
    centroid = (v[:, None] * s).sum(0) / 4.0 / volume
    covariance -= volume * np.outer(centroid, centroid)
    return volume, centroid, np.trace(covariance) * np.eye(3) - covariance


def set_hub_inertials(spec: mujoco.MjSpec, masses, d435_mesh=None):
    """Torso, Raspberry Pi and camera inertials from their parts' volumes.

    The torso and the Raspberry Pi have a uniform density each; the camera
    body puts D435_KG in the D435 part and the rest of its mass in the bracket.
    """
    torso_kg, rpi_kg, camera_kg = masses
    if d435_mesh is None:
        camera_kg = 0.0
    elif camera_kg <= D435_KG:
        raise SystemExit(f"masses.camera_kg {camera_kg} does not cover the D435's {D435_KG} kg")
    torso = spec.bodies[1]
    model = spec.compile()
    tid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, torso.name)
    totals = {}
    camera_parts = {}
    for g in range(model.ngeom):
        if (model.geom_bodyid[g] != tid or model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH
                or model.geom_group[g] != 2):
            continue
        mid = model.geom_dataid[g]
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, mid)
        R = np.empty(9)
        mujoco.mju_quat2Mat(R, model.geom_quat[g])
        R = R.reshape(3, 3)
        verts = model.mesh_vert[model.mesh_vertadr[mid]:model.mesh_vertadr[mid]
                                + model.mesh_vertnum[mid]] @ R.T + model.geom_pos[g]
        faces = model.mesh_face[model.mesh_faceadr[mid]:model.mesh_faceadr[mid]
                                + model.mesh_facenum[mid]]
        vol, com, inertia = solid_properties(verts.astype(float), faces)
        if camera_kg > 0.0 and (name == d435_mesh or re.search(CAMERA_BRACKET_PARTS, name)):
            V, S, I = camera_parts.get(name == d435_mesh, (0.0, np.zeros(3), np.zeros((3, 3))))
            camera_parts[name == d435_mesh] = (V + vol, S + vol * com,
                                               I + inertia_about_origin(vol, com, inertia))
            continue
        group = RPI_BODY if re.search(RPI_PARTS, name) else torso.name
        V, S, I = totals.get(group, (0.0, np.zeros(3), np.zeros((3, 3))))
        totals[group] = (V + vol, S + vol * com,
                         I + inertia_about_origin(vol, com, inertia))
    if set(totals) != {torso.name, RPI_BODY}:
        raise SystemExit(f"hub parts not found on the torso: {sorted(totals)}")
    if camera_kg > 0.0 and set(camera_parts) != {True, False}:
        raise SystemExit(f"camera body needs the D435 and a part matching "
                         f"{CAMERA_BRACKET_PARTS!r} on the torso")

    def inertial(group, kg):
        V, S, I = totals[group]
        com = S / V
        I_com = (I - inertia_about_origin(V, com, np.zeros((3, 3)))) * kg / V
        return com, I_com

    def add_child(name, kg, com, I):
        body = torso.add_body(name=name, pos=com)
        body.explicitinertial = True
        body.mass, body.ipos, body.iquat = kg, [0, 0, 0], [1, 0, 0, 0]
        body.fullinertia = [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]

    com, I = inertial(torso.name, torso_kg)
    torso.explicitinertial = True
    torso.mass, torso.ipos, torso.iquat = torso_kg, com, [1, 0, 0, 0]
    torso.fullinertia = [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]
    com_rpi, I_rpi = inertial(RPI_BODY, rpi_kg)
    add_child(RPI_BODY, rpi_kg, com_rpi, I_rpi)
    print(f"hub: torso {torso_kg:.3f} kg at {np.round(com, 4)} "
          f"({totals[torso.name][0] * 1e6:.0f} cm3), {RPI_BODY} {rpi_kg:.3f} kg at "
          f"{np.round(com_rpi, 4)} ({totals[RPI_BODY][0] * 1e6:.0f} cm3)")
    if camera_kg > 0.0:
        # parts at their own densities: mass-weighted sums about the torso origin
        S, I = np.zeros(3), np.zeros((3, 3))
        for is_d435, (V, Sv, Iv) in camera_parts.items():
            density = (D435_KG if is_d435 else camera_kg - D435_KG) / V
            S, I = S + density * Sv, I + density * Iv
        com_cam = S / camera_kg
        I_cam = I - inertia_about_origin(camera_kg, com_cam, np.zeros((3, 3)))
        add_child(CAMERA_BODY, camera_kg, com_cam, I_cam)
        print(f"{CAMERA_BODY}: {camera_kg:.3f} kg at {np.round(com_cam, 4)} "
              f"(D435 {D435_KG} kg, bracket {camera_kg - D435_KG:.3f} kg)")


def load_wheel_mass():
    """The weighed wheel (hub, tyre, motor rotor) of sim_identified.yaml masses, kg."""
    import yaml

    masses = (yaml.safe_load(IDENTIFIED_YAML.read_text()) or {}).get("masses") or {}
    return float(masses["wheel_kg"])


def _full_inertia(body):
    fi = np.asarray(body.fullinertia, dtype=float)
    return np.array([[fi[0], fi[3], fi[4]], [fi[3], fi[1], fi[5]], [fi[4], fi[5], fi[2]]])


def _set_inertial(body, mass, com, I):
    body.explicitinertial = True
    body.mass, body.ipos, body.iquat = mass, com, [1, 0, 0, 0]
    body.fullinertia = [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]


def load_leg(xml: Path, wheel_kg: float, quiet: bool = False) -> mujoco.MjSpec:
    """A leg export as a spec, with what its Onshape assembly leaves out put back.

    The five-bar closes at the wheel axis: the lower link that carries the
    wheel and the other lower link turn about it. Three things about that
    joint depend on how the CAD assembly is mated and filled in, and since
    the wheel_v2 / manovella 2 remodel (2026-11-25) the export lacks all three:

    - the loop closure. onshape-to-robot writes it from a mate connector named
      closing_*; without one the export is an open chain. It is rebuilt at the
      wheel axis, where the assembly's own pose has both lower links. That
      pose is taken as assembled: nothing here can tell a leg that was left
      open in the CAD, so the link lengths are printed;
    - a part of the closure joint that is not fastened to either link (its
      bearing) comes out as a free body. One on the wheel axis goes to the
      lower link without the wheel, where earlier exports had it; any other
      free part is dropped;
    - a wheel whose parts carry no material has no inertia. It gets wheel_kg
      at uniform density over its parts' volumes (tools/sync_model.py scales
      a wheel that has a CAD mass to the same wheel_kg).
    """
    def say(text):
        if not quiet:
            print(f"{xml.parent.name}: {text}")

    spec = mujoco.MjSpec.from_file(str(xml))
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(model.njnt)]
    wheels = [j for j, n in enumerate(names) if re.fullmatch(r"wheel(_[rl])?", n)]
    passive = [j for j, n in enumerate(names) if n.startswith("passive_")]
    if len(wheels) != 1 or len(passive) != 2:
        raise SystemExit(f"{xml}: expected one wheel and two passive joints, found {names}")
    wj = wheels[0]
    suffix = names[wj][len("wheel"):]
    wheel_id = int(model.jnt_bodyid[wj])
    carrier_id = int(model.body_parentid[wheel_id])
    lower = {int(model.jnt_bodyid[j]): j for j in passive}
    if carrier_id not in lower:
        raise SystemExit(f"{xml}: the wheel is not on a lower link")
    other_id = next(b for b in lower if b != carrier_id)
    anchor, axis = data.xanchor[wj].copy(), data.xaxis[wj] / np.linalg.norm(data.xaxis[wj])

    def body_pose(b):
        return pose44(data.xpos[b], R=data.xmat[b].reshape(3, 3))

    def spec_body(b):
        return spec.body(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b))

    def off_axis(p):
        rel = np.asarray(p) - anchor
        return float(np.linalg.norm(rel - (rel @ axis) * axis))

    # -- parts fastened to nothing
    other = spec_body(other_id)
    T_other = np.linalg.inv(body_pose(other_id))
    for body in list(spec.worldbody.bodies)[1:]:
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body.name)
        T_free = body_pose(bid)
        on_axis = body.geoms and all(
            off_axis((T_free @ pose44(g.pos, g.quat))[:3, 3]) < POS_TOL for g in body.geoms)
        if on_axis:
            for g in body.geoms:
                T = T_other @ T_free @ pose44(g.pos, g.quat)
                other.add_geom(g.classname, type=g.type, meshname=g.meshname, material=g.material,
                               pos=T[:3, 3], quat=mat2quat(T[:3, :3]))
            A = T_other @ T_free
            parts = [(other.mass, np.asarray(other.ipos, dtype=float), _full_inertia(other)),
                     (body.mass, A[:3, :3] @ np.asarray(body.ipos) + A[:3, 3],
                      A[:3, :3] @ _full_inertia(body) @ A[:3, :3].T)]
            m = sum(p[0] for p in parts)
            c = sum(p[0] * p[1] for p in parts) / m
            _set_inertial(other, m, c, sum(I + inertia_about_origin(k, x - c, 0.0) for k, x, I in parts))
            say(f"WARNING: part '{body.name}' ({body.mass * 1000:.1f} g) is fastened to nothing in "
                f"the Onshape assembly; it lies on the wheel axis, so it rides on '{other.name}'")
        else:
            say(f"WARNING: part '{body.name}' is fastened to nothing in the Onshape assembly "
                f"(a free body); dropped")
        spec.delete(body)

    # -- the loop closure
    if not any(e.type == mujoco.mjtEq.mjEQ_CONNECT for e in spec.equalities):
        lengths = []
        for b, tag in ((other_id, "1"), (carrier_id, "2")):
            T = np.linalg.inv(body_pose(b))
            lengths.append(off_axis(data.xanchor[lower[b]]))
            for end, along in (("", 0.0), ("_z", 0.1)):
                p = T[:3, :3] @ (anchor + along * axis) + T[:3, 3]
                spec_body(b).add_site(name=f"closing_manovelle_meeting{suffix}_{tag}{end}",
                                      pos=p, group=3)
        for end in ("", "_z"):
            spec.add_equality(type=mujoco.mjtEq.mjEQ_CONNECT, objtype=mujoco.mjtObj.mjOBJ_SITE,
                              name1=f"closing_manovelle_meeting{suffix}_1{end}",
                              name2=f"closing_manovelle_meeting{suffix}_2{end}")
        say(f"WARNING: the export has no loop closure (no closing_* mate connector in the Onshape "
            f"assembly); rebuilt at the wheel axis of the assembly pose, lower links "
            f"{lengths[0] * 1000:.2f} and {lengths[1] * 1000:.2f} mm")

    # -- the wheel's inertia
    wheel = spec_body(wheel_id)
    if wheel.mass < 1e-6:
        V, S, I = 0.0, np.zeros(3), np.zeros((3, 3))
        for g in range(model.ngeom):
            if (model.geom_bodyid[g] != wheel_id or model.geom_group[g] != 2
                    or model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH):
                continue
            mid = model.geom_dataid[g]
            R = np.empty(9)
            mujoco.mju_quat2Mat(R, model.geom_quat[g])
            verts = model.mesh_vert[model.mesh_vertadr[mid]:model.mesh_vertadr[mid]
                                    + model.mesh_vertnum[mid]] @ R.reshape(3, 3).T + model.geom_pos[g]
            faces = model.mesh_face[model.mesh_faceadr[mid]:model.mesh_faceadr[mid]
                                    + model.mesh_facenum[mid]]
            vol, com, inertia = solid_properties(verts.astype(float), faces)
            V, S, I = V + vol, S + vol * com, I + inertia_about_origin(vol, com, inertia)
        if V <= 0.0:
            raise SystemExit(f"{xml}: the wheel body has neither mass nor parts")
        com = S / V
        I_com = (I - inertia_about_origin(V, com, np.zeros((3, 3)))) * wheel_kg / V
        _set_inertial(wheel, wheel_kg, com, I_com)
        say(f"WARNING: the wheel's parts carry no material in Onshape; {wheel_kg} kg spread over "
            f"their {V * 1e6:.0f} cm3, inertia about the axle "
            f"{float(np.diag(I_com)[2]) * 1e6:.0f} kg mm2")
    return spec


def strip_side_suffix(spec: mujoco.MjSpec):
    """Drop trailing _r/_l on joint and actuator names (mates were named per side)."""
    ren = {}
    for j in spec.joints:
        new = re.sub(r"_[rl]$", "", j.name)
        if new != j.name:
            ren[j.name] = new
            j.name = new
    for a in spec.actuators:
        if a.target in ren:
            a.target = ren[a.target]
        a.name = re.sub(r"_[rl]$", "", a.name)


def add_motor_masses(spec: mujoco.MjSpec, motor_mass: float):
    """Fold the motor mass into each body's explicit inertial.

    The CAD motors are massless shells, so the exported inertials miss them.
    Each motor geom contributes a solid cylinder (axis = mesh frame z) of
    motor_mass at the geom pose; the body inertial is recomposed rigidly.
    Set --motor-mass 0 once the CAD carries real motor masses.
    """
    r, h = GIM6010_8["radius"], GIM6010_8["height"]
    I_local = np.diag([motor_mass * (3 * r * r + h * h) / 12,
                       motor_mass * (3 * r * r + h * h) / 12,
                       motor_mass * r * r / 2])
    n_added = 0
    for body in spec.bodies:
        if body.name == "world":
            continue
        motors, seen = [], set()
        for g in body.geoms:
            if g.meshname.startswith(MOTOR_MESH_PREFIX):
                key = tuple(np.round(np.asarray(g.pos), 5))
                if key not in seen:
                    seen.add(key)
                    motors.append(pose44(g.pos, g.quat))
        if not motors:
            continue
        # existing inertial (body frame, about its com)
        m0 = body.mass
        c0 = np.asarray(body.ipos)
        fi = np.asarray(body.fullinertia)
        I0 = np.array([[fi[0], fi[3], fi[4]],
                       [fi[3], fi[1], fi[5]],
                       [fi[4], fi[5], fi[2]]])
        parts = [(m0, c0, I0)]
        for T in motors:
            parts.append((motor_mass, T[:3, 3], T[:3, :3] @ I_local @ T[:3, :3].T))
            n_added += 1
        m = sum(p[0] for p in parts)
        c = sum(p[0] * p[1] for p in parts) / m
        I = sum(p[2] + p[0] * (np.dot(p[1] - c, p[1] - c) * np.eye(3)
                               - np.outer(p[1] - c, p[1] - c)) for p in parts)
        body.explicitinertial = True
        body.mass = m
        body.ipos = c
        body.iquat = [1, 0, 0, 0]
        body.fullinertia = [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]
    return n_added


def tune_joints(spec: mujoco.MjSpec):
    """Per-joint passive dynamics, overriding the exporter's one-size default."""
    for j in spec.joints:
        if re.sub(r"_[rl]$", "", j.name) in MOTOR_JOINTS:
            j.armature = GIM6010_8["armature"]  # reflected rotor inertia
            j.frictionloss = 0.1                # gearbox dry friction (guess, tune)
            j.damping = [0.01, 0, 0]            # viscous part (guess, tune)
        else:  # passive bearing pivots: nearly free
            j.armature = 1e-5
            j.frictionloss = 0.005
            j.damping = [0.001, 0, 0]


def add_actuators(spec: mujoco.MjSpec, sides, kp: float, kv: float, wheel_kv: float):
    """Mirror the real drive modes: MIT-mode PD on the leg motors (ctrl = target
    angle, rad), velocity mode on the wheels (ctrl = target speed, rad/s)."""
    tmax = GIM6010_8["peak_torque"]
    wmax = GIM6010_8["max_speed"]
    for side in sides:
        for jn in MOTOR_JOINTS:
            name = f"{side}_{jn}"
            if jn == "wheel":
                # velocity loop: tau = wheel_kv * (ctrl - qvel), saturated
                spec.add_actuator(
                    name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                    gaintype=mujoco.mjtGain.mjGAIN_FIXED, gainprm=[wheel_kv] + [0] * 9,
                    biastype=mujoco.mjtBias.mjBIAS_AFFINE,
                    biasprm=[0, 0, -wheel_kv] + [0] * 7,
                    ctrlrange=[-wmax, wmax], forcerange=[-tmax, tmax])
            else:
                # onboard PD (MIT mode): tau = kp*(ctrl - q) - kv*qvel, saturated
                spec.add_actuator(
                    name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                    gaintype=mujoco.mjtGain.mjGAIN_FIXED, gainprm=[kp] + [0] * 9,
                    biastype=mujoco.mjtBias.mjBIAS_AFFINE,
                    biasprm=[0, -kp, -kv] + [0] * 7,
                    forcerange=[-tmax, tmax])


def add_imu(spec: mujoco.MjSpec, torso, pos, quat, chip_quat=None):
    """The BNO085 frame (`imu_mount`) with the `imu` site and an RGB triad.

    `imu` is the body frame the controllers expect (x forward, y left, z up);
    `imu_chip`, when the board's CAD axes are known, is the chip's own frame
    in it, which the real driver's mount rotation must undo.
    """
    frame = torso.add_frame(name="imu_mount", pos=pos, quat=quat)
    S, O, G = mujoco.mjtSensor, mujoco.mjtObj, mujoco.mjtGeom
    frame.add_site(name="imu", size=[0.005, 0.005, 0.005], group=2, rgba=[1, 0.85, 0.1, 1])
    if chip_quat is not None:
        frame.add_site(name="imu_chip", quat=chip_quat, size=[0.003, 0.003, 0.003], group=3)
    # imu_x/imu_y/imu_z draw the frame (red x, green y, blue z); no dynamics.
    for axis, rgba in enumerate(([0.9, 0.12, 0.12, 1], [0.12, 0.8, 0.2, 1],
                                 [0.15, 0.4, 0.95, 1])):
        name = "imu_" + "xyz"[axis]
        tip = np.zeros(3)
        tip[axis] = 0.045
        frame.add_site(name=name, type=G.mjGEOM_CYLINDER, fromto=[0, 0, 0, *tip],
                       size=[0.002, 0.005, 0.005], group=2, rgba=rgba)
        half = np.full(3, 0.0045)
        half[axis] = 0.0075
        frame.add_site(name=f"{name}_tip", type=G.mjGEOM_ELLIPSOID, pos=tip * 0.0515 / 0.045,
                       size=half, group=2, rgba=rgba)
    for name, stype, noise in (
            ("imu_quat", S.mjSENS_FRAMEQUAT, BNO085["quat_noise"]),
            ("imu_gyro", S.mjSENS_GYRO, BNO085["gyro_noise"]),
            ("imu_accel", S.mjSENS_ACCELEROMETER, BNO085["accel_noise"])):
        spec.add_sensor(name=name, type=stype, objtype=O.mjOBJ_SITE,
                        objname="imu", noise=noise)


def add_encoders(spec: mujoco.MjSpec, sides):
    S, O = mujoco.mjtSensor, mujoco.mjtObj
    for side in sides:
        for jn in MOTOR_JOINTS:
            spec.add_sensor(name=f"{side}_{jn}_pos", type=S.mjSENS_JOINTPOS,
                            objtype=O.mjOBJ_JOINT, objname=f"{side}_{jn}")
            spec.add_sensor(name=f"{side}_{jn}_vel", type=S.mjSENS_JOINTVEL,
                            objtype=O.mjOBJ_JOINT, objname=f"{side}_{jn}")


@dataclass
class SubAssembly:
    dir: Path
    cfg: Config
    model: mujoco.MjModel
    data: mujoco.MjData
    xml: Path
    geoms: list          # authored world poses
    occ: dict            # leg-doc occurrence path -> transform
    occ_body: dict = field(default_factory=dict)  # occurrence path -> model body id
    pose0: dict = field(default_factory=dict)     # body id -> world pose at qpos0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot-dir", default=HERE / "robot", type=Path)
    ap.add_argument("--sub", action="append", type=Path,
                    help="sub-assembly export dir (repeatable; default: leg, leg_left)")
    ap.add_argument("--out", default=None, type=Path, help="output xml (default <robot-dir>/robot_full.xml)")
    ap.add_argument("--export", action="store_true", help="re-run onshape-to-robot for every dir first")
    ap.add_argument("--motor-mass", type=float, default=GIM6010_8["mass"],
                    help="mass added per motor geom (0 once CAD carries motor masses)")
    ap.add_argument("--kp", type=float, default=20.0, help="leg MIT-mode PD stiffness (N m/rad)")
    ap.add_argument("--kv", type=float, default=0.5, help="leg MIT-mode PD damping (N m s/rad)")
    ap.add_argument("--wheel-kv", type=float, default=1.0,
                    help="wheel velocity-loop gain (N m s/rad). Do not raise "
                         "above ~2 with the cylinder tire colliders: a stiff "
                         "velocity servo interacts badly with cylinder-plane "
                         "contact and the robot cannot balance")
    ap.add_argument("--stand-axle", type=float, nargs=2, default=stand_pose.STAND_AXLE_M,
                    metavar=("FORWARD_M", "DOWN_M"),
                    help="stand keyframe: the axle from the midpoint of the right leg's motor "
                         "axes, forward (inner to outer motor) and down")
    ap.add_argument("--stand-extension", type=float, default=None,
                    help="instead: the way from the CAD assembly pose to the maximum leg "
                         "extension, as a fraction (0 keeps the CAD assembly pose)")
    ap.add_argument("--imu-board", default=IMU_BOARD_PATTERN,
                    help="regex of the BNO085 board's mesh name on the torso; the "
                         "IMU frame is derived from that part")
    ap.add_argument("--imu-pos", type=float, nargs=3, default=None,
                    help="override: BNO085 frame position in the torso frame")
    ap.add_argument("--imu-quat", type=float, nargs=4, default=None,
                    help="override: BNO085 frame orientation (w x y z) in the torso frame")
    args = ap.parse_args()
    out = args.out or args.robot_dir / "robot_full.xml"
    sub_dirs = args.sub or [d for d in (HERE / "leg", HERE / "leg_left") if d.is_dir()]

    if args.export:
        for d in (*sub_dirs, args.robot_dir):
            print(f"== onshape-to-robot {d.name}")
            subprocess.run(["onshape-to-robot", str(d)], cwd=HERE, check=True)

    robot_xml = args.robot_dir / "robot.xml"
    robot_cfg = Config(str(args.robot_dir))
    client = Client(logging=False, creds=robot_cfg.config_file)
    robot_occ, robot_instances = assembly_occurrences(client, robot_cfg)

    wheel_kg = load_wheel_mass()
    subs: dict[str, SubAssembly] = {}
    for d in sub_dirs:
        cfg = Config(str(d))
        xml = d / "robot.xml"
        spec = load_leg(xml, wheel_kg)
        model = spec.compile()
        data = mujoco.MjData(model)
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        sub = SubAssembly(d, cfg, model, data, xml,
                          authored_geoms(spec, model),
                          assembly_occurrences(client, cfg)[0])
        sub.pose0 = {b: pose44(data.xpos[b], R=data.xmat[b].reshape(3, 3))
                     for b in range(1, model.nbody)}
        for path, L in sub.occ.items():
            for mesh, pos, R, b in sub.geoms:
                if (np.linalg.norm(L[:3, 3] - pos) < POS_TOL
                        and np.linalg.norm(L[:3, :3] - R) < 1e-2):
                    sub.occ_body[path] = b
                    break
        unmapped = len(sub.occ) - len(sub.occ_body)
        if unmapped:
            print(f"note: {d.name}: {unmapped}/{len(sub.occ)} occurrences carry no exported "
                  f"geometry (sub-sub-assemblies or ignored parts)")
        subs[cfg.element_id] = sub

    instances = []  # (sub, side, {body id: T}, {joint name: angle})
    for inst in robot_instances:
        if inst.get("type") != "Assembly" or inst.get("suppressed"):
            continue
        sub = subs.get(inst.get("elementId"))
        if sub is None:
            print(f"WARNING: sub-assembly instance '{inst['name']}' has no export dir; "
                  f"its parts stay rigid in the torso")
            continue
        T_by_body, spread = {}, 0.0
        for path, Rw in robot_occ.items():
            if len(path) < 2 or path[0] != inst["id"]:
                continue
            b = sub.occ_body.get(path[1:])
            if b is None:
                continue
            T = Rw @ np.linalg.inv(sub.occ[path[1:]])
            if b in T_by_body:
                spread = max(spread, np.linalg.norm(T[:3, 3] - T_by_body[b][:3, 3]))
            else:
                T_by_body[b] = T
        missing = [mujoco.mj_id2name(sub.model, mujoco.mjtObj.mjOBJ_BODY, b)
                   for b in range(1, sub.model.nbody) if b not in T_by_body]
        if missing:
            raise SystemExit(f"instance {inst['name']}: no occurrence found for link(s) "
                             f"{missing} -- stale exports? (try --export)")
        if spread > POS_TOL:
            print(f"WARNING: {inst['name']}: parts of one link disagree by up to "
                  f"{spread*1000:.2f} mm -- CAD moved between exports? (try --export)")

        # recover the assembly's joint angles (all joints are hinges about z)
        qs = {}
        for j in range(sub.model.njnt):
            b = sub.model.jnt_bodyid[j]
            p = sub.model.body_parentid[b]
            A0 = np.linalg.inv(sub.pose0[p]) @ sub.pose0[b]
            A = np.linalg.inv(T_by_body[p] @ sub.pose0[p]) @ T_by_body[b] @ sub.pose0[b]
            Rz = A0[:3, :3].T @ A[:3, :3]
            name = mujoco.mj_id2name(sub.model, mujoco.mjtObj.mjOBJ_JOINT, j)
            qs[re.sub(r"_[rl]$", "", name)] = float(np.arctan2(Rz[1, 0], Rz[0, 0]))
        instances.append((sub, side_prefix(inst["name"]), T_by_body, qs))

    if not instances:
        raise SystemExit("no sub-assembly instance matched any export dir")
    sides = [side for _, side, _, _ in instances]
    if len(set(sides)) != len(sides):
        raise SystemExit(f"instance prefixes not unique: {sides}")
    for sub, side, T_by_body, qs in instances:
        print(f"  {side} ({sub.dir.name}): base at {np.round(T_by_body[1][:3, 3], 4)}, angles "
              + ", ".join(f"{k}={v:+.3f}" for k, v in qs.items()))

    # robot geoms that belong to an attached instance (they get replaced)
    sub_part_pos = []
    for inst in robot_instances:
        sub = subs.get(inst.get("elementId"))
        if sub is None or inst.get("suppressed"):
            continue
        for path, Rw in robot_occ.items():
            if len(path) >= 2 and path[0] == inst["id"] and path[1:] in sub.occ_body:
                sub_part_pos.append(Rw[:3, 3])
    sub_meshes = {g[0] for s in subs.values() for g in s.geoms}

    m_robot = mujoco.MjModel.from_xml_path(str(robot_xml))
    d_robot = mujoco.MjData(m_robot)
    mujoco.mj_kinematics(m_robot, d_robot)

    # -- build the composed spec
    spec = mujoco.MjSpec.from_file(str(robot_xml))
    # velocity/PD actuators put damping in the actuator bias, which the default
    # Euler integrator treats explicitly -- unstable for the low-inertia wheels.
    # implicitfast integrates that damping implicitly and costs almost nothing.
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    torso = spec.bodies[1]
    torso.name = "torso"
    for body in list(spec.worldbody.bodies):
        if body is not torso:
            print(f"WARNING: part '{body.name}' is not fastened to the robot in the Onshape "
                  f"assembly (a free body); dropped")
            meshes = {g.meshname for g in body.geoms}
            materials = {g.material for g in body.geoms}
            spec.delete(body)
            used = {g.meshname for g in spec.geoms}
            for mesh in [m for m in spec.meshes if m.name in meshes - used]:
                spec.delete(mesh)
            used = {g.material for g in spec.geoms}
            for material in [m for m in spec.materials if m.name in materials - used]:
                spec.delete(material)
    d435 = find_d435(spec, spec.compile())
    d435_mesh = d435[0] if d435 else None
    if d435_mesh is None:
        print("WARNING: no D435-sized box on the torso; no camera frames")

    # drop the rigid copies of the attached parts; the torso body frame is
    # identity so spec-level pos are world coordinates
    dropped = 0
    for g in list(spec.geoms):
        if g.meshname in sub_meshes and any(
                np.linalg.norm(np.asarray(g.pos) - p) < POS_TOL for p in sub_part_pos):
            spec.delete(g)
            dropped += 1
    print(f"dropped {dropped} rigid geoms from the torso")
    kept = set()
    for g in list(torso.geoms):
        if g.classname.name == "collision":
            if re.search(TORSO_COLLIDERS, g.meshname) or g.meshname == d435_mesh:
                kept.add(g.meshname)
            else:
                spec.delete(g)
    print(f"torso colliders: {', '.join(sorted(kept))}")

    # attached models resolve mesh files against the robot meshdir
    for sub in subs.values():
        for f in (sub.dir / "assets").glob("*.stl"):
            tgt = args.robot_dir / "assets" / f.name
            if not tgt.exists():
                shutil.copy(f, tgt)
                print(f"copied missing asset {f.name} into {tgt.parent}")

    n_motors = 0
    for sub, side, T_by_body, _ in instances:
        child = load_leg(sub.xml, wheel_kg, quiet=True)
        strip_side_suffix(child)
        if args.motor_mass > 0:
            n_motors += add_motor_masses(child, args.motor_mass)
        tune_joints(child)
        for a in list(child.actuators):  # replaced by our actuator model below
            child.delete(a)
        # only the tires need contact; the linkage's collision meshes would
        # grind against each other and fight the loop-closure constraints
        for g in child.geoms:
            if not re.search(stand_pose.TYRE_MESH, g.meshname):
                g.contype = 0
                g.conaffinity = 0
        T = T_by_body[1]
        frame = torso.add_frame(name=f"{side}_mount", pos=T[:3, 3], quat=mat2quat(T[:3, :3]))
        spec.attach(child, prefix=f"{side}_", frame=frame)
    if n_motors:
        print(f"added {args.motor_mass} kg x {n_motors} GIM6010-8 motors "
              f"({args.motor_mass * n_motors:.2f} kg total)")

    # polygonal mesh tires make the rolling contact hop facet to facet;
    # swap them for analytic cylinders of the same radius/width
    stand_pose.replace_tire_collision(spec)
    set_hub_inertials(spec, load_hub_masses(), d435_mesh)

    add_actuators(spec, sides, args.kp, args.kv, args.wheel_kv)

    model = spec.compile()
    data = mujoco.MjData(model)
    for _, side, _, qs in instances:  # the CAD assembly pose
        for jname, q in qs.items():
            j = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_{jname}")
            data.qpos[model.jnt_qposadr[j]] = q
    mujoco.mj_kinematics(model, data)
    mujoco.mj_comPos(model, data)
    board = imu_from_board(spec, model, data, args.imu_board)
    chip_quat = None
    if args.imu_pos is not None or args.imu_quat is not None:
        if args.imu_pos is None or args.imu_quat is None:
            raise SystemExit("--imu-pos and --imu-quat go together")
        imu_pos, imu_quat = args.imu_pos, args.imu_quat
        print("IMU from --imu-pos/--imu-quat")
    elif board is not None:
        imu_pos, imu_quat, chip_quat, report = board
        print(report)
    else:
        imu_pos, imu_quat = IMU_MOUNT_POS, IMU_MOUNT_QUAT
        print(f"WARNING: no torso mesh matches {args.imu_board!r}; IMU at the old roof mount")
    add_imu(spec, torso, imu_pos, imu_quat, chip_quat)
    camera = camera_from_part(spec, model, imu_pos, imu_quat)
    if camera is not None:
        _, camera_pos, camera_quat, report = camera
        print(report)
        add_camera(spec, torso, camera_pos, camera_quat)
    add_encoders(spec, sides)

    model = spec.compile()

    def fill_joint_angles(model, qpos):
        for _, side, _, qs in instances:
            for jname, q in qs.items():
                j = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_{jname}")
                qpos[model.jnt_qposadr[j]] = q

    def hold_ctrl(model, qpos):
        """ctrl that holds qpos: leg PDs track their joint, wheels command 0 speed."""
        ctrl = np.zeros(model.nu)
        for a in range(model.nu):
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, a)
            if not name.endswith("_wheel"):
                j = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
                ctrl[a] = qpos[model.jnt_qposadr[j]]
        return ctrl

    # keyframe with the joint angles the robot assembly was posed at
    key_qpos = np.zeros(model.nq)
    fill_joint_angles(model, key_qpos)
    key = spec.add_key(name="assembly")
    key.qpos = key_qpos
    key.ctrl = hold_ctrl(model, key_qpos)
    spec.compile()
    out.write_text(spec.to_xml())
    print(f"wrote {out}")

    scene = args.robot_dir / "scene_full.xml"
    src = args.robot_dir / "scene.xml"
    if src.exists() and not scene.exists():
        scene.write_text(src.read_text().replace("robot.xml", out.name))
        print(f"wrote {scene}")

    # ---- floating-base variant with a symmetric computed spawn pose --------
    # (physical-space IK across sides; see stand_pose.py -- the two leg
    # exports have unrelated joint zeros, so angles must never be copied)
    stand_pose.build_floating(out, args.stand_extension, axle=tuple(args.stand_axle))

    # -- self-check: recompile from disk at the assembly keyframe; geoms must
    # land where the rigid export had them (compiled poses on both sides)
    m = mujoco.MjModel.from_xml_path(str(out))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_kinematics(m, d)
    ref = {}
    for mesh, pos in compiled_geoms(m_robot, d_robot):
        ref.setdefault(mesh, []).append(pos)
    side_re = re.compile(rf"^({'|'.join(map(re.escape, set(sides)))})_")
    worst = 0.0
    for mesh, pos in compiled_geoms(m, d):
        cands = ref.get(side_re.sub("", mesh), [])
        if cands:
            worst = max(worst, min(np.linalg.norm(pos - p) for p in cands))
    print(f"\nself-check: max geom position error vs rigid export = {worst * 1000:.3f} mm")
    print(f"model: nq={m.nq} nv={m.nv} nu={m.nu} neq={m.neq}")
    print("joints:   ", ", ".join(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(m.njnt)))
    print("actuators:", ", ".join(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a) for a in range(m.nu)))


if __name__ == "__main__":
    main()
