#!/usr/bin/env python3
"""The whole-body controller's model values, evaluated in mjcf/scene_ros2.xml.

A changed body moves `whole_body_controller.model` in
sandro_bringup/config/controllers.yaml. This prints the values the generated
model gives, next to the ones in the file:

    python3 tools/wbc_model.py [--heights 0.16 0.20] [--forward -0.0111]

- body_mass_kg: everything but the two wheel bodies.
- com_height_per_leg_height: the body's centre of mass from the axle, in the
  legs' plane, over the leg height (motor axes' midpoint to the axle), fitted
  through the origin over the height range (com_height_offset_m stays 0).
- pitch_inertia_kgm2, pitch_inertia_per_m: the body about its own centre of
  mass and the axle's direction, a line fitted over the range and read at
  pitch_inertia_reference_height_m.
- yaw_inertia_kgm2: the whole robot, wheels as rigid parts of it, about the
  vertical through its centre of mass at the stand keyframe. This is how the
  file's value was made (0.0935 for the model of 2026-11-18, 0.094 in the
  file). The wheels' spin reflected through the track, 2 I_w (track / 2 r)^2
  with the file's wheel_inertia_kgm2, track_width_m and wheel_radius_m, is
  printed beside it and is not in the value.
- wheel_inertia_kgm2: a wheel body about its axle plus the joint's armature.

The legs are posed with the axle `--forward` of the motor axes' midpoint (the
stand keyframe's, onshape_export/stand_pose.py STAND_AXLE_M) at each height.
It needs the `mujoco` Python package, like derive_joint_frames.py.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import com_from_weighing as weighing  # noqa: E402

WHEELS = weighing.WHEELS


def leg_angles(forward_m: float, down_m: float, geometry: dict) -> tuple[float, float]:
    """Logical (inner, outer) motor angles that put the axle at (planar x, down)."""
    base, upper, lower = (float(geometry[k]) for k in ("base_m", "upper_m", "lower_m"))
    angles = []
    for side in (-1.0, 1.0):  # inner motor at -base/2, outer at +base/2
        dx, dy = forward_m - side * base / 2.0, -down_m
        k = (upper**2 + dx**2 + dy**2 - lower**2) / (2.0 * upper)
        a, b = side * dx, -dy
        angles.append(math.atan2(a, b) + math.acos(k / math.hypot(a, b)))
    return angles[0], angles[1]


def inertia_about(model, data, bodies, point):
    total = np.zeros((3, 3))
    for b in bodies:
        rotation = data.ximat[b].reshape(3, 3)
        r = data.xipos[b] - point
        total += rotation @ np.diag(model.body_inertia[b]) @ rotation.T
        total += model.body_mass[b] * (r @ r * np.eye(3) - np.outer(r, r))
    return total


def evaluate(legs=None) -> dict:
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(weighing.SCENE))
    data = mujoco.MjData(model)
    weighing._pose(model, data, legs)
    wheel_bodies = [int(model.jnt_bodyid[model.joint(n).id]) for n in WHEELS]
    body = [b for b in range(1, model.nbody) if b not in wheel_bodies]
    anchors = [data.xanchor[model.joint(n).id] for n in WHEELS]
    axle_mid = np.mean(anchors, axis=0)
    axle = (anchors[1] - anchors[0]) / np.linalg.norm(anchors[1] - anchors[0])
    mass = float(model.body_mass[body].sum())
    com = sum(model.body_mass[b] * data.xipos[b] for b in body) / mass
    rel = com - axle_mid
    rel -= (rel @ axle) * axle
    heights = []
    for side in ("right", "left"):
        pivot = np.mean([data.xanchor[model.joint(f"{side}_motor_{m}").id]
                         for m in ("inner", "outer")], axis=0)
        leg = data.xanchor[model.joint(f"{side}_wheel").id] - pivot
        heights.append(float(np.linalg.norm(leg - (leg @ axle) * axle)))
    everything = list(range(1, model.nbody))
    total = float(model.body_mass[everything].sum())
    whole_com = sum(model.body_mass[b] * data.xipos[b] for b in everything) / total
    wheel = wheel_bodies[0]
    wheel_axis = data.xaxis[model.joint(WHEELS[0]).id]
    return {
        "leg_height": float(np.mean(heights)),
        "body_mass": mass,
        "total_mass": total,
        "com_height": float(np.linalg.norm(rel)),
        "pitch_inertia": float(axle @ inertia_about(model, data, body, com) @ axle),
        "yaw_inertia": float(inertia_about(model, data, everything, whole_com)[2, 2]),
        "wheel_mass": float(model.body_mass[wheel]),
        "wheel_inertia": float(wheel_axis @ inertia_about(model, data, [wheel], data.xipos[wheel])
                               @ wheel_axis + model.dof_armature[model.joint(WHEELS[0]).dofadr[0]]),
        "tyre_spacing": float(np.linalg.norm(
            data.geom_xpos[model.geom("left_motor_shaft_2_2_tire_cyl").id]
            - data.geom_xpos[model.geom("right_motor_shaft_2_3_tire_cyl").id])),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--heights", type=float, nargs=2, default=(0.16, 0.20),
                        metavar=("MIN_M", "MAX_M"), help="leg height range of the fits")
    parser.add_argument("--points", type=int, default=9)
    parser.add_argument("--forward", type=float, default=-0.0111,
                        help="axle forward of the motor axes' midpoint, m (the stand keyframe's)")
    args = parser.parse_args()

    current = weighing.controller_model()
    stand = evaluate()
    rows = []
    for height in np.linspace(*args.heights, args.points):
        down = math.sqrt(height**2 - args.forward**2)
        right = leg_angles(args.forward, down, current["right"])
        # planar +x is backward on the left leg (forward_sign -1)
        left = leg_angles(-args.forward, down, current["left"])
        rows.append(evaluate([*right, *left]))
    h = np.array([r["leg_height"] for r in rows])
    com = np.array([r["com_height"] for r in rows])
    pitch = np.array([r["pitch_inertia"] for r in rows])
    per_height = float(h @ com / (h @ h))
    slope, intercept = np.polyfit(h, pitch, 1)
    reference = float(current.get("pitch_inertia_reference_height_m", stand["leg_height"]))
    radius, track = float(current["wheel_radius_m"]), float(current["track_width_m"])
    wheel_inertia = float(current["wheel_inertia_kgm2"])
    reflected = 2.0 * wheel_inertia * (track / (2.0 * radius)) ** 2

    print("leg height  CoM above axle  ratio   pitch inertia")
    for r in rows:
        print(f"  {r['leg_height']:.4f}      {r['com_height']:.4f}       "
              f"{r['com_height'] / r['leg_height']:.3f}   {r['pitch_inertia']:.4f}")
    print(f"stand keyframe: leg height {stand['leg_height']:.4f} m, CoM {stand['com_height']:.4f} m "
          f"above the axle, pitch inertia {stand['pitch_inertia']:.4f}, total {stand['total_mass']:.3f} kg, "
          f"tyre spacing {stand['tyre_spacing']:.4f} m")
    print(f"\n{'model value':34s} {'this MJCF':>10s} {'controllers.yaml':>17s}")
    for name, value in (
            ("body_mass_kg", stand["body_mass"]),
            ("wheel_mass_kg", stand["wheel_mass"]),
            ("wheel_inertia_kgm2", stand["wheel_inertia"]),
            ("com_height_per_leg_height", per_height),
            ("pitch_inertia_kgm2", slope * reference + intercept),
            ("pitch_inertia_per_m", slope),
            ("yaw_inertia_kgm2", stand["yaw_inertia"])):
        print(f"{name:34s} {value:10.5f} {float(current[name]):17.5f}")
    print(f"(pitch inertia at {reference} m; the wheels' spin through the file's track {track} m "
          f"would add {reflected:.4f} to the yaw inertia)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
