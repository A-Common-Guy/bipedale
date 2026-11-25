# sandro_perception

Where Sandro is and what is around it, from what the robot already carries:
the wheel encoders, the IMU and a RealSense D435 on the front bracket (its
depth origin 114 mm ahead of the IMU, looking 20 degrees down:
`config/perception.yaml`), for now on the Raspberry Pi's USB 3 port.

One node, `height_profile`, publishes:

| topic | what |
| --- | --- |
| `/odom`, tf `odom` -> `base_link` | wheel odometry with the IMU's attitude, 25 Hz. Needs no camera (`odom:=true`) |
| `/local_map` | `nav_msgs/OccupancyGrid` in `odom`, 5 Hz: the 2.56 m window of 4 cm cells around the robot, free / obstacle / unknown |
| `/clear_ahead` | `std_msgs/Float32`, 5 Hz: m the robot can drive straight on before its track meets an obstacle (2.0: nothing in the way) |
| `/drive_hints` | `std_msgs/Float32MultiArray`, for `joy_teleop`'s drive assist: the distance to the nearest edge of a drop in the track, the range and bearing of the thing to follow (`follow.py`), and the free distance along nine headings |

Nothing here commands the robot, and the control loop keeps its priority:
depth runs at 424 x 240 and 15 Hz, an image costs about 5 ms on an idle Pi 4, and
the 300 Hz topics are sampled at 50 Hz without waking an executor.

## Odometry and the local map

- **Odometry.** The axle midpoint advances by the wheel radius times the mean
  wheel rate plus the body's pitch rate, along the IMU's yaw; height, roll
  and pitch come from the legs and the IMU. The yaw is the BNO085's game
  rotation vector: no magnetometer, it drifts slowly and nothing corrects it
  yet. Not handled yet either: wheel slip, a hop (wheels spinning in the air
  count as travel), and the lower links' rotation when the height changes.
- **Obstacles.** A cell is an obstacle where the floor height changes by more
  than `local_map.step_m` (5 cm) to its neighbour: a wall's foot, a kerb, a
  box. A 3 cm plank and a slope are not. The camera cannot see the floor just
  behind an edge it looks down over, so known cells up to `gap_m` apart with
  nothing seen between them are compared too: that is how a drop shows.
- **Drops.** An edge whose lower side is more than `local_map.drop_m` (8 cm)
  below the floor under the wheels is marked apart from an obstacle (90 in
  the grid, 100 an obstacle): the cliff guard stops further from it. A stair
  down or a table's edge has its bottom outside the map's band, or beyond the
  camera's useful range: there, every ray that goes on below the floor marks
  the place where it would have met the floor as having none
  (`local_map.void_floor`). A pixel with no depth at all says nothing.
- **Something to follow** (`follow.py`). What stands 0.12-0.45 m above the
  floor, 0.35-1.6 m ahead and within 0.35 m of straight on, is taken as the
  target and kept track of as it moves: its points are looked for where it
  should be now (its last place moved on at its speed), its place is the
  middle of them in two passes, and its velocity over the floor is kept, so
  `/drive_hints` also says how fast it walks away or comes closer. Unseen, it
  is reported where it was last seen with its age, the search widening, for
  3 s. The camera sees legs, not people: it cannot tell a person from a chair,
  only that the thing is narrower than a wall.
- **Limits.** The view is 87 degrees wide and starts 0.35 m ahead of the
  wheels; nothing beside or behind the robot is seen, and what was seen is
  forgotten after `map.max_age_s`. Anything above 0.45 m over the floor is
  ignored. The thresholds are from rendered depth
  (`test/test_height_profile.py`), not tuned on the robot yet.

## The floor map

The terrain profile for the policies (`/terrain_profile`, the floor height at
eight points ahead of each wheel) is **no longer published** (2026-11-25):
the camera did not help the policies on the robot, and computing it cost the
Pi more than everything above. `rl_agile_step` and `rl_agile_step_v2`, which
were trained on it, now drive blind. `HeightProfile.profile()` is still in
`height_profile.py`: `sandro_rl`'s evaluator and `recordings/replay_profile.py`
call it.

The map everything here is made from, in `height_profile.py` (numpy only, no ROS) is the definition:

- The camera sees the floor only from 0.3-0.45 m ahead of the wheels (0.25-0.35 m
  up, 20 degrees down, 58 degrees of vertical view; 0.55-0.75 m with the level
  bracket), and floor behind an obstacle not at all. What it saw is kept in a 4 cm grid fixed to the floor, a
  2.5 m window that travels with the robot on wheel odometry and the IMU's
  heading, so a plank seen at 0.8 m is still known when the wheel reaches it.
- Floor never seen (at start, after a turn on the spot) is **unknown**, as is
  floor not seen for 8 s. A policy must then behave as a blind one.
- Each image is placed with the body pose at the image's own stamp, 30-60 ms
  back: a body pitching at 1 rad/s would otherwise misplace the floor at
  1.3 m by 5 cm.
- The floor under a wheel is the map there once it is known, so the profile
  stays right while the robot climbs what it has seen: the lowest cell within
  5 cm before and behind the contact point. Taken from the one cell under the
  axle, a wheel 5 cm short of a step read as standing on it and the step
  vanished from the profile just before the hop (2026-11-19).
- A cell reads the top of what is in it (its points' mean plus 1.5 standard
  deviations, at most the highest point), not the mean: the face of a 15 cm
  block averaged 7 cm, a 3 cm edge 2.
- A cell becomes known, or changes by more than 3 cm, only when two images in
  a row say so: one bad image no longer leaves an obstacle in the part of the
  map the camera cannot see again. The robot's recording of 2026-11-19 has
  such cells, 16 cm at 0.2-0.3 m ahead of a standing robot for up to 1.5 s.

`test/test_height_profile.py` renders depth from the mount over a floor with
a plank and drives the robot across kinematically: flat reads 0 within 5 mm,
the plank 3 cm within 8 mm through the blind zone, with a rocking body and
60 ms late images. `sandro_rl`'s evaluator runs the same file in the policy's
loop on images rendered in MuJoCo (`--sim depth=1`, `sandro_rl/depth_camera.py`).

## What the camera saw, afterwards

`~/depth_preview` publishes every fifth image at a quarter of the resolution
(106 x 60, about 40 kB/s; `preview.hz`, `preview.stride`), and
`policy_record.py` records it. `recordings/replay_profile.py <run>` runs
`height_profile.py` on it again (and, in recordings made before 2026-11-25,
beside the profile the robot published): what a change to the map would
have made of the same images.

## Running it

```bash
# beside a running stack (nothing is armed or commanded by this)
ros2 launch sandro_perception camera.launch.py \
    extra_params:=$(ros2 pkg prefix sandro_bringup)/share/sandro_bringup/config/sandro_real_overrides.yaml
# or with the stack
ros2 launch sandro_bringup sandro.launch.py hardware:=real camera:=true ...

ros2 topic echo /height_profile/diagnostics      # depth_hz, process_ms, odometry, cells, floor fit
ros2 topic echo /clear_ahead
```

## Checking the mount

Stand the robot on a flat floor with a clear 2 m ahead. `~/diagnostics`
then gives the plane through the floor it sees 0.6-1.6 m ahead:

- `floor_pitch_deg`: the mount looks this much further down than
  `mount.pitch_rad` says. Add it (in radians) to `mount.pitch_rad`.
- `floor_roll_deg`: likewise `mount.roll_rad`, or the IMU's roll offset.
- `floor_offset_mm`: the floor appears this much too high: the mount's
  height, or the wheel radius.

Half a degree of pitch is 1 cm at 1.3 m, as much as a third of a plank: do
this once after every change to the bracket.

## Not yet

- The camera is in the simulation model (`d435_depth`, a MuJoCo camera with
  the depth stream's field of view, which nothing renders yet) and in the URDF
  (`camera_link`, `camera_depth_optical_frame`, the frames realsense2_camera
  stamps), but this node takes its mount from `mount.*`, not from TF.
  `sandro_description`'s tests keep the three the same.
- Obstacles are only "high floor": nothing tells a person from a wall, and a
  wall reads high only in the cell of its visible face, unknown behind.
- From the 2026-11-18 review, unchecked on the robot: the cost while
  balancing (pin the camera and this node off the control loop's core), the
  depth stamps' accuracy, the odometry's scale, coverage at 1.35 m.
