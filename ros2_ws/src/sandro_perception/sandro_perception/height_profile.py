"""The terrain ahead of each wheel, from the depth camera: the perception contract.

Plain numpy, no ROS: the node (node.py) feeds it on the robot, the tests and
sandro_rl's evaluator feed it rendered depth, and the training environment
emulates what it outputs.

What comes out, `profile()`: for the right and the left wheel track, the
floor height at `distances_m` ahead of the axle along the heading, relative
to the floor that wheel stands on now, with a flag per point saying whether
it is known. A step up 0.3 m ahead of the right wheel reads +0.03 at that
point. Unknown points read 0: a policy that gets no terrain behaves as a
blind one.

How it gets there:

  - Poses. `update_state()` takes the joint angles, wheel velocities and the
    IMU attitude at the control side's rate and keeps a planar odometry of
    the axle midpoint (wheel speeds plus the body's pitch rate, heading from
    the IMU's yaw) in a gravity-aligned frame. The body's height in that
    frame follows from the leg kinematics and the floor under the wheels.
  - Depth. `add_depth()` deprojects an image with the camera intrinsics,
    carries the points through the mount and the body pose *at the image's
    stamp* (the frame is 30-60 ms old when it arrives) and bins them into
    a grid of `cell_m` cells fixed to the floor, a square window that travels
    with the robot. A cell's height is the upper end of its points (mean plus
    `spread` standard deviations, at most the highest), not their mean: a cell on an edge or on the
    face of a block holds points from the floor to the top, and the top is what
    a wheel meets. A cell changes by more than `confirm_m`, or becomes known,
    only when two images in a row agree: one bad image leaves no obstacle
    behind in the part of the map the camera cannot see again.
  - Memory. The camera looks ahead: at 0.34 m height and level, a D435 sees
    the floor only from about 0.6 m. Cells keep their height until they are
    seen again or `max_age_s` old, so a plank seen at 0.8 m is still known
    when the wheel reaches it. Cells never seen (after a turn on the spot, or
    at start) are unknown.
  - The floor under a wheel is the map there when it is known, so the
    heights stay consistent while the robot climbs what it has seen; where
    it is not, the last value is kept (flat is assumed). It is the lowest of
    the cells within `footprint_m` before and behind the contact point: the
    odometry is a few cm off after a metre, and a wheel 5 cm short of a step
    must not read as standing on it, or the step vanishes from the profile
    just when the policy has to act on it.

Frames: body is x forward, y left, z up with its origin at the IMU, the frame
of /imu_broadcaster/imu. The optical frame of the depth image is z along the
view, x right, y down.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Layout:
    """The contract with the policy: where the profile is sampled."""

    distances_m: tuple = (0.10, 0.20, 0.30, 0.45, 0.60, 0.80, 1.05, 1.35)   # ahead of the axle
    half_track_m: float = 0.152
    clip_m: tuple = (-0.15, 0.25)       # a wall ahead reads as the upper clip


@dataclass
class Body:
    """Sandro's legs and wheels in the body frame (sandro_description, stand keyframe)."""

    pivot_z_m: float = -0.0922          # the leg pivots' line below the IMU
    rear_pivot_x_m: float = -0.0131     # right inner, left outer
    front_pivot_x_m: float = 0.0769     # right outer, left inner
    base_m: float = 0.09                # five-bar: pivot spacing, upper and lower link
    upper_m: float = 0.08
    lower_m: float = 0.13
    wheel_radius_m: float = 0.0672      # loaded tyre
    half_track_m: float = 0.152


@dataclass
class Mount:
    """The camera's depth origin in the body frame. From the CAD camera on the 20-degree
    bracket (camera_link in the URDF); the D435's depth origin is its left imager."""

    x_m: float = 0.11411
    y_m: float = 0.0175
    z_m: float = 0.00056
    pitch_rad: float = 0.349066         # positive looks down
    roll_rad: float = 0.0
    yaw_rad: float = 0.0


@dataclass
class Settings:
    layout: Layout = field(default_factory=Layout)
    body: Body = field(default_factory=Body)
    mount: Mount = field(default_factory=Mount)
    cell_m: float = 0.04
    cells: int = 64                     # the window is cells x cells, 2.56 m square,
    window_ahead_m: float = 0.5         # centred this far ahead of the robot
    min_range_m: float = 0.25           # of the depth along the view
    max_range_m: float = 2.5
    stride: int = 2                     # use every stride-th pixel each way
    min_points: int = 3                 # per cell and image
    blend: float = 0.6                  # weight of a new image on a cell seen before
    spread: float = 1.5                 # a cell's height: its points' mean + spread x their deviation
    confirm_m: float = 0.03             # a larger change of a cell needs two images that agree,
    confirm_s: float = 0.4              # this close in time
    footprint_m: float = 0.05           # the floor under a wheel: the lowest cell this far either way
    max_age_s: float = 8.0
    band_m: tuple = (-0.30, 0.45)       # heights kept, about the floor under the wheels
    floor_rate_m_s: float = 0.5         # how fast the floor under a wheel may move
    history_s: float = 1.0              # poses kept for late images
    # The camera cannot see the floor behind an obstacle, nor the top of one taller than
    # itself: only the face. A sample that is unknown up to shadow_m behind a known cell
    # more than obstacle_m above the wheel's floor takes that cell's height, known: an
    # obstacle then reads as one, not as a hole in the map.
    obstacle_m: float = 0.07
    shadow_m: float = 0.6
    # The local map (`local_map()`): a cell is an obstacle where the floor changes by more
    # than step_m to a neighbouring cell, a kerb, a wall's foot or the edge of a drop. A
    # slope is not one. The camera does not see the floor just behind an edge it looks
    # down over, so two known cells with only unknown ones between them, up to gap_m
    # apart, are compared as well, allowing `slope` (m per m) over the gap.
    # `clear_ahead()` looks along a corridor this much wider than the track on each side.
    step_m: float = 0.05
    gap_m: float = 0.6
    slope: float = 0.15
    # A drop: an edge whose lower side is more than drop_m below the floor under the
    # wheels. The local map marks it apart from an obstacle (the cliff guard has its own
    # distance). void_floor: a ray that ends more than the band below the floor shows
    # there is no floor where it would have met it: a stair down or a table's edge, whose
    # bottom is outside the map's band or the camera's useful range. Such a cell reads
    # the band's lower end, known.
    drop_m: float = 0.08
    void_floor: bool = True
    corridor_margin_m: float = 0.08


def leg_forward_kinematics(theta_inner, theta_outer, body: Body):
    """Planar axle position (x toward the outer pivot, y down from the pivot line): the
    closed form of sandro_controllers/kinematics.cpp."""
    p = body.upper_m * (math.cos(theta_outer) - math.cos(theta_inner))
    q = body.base_m + body.upper_m * (math.sin(theta_inner) + math.sin(theta_outer))
    radius = math.hypot(p, q)
    if radius > 2.0 * body.lower_m:
        return None
    b1 = math.acos(min(1.0, radius / (2.0 * body.lower_m))) + math.atan2(p, q)
    return (-body.upper_m * math.sin(theta_inner) + body.lower_m * math.cos(b1),
            body.upper_m * math.cos(theta_inner) + body.lower_m * math.sin(b1))


def _axle_points(joints: dict, body: Body):
    """axles() as two tuples of floats, (right, left): the state update runs on these, a
    numpy call on two or three numbers costs the Pi more than the arithmetic."""
    right = leg_forward_kinematics(joints["right_motor_inner"], joints["right_motor_outer"], body)
    left = leg_forward_kinematics(joints["left_motor_inner"], joints["left_motor_outer"], body)
    if right is None:
        right = (0.5 * body.base_m, 0.17)
    if left is None:
        left = (0.5 * body.base_m, 0.17)
    return ((body.rear_pivot_x_m + 1.0 * right[0], -body.half_track_m, body.pivot_z_m - right[1]),
            (body.front_pivot_x_m + -1.0 * left[0], body.half_track_m, body.pivot_z_m - left[1]))


def axles(joints: dict, body: Body) -> np.ndarray:
    """The two wheel centres in the body frame, [right, left] x (x, y, z). `joints`: angle by
    joint name. The right leg's inner motor is the rear one, the left leg's the front one."""
    return np.array(_axle_points(joints, body))


def _rotation(roll, pitch, yaw):
    """rotation() as nine floats, row by row."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
            -sp, cp * sr, cp * cr)


def rotation(roll, pitch, yaw) -> np.ndarray:
    """Body to world, ZYX."""
    return np.array(_rotation(roll, pitch, yaw)).reshape(3, 3)


def euler(quaternion_xyzw):
    """(roll, pitch, yaw) of a body-to-world quaternion (x, y, z, w)."""
    x, y, z, w = quaternion_xyzw
    return (math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def optical_to_body(mount: Mount) -> np.ndarray:
    """Rotation taking optical-frame vectors (z along the view, x right, y down) to the body."""
    level = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    return rotation(mount.roll_rad, mount.pitch_rad, mount.yaw_rad) @ level


class _Work:
    """What add_depth keeps between images of one size and intrinsics: the pixels' rays in
    the body frame and the arrays it computes in, so that an image allocates next to
    nothing. A row per coordinate and a column per pixel: every pass over the pixels runs
    through contiguous memory."""

    def __init__(self, key, rays, cells: int) -> None:
        n = rays.shape[1]
        self.key = key
        self.rays = rays                                # [3, pixels] float32: body frame, per metre of depth
        self.depth = np.zeros(n, dtype=np.float32)
        self.good = np.zeros(n, dtype=bool)
        self.mask = np.zeros(n, dtype=bool)
        self.points = np.ones((4, n))                   # depth x ray in the body frame, and a row of ones
        self.products = self.points[:3]
        self.out = np.zeros((3, n))                     # per pixel: x and y in cells, height about the floor
        self.top = np.zeros(cells * cells)              # the highest point per cell of the window
        self.wrapped = np.concatenate([np.arange(cells)] * 2)   # [k:k + cells] is (k + 0, 1, ...) % cells
        self.cell_row, self.cell_column = np.divmod(np.arange(cells * cells), cells)


class HeightProfile:
    def __init__(self, settings: Settings | None = None) -> None:
        self.s = s = settings or Settings()
        n = s.cells
        self.height = np.zeros((n, n), dtype=np.float32)
        self.seen = np.full((n, n), -1e9)              # time of the last look
        self.candidate = np.zeros((n, n), dtype=np.float32)   # a height one image saw, to be confirmed
        self.candidate_seen = np.full((n, n), -1e9)
        self.key_i = np.full((n, n), np.iinfo(np.int64).min, dtype=np.int64)   # the floor cell a slot holds
        self.key_j = np.full((n, n), np.iinfo(np.int64).min, dtype=np.int64)
        self.x = self.y = 0.0                          # the axle midpoint on the floor
        self.yaw = 0.0
        self.roll = self.pitch = 0.0
        self.floor = np.zeros(2)                       # under the right and the left wheel
        self.axles = axles({"right_motor_inner": 0.41, "right_motor_outer": 0.22,
                            "left_motor_inner": 0.22, "left_motor_outer": 0.41}, s.body)
        self.time = None
        self.speed = self.yaw_rate = 0.0               # of the axle midpoint along the heading; of the body
        self._history: list[tuple] = []                # (t, x, y, z, roll, pitch, yaw) of the body origin
        self._work = None                              # add_depth's rays and arrays (_Work)
        self._grid = None                              # local_map's index arrays
        self._fan = None                               # clear_fan's sample offsets and padded map
        self.images = 0
        self._kept, self._points = None, None           # of the last image put into the map: last_points
        self._fit = None

    # Poses --------------------------------------------------------------
    #
    # In plain floats: these run 50 times a second on two or three numbers at a time, where
    # a numpy call costs far more than the arithmetic in it (some 10 us a call on the Pi 4).

    def _frame(self, right, left):
        """From the pose and the axles (right, left: body frame): the body's rotation (nine
        floats, by rows), the two axles turned into the floor frame, and the body origin's
        x and y there."""
        r = r00, r01, r02, r10, r11, r12, r20, r21, r22 = _rotation(self.roll, self.pitch, self.yaw)
        (ax, ay, az), (bx, by, bz) = right, left
        mx, my, mz = 0.5 * (ax + bx), 0.5 * (ay + by), 0.5 * (az + bz)
        return (r, (r00 * ax + r01 * ay + r02 * az, r10 * ax + r11 * ay + r12 * az, r20 * ax + r21 * ay + r22 * az),
                (r00 * bx + r01 * by + r02 * bz, r10 * bx + r11 * by + r12 * bz, r20 * bx + r21 * by + r22 * bz),
                self.x - (r00 * mx + r01 * my + r02 * mz), self.y - (r10 * mx + r11 * my + r12 * mz))

    def _origin_floats(self):
        """(x, y, z) of the body origin in the floor frame from the pose, the legs and the
        floor under the wheels; then the rotation (nine floats) and the two axles there."""
        r, right, left, x, y = self._frame(*self.axles.tolist())
        floor_right, floor_left = self.floor.tolist()
        radius = self.s.body.wheel_radius_m
        return x, y, ((floor_right + radius - right[2]) + (floor_left + radius - left[2])) / 2, r, right, left

    def _origin(self):
        """_origin_floats() as arrays: (origin [3], rotation [3, 3])."""
        x, y, z, r, _, _ = self._origin_floats()
        return np.array([x, y, z]), np.array(r).reshape(3, 3)

    def wheel_points(self):
        """Where the wheels touch the floor, [right, left] x (x, y)."""
        x, y, _, _, right, left = self._origin_floats()
        return np.array([[right[0] + x, right[1] + y], [left[0] + x, left[1] + y]])

    def update_state(self, t: float, joints: dict, wheel_velocity, quaternion_xyzw, pitch_rate: float,
                     yaw_rate: float = 0.0) -> None:
        """One sample of the robot's state. wheel_velocity: (right, left) rad/s, positive rolling
        forward; quaternion: the IMU's body-to-world attitude; pitch_rate, yaw_rate: its gyro
        y and z, rad/s (the yaw rate is only passed on, in the odometry's twist)."""
        s = self.s
        roll, pitch, yaw = euler(quaternion_xyzw)
        self.yaw_rate = yaw_rate
        if self.time is not None and 0.0 < t - self.time < 0.5:
            dt = t - self.time
            # The wheels turn relative to the body: add its pitch rate (as the WBC's forward speed).
            speed = s.body.wheel_radius_m * (0.5 * (wheel_velocity[0] + wheel_velocity[1]) + pitch_rate)
            self.speed = speed
            heading = self.yaw + 0.5 * math.remainder(yaw - self.yaw, 2 * math.pi)
            self.x += speed * math.cos(heading) * dt
            self.y += speed * math.sin(heading) * dt
        else:
            dt = 0.0
        self.time, self.roll, self.pitch, self.yaw = t, roll, pitch, yaw
        axle_right, axle_left = _axle_points(joints, s.body)
        self.axles = np.array((axle_right, axle_left))
        _, right, left, x, y = self._frame(axle_right, axle_left)
        # The floor under each wheel: the map there when it is known, else unchanged.
        height, known = self._floor_under(((right[0] + x, right[1] + y), (left[0] + x, left[1] + y)), t)
        step = s.floor_rate_m_s * dt
        floor = self.floor.tolist()
        for k in (0, 1):
            if known[k]:
                floor[k] = floor[k] + min(max(height[k] - floor[k], -step), step)
        self.floor = np.array(floor)
        radius = s.body.wheel_radius_m
        z = ((floor[0] + radius - right[2]) + (floor[1] + radius - left[2])) / 2
        history = self._history
        history.append((t, x, y, z, roll, pitch, yaw))
        oldest = t - s.history_s
        while history and history[0][0] < oldest:
            history.pop(0)

    def _pose_floats(self, t: float):
        """The body origin (x, y, z) and its rotation (nine floats) at an earlier time,
        between the kept samples."""
        h = self._history
        if not h:
            return None
        if t <= h[0][0]:
            a = b = h[0]
        elif t >= h[-1][0]:
            a = b = h[-1]
        else:
            k = next(i for i in range(1, len(h)) if h[i][0] >= t)
            a, b = h[k - 1], h[k]
        w = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
        yaw = a[6] + w * math.remainder(b[6] - a[6], 2 * math.pi)
        return (a[1] + w * (b[1] - a[1]), a[2] + w * (b[2] - a[2]), a[3] + w * (b[3] - a[3]),
                _rotation(a[4] + w * (b[4] - a[4]), a[5] + w * (b[5] - a[5]), yaw))

    def _pose_at(self, t: float):
        """_pose_floats() as arrays: (origin [3], rotation [3, 3])."""
        pose = self._pose_floats(t)
        return None if pose is None else (np.array(pose[:3]), np.array(pose[3]).reshape(3, 3))

    def pose(self, offset_m=(0.0, 0.0, 0.0)):
        """The odometry: (position, (roll, pitch, yaw)) in the floor frame of the point at
        `offset_m` in the body (IMU) frame. The frame starts at the axle midpoint on the
        floor, x along the IMU's yaw zero, z up from the floor the wheels started on."""
        x, y, z, (r00, r01, r02, r10, r11, r12, r20, r21, r22), _, _ = self._origin_floats()
        a, b, c = (float(v) for v in offset_m)
        return (np.array([x + (r00 * a + r01 * b + r02 * c), y + (r10 * a + r11 * b + r12 * c),
                          z + (r20 * a + r21 * b + r22 * c)]), (self.roll, self.pitch, self.yaw))

    # Map ----------------------------------------------------------------

    def _slots(self, xy):
        i = np.floor(xy[..., 0] / self.s.cell_m).astype(np.int64)
        j = np.floor(xy[..., 1] / self.s.cell_m).astype(np.int64)
        return i, j, i % self.s.cells, j % self.s.cells

    def _lookup(self, xy, t):
        """(height, known) of the floor cells at points [n, 2]."""
        i, j, a, b = self._slots(np.asarray(xy))
        known = (self.key_i[a, b] == i) & (self.key_j[a, b] == j) & (t - self.seen[a, b] <= self.s.max_age_s)
        return self.height[a, b].astype(float), known

    def _floor_under(self, wheels, t):
        """(height, known) of the floor each wheel of `wheels` ((x, y) each) stands on: the
        lowest known cell from footprint_m behind the contact point to footprint_m ahead of
        it. What _lookup() gives for those points, read one number at a time."""
        s = self.s
        cell, n = s.cell_m, s.cells
        ahead_x, ahead_y = math.cos(self.yaw), math.sin(self.yaw)
        key_i, key_j, seen, height = self.key_i.item, self.key_j.item, self.seen.item, self.height.item
        heights, known = [], []
        for x, y in wheels:
            lowest, any_known = math.inf, False
            for offset in (-s.footprint_m, 0.0, s.footprint_m):
                i, j = math.floor((x + offset * ahead_x) / cell), math.floor((y + offset * ahead_y) / cell)
                a, b = i % n, j % n
                if key_i(a, b) == i and key_j(a, b) == j and t - seen(a, b) <= s.max_age_s:
                    any_known = True
                    lowest = min(lowest, height(a, b))
            heights.append(lowest)
            known.append(any_known)
        return heights, known

    def add_depth(self, t: float, depth_m: np.ndarray, fx: float, fy: float, cx: float, cy: float,
                  scale: float = 1.0) -> int:
        """One depth image taken at time t: depth along the view, 0 where there is none, in
        metres times `scale` (a D435's 16-bit image is millimetres: scale 0.001). Returns how
        many floor cells it refreshed."""
        s = self.s
        pose = self._pose_floats(t)
        if pose is None:
            return 0
        x, y, z, (r00, r01, r02, r10, r11, r12, r20, r21, r22) = pose
        # Only the pixels used are converted: this runs beside the control loop.
        image = np.asarray(depth_m)
        used = image[::s.stride, ::s.stride]
        key = used.shape + (fx, fy, cx, cy)
        w = self._work
        if w is None or w.key != key:
            v, u = np.mgrid[0:image.shape[0]:s.stride, 0:image.shape[1]:s.stride]
            rays = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u, dtype=float)], -1)
            # Into the body frame once: optical x, y, z -> body, scaled by the depth later.
            rays = (rays @ optical_to_body(s.mount).T).astype(np.float32)
            w = self._work = _Work(key, np.ascontiguousarray(rays.reshape(-1, 3).T), s.cells)
        depth, good, mask = w.depth, w.good, w.mask
        depth.reshape(used.shape)[...] = used
        if scale != 1.0:
            depth *= scale
        # Beyond max_range_m a point is too noisy for the map, but still shows a void.
        np.greater(depth, s.min_range_m, out=good)
        if not s.void_floor:
            np.less(depth, s.max_range_m, out=mask)
            good &= mask
        if not good.any():
            return 0
        # Every pixel through the mount and the body pose in one product, [3, 4] x [4, pixels]
        # (the depth times the ray is single precision, as the rays are; from there double).
        # The rows: the point's place along x and y in cells, counted from the first cell
        # the window reaches, and its height about the floor under the wheels (for the
        # squares' precision). Pixels out of range ride along and are dropped with the rest
        # below: one pass over all of them costs less than picking them out first.
        floor_right, floor_left = self.floor.tolist()
        reference = (floor_right + floor_left) / 2
        cell, n = s.cell_m, s.cells
        half = 0.5 * n * cell - cell
        centre_x, centre_y = x + s.window_ahead_m * r00, y + s.window_ahead_m * r10
        low_x, low_y = (centre_x - half) / cell, (centre_y - half) / cell
        first_i, first_j = math.floor(low_x), math.floor(low_y)
        mount = s.mount
        eye_x = r00 * mount.x_m + r01 * mount.y_m + r02 * mount.z_m + x
        eye_y = r10 * mount.x_m + r11 * mount.y_m + r12 * mount.z_m + y
        eye_z = r20 * mount.x_m + r21 * mount.y_m + r22 * mount.z_m + z
        transform = np.array(((r00 / cell, r01 / cell, r02 / cell, eye_x / cell - first_i),
                              (r10 / cell, r11 / cell, r12 / cell, eye_y / cell - first_j),
                              (r20, r21, r22, eye_z - reference)))
        out = w.out
        cell_x, cell_y, up = out
        with np.errstate(invalid="ignore", over="ignore"):      # a pixel may hold inf or nan: it is dropped below
            np.multiply(w.rays, depth, out=w.products)
            np.matmul(transform, w.points, out=out)
            if s.void_floor:
                np.less(up, s.band_m[0], out=mask)
                mask &= good
                void = np.flatnonzero(mask) if eye_z > reference else ()
                np.less(depth, s.max_range_m, out=mask)
                good &= mask
                if len(void):
                    # Where the ray would have met the floor, at the band's lower end.
                    part = (eye_z - reference) / ((eye_z - reference) - up.take(void))
                    for row, eye in ((cell_x, eye_x / cell - first_i), (cell_y, eye_y / cell - first_j)):
                        row[void] = eye + (row.take(void) - eye) * part
                    up[void] = (reference + s.band_m[0] + 0.01) - reference
                    good[void] = True
        # In the band of heights, and in the window: n - 2 cells wide, so the cells of the
        # points kept count 0 to n - 2 here and no two of them share a slot of the map.
        width = 2.0 * half / cell
        for row, low, high in ((up, s.band_m[0], s.band_m[1]), (cell_x, low_x - first_i, low_x - first_i + width),
                               (cell_y, low_y - first_j, low_y - first_j + width)):
            np.greater(row, low, out=mask)
            good &= mask
            np.less(row, high, out=mask)
            good &= mask
        kept = np.flatnonzero(good)
        if not len(kept):
            return 0
        cell_x, cell_y, up = cell_x.take(kept), cell_y.take(kept), up.take(kept)
        flat = cell_x.astype(np.intp)
        flat *= n
        flat += cell_y.astype(np.intp)
        bins = n * n
        count = np.bincount(flat, minlength=bins)
        total = np.bincount(flat, weights=up, minlength=bins)
        squares = np.bincount(flat, weights=up * up, minlength=bins)
        top = w.top
        top.fill(-math.inf)
        np.maximum.at(top, flat, up)
        # From the window's cells to the map's slots: slot a holds the cell first_i + (a - first_i) % n.
        ahead, across = w.wrapped[-first_i % n:][:n], w.wrapped[-first_j % n:][:n]
        cells = ((ahead * n)[:, None] + across).reshape(-1)
        hit = np.flatnonzero(count.take(cells) >= s.min_points)
        if not len(hit):
            return 0
        chosen = cells.take(hit)
        number = count.take(chosen)
        mean = total.take(chosen) / number
        deviation = np.sqrt(np.maximum(squares.take(chosen) / number - mean * mean, 0.0))
        # Never above the cell's highest point: half floor and half plank would overshoot.
        mean = (reference + np.minimum(mean + s.spread * deviation, top.take(chosen))).astype(np.float32)
        # The floor cell each slot now stands for.
        ci, cj = first_i + w.cell_row.take(chosen), first_j + w.cell_column.take(chosen)
        slot = hit
        height, seen = self.height.reshape(-1), self.seen.reshape(-1)
        candidate, candidate_seen = self.candidate.reshape(-1), self.candidate_seen.reshape(-1)
        key_i, key_j = self.key_i.reshape(-1), self.key_j.reshape(-1)
        held = (key_i.take(slot) == ci) & (key_j.take(slot) == cj)
        seen_before = seen.take(slot)
        same = held & (t - seen_before <= s.max_age_s)
        # A cell that is new, or that this image moves by more than confirm_m, waits for the
        # next image to say the same.
        agrees = (held & (t - candidate_seen.take(slot) <= s.confirm_s)
                  & (np.abs(candidate.take(slot) - mean) <= s.confirm_m))
        small = same & (np.abs(height.take(slot) - mean) <= s.confirm_m)
        accept = small | agrees
        candidate[slot] = mean
        candidate_seen[slot] = t
        # A slot that now stands for another floor cell forgets what it held.
        seen[slot] = np.where(held, seen_before, -1e9)
        key_i[slot], key_j[slot] = ci, cj
        slot, mean, same = slot[accept], mean[accept], same[accept]
        height[slot] = np.where(same, (1 - s.blend) * height.take(slot) + s.blend * mean, mean)
        seen[slot] = t
        self.images += 1
        self._kept = (cell_x, cell_y, up, cell, first_i, first_j, reference, (x, y, z), pose[3])
        self._points, self._fit = None, False
        return int(len(slot))

    @property
    def last_points(self):
        """The points [n, 3] of the last image that went into the map, in the floor frame
        (those in the map's band and window); None before the first. Put together when
        asked for: the map itself is built from them as they come out of add_depth, in
        cells and about the floor."""
        if self._points is None and self._kept is not None:
            cell_x, cell_y, up, cell, first_i, first_j, reference = self._kept[:7]
            self._points = np.stack([(cell_x + first_i) * cell, (cell_y + first_j) * cell, up + reference], 1)
        return self._points

    @property
    def _fit_input(self):
        """(last_points, the body origin [3] and rotation [3, 3] that image was placed with), or None."""
        if self._kept is None:
            return None
        return self.last_points, np.array(self._kept[7]), np.array(self._kept[8]).reshape(3, 3)

    @property
    def last_fit(self):
        """A plane through the floor points of the last image 0.6-1.6 m ahead: on a flat floor
        its slopes are the mount's pitch and roll errors and its offset the height error.
        (pitch, roll, offset, points), or None. Computed when asked for, not per image."""
        if self._fit is False:
            self._fit = self._floor_fit(self.last_points, self._kept[7], (self._kept[8][0], self._kept[8][3]))
        return self._fit

    def _floor_fit(self, points, origin, forward):
        norm = max(math.hypot(forward[0], forward[1]), 1e-9)
        ahead_x, ahead_y = forward[0] / norm, forward[1] / norm
        rel_x, rel_y = points[:, 0] - origin[0], points[:, 1] - origin[1]
        along, across = rel_x * ahead_x + rel_y * ahead_y, rel_y * ahead_x - rel_x * ahead_y
        z = points[:, 2] - float(np.mean(self.floor))
        use = (along > 0.6) & (along < 1.6) & (np.abs(across) < 0.4) & (np.abs(z) < 0.08)
        if use.sum() < 200:
            return None
        basis = np.stack([along[use], across[use], np.ones(int(use.sum()))], 1)
        (slope_x, slope_y, offset), *_ = np.linalg.lstsq(basis, z[use], rcond=None)
        # A camera that really looks further down than the mount says sees the floor rise ahead.
        return float(math.atan(slope_x)), float(math.atan(slope_y)), float(offset), int(use.sum())

    # The local map --------------------------------------------------------

    def local_map(self, t: float | None = None):
        """The map's window around the robot, for driving: (cells, corner). `cells` [n, n]
        is indexed [along x, along y] of the floor frame: -1 unknown, 0 free, 100 obstacle
        (Settings.step_m), 90 the edge of a drop (Settings.drop_m: an obstacle too, told
        apart); `corner` is the (x, y) of cell [0, 0]'s low corner."""
        s = self.s
        t = self.time if t is None else t
        n = s.cells
        key = (n, s.gap_m, s.cell_m, s.step_m, s.slope)
        if self._grid is None or self._grid[0] != key:
            steps = np.arange(n, dtype=np.int64)
            # The change of height that makes an obstacle of two cells, by how far apart they
            # are; none beyond gap_m (nor from n on: that is a cell with no known cell before it).
            gap = np.arange(2 * n)
            step = np.where((gap >= 1) & (gap <= int(round(s.gap_m / s.cell_m))) & (gap < n),
                            s.step_m + s.slope * s.cell_m * (gap - 1), np.inf)
            self._grid = (key, steps[:, None], np.broadcast_to(steps, (n - 1, n)), np.concatenate([steps, steps]), step)
        _, index, column, wrapped, step = self._grid
        x, y, _, r, _, _ = self._origin_floats()
        first_i = int(math.floor((x + s.window_ahead_m * r[0]) / s.cell_m)) - n // 2
        first_j = int(math.floor((y + s.window_ahead_m * r[3]) / s.cell_m)) - n // 2
        # Known, slot by slot: slot a stands for the window's cell first_i + (a - first_i) % n.
        known = ((self.key_i == (first_i + wrapped[-first_i % n:][:n])[:, None])
                 & (self.key_j == first_j + wrapped[-first_j % n:][:n]) & (t - self.seen <= s.max_age_s))
        # Then the slots in the window's order.
        slot = (wrapped[first_i % n:][:n] * n)[:, None] + wrapped[first_j % n:][:n]
        known, height = known.take(slot), self.height.take(slot)
        obstacle = np.zeros((n, n), dtype=bool)
        drop = np.zeros((n, n), dtype=bool)
        floor_right, floor_left = self.floor.tolist()
        deep = (floor_right + floor_left) / 2 - s.drop_m
        # Each known cell against the known cell before it along x, then along y, when no
        # more than gap_m lies between them (a handful of array operations per axis: this
        # runs on the robot's computer).
        for h, k, hit, fall in ((height, known, obstacle, drop), (height.T, known.T, obstacle.T, drop.T)):
            before = np.maximum.accumulate(np.where(k, index, -n), axis=0)[:-1]     # for rows 1..n-1; -n: none
            other = h[before, column]
            edge = k[1:] & (np.abs(h[1:] - other) > step.take(index[1:] - before))
            rows, columns = np.nonzero(edge)
            if not len(rows):
                continue
            first = before[rows, columns]
            hit[rows + 1, columns] = True
            hit[first, columns] = True
            down = np.minimum(h[rows + 1, columns], other[rows, columns]) < deep
            rows, columns, first = rows[down], columns[down], first[down]
            fall[rows + 1, columns] = True
            fall[first, columns] = True
        cells = np.where(drop, 90, np.where(obstacle, 100, np.where(known, 0, -1))).astype(np.int8)
        return cells, (float(first_i * s.cell_m), float(first_j * s.cell_m))

    def clear_ahead(self, local=None, max_m: float = 2.0) -> float:
        """How far the robot can drive straight on before its track (plus
        Settings.corridor_margin_m each side) meets an obstacle cell of `local` (a
        local_map() result; taken now when None): m from the wheels' contact line, max_m
        when nothing is in the way. Unknown floor does not count: the camera never sees
        the first 0.35 m."""
        return float(self.clear_fan((0.0,), local, max_m)[0])

    def clear_fan(self, angles_rad, local=None, max_m: float = 2.0, drops_only: bool = False) -> np.ndarray:
        """clear_ahead() along each of several headings, `angles_rad` to the left of the
        robot's own: what it would have free if it turned that far on the spot first.
        drops_only: the distance to the first edge of a drop, whatever stands before it."""
        s = self.s
        cells, corner = self.local_map() if local is None else local
        n, cell = s.cells, s.cell_m
        half = s.body.half_track_m + s.corridor_margin_m
        if self._fan is None or self._fan[0] != (max_m, half, cell, n):
            self._fan = ((max_m, half, cell, n), np.arange(0.5 * cell, max_m, 0.5 * cell),
                         np.linspace(-half, half, 2 * int(math.ceil(2 * half / cell)) + 1),
                         np.zeros((n + 2, n + 2), dtype=bool))
        _, along, across, padded = self._fan
        yaw = self.yaw + np.asarray(angles_rad, dtype=float)
        ahead_x, ahead_y = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
        # The corridors' points [angles, along, across], x and y apart, each to its cell from
        # the map's corner: -1 and n are a rim of free cells, where every point off the map
        # lands. (The sums stay in this order: standing square to the map, the points lie on
        # the cells' edges, and the rounding decides the side.)
        index = []
        for position, low, ahead, left in ((self.x, corner[0], ahead_x, -ahead_y), (self.y, corner[1], ahead_y, ahead_x)):
            p = (position + along * ahead)[:, :, None] + across * left[:, :, None]
            p -= low
            p /= cell
            np.clip(p, -1.0, n + 0.5, out=p)
            np.floor(p, out=p)
            index.append(p)
        flat, column = index
        flat *= n + 2
        flat += column
        flat = flat.astype(np.intp)
        flat += n + 3                                                       # the rim: one row, one column
        (np.equal if drops_only else np.greater_equal)(cells, 90, out=padded[1:-1, 1:-1])
        rows = padded.reshape(-1).take(flat).any(2)                         # [angles, along]
        first = np.argmax(rows, axis=1)
        return np.where(rows.any(1), along[first], float(max_m))

    # Output -------------------------------------------------------------

    def profile(self, t: float | None = None):
        """(heights [2, k], known [2, k]): right then left track, at the layout's distances ahead
        of each wheel along the heading, relative to the floor under that wheel; 0 where unknown."""
        t = self.time if t is None else t
        layout = self.s.layout
        wheels = self.wheel_points()
        heading = np.array([math.cos(self.yaw), math.sin(self.yaw)])
        distances = np.asarray(layout.distances_m)
        points = wheels[:, None, :] + distances[None, :, None] * heading[None, None, :]
        height, known = self._lookup(points.reshape(-1, 2), t)
        height = height.reshape(2, -1) - self.floor[:, None]
        known = known.reshape(2, -1)
        if self.s.shadow_m > 0.0 and not known.all():
            # Every cell along each track up to the last sample, for the obstacle's shadow.
            steps = np.arange(self.s.cell_m, distances[-1] + self.s.cell_m, self.s.cell_m)
            line = wheels[:, None, :] + steps[None, :, None] * heading[None, None, :]
            line_h, line_known = self._lookup(line.reshape(-1, 2), t)
            line_h = line_h.reshape(2, -1) - self.floor[:, None]
            line_known = line_known.reshape(2, -1)
            for w in range(2):
                for k in np.flatnonzero(~known[w]):
                    before = np.flatnonzero(line_known[w] & (steps < distances[k])
                                            & (steps >= distances[k] - self.s.shadow_m))
                    if len(before) and line_h[w, before[-1]] > self.s.obstacle_m:
                        height[w, k], known[w, k] = line_h[w, before[-1]], True
        return np.where(known, np.clip(height, *layout.clip_m), 0.0), known
