"""height_profile: where the robot is and what is around it, from the wheels, the IMU and the
depth camera. It commands nothing: it can run beside any controller.

Publishes, all from height_profile.py's one estimate:

  - `/odom` (nav_msgs/Odometry) and the `odom` -> `base_link` transform at `odom.publish_hz`:
    wheel odometry with the IMU's attitude. Needs no camera.
  - `/local_map` (nav_msgs/OccupancyGrid, in `odom`) and `/clear_ahead` (std_msgs/Float32, m
    of free straight driving) at `local_map.publish_hz`: the obstacles the camera has seen.
  - `/drive_hints` (std_msgs/Float32MultiArray) for joy_teleop's drive assist
    (sandro_bringup/assist.py reads it): [m to the nearest edge of a drop in the robot's
    track; the thing to follow: its range (m), bearing (rad to the left), the speed at
    which it moves away (m/s) and how long ago it was last seen (s), or four NaN; then the
    free distance along several headings as pairs (rad to the left of the robot's heading,
    m; 180 degrees is straight back)]. With the map, and again after every depth image
    for the target.
  - `~/diagnostics` twice a second, with where this node's time goes (`load_*_pct` of one
    core per part, `cpu_pct` of the whole process, `tick_hz` and `tick_gap_ms` of its
    50 Hz state timer).

`~/depth_preview` carries every few images at a quarter of the resolution (`preview.hz`,
`preview.stride`; 16UC1 millimetres, stamped as the image was used, the intrinsics of the
small image in frame_id), about 40 kB/s: light enough for policy_record.py's bag, and enough
for recordings/replay_profile.py to run height_profile.py again on what the camera saw.

The terrain profile for the policies (`/terrain_profile`) is no longer published: the
library still computes it (`HeightProfile.profile()`, for sandro_rl's evaluator and the
replay tool), the robot does not.

Kept light, because on the Pi it shares the computer with the 300 Hz control loop: the two
300 Hz topics (joint states, IMU) are not given to the executor; a 50 Hz timer takes the
newest of each from a queue of one, so they cost no wake-up per message, and reads only the
fields it uses out of the serialized message. The messages published 25 times a second are
built once and refilled. On an idle Pi 4 a depth image costs about 5 ms, 15 times a second,
and a state sample about 0.3 ms, 50 times (beside the running robot roughly twice that).
"""

from __future__ import annotations

import math
import os
import struct
import time

import numpy as np
import rclpy
from array import array

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState
from std_msgs.msg import Float32, Float32MultiArray
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster

from .follow import Follower
from .follow import Settings as FollowSettings
from .height_profile import HeightProfile, Mount, Settings

LEGS = ("right_motor_inner", "right_motor_outer", "left_motor_inner", "left_motor_outer")
WHEELS = ("right_wheel", "left_wheel")
STATE_HZ = 50.0     # joint states and IMU into the odometry; images are placed between samples
# A queue of one: the middleware keeps the newest sample, one take a tick hands it over.
SAMPLED = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)


def stamp_s(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


# The two fast messages, read from their serialized bytes (plain CDR after a 4-byte header:
# every value aligned to its own size, counted from the end of that header). Decoding them
# into message objects costs the Pi 0.2 ms a tick, mostly for the fields not used here: the
# covariances, the efforts. Each returns None for an encoding it does not know, and the node
# checks the first message of each topic against rclpy's own decoding.

def read_joint_state(raw):
    """(sec, nanosec, names, positions, velocities) of a serialized sensor_msgs/JointState."""
    if raw[0] != 0 or raw[1] > 1:
        return None
    e = "<" if raw[1] else ">"
    sec, nanosec, length = struct.unpack_from(e + "iII", raw, 4)
    at = 16 + length                                 # past the frame_id
    at += -(at - 4) % 4
    (count,) = struct.unpack_from(e + "I", raw, at)
    at += 4
    names = []
    for _ in range(count):
        at += -(at - 4) % 4
        (length,) = struct.unpack_from(e + "I", raw, at)
        names.append(raw[at + 4:at + 3 + length].decode())
        at += 4 + length
    arrays = []
    for _ in range(2):
        at += -(at - 4) % 4
        (count,) = struct.unpack_from(e + "I", raw, at)
        at += 4
        if count:
            at += -(at - 4) % 8
        arrays.append(struct.unpack_from(f"{e}{count}d", raw, at))
        at += 8 * count
    return sec, nanosec, names, arrays[0], arrays[1]


def read_imu(raw):
    """(sec, nanosec, orientation (x, y, z, w), angular velocity (x, y, z)) of a serialized
    sensor_msgs/Imu."""
    if raw[0] != 0 or raw[1] > 1:
        return None
    e = "<" if raw[1] else ">"
    sec, nanosec, length = struct.unpack_from(e + "iII", raw, 4)
    at = 16 + length
    at += -(at - 4) % 8
    # The orientation, its covariance (9), the angular velocity.
    return sec, nanosec, struct.unpack_from(e + "4d", raw, at), struct.unpack_from(e + "3d", raw, at + 104)


def joint_state_values(msg: JointState):
    """What read_joint_state() gives, from the message."""
    return msg.header.stamp.sec, msg.header.stamp.nanosec, list(msg.name), tuple(msg.position), tuple(msg.velocity)


def imu_values(msg: Imu):
    """What read_imu() gives, from the message."""
    q, w = msg.orientation, msg.angular_velocity
    return msg.header.stamp.sec, msg.header.stamp.nanosec, (q.x, q.y, q.z, q.w), (w.x, w.y, w.z)


def quaternion(roll: float, pitch: float, yaw: float):
    """(x, y, z, w) of ZYX angles."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2),
                              math.sin(pitch / 2), math.cos(yaw / 2), math.sin(yaw / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def depth_image(msg: Image):
    """(array, metres per unit) of a 16UC1 (millimetres) or 32FC1 (metres) image, without
    copying it; (None, 0) for anything else."""
    if msg.encoding in ("16UC1", "mono16"):
        raw = np.frombuffer(msg.data, dtype=np.dtype(np.uint16).newbyteorder(">" if msg.is_bigendian else "<"))
        return raw.reshape(msg.height, msg.step // 2)[:, :msg.width], 1e-3
    if msg.encoding == "32FC1":
        raw = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
        return np.nan_to_num(raw, nan=0.0, posinf=0.0, neginf=0.0), 1.0
    return None, 0.0


def preview_image(depth, scale: float, intrinsics, stride: int, stamp: float) -> Image:
    """Every stride-th pixel of a depth image as 16UC1 millimetres, stamped `stamp`, with the
    small image's intrinsics in frame_id ("fx fy cx cy")."""
    small = np.asarray(depth)[::stride, ::stride]
    small = np.clip(np.rint(small * (scale * 1e3)), 0, 65535).astype("<u2")
    fx, fy, cx, cy = (v / stride for v in intrinsics)
    msg = Image(height=small.shape[0], width=small.shape[1], encoding="16UC1", is_bigendian=0,
                step=2 * small.shape[1], data=small.tobytes())
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = int((stamp - int(stamp)) * 1e9)
    msg.header.frame_id = f"{fx:.4f} {fy:.4f} {cx:.4f} {cy:.4f}"
    return msg


class Load:
    """Where the node's time goes: per part, the time spent since the last report."""

    def __init__(self) -> None:
        self.spent: dict[str, float] = {}
        self.since, self.cpu = time.perf_counter(), time.process_time()
        self.ticks, self.last_tick, self.gap = 0, None, 0.0

    def add(self, part: str, started: float) -> None:
        self.spent[part] = self.spent.get(part, 0.0) + time.perf_counter() - started

    def tick(self) -> None:
        now = time.perf_counter()
        if self.last_tick is not None:
            self.gap = max(self.gap, now - self.last_tick)
        self.last_tick, self.ticks = now, self.ticks + 1

    def report(self) -> dict:
        now, cpu = time.perf_counter(), time.process_time()
        elapsed = max(now - self.since, 1e-6)
        values = {f"load_{part}_pct": 100.0 * spent / elapsed for part, spent in self.spent.items()}
        # Every thread of the process, the middleware's included: what is not in the parts
        # above is receiving and decoding messages.
        values.update(cpu_pct=100.0 * (cpu - self.cpu) / elapsed, tick_hz=self.ticks / elapsed,
                      tick_gap_ms=1e3 * self.gap)
        self.spent = dict.fromkeys(self.spent, 0.0)
        self.since, self.cpu, self.ticks, self.gap = now, cpu, 0, 0.0
        return values


class HeightProfileNode(Node):
    def __init__(self) -> None:
        super().__init__("height_profile")
        p = lambda name, default: self.declare_parameter(name, default).value
        cad = Mount()
        mount = Mount(x_m=p("mount.x_m", cad.x_m), y_m=p("mount.y_m", cad.y_m), z_m=p("mount.z_m", cad.z_m),
                      pitch_rad=p("mount.pitch_rad", cad.pitch_rad), roll_rad=p("mount.roll_rad", cad.roll_rad),
                      yaw_rad=p("mount.yaw_rad", cad.yaw_rad))
        defaults = Settings()
        self.profile = HeightProfile(Settings(
            mount=mount, cell_m=p("map.cell_m", defaults.cell_m),
            max_range_m=p("depth.max_range_m", defaults.max_range_m),
            min_range_m=p("depth.min_range_m", defaults.min_range_m),
            stride=p("depth.stride", defaults.stride), max_age_s=p("map.max_age_s", defaults.max_age_s),
            step_m=p("local_map.step_m", defaults.step_m), gap_m=p("local_map.gap_m", defaults.gap_m),
            slope=p("local_map.slope", defaults.slope),
            corridor_margin_m=p("local_map.corridor_margin_m", defaults.corridor_margin_m),
            drop_m=p("local_map.drop_m", defaults.drop_m), void_floor=p("local_map.void_floor", defaults.void_floor)))
        # Something to follow (follow.py): what stands in front of the robot, kept track of.
        follow = FollowSettings()
        self.follower = Follower(FollowSettings(
            gate_far_m=p("follow.gate_far_m", follow.gate_far_m), gate_half_m=p("follow.gate_half_m", follow.gate_half_m),
            max_width_m=p("follow.max_width_m", follow.max_width_m), search_s=p("follow.search_s", follow.search_s))
        ) if p("follow.enable", True) else None
        self.hints = None               # (drop ahead, the fan's distances), as last computed with the map
        # Odometry: the pose of base_frame (base_in_imu_m: its origin in the IMU's frame, the
        # inverse of the URDF's imu_mount) in odom_frame.
        self.odom_frame, self.base_frame = p("odom.frame", "odom"), p("odom.base_frame", "base_link")
        self.base_in_imu = tuple(p("odom.base_in_imu_m", [0.027, 0.0, -0.070]))
        self.clear_max = p("local_map.clear_max_m", 2.0)
        self.fan = [math.radians(v) for v in p("local_map.fan_deg", [-60.0, -45.0, -30.0, -15.0, 0.0,
                                                                     15.0, 30.0, 45.0, 60.0, 180.0])]
        if 0.0 not in self.fan:
            self.fan.append(0.0)
        self.load = Load()
        self.clear_ahead = float("nan")
        self.map_counts: dict = {}
        # The IMU's roll when the body is level, as tasks.roll.imu_offset_rad of the controllers.
        self.imu_roll_offset = p("imu.roll_offset_rad", 0.0)
        preview_hz = p("preview.hz", 3.0)
        self.preview_period = 1.0 / preview_hz if preview_hz > 0.0 else math.inf
        self.preview_stride = max(1, int(p("preview.stride", 4)))
        self.preview_next = 0.0
        self.intrinsics = None
        self.latest = {"joints": None, "imu": None}
        self.names, self.index = None, None             # the joint states' order, and where the six used are
        self.depth_stamps: list[float] = []
        self.refreshed = self.process_ms = self.image_age_ms = 0.0
        self.clock_warned = False

        # The fast topics: on a node of their own that no executor spins.
        # (Its own name: the launch file's name remapping is for this node only.)
        self.sampler = rclpy.create_node("height_profile_sampler", context=self.context,
                                         use_global_arguments=False)
        self.sampled = {
            "joints": (self.sampler.create_subscription(JointState, p("topics.joint_states", "/joint_states"),
                                                        lambda _: None, SAMPLED, raw=True),
                       JointState, read_joint_state, joint_state_values),
            "imu": (self.sampler.create_subscription(Imu, p("topics.imu", "/imu_broadcaster/imu"),
                                                     lambda _: None, SAMPLED, raw=True), Imu, read_imu, imu_values)}
        self.read_raw = {"joints": None, "imu": None}   # None: to be checked on the first message
        depth_topic = p("topics.depth", "/camera/camera/depth/image_rect_raw")
        self.create_subscription(Image, depth_topic, self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, p("topics.camera_info", "/camera/camera/depth/camera_info"),
                                 self.on_info, qos_profile_sensor_data)
        self.diagnostics = self.create_publisher(DiagnosticArray, "~/diagnostics", 5)
        self.preview = self.create_publisher(Image, "~/depth_preview", 2)
        odom_hz, map_hz = p("odom.publish_hz", 25.0), p("local_map.publish_hz", 5.0)
        self.odom_every = max(1, round(STATE_HZ / odom_hz)) if odom_hz > 0.0 else 0
        self.map_every = max(1, round(STATE_HZ / map_hz)) if map_hz > 0.0 else 0
        self.odom = self.create_publisher(Odometry, p("topics.odom", "/odom"), 10)
        self.tf = TransformBroadcaster(self) if p("odom.publish_tf", True) else None
        # Built once, refilled for each publication: making an Odometry (two 6 x 6
        # covariances) and a TransformStamped costs the Pi as much as publishing them.
        self.odom_message = Odometry()
        self.odom_message.header.frame_id, self.odom_message.child_frame_id = self.odom_frame, self.base_frame
        self.transform = TransformStamped()
        self.transform.header.frame_id, self.transform.child_frame_id = self.odom_frame, self.base_frame
        self.tf_message = TFMessage(transforms=[self.transform])
        self.local_map = self.create_publisher(OccupancyGrid, p("topics.local_map", "/local_map"), 1)
        self.clear = self.create_publisher(Float32, p("topics.clear_ahead", "/clear_ahead"), 5)
        self.drive_hints = self.create_publisher(Float32MultiArray, p("topics.drive_hints", "/drive_hints"), 5)
        self.tick = 0
        self.create_timer(1.0 / STATE_HZ, self.on_timer)
        self.create_timer(0.5, self.on_diagnostics)
        self.get_logger().info(
            f"odometry {self.odom_frame} -> {self.base_frame}; local map from {depth_topic}; camera {mount.x_m:g} m ahead of "
            f"the IMU, pitched {math.degrees(mount.pitch_rad):.1f} deg down")

    def take_latest(self, name: str):
        """The newest sample of a fast topic as its values (read_joint_state, read_imu); the
        last one again when none has come since."""
        subscription, kind, read, values_of = self.sampled[name]
        with subscription.handle:
            taken = subscription.handle.take_message(subscription.msg_type, subscription.raw)
        if taken is None:
            return self.latest[name]
        raw = taken[0] if isinstance(taken, tuple) else taken
        values = None
        if self.read_raw[name] is not False:
            try:
                values = read(raw)
            except (struct.error, IndexError, UnicodeDecodeError):
                values = None
            if self.read_raw[name] is None:
                # The first message: the bytes must read as rclpy decodes them, or rclpy does it.
                self.read_raw[name] = values is not None and values == values_of(deserialize_message(raw, kind))
                if not self.read_raw[name]:
                    self.get_logger().warn(f"{kind.__name__} messages are not in the encoding expected: decoding "
                                           "them with rclpy (0.1 ms more per message)")
                    values = None
        if values is None:
            values = values_of(deserialize_message(raw, kind))
        self.latest[name] = values
        return values

    def on_timer(self) -> None:
        started = time.perf_counter()
        self.load.tick()
        joints, imu = self.take_latest("joints"), self.take_latest("imu")
        if joints is None or imu is None:
            return
        sec, nanosec, names, position, velocity = joints
        if names != self.names:
            self.names = names
            try:
                self.index = [names.index(name) for name in (*LEGS, *WHEELS)]
            except ValueError:
                self.index = None
        if self.index is None:
            return
        _, _, (qx, qy, qz, qw), rates = imu
        if qw == 0.0 and qx == 0.0 and qy == 0.0 and qz == 0.0:
            return
        # Take the mounting roll out of the attitude: rotate by -offset about the body's x.
        half = -0.5 * self.imu_roll_offset
        c, s = math.cos(half), math.sin(half)
        attitude = (qx * c + qw * s, qy * c + qz * s, qz * c - qy * s, qw * c - qx * s)
        inner_r, outer_r, inner_l, outer_l, right, left = self.index
        self.profile.update_state(
            sec + nanosec * 1e-9,
            {LEGS[0]: position[inner_r], LEGS[1]: position[outer_r], LEGS[2]: position[inner_l], LEGS[3]: position[outer_l]},
            (velocity[right], velocity[left]), attitude, rates[1], rates[2])
        self.tick += 1
        self.load.add("state", started)
        if self.odom_every and self.tick % self.odom_every == 0:
            started = time.perf_counter()
            self.publish_odometry(sec, nanosec, rates)
            self.load.add("odom", started)
        if self.map_every and self.tick % self.map_every == 0:
            started = time.perf_counter()
            self.publish_local_map(sec, nanosec)
            self.load.add("map", started)

    def publish_odometry(self, sec: int, nanosec: int, rates) -> None:
        position, (roll, pitch, yaw) = self.profile.pose(self.base_in_imu)
        x, y, z = position.tolist()
        odom = self.odom_message
        odom.header.stamp.sec, odom.header.stamp.nanosec = sec, nanosec
        pose = odom.pose.pose
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        o = pose.orientation
        o.x, o.y, o.z, o.w = quaternion(roll, pitch, yaw)
        # In the base frame: the axle midpoint's speed along the heading, the gyro's rates.
        twist = odom.twist.twist
        twist.linear.x = float(self.profile.speed)
        twist.angular.x, twist.angular.y, twist.angular.z = rates
        self.odom.publish(odom)
        if self.tf is not None:
            transform = self.transform
            transform.header.stamp = odom.header.stamp
            t = transform.transform
            t.translation.x, t.translation.y, t.translation.z = x, y, z
            t.rotation = o
            self.tf.pub_tf.publish(self.tf_message)

    def publish_local_map(self, sec: int, nanosec: int) -> None:
        local = self.profile.local_map()
        cells, corner = local
        fan = self.profile.clear_fan(self.fan, local, self.clear_max)
        self.clear_ahead = float(fan[self.fan.index(0.0)])
        drop = float(self.profile.clear_fan((0.0,), local, self.clear_max, drops_only=True)[0])
        self.hints = (drop, [float(v) for v in fan])
        self.publish_hints()
        self.map_counts = {"cells_known": float((cells >= 0).sum()), "cells_obstacle": float((cells == 100).sum()), "cells_drop": float((cells == 90).sum()),
                           "cells": float(cells.size)}
        self.map_counts["drop_ahead_m"] = drop
        self.clear.publish(Float32(data=self.clear_ahead))
        if self.local_map.get_subscription_count() == 0:
            return
        grid = OccupancyGrid()
        grid.header.stamp.sec, grid.header.stamp.nanosec, grid.header.frame_id = sec, nanosec, self.odom_frame
        grid.info.resolution = float(self.profile.s.cell_m)
        grid.info.width, grid.info.height = cells.shape
        grid.info.origin.position.x, grid.info.origin.position.y = corner
        # The floor under the wheels, for a viewer that draws the map in 3D.
        grid.info.origin.position.z = float(np.mean(self.profile.floor))
        grid.info.origin.orientation.w = 1.0
        # Row-major with x along a row: the transpose of cells[along x, along y].
        grid.data = array("b", np.ascontiguousarray(cells.T).tobytes())
        self.local_map.publish(grid)

    def publish_hints(self) -> None:
        if self.hints is None or self.profile.time is None:
            return
        drop, fan = self.hints
        target = self.follower.target(self.profile.time, self.profile.x, self.profile.y, self.profile.yaw) \
            if self.follower is not None else None
        told = [float(v) for v in target] if target is not None else [math.nan] * 4
        self.drive_hints.publish(Float32MultiArray(
            data=[drop, *told, *[v for pair in zip(self.fan, fan) for v in pair]]))

    def on_info(self, msg: CameraInfo) -> None:
        self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def on_depth(self, msg: Image) -> None:
        if self.intrinsics is None or self.profile.time is None:
            return
        entered = time.perf_counter()
        depth, scale = depth_image(msg)
        if depth is None:
            self.get_logger().error(f"depth encoding {msg.encoding} is not 16UC1 or 32FC1", once=True)
            return
        stamp = stamp_s(msg.header.stamp)
        age = self.profile.time - stamp
        if not -0.2 < age < 0.5:
            # The camera's clock is not the controller manager's: assume a usual latency.
            if not self.clock_warned:
                self.clock_warned = True
                self.get_logger().warn(f"depth stamps are {age:+.2f} s from the joint states': using "
                                       "arrival time minus 50 ms")
            stamp, age = self.profile.time - 0.05, 0.05
        started = time.perf_counter()
        images = self.profile.images
        self.refreshed = self.profile.add_depth(stamp, depth, *self.intrinsics, scale=scale)
        if self.follower is not None and self.profile.images != images:
            # The points this image put into the map: the target's are among them.
            self.follower.update(stamp, self.profile.last_points, float(np.mean(self.profile.floor)),
                                 self.profile.x, self.profile.y, self.profile.yaw)
            self.publish_hints()
        self.process_ms = 1e3 * (time.perf_counter() - started)
        self.image_age_ms = 1e3 * age
        self.depth_stamps = [t for t in self.depth_stamps if t > stamp - 2.0] + [stamp]
        if stamp >= self.preview_next:
            self.preview_next = stamp + self.preview_period
            self.preview.publish(preview_image(depth, scale, self.intrinsics, self.preview_stride, stamp))
        self.load.add("depth", entered)

    def on_diagnostics(self) -> None:
        status = DiagnosticStatus(name="height_profile", hardware_id="d435")
        values = {"state": 1.0 if self.profile.time is not None else 0.0,
                  "depth_hz": max(len(self.depth_stamps) - 1, 0) / 2.0,
                  "image_age_ms": self.image_age_ms, "process_ms": self.process_ms,
                  "cells_refreshed": float(self.refreshed)}
        values.update(self.load.report())
        if self.profile.time is not None:
            position, angles = self.profile.pose(self.base_in_imu)
            values.update(odom_x_m=float(position[0]), odom_y_m=float(position[1]),
                          odom_yaw_deg=math.degrees(angles[2]), speed_m_s=float(self.profile.speed))
            if math.isfinite(self.clear_ahead):
                values["clear_ahead_m"] = self.clear_ahead
            target = self.follower.target(self.profile.time, self.profile.x, self.profile.y, self.profile.yaw) \
                if self.follower is not None else None
            if target is not None:
                values.update(target_range_m=target[0], target_bearing_deg=math.degrees(target[1]),
                              target_speed_m_s=target[2], target_age_s=target[3])
            values.update(self.map_counts)
        fit = self.profile.last_fit
        if fit is not None:
            # Standing on a flat floor these are the mount's errors: add floor_pitch_deg to
            # mount.pitch_rad (in radians) to zero it.
            values.update(floor_pitch_deg=math.degrees(fit[0]), floor_roll_deg=math.degrees(fit[1]),
                          floor_offset_mm=1e3 * fit[2])
        fresh = values["depth_hz"] > 5.0
        status.level = DiagnosticStatus.OK if fresh else DiagnosticStatus.WARN
        status.message = "running" if fresh else "no depth images: odometry only"
        status.values = [KeyValue(key=k, value=f"{v:.4g}") for k, v in values.items()]
        message = DiagnosticArray(status=[status])
        message.header.stamp = self.get_clock().now().to_msg()
        self.diagnostics.publish(message)


def make_executor():
    """The executor this node spins on. rclpy's default one rebuilds its wait set on every
    wake-up, about 1 ms of a Raspberry Pi 4 core each: measured there, a node like this
    one costs 2 to 7 times less on the events executor (rclpy.experimental, Jazzy 7.1.4
    on). SANDRO_EXECUTOR=single in the environment takes the default one back; so does an
    rclpy without it."""
    if os.environ.get("SANDRO_EXECUTOR", "events") != "single":
        try:
            from rclpy.experimental import EventsExecutor
            return EventsExecutor()
        except ImportError:
            pass
    from rclpy.executors import SingleThreadedExecutor
    return SingleThreadedExecutor()


def main() -> None:
    rclpy.init()
    node = HeightProfileNode()
    try:
        rclpy.spin(node, executor=make_executor())
    except KeyboardInterrupt:
        pass
    finally:
        node.sampler.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
