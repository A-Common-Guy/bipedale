"""height_profile: where the robot is and what is around it, from the wheels, the IMU and the
depth camera. It commands nothing: it can run beside any controller.

Publishes, all from height_profile.py's one estimate:

  - `/odom` (nav_msgs/Odometry) and the `odom` -> `base_link` transform at `odom.publish_hz`:
    wheel odometry with the IMU's attitude. Needs no camera.
  - `/local_map` (nav_msgs/OccupancyGrid, in `odom`) and `/clear_ahead` (std_msgs/Float32, m
    of free straight driving) at `local_map.publish_hz`: the obstacles the camera has seen.
  - `/drive_hints` (std_msgs/Float32MultiArray) for joy_teleop's drive assist
    (sandro_bringup/assist.py reads it): [m to the nearest edge of a drop in the robot's
    track, the range (m) and bearing (rad to the left) of the thing to follow or NaN, NaN,
    then the free distance along several headings as pairs (rad to the left of the robot's
    heading, m)]. With the map, and again after every depth image for the target.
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
300 Hz topics (joint states, IMU) are not given to the executor; a 50 Hz timer takes whatever
has queued and uses the newest, so they cost no wake-up per message. On the Pi 4 a depth
image costs about 8 ms, 15 times a second, and a state sample under 1 ms, 50 times.
"""

from __future__ import annotations

import math
import os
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
from tf2_ros import TransformBroadcaster

from .follow import Follower
from .follow import Settings as FollowSettings
from .height_profile import HeightProfile, Mount, Settings

LEGS = ("right_motor_inner", "right_motor_outer", "left_motor_inner", "left_motor_outer")
STATE_HZ = 50.0     # joint states and IMU into the odometry; images are placed between samples
SAMPLED = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)


def stamp_s(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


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
            max_width_m=p("follow.max_width_m", follow.max_width_m), lost_s=p("follow.lost_s", follow.lost_s))
        ) if p("follow.enable", True) else None
        self.hints = None               # (drop ahead, the fan's distances), as last computed with the map
        # Odometry: the pose of base_frame (base_in_imu_m: its origin in the IMU's frame, the
        # inverse of the URDF's imu_mount) in odom_frame.
        self.odom_frame, self.base_frame = p("odom.frame", "odom"), p("odom.base_frame", "base_link")
        self.base_in_imu = tuple(p("odom.base_in_imu_m", [0.027, 0.0, -0.070]))
        self.clear_max = p("local_map.clear_max_m", 2.0)
        self.fan = [math.radians(v) for v in p("local_map.fan_deg", [-60.0, -45.0, -30.0, -15.0, 0.0,
                                                                     15.0, 30.0, 45.0, 60.0])]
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
        self.depth_stamps: list[float] = []
        self.refreshed = self.process_ms = self.image_age_ms = 0.0
        self.clock_warned = False

        # The fast topics: on a node of their own that no executor spins.
        # (Its own name: the launch file's name remapping is for this node only.)
        self.sampler = rclpy.create_node("height_profile_sampler", context=self.context,
                                         use_global_arguments=False)
        self.sampled = {
            "joints": (self.sampler.create_subscription(JointState, p("topics.joint_states", "/joint_states"),
                                                        lambda _: None, SAMPLED, raw=True), JointState),
            "imu": (self.sampler.create_subscription(Imu, p("topics.imu", "/imu_broadcaster/imu"),
                                                     lambda _: None, SAMPLED, raw=True), Imu)}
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
        subscription, kind = self.sampled[name]
        newest = None
        for _ in range(50):
            with subscription.handle:
                taken = subscription.handle.take_message(subscription.msg_type, subscription.raw)
            if taken is None:
                break
            newest = taken[0] if isinstance(taken, tuple) else taken
        if newest is not None:
            self.latest[name] = deserialize_message(newest, kind)
        return self.latest[name]

    def on_timer(self) -> None:
        started = time.perf_counter()
        self.load.tick()
        joints, imu = self.take_latest("joints"), self.take_latest("imu")
        if joints is None or imu is None:
            return
        try:
            index = {name: joints.name.index(name) for name in (*LEGS, "right_wheel", "left_wheel")}
        except ValueError:
            return
        q = imu.orientation
        if q.w == 0.0 and q.x == 0.0 and q.y == 0.0 and q.z == 0.0:
            return
        # Take the mounting roll out of the attitude: rotate by -offset about the body's x.
        half = -0.5 * self.imu_roll_offset
        c, s = math.cos(half), math.sin(half)
        attitude = (q.x * c + q.w * s, q.y * c + q.z * s, q.z * c - q.y * s, q.w * c - q.x * s)
        self.profile.update_state(
            stamp_s(joints.header.stamp), {name: joints.position[index[name]] for name in LEGS},
            (joints.velocity[index["right_wheel"]], joints.velocity[index["left_wheel"]]),
            attitude, imu.angular_velocity.y, imu.angular_velocity.z)
        self.tick += 1
        self.load.add("state", started)
        if self.odom_every and self.tick % self.odom_every == 0:
            started = time.perf_counter()
            self.publish_odometry(joints.header.stamp, imu.angular_velocity)
            self.load.add("odom", started)
        if self.map_every and self.tick % self.map_every == 0:
            started = time.perf_counter()
            self.publish_local_map(joints.header.stamp)
            self.load.add("map", started)

    def publish_odometry(self, stamp, rates) -> None:
        position, angles = self.profile.pose(self.base_in_imu)
        x, y, z, w = quaternion(*angles)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, self.odom_frame, self.base_frame
        pose = odom.pose.pose
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in position)
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = x, y, z, w
        # In the base frame: the axle midpoint's speed along the heading, the gyro's rates.
        odom.twist.twist.linear.x = float(self.profile.speed)
        odom.twist.twist.angular = rates
        self.odom.publish(odom)
        if self.tf is not None:
            transform = TransformStamped()
            transform.header, transform.child_frame_id = odom.header, self.base_frame
            t = transform.transform
            t.translation.x, t.translation.y, t.translation.z = (float(v) for v in position)
            t.rotation = pose.orientation
            self.tf.sendTransform(transform)

    def publish_local_map(self, stamp) -> None:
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
        grid.header.stamp, grid.header.frame_id = stamp, self.odom_frame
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
        distance, bearing = target if target is not None else (math.nan, math.nan)
        self.drive_hints.publish(Float32MultiArray(
            data=[drop, float(distance), float(bearing), *[v for pair in zip(self.fan, fan) for v in pair]]))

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
            self.follower.update(stamp, self.profile._fit_input[0], float(np.mean(self.profile.floor)),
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
                values.update(target_range_m=target[0], target_bearing_deg=math.degrees(target[1]))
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
