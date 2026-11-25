"""height_profile: where the robot is and what is around it, from the wheels, the IMU and the
depth camera. It commands nothing: it can run beside any controller.

Publishes, all from height_profile.py's one estimate:

  - `/odom` (nav_msgs/Odometry) and the `odom` -> `base_link` transform at `odom.publish_hz`:
    wheel odometry with the IMU's attitude. Needs no camera.
  - `/local_map` (nav_msgs/OccupancyGrid, in `odom`) and `/clear_ahead` (std_msgs/Float32, m
    of free straight driving) at `local_map.publish_hz`: the obstacles the camera has seen.
  - `/terrain_profile` (std_msgs/Float32MultiArray: the right track's heights, the left
    track's, then the same 2 x k values as known flags, 1 or 0) at `publish_hz`.
  - `~/diagnostics` twice a second.

`~/depth_preview` carries every few images at a quarter of the resolution (`preview.hz`,
`preview.stride`; 16UC1 millimetres, stamped as the image was used, the intrinsics of the
small image in frame_id), about 40 kB/s: light enough for policy_record.py's bag, and enough
for recordings/replay_profile.py to run height_profile.py again on what the camera saw.

Kept light, because on the Pi it shares the computer with the 300 Hz control loop: the two
300 Hz topics (joint states, IMU) are not given to the executor; a 50 Hz timer takes whatever
has queued and uses the newest, so they cost no wake-up per message. On the Pi 4 a depth
image costs about 8 ms, 15 times a second, and a state sample under 1 ms, 50 times.
"""

from __future__ import annotations

import math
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

from .height_profile import HeightProfile, Layout, Mount, Settings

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


class HeightProfileNode(Node):
    def __init__(self) -> None:
        super().__init__("height_profile")
        p = lambda name, default: self.declare_parameter(name, default).value
        cad = Mount()
        mount = Mount(x_m=p("mount.x_m", cad.x_m), y_m=p("mount.y_m", cad.y_m), z_m=p("mount.z_m", cad.z_m),
                      pitch_rad=p("mount.pitch_rad", cad.pitch_rad), roll_rad=p("mount.roll_rad", cad.roll_rad),
                      yaw_rad=p("mount.yaw_rad", cad.yaw_rad))
        layout = Layout(distances_m=tuple(p("layout.distances_m", list(Layout().distances_m))),
                        half_track_m=p("layout.half_track_m", Layout().half_track_m))
        defaults = Settings()
        self.profile = HeightProfile(Settings(
            layout=layout, mount=mount, cell_m=p("map.cell_m", defaults.cell_m),
            max_range_m=p("depth.max_range_m", defaults.max_range_m),
            min_range_m=p("depth.min_range_m", defaults.min_range_m),
            stride=p("depth.stride", defaults.stride), max_age_s=p("map.max_age_s", defaults.max_age_s),
            step_m=p("local_map.step_m", defaults.step_m), gap_m=p("local_map.gap_m", defaults.gap_m),
            slope=p("local_map.slope", defaults.slope),
            corridor_margin_m=p("local_map.corridor_margin_m", defaults.corridor_margin_m)))
        # Odometry: the pose of base_frame (base_in_imu_m: its origin in the IMU's frame, the
        # inverse of the URDF's imu_mount) in odom_frame.
        self.odom_frame, self.base_frame = p("odom.frame", "odom"), p("odom.base_frame", "base_link")
        self.base_in_imu = tuple(p("odom.base_in_imu_m", [0.027, 0.0, -0.070]))
        self.clear_max = p("local_map.clear_max_m", 2.0)
        self.clear_ahead = float("nan")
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
        self.publisher = self.create_publisher(Float32MultiArray, p("topics.profile", "/terrain_profile"), 5)
        self.diagnostics = self.create_publisher(DiagnosticArray, "~/diagnostics", 5)
        self.preview = self.create_publisher(Image, "~/depth_preview", 2)
        self.publish_every = max(1, round(STATE_HZ / p("publish_hz", 25.0)))
        odom_hz, map_hz = p("odom.publish_hz", 50.0), p("local_map.publish_hz", 5.0)
        self.odom_every = max(1, round(STATE_HZ / odom_hz)) if odom_hz > 0.0 else 0
        self.map_every = max(1, round(STATE_HZ / map_hz)) if map_hz > 0.0 else 0
        self.odom = self.create_publisher(Odometry, p("topics.odom", "/odom"), 10)
        self.tf = TransformBroadcaster(self) if p("odom.publish_tf", True) else None
        self.local_map = self.create_publisher(OccupancyGrid, p("topics.local_map", "/local_map"), 1)
        self.clear = self.create_publisher(Float32, p("topics.clear_ahead", "/clear_ahead"), 5)
        self.tick = 0
        self.create_timer(1.0 / STATE_HZ, self.on_timer)
        self.create_timer(0.5, self.on_diagnostics)
        self.get_logger().info(
            f"odometry {self.odom_frame} -> {self.base_frame}; local map and terrain profile from {depth_topic}: {len(layout.distances_m)} points per wheel track, "
            f"{layout.distances_m[0]:g}-{layout.distances_m[-1]:g} m ahead; camera {mount.x_m:g} m ahead of "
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
        if self.odom_every and self.tick % self.odom_every == 0:
            self.publish_odometry(joints.header.stamp, imu.angular_velocity)
        if self.map_every and self.tick % self.map_every == 0:
            self.publish_local_map(joints.header.stamp)
        if self.tick % self.publish_every == 0:
            heights, known = self.profile.profile()
            self.publisher.publish(Float32MultiArray(
                data=[*heights.reshape(-1).tolist(), *known.reshape(-1).astype(float).tolist()]))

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
        self.clear_ahead = self.profile.clear_ahead(local, self.clear_max)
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

    def on_info(self, msg: CameraInfo) -> None:
        self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def on_depth(self, msg: Image) -> None:
        if self.intrinsics is None or self.profile.time is None:
            return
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
        self.refreshed = self.profile.add_depth(stamp, depth, *self.intrinsics, scale=scale)
        self.process_ms = 1e3 * (time.perf_counter() - started)
        self.image_age_ms = 1e3 * age
        self.depth_stamps = [t for t in self.depth_stamps if t > stamp - 2.0] + [stamp]
        if stamp >= self.preview_next:
            self.preview_next = stamp + self.preview_period
            self.preview.publish(preview_image(depth, scale, self.intrinsics, self.preview_stride, stamp))

    def on_diagnostics(self) -> None:
        status = DiagnosticStatus(name="height_profile", hardware_id="d435")
        values = {"state": 1.0 if self.profile.time is not None else 0.0,
                  "depth_hz": max(len(self.depth_stamps) - 1, 0) / 2.0,
                  "image_age_ms": self.image_age_ms, "process_ms": self.process_ms,
                  "cells_refreshed": float(self.refreshed)}
        if self.profile.time is not None:
            position, angles = self.profile.pose(self.base_in_imu)
            values.update(odom_x_m=float(position[0]), odom_y_m=float(position[1]),
                          odom_yaw_deg=math.degrees(angles[2]), speed_m_s=float(self.profile.speed))
            if math.isfinite(self.clear_ahead):
                values["clear_ahead_m"] = self.clear_ahead
            heights, known = self.profile.profile()
            values.update(points_known=float(known.sum()), points=float(known.size),
                          highest_m=float(heights.max()), lowest_m=float(heights.min()))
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


def main() -> None:
    rclpy.init()
    node = HeightProfileNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.sampler.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
