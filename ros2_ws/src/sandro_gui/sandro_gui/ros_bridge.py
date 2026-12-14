"""Everything the panel reads from and asks of the ROS graph.

Read side: topic rates (raw subscriptions, so counting costs no
deserialisation), joint states, IMU, gamepad, per-drive health from the
health broadcaster's DynamicJointState, the controllers' ~/diagnostics,
/rosout, and the perception node's world map while a browser shows it. The streams (`sampled` in gui.yaml) and the diagnostics are taken by
the ticker from a node no executor spins, so their messages wake nothing. Write side: only the controller manager's own services (load,
configure, switch, hardware lifecycle), parameter services and Trigger
services (E-stop, clear errors, a policy's arm_handover); the same calls
`ros2 control`, joy_teleop and joy_estop make. The panel publishes one
thing: the Drive page's on-screen sticks as /joy (touch.py), which joy_teleop
turns into commands as it does a gamepad's. What the actions do with the
service calls is in control.py.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time

import rclpy
import yaml
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import (
    ConfigureController, ListControllers, ListHardwareComponents, LoadController,
    SetHardwareComponentState, SwitchController)
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from lifecycle_msgs.msg import State
from rcl_interfaces.msg import Log, Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import DescribeParameters, GetParameters, ListParameters, SetParameters
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import Imu, JointState, Joy
from std_msgs.msg import Float32, Float32MultiArray, String
from std_srvs.srv import Trigger

from . import gamepad, worldmap
from .logbook import ERROR, INFO, WARN, Logbook

SENSOR_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
# Sampled topics queue between two ticker passes: 300 Hz for up to a third of a second.
SAMPLED_QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
# Diagnostics are read twice a second: only the newest message is kept.
NEWEST_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
DIAGNOSTICS_PERIOD_S = 0.2
RATES_PERIOD_S = 0.5
LATCHED_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
ROSOUT_QOS = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
ROS_LEVELS = {10: 10, 20: 20, 30: 30, 40: 40, 50: 50}
HIDDEN_NODES = ("_ros2cli", "sandro_gui", "launch_ros", "transform_listener_impl")
HEALTH_TYPE = "control_msgs/msg/DynamicJointState"
# The world map is read only while a browser asks for it: this long after the last
# request the subscription goes, and with it the transfer of every new map.
WORLD_MAP_KEEP_S = 10.0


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


def parameter_to_python(value: ParameterValue):
    t = value.type
    return {
        ParameterType.PARAMETER_BOOL: lambda: value.bool_value,
        ParameterType.PARAMETER_INTEGER: lambda: value.integer_value,
        ParameterType.PARAMETER_DOUBLE: lambda: value.double_value,
        ParameterType.PARAMETER_STRING: lambda: value.string_value,
        ParameterType.PARAMETER_BYTE_ARRAY: lambda: list(value.byte_array_value),
        ParameterType.PARAMETER_BOOL_ARRAY: lambda: list(value.bool_array_value),
        ParameterType.PARAMETER_INTEGER_ARRAY: lambda: list(value.integer_array_value),
        ParameterType.PARAMETER_DOUBLE_ARRAY: lambda: list(value.double_array_value),
        ParameterType.PARAMETER_STRING_ARRAY: lambda: list(value.string_array_value),
    }.get(t, lambda: None)()


TYPE_NAMES = {0: "unset", 1: "bool", 2: "int", 3: "double", 4: "string", 5: "bytes",
              6: "bool[]", 7: "int[]", 8: "double[]", 9: "string[]"}


def python_to_parameter(kind: int, value) -> ParameterValue:
    out = ParameterValue(type=kind)
    if kind == ParameterType.PARAMETER_BOOL:
        if not isinstance(value, bool):
            raise ValueError("expected true or false")
        out.bool_value = value
    elif kind == ParameterType.PARAMETER_INTEGER:
        if isinstance(value, bool) or not float(value).is_integer():
            raise ValueError("expected an integer")
        out.integer_value = int(value)
    elif kind == ParameterType.PARAMETER_DOUBLE:
        number = float(value)
        if not math.isfinite(number):
            raise ValueError("expected a finite number")
        out.double_value = number
    elif kind == ParameterType.PARAMETER_STRING:
        out.string_value = str(value)
    elif kind == ParameterType.PARAMETER_BOOL_ARRAY:
        out.bool_array_value = [bool(v) for v in value]
    elif kind == ParameterType.PARAMETER_INTEGER_ARRAY:
        out.integer_array_value = [int(v) for v in value]
    elif kind == ParameterType.PARAMETER_DOUBLE_ARRAY:
        out.double_array_value = [float(v) for v in value]
    elif kind == ParameterType.PARAMETER_STRING_ARRAY:
        out.string_array_value = [str(v) for v in value]
    else:
        raise ValueError(f"cannot set a {TYPE_NAMES.get(kind, kind)} parameter")
    return out


def nest(flat: dict) -> dict:
    """{'a.b': 1} -> {'a': {'b': 1}}, the layout of a ros__parameters file."""
    tree: dict = {}
    for key in sorted(flat):
        node = tree
        parts = key.split(".")
        for part in parts[:-1]:
            node = node.setdefault(part, {})
        node[parts[-1]] = flat[key]
    return tree


class _Topic:
    """Message count, rate and the latest serialized message of one topic."""

    __slots__ = ("count", "last", "rate", "raw", "_count")

    def __init__(self) -> None:
        self.count = self._count = 0
        self.last = self.raw = None
        self.rate = 0.0

    def update(self, dt: float) -> None:
        self.rate = (self.count - self._count) / dt
        self._count = self.count


def _take(subscription):
    """(raw bytes, message info) of the oldest queued message, or (None, None)."""
    with subscription.handle:
        taken = subscription.handle.take_message(subscription.msg_type, subscription.raw)
    if taken is None:
        return None, None
    if isinstance(taken, tuple):
        return taken[0], taken[1] if len(taken) > 1 else None
    return taken, None


def _lag(info, wall: float, gap: float, limit: float = 1.0) -> float:
    """How long ago the message with this info arrived, taken `gap` s after the take before.

    The middleware's reception time when it has one (Cyclone DDS reports the time of the
    take instead); otherwise the publication time, which cannot say more than `gap`.
    """
    if not isinstance(info, dict):
        return 0.0
    received, source = info.get("received_timestamp"), info.get("source_timestamp")
    lag = wall - received * 1e-9 if received else 0.0
    if source:
        lag = max(lag, min(wall - source * 1e-9, gap))
    return min(max(lag, 0.0), limit)


class RosBridge:
    def __init__(self, cfg: dict, logbook: Logbook, use_rosout=lambda: True) -> None:
        self.cfg = cfg
        self.log = logbook
        self.use_rosout = use_rosout
        robot = cfg.get("robot", {})
        if not rclpy.ok():
            rclpy.init()
        self.node = Node("sandro_gui")
        # No executor spins this node: the ticker takes its messages (sample()),
        # so the 300 Hz topics cost no executor wake-up per message.
        self.sampler = Node("sandro_gui_sampler")
        self.group = ReentrantCallbackGroup()
        manager = "/controller_manager"
        c = self.node.create_client
        self.cm = {
            "list": c(ListControllers, f"{manager}/list_controllers", callback_group=self.group),
            "hardware": c(ListHardwareComponents, f"{manager}/list_hardware_components",
                          callback_group=self.group),
            "switch": c(SwitchController, f"{manager}/switch_controller", callback_group=self.group),
            "load": c(LoadController, f"{manager}/load_controller", callback_group=self.group),
            "configure": c(ConfigureController, f"{manager}/configure_controller",
                           callback_group=self.group),
            "set_hardware": c(SetHardwareComponentState,
                              f"{manager}/set_hardware_component_state", callback_group=self.group),
        }
        self.estop_service = robot.get("estop_service", "/gim6010_estop/trigger")
        self.clear_service = robot.get("clear_errors_service", "/gim6010_estop/clear_errors")
        self._clients_lock = threading.Lock()
        self._triggers: dict[str, object] = {}
        self._trigger(self.estop_service)
        self._trigger(self.clear_service)
        self._param_clients: dict[tuple[str, str], object] = {}
        self.baseline: dict[str, dict] = {}
        self.param_types: dict[str, dict] = {}

        topics = cfg.get("topics", []) + cfg.get("legacy_topics", [])
        self.topics = {topic["name"]: topic for topic in topics}
        self.streams: dict[str, _Topic] = {name: _Topic() for name in self.topics}
        self.health_topics = [t["name"] for t in topics if t["type"] == HEALTH_TYPE]
        self._sampled: list[tuple[_Topic, object]] = []
        self._sample_lock = threading.Lock()
        self._sample_time = self._sampled_rates = self._diag_time = time.monotonic()
        self._dynamic_cache: tuple[float, dict] = (0.0, {})
        self.polled_controllers: list[dict] = []
        self.controllers_time = None
        self.polled_hardware: list[dict] = []
        self.active_controller = self.selected_policy = None
        self.assist: dict | None = None
        self._diag_raw: dict[str, tuple[bytes, float]] = {}
        self._diag_subs: dict[str, object] = {}
        self._rosout = None
        world = cfg.get("world_map", {})
        self.map_topic = world.get("topic", "/map")
        self.world = worldmap.WorldMap()
        self._map_sub = None
        self._map_wanted = -math.inf
        self.nodes: list[str] = []
        self._listing = self._listing_hw = 0.0

        self._joy_pub = None
        self._subscribe()
        self.node.create_timer(0.5, self._update_rates, callback_group=self.group)
        self.node.create_timer(1.0, self._poll_manager, callback_group=self.group)
        self.node.create_timer(2.0, self._poll_graph, callback_group=self.group)
        self._last_rates = time.monotonic()
        # One thread on purpose: every callback is short and service calls are
        # made from the HTTP threads; the multi-threaded executor spun a whole
        # Pi core while callbacks were in flight. The events executor ignores
        # callback groups: everything here runs serially on it anyway.
        self.executor = make_executor()
        self.executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, name="ros", daemon=True)
        self._thread.start()

    def _spin(self) -> None:
        try:
            self.executor.spin()
        except Exception as error:  # noqa: BLE001 - shutdown races
            if rclpy.ok():
                self.log.note(f"ROS executor stopped: {error}", ERROR)

    def shutdown(self) -> None:
        # The spin thread must be out of rcl before the node and context go:
        # tearing them down under it aborts the process (and dumps core).
        self.executor.shutdown(timeout_sec=1.0)
        self._thread.join(timeout=2.0)
        with self._sample_lock:
            self._sampled = []
            self._diag_fixed, self._diag_subs = {}, {}
            self.sampler.destroy_node()
        self.node.destroy_node()
        rclpy.try_shutdown()

    def publish_joy(self, axes: list[float], buttons: list[int]) -> None:
        """The Drive page's sticks as a gamepad's message (touch.py), on the topic joy_node uses."""
        if self._joy_pub is None:
            self._joy_pub = self.node.create_publisher(Joy, "/joy", 10)
        msg = Joy()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "touch"
        msg.axes = [float(a) for a in axes]
        msg.buttons = [int(b) for b in buttons]
        self._joy_pub.publish(msg)

    # Subscriptions ------------------------------------------------------

    def _subscribe(self) -> None:
        # Raw: only counted and the bytes kept; the snapshots deserialize the
        # latest message, 20 times a second.
        sub = self.node.create_subscription
        for name, topic in self.topics.items():
            kind, stream = get_message(topic["type"]), self.streams[name]
            if topic.get("sampled"):
                self._sampled.append((stream, self.sampler.create_subscription(
                    kind, name, lambda _: None, SAMPLED_QOS, raw=True)))
                continue
            qos = LATCHED_QOS if topic.get("latched") else SENSOR_QOS
            sub(kind, name, lambda raw, stream=stream: self._on_raw(stream, raw), qos,
                callback_group=self.group, raw=True)
        # The perception node's diagnostics (sandro_perception), when the camera or the odometry runs.
        self._diag_fixed = {"height_profile": self._diagnostics_subscription("height_profile")}
        sub(String, "/teleop/active_controller",
            lambda m: setattr(self, "active_controller", m.data or None), LATCHED_QOS,
            callback_group=self.group)
        sub(String, "/teleop/selected_policy",
            lambda m: setattr(self, "selected_policy", m.data or None), LATCHED_QOS,
            callback_group=self.group)
        sub(String, "/teleop/assist", self._on_assist, LATCHED_QOS, callback_group=self.group)

    def _on_assist(self, message: String) -> None:
        """joy_teleop's drive assist: its mode and what it is doing to the command."""
        try:
            assist = json.loads(message.data)
        except ValueError:
            return
        if isinstance(assist, dict):
            self.assist = assist

    def drive_hints(self) -> dict:
        """/drive_hints (sandro_perception, for joy_teleop's assist): the free distance along
        several headings as [rad to the left, m] pairs, the distance to the nearest drop in
        the track, and the thing to follow: [range m, bearing rad, speed away m/s, s since
        it was last seen]."""
        message, _ = self._latest("/drive_hints", Float32MultiArray, 1.0)
        if message is None or len(message.data) < 7 or len(message.data) % 2 == 0:
            return {"clear_fan": None, "drop_ahead": None, "follow_target": None}
        values = [float(v) for v in message.data]
        target = values[1:5] if all(math.isfinite(v) for v in values[1:5]) else None
        return {"clear_fan": [[a, d] for a, d in zip(values[5::2], values[6::2])],
                "drop_ahead": values[0] if math.isfinite(values[0]) else None, "follow_target": target}

    @staticmethod
    def _on_raw(stream: _Topic, raw: bytes) -> None:
        stream.count += 1
        stream.last = time.monotonic()
        stream.raw = raw

    def _diagnostics_subscription(self, name: str):
        return self.sampler.create_subscription(
            DiagnosticArray, f"/{name}/diagnostics", lambda _: None, NEWEST_QOS, raw=True)

    def sample(self) -> None:
        """Take every queued message of the sampled topics; the ticker calls it at its fast rate."""
        with self._sample_lock:
            now, wall = time.monotonic(), time.time()
            gap, self._sample_time = now - self._sample_time, now
            for stream, subscription in self._sampled:
                latest = info = None
                for _ in range(1000):
                    try:
                        raw, meta = _take(subscription)
                    except Exception:  # noqa: BLE001 - a broken take is no message
                        break
                    if raw is None:
                        break
                    stream.count += 1
                    latest, info = raw, meta
                if latest is None:
                    continue
                stream.raw = latest
                # The age of the newest message, not of this pass.
                stream.last = now - _lag(info, wall, gap)
            # Right after the take, so a rate counts every message that has arrived.
            if now - self._sampled_rates >= RATES_PERIOD_S:
                for stream, _ in self._sampled:
                    stream.update(now - self._sampled_rates)
                self._sampled_rates = now
            if now - self._diag_time >= DIAGNOSTICS_PERIOD_S:
                self._take_diagnostics(now, wall)

    def _take_diagnostics(self, now: float, wall: float) -> None:
        """The newest diagnostics message of each controller; call with the sample lock held."""
        gap, self._diag_time = now - self._diag_time, now
        for name, subscription in (*self._diag_fixed.items(), *self._diag_subs.items()):
            try:
                raw, info = _take(subscription)
            except Exception:  # noqa: BLE001 - a broken take is no message
                continue
            if raw is not None:
                self._diag_raw[name] = (raw, now - _lag(info, wall, gap, 10.0))

    def _sync_rosout(self) -> None:
        want = self.use_rosout()
        if want and self._rosout is None:
            self._rosout = self.node.create_subscription(Log, "/rosout", self._on_rosout,
                                                         ROSOUT_QOS, callback_group=self.group)
        elif not want and self._rosout is not None:
            self.node.destroy_subscription(self._rosout)
            self._rosout = None

    def _sync_map(self, now: float) -> None:
        """Subscribe to the world map while a browser shows it; called twice a second.

        The topic is latched: a new subscription gets the map as it is now. Without a
        publisher (the perception node stopped) the map held is of no use any more.
        """
        want = now - self._map_wanted < WORLD_MAP_KEEP_S
        if want and self._map_sub is None:
            self._map_sub = self.node.create_subscription(
                OccupancyGrid, self.map_topic, self._on_map, LATCHED_QOS, callback_group=self.group)
        elif not want and self._map_sub is not None:
            self.node.destroy_subscription(self._map_sub)
            self._map_sub = None
            self.world.clear()
        elif want and self.world.held and self.node.count_publishers(self.map_topic) == 0:
            self.world.clear()

    def _on_map(self, message: OccupancyGrid) -> None:
        info = message.info
        self.world.update(message.header.frame_id, info.resolution, info.width, info.height,
                          (info.origin.position.x, info.origin.position.y), message.data)

    def world_map(self, since: int | None = None) -> dict:
        """/map for the page's World view (GET /api/worldmap, every 2 s while it is on
        screen): the map as local_map() gives one, with its revision and without the cells
        when the browser has that revision; where the robot is in it and how the odom
        frame lies in it, from the perception node's diagnostics."""
        first = self._map_sub is None
        self._map_wanted = time.monotonic()
        if first:
            # The first request starts the subscription: the latched map is there shortly.
            self.world.wait(1.2)
        pose, correction = worldmap.pose(self._diagnostic_values("height_profile"))
        return {"map": self.world.answer(since), "pose": pose, "correction": correction}

    def map_pose(self) -> dict | None:
        """The robot in the map frame, as fresh as /odom: the odometry moved by the
        perception node's map -> odom correction (a slow thing, from its diagnostics).
        None without one of the two. For the path follower (pathdrive.py)."""
        odom = self.odometry()
        pose, correction = worldmap.pose(self._diagnostic_values("height_profile"))
        if odom is None or correction is None:
            return None
        x, y, yaw = worldmap.to_map(correction, odom["x"], odom["y"], odom["yaw"])
        return {"x": x, "y": y, "yaw": yaw, "age_s": odom["age_s"], "localized": pose["localized"]}

    def _diagnostic_values(self, name: str, max_age: float = 2.0) -> dict | None:
        """The numbers of a node's newest diagnostics message, or None when absent or old."""
        raw, stamp = self._diag_raw.get(name, (None, 0.0))
        if raw is None or time.monotonic() - stamp > max_age:
            return None
        try:
            message = deserialize_message(raw, DiagnosticArray)
        except Exception:  # noqa: BLE001 - a malformed message is no data
            return None
        values = {}
        for status in message.status[:1]:
            for item in status.values:
                try:
                    values[item.key] = float(item.value)
                except ValueError:
                    pass
        return values

    def _latest(self, name: str, kind, max_age: float = 1.0):
        """(message, age) of a topic's latest message, or (None, age) when absent or old."""
        stream = self.streams.get(name)
        if stream is None or stream.raw is None:
            return None, None
        age = time.monotonic() - stream.last
        if age > max_age:
            return None, age
        try:
            return deserialize_message(stream.raw, kind), age
        except Exception:  # noqa: BLE001 - a malformed message is no data
            return None, age

    def odometry(self) -> dict | None:
        """/odom (sandro_perception): base_link in the odom frame, its speed and yaw rate."""
        message, age = self._latest("/odom", Odometry, 1.0)
        if message is None:
            return None
        p, q, twist = message.pose.pose.position, message.pose.pose.orientation, message.twist.twist
        return {"age_s": age, "x": p.x, "y": p.y, "z": p.z,
                "yaw": math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)),
                "speed": twist.linear.x, "yaw_rate": twist.angular.z}

    def clear_ahead(self) -> float | None:
        """/clear_ahead: m of straight driving before the track meets an obstacle."""
        message, _ = self._latest("/clear_ahead", Float32, 1.0)
        return None if message is None or not math.isfinite(message.data) else float(message.data)

    def local_map(self) -> dict | None:
        """/local_map for the page's map view: the cells as text, a row per y from the
        origin up, a character per x: ' ' not seen, '.' free, '#' obstacle, 'v' the edge of a
        drop. The browser
        asks for it a few times a second while the map is on screen (GET /api/map)."""
        message, age = self._latest("/local_map", OccupancyGrid, 3.0)
        if message is None:
            return None
        info = message.info
        cells = worldmap.encode(message.data, info.width, info.height)
        if cells is None:
            return None
        return {"age_s": age, "frame": message.header.frame_id, "resolution": info.resolution,
                "width": info.width, "height": info.height,
                "origin": [info.origin.position.x, info.origin.position.y], "cells": cells}

    def _health_stream(self) -> str | None:
        """The health topic that has the freshest message (the new broadcaster, or the old one)."""
        fresh = [(self.streams[n].last, n) for n in self.health_topics
                 if self.streams[n].last is not None]
        return max(fresh)[1] if fresh else None

    def dynamic(self) -> dict:
        """Drive and IMU health as {joint or sensor: {interface: value}}, parsed at most at 5 Hz."""
        stamp, parsed = self._dynamic_cache
        if time.monotonic() - stamp < 0.2:
            return parsed
        name = self._health_stream()
        msg, _ = self._latest(name, DynamicJointState, 2.0) if name else (None, None)
        parsed = {}
        if msg is not None:
            for i, joint in enumerate(msg.joint_names):
                values = msg.interface_values[i]
                parsed[joint] = dict(zip(values.interface_names, values.values))
        self._dynamic_cache = (time.monotonic(), parsed)
        return parsed

    def _on_rosout(self, msg: Log) -> None:
        if msg.name in (self.node.get_name(), self.sampler.get_name()) or not self.use_rosout():
            return
        stamp = msg.stamp.sec + msg.stamp.nanosec * 1e-9
        self.log.add(ROS_LEVELS.get(msg.level, INFO), msg.name, msg.msg, origin="rosout",
                     stamp=stamp or None)

    def _update_rates(self) -> None:
        """The rates of the topics the executor delivers; sample() has those of the sampled ones."""
        now = time.monotonic()
        self._sync_map(now)
        dt = now - self._last_rates
        self._last_rates = now
        if dt <= 0:
            return
        sampled = {id(stream) for stream, _ in self._sampled}
        for stream in self.streams.values():
            if id(stream) not in sampled:
                stream.update(dt)
        # No ticker pass for a while: nothing is being counted.
        with self._sample_lock:
            if now - self._sampled_rates > 3 * RATES_PERIOD_S:
                for stream, _ in self._sampled:
                    stream.update(now - self._sampled_rates)
                self._sampled_rates = now

    # Polling ------------------------------------------------------------

    def _poll_manager(self) -> None:
        if not self.cm["list"].service_is_ready():
            self.polled_controllers, self.polled_hardware = [], []
            self._forget_diagnostics(set())
            return
        now = time.monotonic()
        # A call the manager never answers (it went away) must not stop the polling.
        if now - self._listing > 3.0:
            self._listing = now
            self.cm["list"].call_async(ListControllers.Request()).add_done_callback(self._on_listed)
        if now - self._listing_hw > 3.0 and self.cm["hardware"].service_is_ready():
            self._listing_hw = now
            self.cm["hardware"].call_async(ListHardwareComponents.Request()).add_done_callback(
                self._on_hardware)

    def _forget_diagnostics(self, keep: set[str]) -> None:
        with self._sample_lock:
            for name in [n for n in self._diag_subs if n not in keep]:
                self.sampler.destroy_subscription(self._diag_subs.pop(name))
                self._diag_raw.pop(name, None)

    def _on_listed(self, future) -> None:
        self._listing = 0.0
        try:
            listed = future.result().controller
        except Exception:  # noqa: BLE001 - manager going away
            return
        self.polled_controllers = [{
            "name": c.name, "type": c.type, "state": c.state,
            "claimed": list(c.claimed_interfaces),
            "owns_commands": c.state == "active" and len(c.claimed_interfaces) > 0,
        } for c in listed]
        self.controllers_time = time.monotonic()
        self._forget_diagnostics({c.name for c in listed})
        with self._sample_lock:
            for c in listed:
                if c.name not in self._diag_subs and "broadcaster" not in c.type.lower():
                    self._diag_subs[c.name] = self._diagnostics_subscription(c.name)

    def _on_hardware(self, future) -> None:
        self._listing_hw = 0.0
        try:
            components = future.result().component
        except Exception:  # noqa: BLE001
            return
        self.polled_hardware = [{
            "name": h.name, "type": h.type, "plugin": h.plugin_name,
            "state": h.state.label, "state_id": h.state.id,
            "command_interfaces": len(h.command_interfaces),
            "claimed": sum(1 for i in h.command_interfaces if i.is_claimed),
        } for h in components]

    def _poll_graph(self) -> None:
        self._sync_rosout()
        try:
            names = self.node.get_node_names_and_namespaces()
        except Exception:  # noqa: BLE001
            return
        self.nodes = sorted({(ns.rstrip("/") + "/" + n) for n, ns in names
                             if not any(h in n for h in HIDDEN_NODES)})
        present = set(self.nodes)
        with self._clients_lock:
            for key in [k for k in self._param_clients if k[0] not in present]:
                self.node.destroy_client(self._param_clients.pop(key))

    # Snapshots ----------------------------------------------------------

    def fast(self) -> dict:
        now = time.monotonic()
        rates = {name: {"hz": round(s.rate, 1), "age_s": None if s.last is None else now - s.last,
                        "count": s.count} for name, s in self.streams.items()}
        # How old the newest sample is at the driver (sandro_hardware's feedback_age and
        # imu/age); absent in simulation, where the message age is all there is.
        dynamic = self.dynamic()
        joints = {}
        msg, joints_age = self._latest("/joint_states", JointState)
        if msg is not None:
            for i, name in enumerate(msg.name):
                joints[name] = {
                    "position": msg.position[i] if i < len(msg.position) else math.nan,
                    "velocity": msg.velocity[i] if i < len(msg.velocity) else math.nan,
                    "effort": msg.effort[i] if i < len(msg.effort) else math.nan,
                    "sensor_age_s": dynamic.get(name, {}).get("feedback_age")}
        imu = None
        msg, imu_age = self._latest("/imu_broadcaster/imu", Imu)
        if msg is not None:
            o, g, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
            imu = {"q": (o.x, o.y, o.z, o.w), "gyro": (g.x, g.y, g.z), "accel": (a.x, a.y, a.z)}
        msg, joy_age = self._latest("/joy", Joy)
        joy = gamepad.from_joy(msg.axes, msg.buttons) if msg is not None else None
        msg, _ = self._latest("/cmd_vel", TwistStamped)
        command = None
        if msg is not None:
            command = {"forward": msg.twist.linear.x, "yaw": msg.twist.angular.z,
                       "height_rate": msg.twist.linear.z, "roll": msg.twist.angular.x}
        return {"joints": joints, "joints_age_s": joints_age if joints else None,
                "imu": imu, "imu_age_s": imu_age if imu else None,
                "imu_sensor_age_s": dynamic.get("imu", {}).get("age") if imu else None,
                "joy": joy, "joy_age_s": joy_age if joy else None, "rates": rates,
                "odom": self.odometry(), "clear_ahead": self.clear_ahead(),
                **self.drive_hints(), "assist": self.assist,
                "cmd_vel": command}

    def slow(self) -> dict:
        now = time.monotonic()
        dynamic = self.dynamic()
        health = self._health_stream()
        with self._sample_lock:
            self._take_diagnostics(now, time.time())
        diagnostics = {}
        for name, (raw, stamp) in list(self._diag_raw.items()):
            if now - stamp > 2.0:
                continue
            try:
                msg = deserialize_message(raw, DiagnosticArray)
            except Exception:  # noqa: BLE001
                continue
            for status in msg.status[:1]:
                values = {}
                for item in status.values:
                    try:
                        values[item.key] = float(item.value)
                    except ValueError:
                        values[item.key] = item.value
                diagnostics[name] = {"level": int.from_bytes(status.level, "little")
                                     if isinstance(status.level, bytes) else int(status.level),
                                     "message": status.message, "values": values,
                                     "age_s": now - stamp}
        manager = self.cm["list"].service_is_ready()
        return {"manager": manager, "controllers": self.polled_controllers if manager else [],
                "hardware": self.polled_hardware if manager else [], "dynamic": dynamic,
                "dynamic_topic": health,
                "dynamic_age_s": None if health is None else now - self.streams[health].last,
                "diagnostics": diagnostics, "nodes": self.nodes,
                "teleop": {"active": self.active_controller, "selected": self.selected_policy},
                "estop_available": self._trigger(self.estop_service).service_is_ready()}

    # Manager calls (from HTTP threads; control.py sequences them) -------

    def _call(self, client, request, timeout: float = 5.0, wait: float | None = None):
        wait = min(2.0, timeout) if wait is None else wait
        if not client.service_is_ready() and (wait <= 0 or not client.wait_for_service(
                timeout_sec=wait)):
            raise RuntimeError(f"{client.srv_name} is not available")
        future = client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            client.remove_pending_request(future)
            raise TimeoutError(f"{client.srv_name} did not answer within {timeout:.0f} s")
        return future.result()

    def _trigger(self, service: str):
        with self._clients_lock:
            client = self._triggers.get(service)
            if client is None:
                client = self._triggers[service] = self.node.create_client(
                    Trigger, service, callback_group=self.group)
            return client

    def controllers(self, timeout: float = 5.0) -> dict:
        return {c.name: {"name": c.name, "type": c.type, "state": c.state,
                         "claimed": list(c.claimed_interfaces)}
                for c in self._call(self.cm["list"], ListControllers.Request(), timeout).controller}

    def hardware_states(self, timeout: float = 5.0) -> dict:
        response = self._call(self.cm["hardware"], ListHardwareComponents.Request(), timeout)
        return {h.name: h.state.label for h in response.component}

    def switch(self, activate: list[str], deactivate: list[str], strict: bool = True,
               timeout: float = 5.0) -> None:
        request = SwitchController.Request()
        request.activate_controllers = activate
        request.deactivate_controllers = deactivate
        request.strictness = (SwitchController.Request.STRICT if strict
                              else SwitchController.Request.BEST_EFFORT)
        request.timeout = Duration(seconds=2.0).to_msg()
        if not self._call(self.cm["switch"], request, timeout).ok:
            raise RuntimeError("the controller manager refused the switch (its log says why)")

    def load(self, name: str) -> None:
        if not self._call(self.cm["load"], LoadController.Request(name=name), 15.0).ok:
            raise RuntimeError(f"could not load {name}")

    def configure(self, name: str) -> None:
        if not self._call(self.cm["configure"], ConfigureController.Request(name=name), 15.0).ok:
            raise RuntimeError(f"could not configure {name}")

    def set_hardware(self, name: str, active: bool) -> str:
        request = SetHardwareComponentState.Request()
        request.name = name
        request.target_state = (State(id=State.PRIMARY_STATE_ACTIVE, label="active") if active
                                else State(id=State.PRIMARY_STATE_INACTIVE, label="inactive"))
        response = self._call(self.cm["set_hardware"], request, 10.0)
        if not response.ok:
            raise RuntimeError(f"{name} stays {response.state.label}")
        return response.state.label

    def trigger(self, service: str, timeout: float = 3.0, wait: float = 1.0) -> tuple[bool, str]:
        response = self._call(self._trigger(service), Trigger.Request(), timeout, wait)
        return response.success, response.message

    # Parameters ---------------------------------------------------------

    def _param_client(self, node: str, kind, service: str):
        key = (node, service)
        with self._clients_lock:
            if key not in self._param_clients:
                self._param_clients[key] = self.node.create_client(
                    kind, f"{node}/{service}", callback_group=self.group)
            return self._param_clients[key]

    def parameters(self, node: str) -> list[dict]:
        names = list(self._call(self._param_client(node, ListParameters, "list_parameters"),
                                ListParameters.Request(depth=0)).result.names)
        names = sorted(n for n in names if n not in ("use_sim_time", "qos_overrides")
                       and not n.startswith("qos_overrides."))
        values = self._call(self._param_client(node, GetParameters, "get_parameters"),
                            GetParameters.Request(names=names)).values
        described = self._call(self._param_client(node, DescribeParameters, "describe_parameters"),
                               DescribeParameters.Request(names=names)).descriptors
        rows, types = [], {}
        baseline = self.baseline.setdefault(node, {})
        for name, value, descriptor in zip(names, values, described):
            python = parameter_to_python(value)
            types[name] = value.type
            baseline.setdefault(name, python)
            ranges = list(descriptor.floating_point_range) or list(descriptor.integer_range)
            rows.append({
                "name": name, "type": TYPE_NAMES.get(value.type, str(value.type)),
                "value": python, "baseline": baseline[name], "read_only": descriptor.read_only,
                "description": descriptor.description,
                "range": [ranges[0].from_value, ranges[0].to_value] if ranges else None,
            })
        self.param_types[node] = types
        return rows

    def set_parameter(self, node: str, name: str, value) -> tuple[bool, str]:
        kind = self.param_types.get(node, {}).get(name)
        if kind is None:
            self.parameters(node)
            kind = self.param_types.get(node, {}).get(name)
        if kind is None:
            return False, f"{node} has no parameter {name}"
        try:
            parameter = Parameter(name=name, value=python_to_parameter(kind, value))
        except (TypeError, ValueError) as error:
            return False, str(error)
        result = self._call(self._param_client(node, SetParameters, "set_parameters"),
                            SetParameters.Request(parameters=[parameter])).results[0]
        if result.successful:
            self.log.note(f"{node} {name} = {value}")
        else:
            self.log.note(f"{node} refused {name} = {value}: {result.reason}", WARN)
        return result.successful, result.reason

    def changed_yaml(self) -> str:
        """The parameters changed in this run, as a file for extra_params or the overrides."""
        out = {}
        for node, baseline in self.baseline.items():
            changed = {}
            try:
                rows = self.parameters(node)
            except Exception:  # noqa: BLE001 - node gone
                continue
            for row in rows:
                if row["value"] != baseline.get(row["name"]):
                    changed[row["name"]] = row["value"]
            if changed:
                out[node.strip("/").split("/")[-1]] = {"ros__parameters": nest(changed)}
        if not out:
            return "# no parameter changed since the launch started\n"
        return ("# Parameters changed from the panel; merge into "
                "sandro_bringup/config/sandro_real_overrides.yaml to keep them.\n"
                + yaml.safe_dump(out, sort_keys=False, default_flow_style=None))

    def new_run(self) -> None:
        """A launch started: its nodes' baselines and clients are those of the new run."""
        self.baseline.clear()
        self.param_types.clear()
        keep = {self.estop_service, self.clear_service}
        with self._clients_lock:
            for client in self._param_clients.values():
                self.node.destroy_client(client)
            self._param_clients.clear()
            for service in [s for s in self._triggers if s not in keep]:
                self.node.destroy_client(self._triggers.pop(service))
