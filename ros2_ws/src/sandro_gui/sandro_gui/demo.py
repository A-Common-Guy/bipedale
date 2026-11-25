"""Synthetic sources with the real interfaces, for working on the panel without a robot.

`ros2 run sandro_gui sandro_gui --demo` (or `python3 -m sandro_gui.main --demo`
from the package directory, no ROS needed) serves the full UI with a robot
that stands, sways and answers every action. It follows the real stack: the
drives come up configured but inactive with the chosen controller loaded
inactive, an E-stop latches the drives and leaves the hardware
unconfigured, and the actions run the same sequences (control.py) against a
fake controller manager. lqr_balancer falls over 15 s after it starts, to
show a fallen controller and its Restart.
"""

from __future__ import annotations

import math
import random
import threading
import time
from pathlib import Path

import yaml

from . import gamepad
from .errors import Busy
from .launcher import LaunchSettings, build_command
from .logbook import INFO, WARN, Logbook

STAND = {"right_motor_inner": 0.411, "right_motor_outer": 0.217, "right_wheel": 0.0,
         "left_motor_inner": 0.215, "left_motor_outer": 0.413, "left_wheel": 0.0}
NODES = {1: "right_motor_inner", 2: "right_motor_outer", 3: "right_wheel",
         5: "left_motor_inner", 4: "left_motor_outer", 6: "left_wheel"}
SYSTEM, IMU = "SandroSystem", "SandroImu"
# Broadcasters that read the drives, so the drives' read error stops them.
DRIVE_BROADCASTERS = ("joint_state_broadcaster", "health_broadcaster")
BROADCASTERS = ("joint_state_broadcaster", "imu_broadcaster", "health_broadcaster")
FALLS_AFTER_S = {"lqr_balancer": 15.0}


def _flatten(tree: dict, prefix: str = "") -> dict:
    out = {}
    for key, value in tree.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            out.update(_flatten(value, name + "."))
        else:
            out[name] = value
    return out


class Robot:
    """The shared fake state every demo source reads."""

    def __init__(self) -> None:
        self.t0 = time.monotonic()
        self.lock = threading.RLock()
        self.running = False
        self.hardware: dict[str, str] = {}
        self.controllers: dict[str, str] = {}
        self.started: dict[str, float] = {}
        self.latched = False

    def t(self) -> float:
        return time.monotonic() - self.t0

    @property
    def armed(self) -> bool:
        return self.hardware.get(SYSTEM) == "active"

    def owning(self) -> list[str]:
        return [n for n, s in self.controllers.items() if s == "active" and "broadcaster" not in n]

    def fallen(self, name: str) -> bool:
        after = FALLS_AFTER_S.get(name)
        return after is not None and name in self.started and \
            time.monotonic() - self.started[name] > after

    def latch(self) -> None:
        """What the drives' E-stop does to the stack: read error, hardware unconfigured."""
        with self.lock:
            self.latched = True
            if not self.running or SYSTEM not in self.hardware:
                return
            self.hardware[SYSTEM] = "unconfigured"
            for name in self.owning() + [b for b in DRIVE_BROADCASTERS if b in self.controllers]:
                self.controllers[name] = "inactive"

    def joints(self) -> dict:
        t = self.t()
        moving = self.armed and any(not self.fallen(n) for n in self.owning())
        sway = 0.12 * math.sin(0.5 * t) if moving else 0.0
        out = {}
        for name, base in STAND.items():
            if name.endswith("wheel"):
                out[name] = 1.2 * math.sin(0.25 * t) if moving else 0.0
            else:
                out[name] = base + sway
        return out

    def imu(self) -> dict:
        t = self.t()
        pitch = 0.03 * math.sin(1.3 * t) + 0.004 * random.random()
        roll = 0.01 * math.sin(0.7 * t)
        yaw = 0.05 * t
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        q = (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
             cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)
        gyro = (0.007 * math.cos(0.7 * t), 0.039 * math.cos(1.3 * t), 0.05)
        accel = (-9.81 * math.sin(pitch), 9.81 * math.sin(roll), 9.81 * math.cos(pitch))
        return {"q": q, "gyro": gyro, "accel": accel}


class DemoLauncher:
    def __init__(self, robot: Robot, log: Logbook, settings: LaunchSettings,
                 partners: dict[str, list[str]]) -> None:
        self.robot, self.log, self.settings = robot, log, settings
        self.partners = partners
        self.run = None
        self.state = "stopped"
        self.last_exit = None
        self._listeners = []

    def on_start(self, callback) -> None:
        self._listeners.append(callback)

    def status(self) -> dict:
        run = dict(self.run, uptime_s=time.time() - self.run["started"]) if self.run else None
        return {"state": self.state, "run": run, "external": [], "last_exit": self.last_exit}

    def mark_ready(self) -> None:
        if self.state == "starting":
            self.state = "running"
            self.log.note(f"stack ready after {time.time() - self.run['started']:.0f} s")

    def start(self, request: dict) -> dict:
        if self.run:
            raise Busy("a launch is already running; stop it first")
        command = build_command(request, self.settings)
        self.run = {"pid": 4242, "pgid": 4242, "log": time.strftime("run-%Y%m%d-%H%M%S.log"),
                    "started": time.time(), "request": request, "command": " ".join(command),
                    "died": []}
        self.state = "starting"
        self.log.note("started: " + " ".join(command))
        for callback in self._listeners:
            callback()

        def boot():
            imu_only = request.get("mode") == "imu" and request.get("hardware") != "mujoco"
            simulation = request.get("hardware") == "mujoco"
            for line in ["[INFO] [launch]: All log files can be found below /root/.ros/log",
                         "[INFO] [robot_state_publisher-1]: process started with pid [101]",
                         "[INFO] [gim6010_estop-2]: process started with pid [102]",
                         "[INFO] [ros2_control_node-3]: process started with pid [103]"]:
                self.log.add_line(line)
                time.sleep(0.4)
            robot = self.robot
            with robot.lock:
                robot.running, robot.latched = True, False
                robot.hardware = {IMU: "active"} if imu_only else \
                    {SYSTEM: "active" if simulation else "inactive", IMU: "active"}
            self.log.add_line("[ros2_control_node-3] [INFO] [1789812592.26] [resource_manager]: "
                              f"Successful 'configure' of hardware '{SYSTEM}'")
            time.sleep(0.8)
            with robot.lock:
                for name in (("imu_broadcaster", "joint_state_broadcaster") if imu_only
                             else BROADCASTERS):
                    robot.controllers[name] = "active"
            self.log.add_line("[spawner-5] [INFO] [1789812593.1] [spawner_imu_broadcaster]: "
                              "Configured and activated imu_broadcaster")
            controller = request.get("controller", "none")
            if controller != "none" and not imu_only:
                time.sleep(0.8)
                with robot.lock:
                    robot.controllers[controller] = "active" if simulation else "inactive"
                    if simulation:
                        robot.started[controller] = time.monotonic()
                    for partner in self.partners.get(controller, []):
                        robot.controllers.setdefault(partner, "inactive")
                self.log.add_line(f"[spawner-6] [INFO] [1789812594.0] [spawner_{controller}]: "
                                  f"Configured {controller}" + ("" if simulation else
                                                                 " (inactive)"))
            self.log.add_line("[ros2_control_node-3] [WARN] [1789812594.0] [GIM6010System]: "
                              "right_wheel (node 3): MIT position bias 0.031 rad corrected")

        threading.Thread(target=boot, daemon=True).start()
        return self.status()

    def stop(self) -> dict:
        if not self.run:
            return self.status()
        self.state = "stopping"
        self.log.note("stopping launch (SIGINT to process group 4242)", WARN)

        def down():
            time.sleep(1.5)
            self.log.add_line("[ros2_control_node-3] [INFO] [1789812600.0] [GIM6010System]: "
                              "drives idle, deadman off")
            with self.robot.lock:
                self.robot.running = False
                self.robot.hardware, self.robot.controllers = {}, {}
            self.last_exit = {"code": 0, "at": time.time(), "log": self.run["log"],
                              "command": self.run["command"]}
            self.run, self.state = None, "stopped"
            self.log.note("launch exited with code 0", INFO)

        threading.Thread(target=down, daemon=True).start()
        return self.status()

    def runs_list(self) -> list[dict]:
        return [{"name": "run-20261108-171203.log", "bytes": 48213, "modified": time.time() - 3600}]

    def run_path(self, name):
        return None


class DemoRos:
    """The read side of RosBridge, and the manager calls control.py makes, on the fake robot."""

    estop_service = "/gim6010_estop/trigger"
    clear_service = "/gim6010_estop/clear_errors"

    def __init__(self, robot: Robot, log: Logbook, controllers_yaml: Path) -> None:
        self.robot, self.log = robot, log
        config = yaml.safe_load(controllers_yaml.read_text())
        policies_yaml = controllers_yaml.with_name("rl_policies.yaml")
        if policies_yaml.is_file():
            policies_config = yaml.safe_load(policies_yaml.read_text())
            config["controller_manager"]["ros__parameters"].update(
                policies_config.pop("controller_manager")["ros__parameters"])
            config.update(policies_config)
        self.types = {k: v["type"] for k, v in config["controller_manager"]["ros__parameters"].items()
                      if isinstance(v, dict) and "type" in v}
        self.types.setdefault("health_broadcaster",
                              "joint_state_broadcaster/JointStateBroadcaster")
        self.params = {f"/{name}": _flatten(section["ros__parameters"])
                       for name, section in config.items() if name != "controller_manager"}
        self.params["/joy_teleop"] = {"speed_fraction": 1.0, "deadman_button": 9,
                                      "handover_height_m": 0.17, "assist.mode": "off", "assist.stop_m": 0.3,
                                      "assist.avoid_within_m": 1.2, "assist.decel_m_s2": 0.5, "assist.cliff": False,
                                      "assist.cliff_stop_m": 0.5, "assist.follow_distance_m": 0.8,
                                      "assist.follow_speed_m_s": 0.5, "assist.follow_back_m_s": 0.35}
        self.baseline = {node: dict(values) for node, values in self.params.items()}
        self._joy: tuple[float, dict] | None = None

    def publish_joy(self, axes, buttons) -> None:
        """The Drive page's sticks: kept, and shown as the /joy and /cmd_vel joy_teleop would make."""
        self._joy = (time.monotonic(), gamepad.from_joy(axes, buttons))

    def _teleop(self) -> tuple[dict | None, float | None, dict | None]:
        if self._joy is None or time.monotonic() - self._joy[0] > 1.0:
            return None, None, None
        stamp, joy = self._joy
        command = None
        if joy["buttons"]["l1"]:
            command = {"forward": 0.5 * joy["ly"], "yaw": -1.5 * joy["lx"],
                       "height_rate": 0.05 * joy["ry"], "roll": 0.0}
        return joy, time.monotonic() - stamp, command

    # Read side ----------------------------------------------------------

    # The perception of the demo: the robot drives a 3 m circle (the heading the demo
    # IMU turns at) past boxes, in a room.
    # (x, y, half size): beside the path, the first one reaching into the corridor's margin.
    BOXES = ((3.25, 2.2, 0.15), (-2.0, 4.4, 0.25), (0.9, 5.45, 0.12), (-3.3, 1.9, 0.2), (1.6, 0.9, 0.12))

    def _pose(self) -> tuple[float, float, float]:
        yaw = 0.05 * self.robot.t()
        return 3.0 * math.sin(yaw), 3.0 * (1.0 - math.cos(yaw)), yaw

    PIT = (-1.3, -0.5, 5.4, 7.2)        # x0, x1, y0, y1: a stair down beside the path

    @classmethod
    def _pit(cls, x: float, y: float) -> bool:
        return cls.PIT[0] < x < cls.PIT[1] and cls.PIT[2] < y < cls.PIT[3]

    @classmethod
    def _solid(cls, x: float, y: float) -> bool:
        if not (-4.2 < x < 4.2 and -1.2 < y < 7.2):
            return True
        return any(abs(x - bx) < half and abs(y - by) < half for bx, by, half in cls.BOXES)

    @staticmethod
    def _seen(dx: float, dy: float, yaw: float) -> bool:
        """A floor cell at (dx, dy) from the robot: in the camera's view now, or just driven past."""
        ahead = dx * math.cos(yaw) + dy * math.sin(yaw)
        left = -dx * math.sin(yaw) + dy * math.cos(yaw)
        in_view = 0.35 < ahead < 2.4 and abs(left) < 0.95 * (ahead - 0.1)
        return in_view or (-0.8 < ahead <= 0.35 and abs(left) < 0.45)

    def local_map(self) -> dict | None:
        if not self.robot.running:
            return None
        x, y, yaw = self._pose()
        n, cell = 64, 0.04
        i0 = math.floor((x + 0.5 * math.cos(yaw)) / cell) - n // 2
        j0 = math.floor((y + 0.5 * math.sin(yaw)) / cell) - n // 2
        rows = []
        for j in range(j0, j0 + n):
            row = []
            for i in range(i0, i0 + n):
                cx, cy = (i + 0.5) * cell, (j + 0.5) * cell
                if not self._seen(cx - x, cy - y, yaw):
                    row.append(" ")
                else:
                    # Only the face the camera sees: a solid cell beside a free one.
                    edge = self._solid(cx, cy) and not all(
                        self._solid(cx + ex, cy + ey) for ex, ey in ((cell, 0), (-cell, 0), (0, cell), (0, -cell)))
                    near = ((cell, 0), (-cell, 0), (0, cell), (0, -cell))
                    pit = self._pit(cx, cy) and not all(self._pit(cx + ex, cy + ey) for ex, ey in near)
                    row.append("v" if pit else "#" if edge else " " if self._solid(cx, cy) or self._pit(cx, cy) else ".")
            rows.append("".join(row))
        return {"age_s": 0.1, "frame": "odom", "resolution": cell, "width": n, "height": n,
                "origin": [i0 * cell, j0 * cell], "cells": "".join(rows)}

    def _clear(self, angle: float = 0.0, drops_only: bool = False) -> float:
        x, y, yaw = self._pose()
        heading = yaw + angle
        for k in range(1, 100):
            ahead = 0.02 * k
            for left in (-0.23, -0.115, 0.0, 0.115, 0.23):
                px = x + ahead * math.cos(heading) - left * math.sin(heading)
                py = y + ahead * math.sin(heading) + left * math.cos(heading)
                if (self._pit(px, py) or (self._solid(px, py) and not drops_only)) and self._seen(px - x, py - y, yaw):
                    return ahead
        return 2.0

    def _target(self) -> list | None:
        """Somebody walking ahead of the demo robot, in and out of its view."""
        t = self.robot.t()
        if t % 30.0 > 25.0:
            return None
        # In view, then out of it for three seconds: still told, with its age.
        age = max(0.0, t % 30.0 - 22.0)
        seen = t - age
        return [1.0 + 0.3 * math.sin(0.5 * seen), 0.35 * math.sin(0.3 * seen),
                0.0 if age else 0.15 * math.cos(0.5 * seen), age]

    def _clear_ahead(self) -> float:
        return self._clear()

    def _assist(self, fan: list) -> dict:
        """What joy_teleop would report for the demo's fan with the stick held forward."""
        tuning = {k[7:]: v for k, v in self.params["/joy_teleop"].items() if k.startswith("assist.") and k != "assist.mode"}
        drop = self._clear(drops_only=True)
        target = self._target()
        tuning.update(drop_m=None if drop >= 2.0 else round(drop, 2), following=False,
                      target=target[:2] if target else None, target_speed_m_s=target[2] if target else None,
                      target_age_s=target[3] if target else None, searching=False, back_m=None,
                      cliff_limiting=bool(tuning["cliff"]) and drop < tuning["cliff_stop_m"] + 0.3)
        mode = self.params["/joy_teleop"]["assist.mode"]
        clear = self._clear()
        limit = None if clear >= 2.0 or mode == "off" else round(
            math.sqrt(2 * tuning["decel_m_s2"] * max(0.0, clear - tuning["stop_m"])), 2)
        steer = 0.0
        if mode == "avoid" and clear < tuning["avoid_within_m"]:
            angle, room = max(fan, key=lambda pair: pair[1] - 0.5 * abs(pair[0]))
            steer = round(angle, 2) if room - 0.5 * abs(angle) > clear + 0.25 else 0.0
        return {"mode": mode, "data": True, "limiting": limit is not None and limit < 0.5, "limit_m_s": limit,
                "clear_m": round(clear, 2), "steer_rad": steer, "yaw_rad_s": round(max(-1.0, min(1.0, 2 * steer)), 2), **tuning}

    def fast(self) -> dict:
        if not self.robot.running:
            return {"joints": {}, "joints_age_s": None, "imu": None, "imu_age_s": None,
                    "joy": None, "joy_age_s": None, "rates": {}, "cmd_vel": None}
        joints = {n: {"position": p, "velocity": 0.05, "effort": 0.3 * random.random(),
                      "sensor_age_s": 0.002 + 0.003 * random.random()}
                  for n, p in self.robot.joints().items()}
        rates = {"/joint_states": {"hz": 300.0, "age_s": 0.003, "count": 1},
                 "/imu_broadcaster/imu": {"hz": 300.0, "age_s": 0.003, "count": 1},
                 "/health_broadcaster/dynamic_joint_states": {"hz": 10.0, "age_s": 0.05, "count": 1},
                 "/joy": {"hz": 20.0, "age_s": 0.04, "count": 1},
                 "/cmd_vel": {"hz": 0.0, "age_s": None, "count": 0},
                 "/odom": {"hz": 25.0, "age_s": 0.02, "count": 1},
                 "/clear_ahead": {"hz": 5.0, "age_s": 0.1, "count": 1},
                 "/drive_hints": {"hz": 5.0, "age_s": 0.1, "count": 1},
                 "/local_map": {"hz": 5.0, "age_s": 0.1, "count": 1}}
        joy, joy_age, command = self._teleop()
        return {"joints": joints, "joints_age_s": 0.003, "imu": self.robot.imu(),
                "imu_age_s": 0.003, "imu_sensor_age_s": 0.002 + 0.004 * random.random(),
                "joy": joy, "joy_age_s": joy_age, "rates": rates, "cmd_vel": command,
                "odom": dict(zip(("x", "y", "yaw"), self._pose()), z=0.25, age_s=0.02, speed=0.15,
                             yaw_rate=0.05),
                "clear_ahead": self._clear_ahead(), **self._fan_and_assist()}

    def _fan_and_assist(self) -> dict:
        fan = [[math.radians(a), self._clear(math.radians(a))] for a in range(-60, 61, 15)]
        drop = self._clear(drops_only=True)
        return {"clear_fan": fan, "assist": self._assist(fan), "drop_ahead": drop, "follow_target": self._target()}

    def _diagnostics(self, name: str) -> dict:
        kind = self.types[name].split("/")[-1]
        if self.robot.fallen(name):
            values = {"RlPolicyController": {"phase": 2.0, "status_mask": 2.0},
                      "WholeBodyController": {"status_mask": 4.0}}.get(
                kind, {"saturation_mask": 512.0})
            return {"level": 2, "message": "fallen" if "Rl" in kind else "fall_latch",
                    "age_s": 0.05, "values": dict(values, pitch_rad=1.31)}
        return {"level": 0, "message": "balancing", "age_s": 0.05, "values": {
            "engaged": 1.0, "pitch_rad": 0.012, "pitch_reference_rad": 0.01,
            "forward_velocity_m_s": 0.002, "velocity_reference_m_s": 0.0,
            "leg_height_m": 0.171, "height_reference_m": 0.17, "roll_rad": 0.004,
            "yaw_rate_rad_s": 0.0, "wheel_torque_nm": 0.18, "status_mask": 0.0}}

    def slow(self) -> dict:
        robot = self.robot
        if not robot.running:
            return {"manager": False, "controllers": [], "hardware": [], "dynamic": {},
                    "diagnostics": {}, "nodes": ["/gim6010_estop", "/robot_state_publisher"],
                    "teleop": {}, "estop_available": False}
        with robot.lock:
            states = dict(robot.controllers)
            hardware_states = dict(robot.hardware)
        controllers = []
        for name in dict.fromkeys([*BROADCASTERS, *self.types]):
            state = states.get(name)
            if state is None or name not in self.types:
                continue
            owns = state == "active" and "broadcaster" not in name
            controllers.append({"name": name, "type": self.types[name], "state": state,
                                "claimed": ["right_wheel/effort"] if owns else [],
                                "owns_commands": owns})
        dynamic = {n: {"online": 1.0, "temperature": 33.0 + i, "error": 0.0,
                       "feedback_age": 0.004, "saturation_count": 0.0,
                       "requested_effort": 0.1, "applied_effort": 0.1}
                   for i, n in enumerate(STAND)} if SYSTEM in hardware_states else {}
        dynamic["imu"] = {"age": 0.004, "online": 1.0}
        active = [c["name"] for c in controllers if c["owns_commands"]]
        diagnostics = {name: self._diagnostics(name) for name in active}
        diagnostics["height_profile"] = {"level": 0, "message": "running", "age_s": 0.2, "values": {
            "depth_hz": 14.5, "image_age_ms": 15.0, "process_ms": 8.2, "cells_known": 1350.0,
            "cells_obstacle": 21.0, "cells": 4096.0, "floor_pitch_deg": -0.4, "floor_roll_deg": 0.3,
            "floor_offset_mm": 4.0}}
        components = {SYSTEM: ("system", "sandro_hardware/GIM6010System", 30),
                      IMU: ("sensor", "sandro_hardware/BNO085Sensor", 0)}
        hardware = [{"name": name, "type": components[name][0], "plugin": components[name][1],
                     "state": state, "state_id": {"active": 3, "inactive": 2}.get(state, 1),
                     "command_interfaces": components[name][2],
                     "claimed": components[name][2] if active and name == SYSTEM else 0}
                    for name, state in hardware_states.items()]
        return {"manager": True, "controllers": controllers, "hardware": hardware,
                "dynamic": dynamic, "dynamic_topic": "/health_broadcaster/dynamic_joint_states",
                "dynamic_age_s": 0.05, "diagnostics": diagnostics,
                "nodes": ["/controller_manager", "/gim6010_estop", "/joy_estop", "/joy_node",
                          "/joy_teleop", "/robot_state_publisher", *[f"/{c['name']}" for c in controllers]],
                "teleop": {"active": active[0] if active else None, "selected": None},
                "estop_available": True}

    # Manager calls ------------------------------------------------------

    def _manager(self) -> None:
        if not self.robot.running:
            raise RuntimeError("/controller_manager/list_controllers is not available")

    def controllers(self, timeout: float = 5.0) -> dict:
        self._manager()
        with self.robot.lock:
            return {name: {"name": name, "type": self.types.get(name, ""), "state": state,
                           "claimed": ["right_wheel/effort"] if state == "active"
                           and "broadcaster" not in name else []}
                    for name, state in self.robot.controllers.items()}

    def hardware_states(self, timeout: float = 5.0) -> dict:
        self._manager()
        with self.robot.lock:
            return dict(self.robot.hardware)

    def load(self, name: str) -> None:
        self._manager()
        if name not in self.types:
            raise RuntimeError(f"could not load {name}")
        time.sleep(0.4)
        with self.robot.lock:
            self.robot.controllers.setdefault(name, "unconfigured")

    def configure(self, name: str) -> None:
        self._manager()
        time.sleep(0.4)
        with self.robot.lock:
            self.robot.controllers[name] = "inactive"

    def switch(self, activate: list[str], deactivate: list[str], strict: bool = True,
               timeout: float = 5.0) -> None:
        self._manager()
        time.sleep(0.2)
        robot = self.robot
        with robot.lock:
            drives = robot.hardware.get(SYSTEM)
            refused = [n for n in activate
                       if robot.controllers.get(n) not in ("inactive", "active")
                       or ("broadcaster" not in n and drives != "active")
                       or (n in DRIVE_BROADCASTERS and drives not in ("active", "inactive"))]
            if refused and strict:
                raise RuntimeError("the controller manager refused the switch (its log says why)")
            for name in deactivate:
                if name in robot.controllers:
                    robot.controllers[name] = "inactive"
                    robot.started.pop(name, None)
            for name in activate:
                if name not in refused:
                    robot.controllers[name] = "active"
                    robot.started[name] = time.monotonic()

    def set_hardware(self, name: str, active: bool) -> str:
        self._manager()
        time.sleep(0.6)
        with self.robot.lock:
            if name not in self.robot.hardware:
                raise RuntimeError(f"{name} stays unknown")
            self.robot.hardware[name] = "active" if active else "inactive"
            if active:
                self.robot.latched = False
            else:
                for other in self.robot.owning():
                    self.robot.controllers[other] = "inactive"
            return self.robot.hardware[name]

    def trigger(self, service: str, timeout: float = 3.0, wait: float = 1.0) -> tuple[bool, str]:
        if service == self.estop_service:
            self._manager()
            self.robot.latch()
            return True, "CAN ESTOP sent to configured GIM6010 nodes"
        if service == self.clear_service:
            self._manager()
            self.robot.latched = False
            return True, "CAN Clear_Errors sent to configured GIM6010 nodes"
        controller = service.strip("/").split("/")[0]
        if service.endswith("/arm_handover") and "RlPolicy" in self.types.get(controller, "") \
                and self.robot.controllers.get(controller) in ("inactive", "active"):
            return True, "the next activation within 1 s takes over without the stand phase"
        raise RuntimeError(f"{service} is not available")

    # Parameters ---------------------------------------------------------

    def parameters(self, node: str) -> list[dict]:
        values = self.params.get(node)
        if values is None:
            raise RuntimeError(f"{node}/list_parameters is not available")
        rows = []
        for name in sorted(values):
            value = values[name]
            kind = ("bool" if isinstance(value, bool) else "int" if isinstance(value, int)
                    else "double" if isinstance(value, float) else "string" if isinstance(value, str)
                    else "double[]" if value and isinstance(value[0], float)
                    else "string[]")
            rows.append({"name": name, "type": kind, "value": value,
                         "baseline": self.baseline[node][name],
                         "read_only": name in ("joints", "imu_name", "command_topic"),
                         "description": "", "range": None})
        return rows

    def set_parameter(self, node: str, name: str, value):
        current = self.params[node][name]
        if isinstance(current, float):
            value = float(value)
        self.params[node][name] = value
        self.log.note(f"{node} {name} = {value}")
        return True, ""

    def changed_yaml(self) -> str:
        out = {}
        for node, values in self.params.items():
            changed = {k: v for k, v in values.items() if v != self.baseline[node][k]}
            if changed:
                out[node.strip("/")] = {"ros__parameters": changed}
        return yaml.safe_dump(out) if out else "# no parameter changed since the launch started\n"

    def new_run(self) -> None:
        pass


class DemoEstopBus:
    def __init__(self, robot: Robot) -> None:
        self.robot = robot

    def send(self) -> str:
        self.robot.latch()
        return "CAN E-stop sent by the panel to 6 drives on can0"


class DemoCan:
    def __init__(self, robot: Robot) -> None:
        self.robot = robot

    def snapshot(self) -> dict:
        joints = self.robot.joints()
        nodes = []
        for node, joint in sorted(NODES.items()):
            error = 0x104000 if self.robot.latched else 0
            nodes.append({
                "node": node, "joint": joint, "seen": True, "age_s": 0.002,
                "heartbeat_age_s": 0.04, "encoder_age_s": 0.003,
                "axis_state": "closed loop" if self.robot.armed else "idle", "axis_error": error,
                "fault_flags": 0,
                "error_text": "0x104000 estop_requested can_watchdog" if error else "",
                "temperature": 31 + node,
                "rates": {"heartbeat": 10.0, "encoder": 200.0},
                "position": joints[joint], "velocity": 0.0, "position_rev": joints[joint] * 8 / 6.283})
        total = sum(sum(n["rates"].values()) for n in nodes)
        return {"interface": "can0", "open": True, "error": None, "frames_hz": total, "nodes": nodes}


class DemoPad:
    demo = True                # an animation, not a pad that could drive: the Drive page is not refused

    def __init__(self, robot: Robot) -> None:
        self.robot = robot

    def snapshot(self) -> dict:
        t = self.robot.t()
        held = int(t) % 6 < 3
        buttons = {name: False for name in ("cross", "circle", "square", "triangle", "create", "ps",
                                            "options", "l3", "r3", "l1", "r1", "up", "down", "left",
                                            "right", "l2", "r2")}
        buttons["l1"] = held
        state = {"buttons": buttons, "lx": 0.0, "ly": 0.6 * math.sin(t) if held else 0.0,
                 "rx": 0.3 * math.sin(0.5 * t), "ry": 0.0, "l2": 0.0, "r2": 0.0}
        return {"device": "/dev/input/js0", "name": "DualSense Wireless Controller",
                "error": None, "state": state, "age_s": 0.01}


class DemoBluetooth:
    available = True

    def __init__(self) -> None:
        self.scanning_until = 0.0
        self.output = []

    def snapshot(self) -> dict:
        scanning = time.monotonic() < self.scanning_until
        devices = [{"mac": "14:3A:9A:3B:34:B7", "name": "DualSense Wireless Controller",
                    "gamepad": True, "paired": True, "trusted": True, "connected": True,
                    "battery": "0x4c (76)", "rssi": None}]
        if scanning:
            devices.append({"mac": "7C:2A:31:0E:91:44", "name": "Wireless Controller",
                            "gamepad": True, "paired": False, "trusted": False, "connected": False,
                            "battery": None, "rssi": "-61"})
        return {"available": True, "error": None, "controller": "B8:27:EB:12:34:56",
                "powered": True, "power_state": "on", "discovering": scanning,
                "rfkill": [{"path": "/sys/class/rfkill/rfkill0", "soft": False, "hard": False}],
                "scanning": scanning, "scan_left_s": max(0.0, self.scanning_until - time.monotonic()),
                "devices": devices, "busy": None, "output": self.output[-30:]}

    def watch(self, seconds=15.0):
        return {"ok": True, "message": "watching"}

    def scan(self, seconds=60.0):
        self.scanning_until = time.monotonic() + seconds
        self.output.append(f"scanning for {seconds:.0f} s: hold PS + Create until the light bar flashes")
        return {"ok": True, "message": "scanning"}

    def stop_scan(self):
        self.scanning_until = 0.0
        return {"ok": True, "message": "scan stopped"}

    def unblock(self):
        return {"ok": True, "message": "Changing power on succeeded"}

    def _say(self, verb, mac):
        self.output += [f"$ bluetoothctl {verb} {mac}", f"{verb.capitalize()} successful"]
        return {"ok": True, "message": f"{verb} successful"}

    def pair(self, mac):
        return self._say("pair", mac)

    def connect(self, mac):
        return self._say("connect", mac)

    def disconnect(self, mac):
        return self._say("disconnect", mac)

    def remove(self, mac):
        return self._say("remove", mac)


class DemoSystem:
    def snapshot(self) -> dict:
        return {"host": "sandro-pi", "time": time.time(), "cpu_temp_c": 54.2 + random.random(),
                "cpu_percent": 38.0 + 5 * random.random(), "cpu_mhz": 1800.0,
                "governor": "performance", "load": [1.21, 1.05, 0.98], "cpus": 4,
                "mem_total": 4 * 1024 ** 3, "mem_available": 2.9 * 1024 ** 3,
                "uptime_s": 5321.0, "throttled": {"raw": "0x0", "now": [], "since_boot": []},
                "devices": {"/dev/spidev6.0": True, "/dev/gpiochip0": True},
                "joysticks": ["/dev/input/js0", "/dev/input/js1"],
                "can": {"present": True, "up": True, "operstate": "UP", "state": "ERROR-ACTIVE",
                        "bitrate": 1000000, "sample_point": "0.875", "berr_tx": 0, "berr_rx": 0,
                        "rx_packets": 1234567, "tx_packets": 456789, "rx_errors": 0,
                        "tx_errors": 0, "bus_off": 0, "restarts": 0,
                        "rx_hz": 4260.0 + 20 * random.random(), "tx_hz": 1800.0}}


def sources(log: Logbook, settings: LaunchSettings, controllers_yaml: Path) -> dict:
    robot = Robot()
    log.note("demo mode: synthetic robot, nothing is commanded")
    teleop = yaml.safe_load(controllers_yaml.with_name("teleop.yaml").read_text())
    policies = teleop["joy_teleop"]["ros__parameters"].get("policies", [])
    partners = {p: [o for o in policies if o != p] for p in policies}
    return {"log": log, "launcher": DemoLauncher(robot, log, settings, partners),
            "system": DemoSystem(), "can": DemoCan(robot), "estop_bus": DemoEstopBus(robot),
            "pad": DemoPad(robot), "bt": DemoBluetooth(),
            "ros": DemoRos(robot, log, controllers_yaml)}
