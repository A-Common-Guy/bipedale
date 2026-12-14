"""Synthetic sources with the real interfaces, for working on the panel without a robot.

`ros2 run sandro_gui sandro_gui --demo` (or `python3 -m sandro_gui.main --demo`
from the package directory, no ROS needed) serves the full UI with a robot
that stands, sways and answers every action. It follows the real stack: the
drives come up configured but inactive with the chosen controller loaded
inactive, an E-stop latches the drives and leaves the hardware
unconfigured, and the actions run the same sequences (control.py) against a
fake controller manager. lqr_balancer falls over 15 s after it starts, to
show a fallen controller and its Restart.

Start and Recover (sequence.py) run on it as on the robot. It begins held
upright, as on its stand; it lies on the floor once it fell or was laid down
(`demo/pose`), and a stand-up policy then gets it up in about 4 s. `demo/fault`
gives the drives a fault for Recover: the supply fault of a hop that a clear
fixes, one drive that keeps its fault until it is rebooted, or a hot drive
that Recover leaves alone. The page offers both under its Start button.
"""

from __future__ import annotations

import math
import random
import threading
import time
from pathlib import Path

import yaml

from . import gamepad, worldmap
from .can_monitor import axis_error_text
from .errors import Busy
from .launcher import LaunchSettings, build_command
from .logbook import INFO, WARN, Logbook
from .sequence import PHASE_POLICY, RL_DISARMED, RL_WAITING_STILL

STAND = {"right_motor_inner": 0.411, "right_motor_outer": 0.217, "right_wheel": 0.0,
         "left_motor_inner": 0.215, "left_motor_outer": 0.413, "left_wheel": 0.0}
NODES = {1: "right_motor_inner", 2: "right_motor_outer", 3: "right_wheel",
         5: "left_motor_inner", 4: "left_motor_outer", 6: "left_wheel"}
SYSTEM, IMU = "SandroSystem", "SandroImu"
# Broadcasters that read the drives, so the drives' read error stops them.
DRIVE_BROADCASTERS = ("joint_state_broadcaster", "health_broadcaster")
BROADCASTERS = ("joint_state_broadcaster", "imu_broadcaster", "health_broadcaster")
FALLS_AFTER_S = {"lqr_balancer": 15.0}
# The pose: flat on the floor, and how a stand-up policy gets the robot up from there.
LYING_RAD = 1.5
STAND_UP = "rl_stand_up"       # every policy named so stands the robot up
STILL_S, RISE_S = 0.5, 4.0     # limp until the robot rests, then this long to upright
# demo/fault: {node: (axis error, fault flags, Get_Error registers)}, whether Clear_Errors
# ends it, whether a reboot does, and what is logged. The first is what a hop's landing
# leaves on every drive; a new launch ends them all.
FAULTS = {
    "hop": ({n: (0x40, 9, {"motor": 0x1000000, "system": 0x04}) for n in NODES}, True, True,
            "every drive faulted on the supply (as after a hop)"),
    "stuck": ({3: (0x40, 1, {"motor": 0x1000})}, False, True,
              "right_wheel faulted and keeps it until it is rebooted"),
    "hot": ({2: (0x40, 1, {"motor": 0x20000})}, False, False,
            "right_motor_outer reports a hot motor"),
}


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
        self.held = True                    # on its stand or in a hand: upright whatever runs
        self.down = False                   # on the floor
        self.fell: set[str] = set()         # controllers that were running when it went down
        self.faults: dict[int, tuple] = {}  # node: (axis error, fault flags, registers)
        self.ends_with = (True, True)       # those faults end with Clear_Errors, with a reboot
        self.rebooted: dict[int, float] = {}

    def t(self) -> float:
        return time.monotonic() - self.t0

    @property
    def armed(self) -> bool:
        return self.hardware.get(SYSTEM) == "active"

    def owning(self) -> list[str]:
        return [n for n, s in self.controllers.items() if s == "active" and "broadcaster" not in n]

    def _timed_out(self, name: str) -> bool:
        after = FALLS_AFTER_S.get(name)
        return after is not None and name in self.started and \
            time.monotonic() - self.started[name] > after

    def fallen(self, name: str) -> bool:
        return self._timed_out(name) or name in self.fell

    def tilt(self) -> float:
        """The body's tilt, which also settles the pose: upright while held or balanced,
        flat once nothing balances it, in between while a stand-up policy raises it."""
        with self.lock:
            owning = self.owning() if self.armed else []
            if any(self._timed_out(name) for name in owning):
                self.held, self.down = False, True      # it fell: nobody was holding it
            if self.held:
                self.down = False
                return 0.0
            rising = next((n for n in owning if n.startswith(STAND_UP)), None)
            if rising and self.down:
                done = (time.monotonic() - self.started[rising] - STILL_S) / RISE_S
                if done < 1.0:
                    return LYING_RAD * (1.0 - max(done, 0.0))
                self.down = False
            elif not any(not self.fallen(name) for name in owning):
                self.down = True
            return LYING_RAD if self.down else 0.0

    def pose(self, pose: str) -> str:
        """demo/pose: lay the robot down, or hold it upright."""
        if pose not in ("lying", "upright"):
            raise ValueError("the demo robot is lying or upright")
        with self.lock:
            self.held, self.down = pose == "upright", pose == "lying"
            if self.down:
                # What balanced it is on the floor with it; a stand-up policy starts over.
                for name in self.owning():
                    if name.startswith(STAND_UP):
                        self.started[name] = time.monotonic()
                    else:
                        self.fell.add(name)
        return "the demo robot lies on the floor" if pose == "lying" else \
            "the demo robot is held upright"

    def fault(self, kind: str) -> str:
        """demo/fault: drives that fault as on the robot: read error, hardware unconfigured."""
        if kind not in FAULTS:
            raise ValueError(f"the demo's drive faults are {', '.join(FAULTS)}")
        with self.lock:
            faults, clear, reboot, text = FAULTS[kind]
            self.faults, self.ends_with = dict(faults), (clear, reboot)
            self._drop()
        return text

    def clear(self) -> None:
        """Clear_Errors: the E-stop latch always, a fault unless it needs more than that."""
        with self.lock:
            self.latched = False
            if self.ends_with[0]:
                self.faults = {}

    def reboot(self, nodes: list[int]) -> None:
        """A rebooted drive is silent for a second and comes back without its fault,
        unless the cause is still there (a hot motor)."""
        with self.lock:
            for node in nodes:
                self.rebooted[node] = time.monotonic()
                if self.ends_with[1]:
                    self.faults.pop(node, None)

    def _drop(self) -> None:
        if not self.running or SYSTEM not in self.hardware:
            return
        self.hardware[SYSTEM] = "unconfigured"
        for name in self.owning() + [b for b in DRIVE_BROADCASTERS if b in self.controllers]:
            self.controllers[name] = "inactive"

    def latch(self) -> None:
        """What the drives' E-stop does to the stack: read error, hardware unconfigured."""
        with self.lock:
            self.latched = True
            self._drop()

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
        pitch = self.tilt() + 0.03 * math.sin(1.3 * t) + 0.004 * random.random()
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
                robot.running, robot.latched, robot.faults = True, False, {}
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
        self._world_lock = threading.Lock()
        self._world_cells: list | None = None
        self._world: tuple | None = None
        self._world_revision = 0
        # The demo starts with most of the round mapped; Clear map starts it over.
        self._world_from = -4.0

    # Where the sticks have driven the robot, (x, y, yaw) in the odom frame, and how far
    # round its circle it was when they first moved it. None until then: the robot keeps
    # to the circle. On the class, for a DemoRos made without __init__ (the tests).
    _driven: tuple | None = None
    _left_round: float | None = None
    _joy: tuple | None = None
    _speed = (0.15, 0.05)                 # m/s and rad/s, as /odom tells them

    def publish_joy(self, axes, buttons) -> None:
        """The Drive page's sticks: kept, shown as the /joy and /cmd_vel joy_teleop would
        make, and driven: a balancing demo robot moves as that command says, so a path
        drawn on the map (pathdrive.py) can be followed to its end."""
        now = time.monotonic()
        joy = gamepad.from_joy(axes, buttons)
        last, self._joy = self._joy, (now, joy)
        self._move(self._command(joy), min(now - last[0], 0.1) if last else 0.05)

    @staticmethod
    def _command(joy: dict) -> dict | None:
        """What joy_teleop would command for a pad: nothing without the deadman."""
        if not joy["buttons"]["l1"]:
            return None
        return {"forward": 0.5 * joy["ly"], "yaw": -1.5 * joy["lx"],
                "height_rate": 0.05 * joy["ry"], "roll": 0.0}

    def _move(self, command: dict | None, dt: float) -> None:
        """One step of the robot under a command. The first command that moves it takes
        it off its circle for good: from then on it stands where the sticks left it."""
        robot = self.robot
        balancing = robot.running and robot.armed and not robot.down and \
            any(not robot.fallen(name) for name in robot.owning())
        v, w = (command["forward"], command["yaw"]) if command and balancing else (0.0, 0.0)
        if self._driven is None:
            if v == 0.0 and w == 0.0:
                return
            self._left_round = self._round()
            self._driven = self._pose()
        x, y, yaw = self._driven
        yaw += w * dt
        self._driven = (x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw), yaw)
        self._speed = (v, w)

    def _teleop(self) -> tuple[dict | None, float | None, dict | None]:
        if self._joy is None or time.monotonic() - self._joy[0] > 1.0:
            return None, None, None
        stamp, joy = self._joy
        return joy, time.monotonic() - stamp, self._command(joy)

    # Read side ----------------------------------------------------------

    # The perception of the demo: the robot drives a 3 m circle (the heading the demo
    # IMU turns at) past boxes, in a room, until the Drive page's sticks take it off it.
    # (x, y, half size): beside the path, the first one reaching into the corridor's margin.
    BOXES = ((3.25, 2.2, 0.15), (-2.0, 4.4, 0.25), (0.9, 5.45, 0.12), (-3.3, 1.9, 0.2), (1.6, 0.9, 0.12))

    def _round(self) -> float:
        """How far round its circle the robot has come (rad): what the world map shows of
        the room. It stays where the sticks took the robot off the circle."""
        return 0.05 * self.robot.t() if self._left_round is None else self._left_round

    def _pose(self) -> tuple[float, float, float]:
        if self._driven is not None:
            return self._driven
        yaw = self._round()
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

    # The world map of the demo: the room as far as the camera has come past it on the
    # circle, in a map frame the odom frame lies turned and shifted in (as it does after
    # the robot was found in a map loaded from file).
    CORRECTION = {"x": 1.5, "y": -0.8, "yaw_deg": 20.0}
    WORLD_CELL_M, WORLD_REACH_M = 0.05, 2.2

    def _world_pose(self) -> tuple[dict, dict] | tuple[None, None]:
        """(pose, correction) as worldmap.pose() reads them from the diagnostics."""
        if not self.robot.running:
            return None, None
        x, y, yaw = worldmap.to_map(self.CORRECTION, *self._pose())
        t = self.robot.t()
        # Looked for again for a few seconds of every minute, with a wide guess meanwhile.
        found = t % 60.0 > 6.0
        return ({"x": x, "y": y, "yaw_deg": math.degrees(math.atan2(math.sin(yaw), math.cos(yaw))),
                 "sigma_m": 0.08 + 0.04 * math.sin(0.2 * t) if found else 0.35,
                 "sigma_deg": 1.5 if found else 17.0, "localized": found}, dict(self.CORRECTION))

    def map_pose(self) -> dict | None:
        """As RosBridge.map_pose: the robot in the map frame, for the path follower."""
        pose, _ = self._world_pose()
        if pose is None:
            return None
        return {"x": pose["x"], "y": pose["y"], "yaw": math.radians(pose["yaw_deg"]), "age_s": 0.02,
                "localized": pose["localized"]}

    def _world_room(self) -> list:
        """Every cell of the room the round can show, once: (column, row, character, where
        on the round the robot passes it, how far from the round it is, x, y in odom)."""
        cell, reach = self.WORLD_CELL_M, self.WORLD_REACH_M
        corners = [worldmap.to_map(self.CORRECTION, x, y)[:2] for x in (-4.4, 4.4) for y in (-1.4, 7.4)]
        i0, i1 = (math.floor(f(c[0] for c in corners) / cell) for f in (min, max))
        j0, j1 = (math.floor(f(c[1] for c in corners) / cell) for f in (min, max))
        near = ((cell, 0), (-cell, 0), (0, cell), (0, -cell))
        cells = []
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                x, y, _ = worldmap.to_odom(self.CORRECTION, (i + 0.5) * cell, (j + 0.5) * cell)
                off = abs(math.hypot(x, y - 3.0) - 3.0)
                if off > reach or self._pit(x, y):
                    continue
                solid = self._solid(x, y)
                # Only the face the camera sees: a solid cell beside a free one.
                if solid and all(self._solid(x + ex, y + ey) for ex, ey in near):
                    continue
                cells.append((i, j, "#" if solid else ".", math.atan2(y - 3.0, x) + math.pi / 2, off, x, y))
        return cells

    def world_map(self, since: int | None = None) -> dict:
        if not self.robot.running:
            return {"map": None, "pose": None, "correction": None}
        pose, correction = self._world_pose()
        cell, reach = self.WORLD_CELL_M, self.WORLD_REACH_M
        with self._world_lock:
            if self._world_cells is None:
                self._world_cells = self._world_room()
            # A new map every 2 s of driving, as the perception node publishes it.
            end = 0.1 * math.floor(self._round() / 0.1)
            start = max(self._world_from, end - 2 * math.pi)
            if self._world is None or self._world[0] != (start, end):
                ends = [(3.0 * math.sin(a), 3.0 * (1.0 - math.cos(a))) for a in (start, end)]
                known = []
                for i, j, kind, where, off, x, y in self._world_cells:
                    passed = (where - start) % (2 * math.pi) <= end - start
                    if passed or min(math.hypot(x - ex, y - ey) for ex, ey in ends) < reach:
                        known.append((i, j, kind))
                i0, j0 = min(k[0] for k in known), min(k[1] for k in known)
                width = max(k[0] for k in known) - i0 + 1
                height = max(k[1] for k in known) - j0 + 1
                rows = [[" "] * width for _ in range(height)]
                for i, j, kind in known:
                    rows[j - j0][i - i0] = kind
                self._world_revision += 1
                self._world = ((start, end), {
                    "frame": "map", "resolution": cell, "width": width, "height": height,
                    "origin": [i0 * cell, j0 * cell], "revision": self._world_revision},
                    "".join("".join(row) for row in rows))
            _, about, cells = self._world
        answer = dict(about, age_s=1.0)
        if since != about["revision"]:
            answer["cells"] = cells
        return {"map": answer, "pose": pose, "correction": correction}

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
                "odom": dict(zip(("x", "y", "yaw"), self._pose()), z=0.25, age_s=0.02,
                             speed=self._speed[0], yaw_rate=self._speed[1]),
                "clear_ahead": self._clear_ahead(), **self._fan_and_assist()}

    def _fan_and_assist(self) -> dict:
        fan = [[math.radians(a), self._clear(math.radians(a))] for a in range(-60, 61, 15)]
        drop = self._clear(drops_only=True)
        return {"clear_fan": fan, "assist": self._assist(fan), "drop_ahead": drop, "follow_target": self._target()}

    def _diagnostics(self, name: str) -> dict:
        kind = self.types[name].split("/")[-1]
        tilt = self.robot.tilt()
        if self.robot.fallen(name):
            values = {"RlPolicyController": {"phase": 2.0, "status_mask": 2.0, "tilt_rad": 1.31,
                                             "rate_rad_s": 0.0},
                      "WholeBodyController": {"status_mask": 4.0}}.get(
                kind, {"saturation_mask": 512.0})
            return {"level": 2, "message": "fallen" if "Rl" in kind else "fall_latch",
                    "age_s": 0.05, "values": dict(values, pitch_rad=1.31)}
        if name.startswith(STAND_UP):
            # As rl_policy_controller reports a start_lying policy: limp until the robot
            # rests, no fall cut-off (RL_DISARMED) until it is upright.
            rising = tilt > 0.02
            limp = rising and time.monotonic() - self.robot.started.get(name, 0.0) < STILL_S
            status = (RL_DISARMED if tilt > 0.25 else 0) | (RL_WAITING_STILL if limp else 0)
            return {"level": 0, "message": "standing up" if rising else "balancing", "age_s": 0.05,
                    "values": {"phase": float(PHASE_POLICY), "status_mask": float(status),
                               "tilt_rad": tilt, "pitch_rad": tilt,
                               "rate_rad_s": 0.0 if limp else 1.2 if rising else 0.02,
                               "roll_rad": 0.004, "height_reference_m": 0.17}}
        return {"level": 0, "message": "balancing", "age_s": 0.05, "values": {
            **({"phase": float(PHASE_POLICY), "tilt_rad": 0.012, "rate_rad_s": 0.02}
               if kind == "RlPolicyController" else {}),
            "engaged": 1.0, "pitch_rad": 0.012, "pitch_reference_rad": 0.01,
            "forward_velocity_m_s": 0.002, "velocity_reference_m_s": 0.0,
            "leg_height_m": 0.171, "height_reference_m": 0.17, "roll_rad": 0.004,
            "yaw_rate_rad_s": 0.0, "wheel_torque_nm": 0.18, "status_mask": 0.0}}

    def _world_diagnostics(self) -> dict:
        """The world map's part of the perception node's diagnostics."""
        pose, correction = self._world_pose()
        return {"map_x_m": pose["x"], "map_y_m": pose["y"], "map_yaw_deg": pose["yaw_deg"],
                "map_odom_x_m": correction["x"], "map_odom_y_m": correction["y"],
                "map_odom_yaw_deg": correction["yaw_deg"], "map_sigma_m": pose["sigma_m"],
                "map_sigma_deg": pose["sigma_deg"], "map_localized": float(pose["localized"]),
                "map_matched": 28.0, "map_new": 2.0, "map_disagreed": 0.0, "map_hits": 412.0,
                "map_inliers": 371.0, "map_chunks": 9.0, "map_ms": 3.1}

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
            "floor_offset_mm": 4.0, **self._world_diagnostics()}}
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
        robot.tilt()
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
                    robot.fell.discard(name)
            for name in activate:
                if name not in refused:
                    robot.controllers[name] = "active"
                    robot.started[name] = time.monotonic()
                    # Only a stand-up policy does anything for a robot on the floor.
                    if robot.down and "broadcaster" not in name and not name.startswith(STAND_UP):
                        robot.fell.add(name)

    def set_hardware(self, name: str, active: bool) -> str:
        self._manager()
        time.sleep(0.6)
        with self.robot.lock:
            if name not in self.robot.hardware:
                raise RuntimeError(f"{name} stays unknown")
            if active and name == SYSTEM and self.robot.faults:
                node, (error, flags, _) = sorted(self.robot.faults.items())[0]
                raise RuntimeError(f"{NODES[node]} (node {node}) refused closed loop: "
                                   f"axis_error=0x{error:X} fault_flags={flags}")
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
            self.robot.clear()
            return True, "CAN Clear_Errors sent to configured GIM6010 nodes"
        if service == "/height_profile/save_map" and self.robot.running:
            return True, "/home/sandro/maps/home.map"
        if service == "/height_profile/clear_map" and self.robot.running:
            with self._world_lock:
                self._world_from = self._round()
            return True, "the map starts again from here"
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

    def demo(self, verb: str, body: dict) -> dict:
        """The actions only the demo has (POST /api/demo/...): the pose and a drive fault."""
        if verb == "pose":
            message = self.robot.pose(str(body.get("pose", "")))
        elif verb == "fault":
            message = self.robot.fault(str(body.get("kind") or "hop"))
        else:
            raise KeyError(f"demo/{verb}")
        self.log.note(f"demo: {message}", WARN)
        return {"message": message}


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
        now = time.monotonic()
        with self.robot.lock:
            faults, rebooted = dict(self.robot.faults), dict(self.robot.rebooted)
        for node, joint in sorted(NODES.items()):
            error, flags, _ = faults.get(node, (0, 0, {}))
            error |= 0x104000 if self.robot.latched else 0
            # A rebooting drive says nothing for a second.
            quiet = now - rebooted.get(node, -10.0)
            nodes.append({
                "node": node, "joint": joint, "seen": True, "age_s": 0.002,
                "heartbeat_age_s": quiet if quiet < 1.0 else 0.04, "encoder_age_s": 0.003,
                "axis_state": "closed loop" if self.robot.armed else "idle", "axis_error": error,
                "fault_flags": flags,
                "error_text": axis_error_text(error, flags),
                "temperature": 31 + node,
                "rates": {"heartbeat": 10.0, "encoder": 200.0},
                "position": joints[joint], "velocity": 0.0, "position_rev": joints[joint] * 8 / 6.283})
        total = sum(sum(n["rates"].values()) for n in nodes)
        return {"interface": "can0", "open": True, "error": None, "frames_hz": total, "nodes": nodes}


class DemoDriveBus:
    """drives.DriveBus on the fake robot: the error registers, Clear_Errors and Reboot."""

    def __init__(self, robot: Robot) -> None:
        self.robot = robot

    def errors(self, node: int, kinds: list[str] | None = None, timeout: float = 0.3) -> dict[str, int]:
        with self.robot.lock:
            return dict((self.robot.faults.get(node) or (0, 0, {}))[2])

    def clear(self, nodes: list[int] | None = None) -> int:
        self.robot.clear()
        return len(NODES)

    def reboot(self, nodes: list[int]) -> int:
        self.robot.reboot(nodes)
        return len(nodes)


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
            "drive_bus": DemoDriveBus(robot),
            "pad": DemoPad(robot), "bt": DemoBluetooth(),
            "ros": DemoRos(robot, log, controllers_yaml)}
