"""Start and Recover (sequence.py) and the drives' fault texts (drives.py), on a robot made here."""

import math
import time
from pathlib import Path
from unittest.mock import ANY

import pytest
import yaml

from sandro_gui import drives
from sandro_gui.sequence import (PHASE_POLICY, RL_DISARMED, RL_FALLEN, RL_WAITING_STILL, Hooks,
                                 Settings, Supervisor, tilt_of)


class Log:
    def __init__(self):
        self.notes = []

    def note(self, text, level=None):
        self.notes.append(text)


def quaternion(pitch):
    return (0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2))


class Robot:
    """A robot that lies or stands, a stand-up policy that takes `rise_s`, drives that fault."""

    def __init__(self, pitch=1.5, rise_s=4.0):
        self.t = 0.0
        self.pitch = pitch
        self.rise_s = rise_s
        self.active = None          # the controller that owns the drives
        self.fault = None
        self.armed = False
        self.started_at = None
        self.estop_count = 0
        self.calls = []
        self.nodes_state = [{"node": n, "joint": f"joint{n}", "heartbeat_age_s": 0.05,
                             "axis_error": 0, "fault_flags": 0} for n in range(1, 7)]
        self.clear_works = True
        self.reboot_works = True
        self.registers = {}
        self.imu_age = 0.02
        self.rises = True
        self.lag = 0.0              # the controller list is this old, as the panel's poll is
        self.history = [(0.0, None, None)]

    # time
    def clock(self):
        return self.t

    def sleep(self, seconds):
        self.t += seconds
        if self.active == "rl_stand_up_v4" and self.rises:
            done = min((self.t - self.started_at) / self.rise_s, 1.0)
            self.pitch = 1.5 * (1.0 - done)

    # hooks
    def imu(self):
        return quaternion(self.pitch), self.imu_age

    def running(self):
        if self.history[-1][1:] != (self.active, self.fault):
            self.history.append((self.t, self.active, self.fault))
        _, active, fault = ([self.history[0]] + [h for h in self.history[1:]
                                                 if h[0] <= self.t - self.lag])[-1]
        return [{"name": active, "fault": fault}] if active else []

    def diagnostics(self, name):
        if name != self.active:
            return None
        up = abs(self.pitch) < 0.25
        status = 0 if up else RL_DISARMED
        if self.t - self.started_at < 0.5:
            status |= RL_WAITING_STILL
        return {"age_s": 0.1, "values": {"phase": str(PHASE_POLICY), "status_mask": str(status),
                                         "tilt_rad": f"{abs(self.pitch):.3f}",
                                         "rate_rad_s": "0.0" if up else "1.2"}}

    def nodes(self):
        return [dict(n) for n in self.nodes_state]

    def arm_and_start(self, name):
        if any(n["axis_error"] or n["fault_flags"] for n in self.nodes_state):
            raise RuntimeError("SandroSystem did not arm: axis_error=64 fault_flags=9")
        self.calls.append(("arm_and_start", name))
        self.armed = True
        self.active, self.fault, self.started_at = name, None, self.t

    def swap(self, name):
        self.calls.append(("swap", name))
        self.active, self.started_at = name, self.t

    def stop_controllers(self):
        self.calls.append(("stop",))
        self.active = self.fault = None

    def estops(self):
        return self.estop_count

    def drive_errors(self, node):
        self.calls.append(("errors", node))
        return dict(self.registers)

    def clear_drives(self):
        self.calls.append(("clear",))
        if self.clear_works:
            for n in self.nodes_state:
                n["axis_error"] = n["fault_flags"] = 0

    def reboot_drives(self, nodes):
        self.calls.append(("reboot", list(nodes)))
        if self.reboot_works:
            for n in self.nodes_state:
                if n["node"] in nodes:
                    n["axis_error"] = n["fault_flags"] = 0

    def hooks(self):
        return Hooks(imu=self.imu, running=self.running, diagnostics=self.diagnostics,
                     nodes=self.nodes, arm_and_start=self.arm_and_start, swap=self.swap,
                     stop_controllers=self.stop_controllers, estops=self.estops,
                     drive_errors=self.drive_errors, clear_drives=self.clear_drives,
                     reboot_drives=self.reboot_drives)


def run(robot, kind="start", **settings):
    supervisor = Supervisor(robot.hooks(), Log(), Settings(**settings), robot.clock, robot.sleep)
    supervisor._job = {"kind": kind, "state": "running", "step": "", "steps": [], "error": None}
    supervisor._estops = robot.estops()
    supervisor._run(kind, None)         # on this thread: the robot's clock is the test's
    return supervisor.status()["job"], supervisor


def test_tilt_of_a_quaternion():
    assert tilt_of(quaternion(0.0)) == pytest.approx(0.0)
    assert tilt_of(quaternion(-1.2)) == pytest.approx(1.2)
    assert tilt_of((math.sin(0.4), 0.0, 0.0, math.cos(0.4))) == pytest.approx(0.8)


def test_lying_it_stands_up_then_the_default_policy_takes_over_once_up_and_still():
    robot = Robot(pitch=1.5, rise_s=4.0)
    job, _ = run(robot)
    assert job["state"] == "done", job
    assert robot.calls == [("arm_and_start", "rl_stand_up_v4"), ("swap", "rl_agile_terrain_v6")]
    # Up after 4 s, still for 1.5 s more, watched for 2 s after the handover.
    assert 5.0 < robot.t < 9.0
    assert job["steps"][-1] == "rl_agile_terrain_v6 is running"


def test_held_upright_the_default_policy_starts_at_once_and_the_default_is_selectable():
    robot = Robot(pitch=0.1)
    job, supervisor = run(robot, default="rl_flat_level", choices=["rl_flat_level", "rl_agile_step"])
    assert job["state"] == "done" and robot.calls == [("arm_and_start", "rl_flat_level")]
    assert supervisor.set_default("rl_agile_step") == "rl_agile_step"
    with pytest.raises(ValueError):
        supervisor.set_default("rl_fun_hop_high")


def test_propped_between_lying_and_upright_it_stands_up_too():
    # On its back against its legs (40 degrees on the robot): the stand-up policy's case.
    robot = Robot(pitch=0.7)
    job, _ = run(robot)
    assert job["state"] == "done", job
    assert ("arm_and_start", "rl_stand_up_v4") in robot.calls


def test_without_a_fresh_imu_nothing_is_armed():
    robot = Robot()
    robot.imu_age = 3.0
    job, _ = run(robot)
    assert job["state"] == "failed" and "IMU" in job["error"] and robot.calls == []


def test_a_fallen_controller_is_stopped_and_the_robot_started_again():
    robot = Robot(pitch=1.4)
    robot.active, robot.started_at = "rl_agile_terrain_v6", 0.0
    robot.fault = {"state": "fallen", "text": "fallen: the policy cut the drives"}
    job, _ = run(robot)
    assert job["state"] == "done"
    assert robot.calls == [("stop",), ("arm_and_start", "rl_stand_up_v4"),
                           ("swap", "rl_agile_terrain_v6")]


def test_the_default_already_running_is_left_alone():
    robot = Robot(pitch=0.05)
    robot.active, robot.started_at = "rl_agile_terrain_v6", 0.0
    job, _ = run(robot)
    assert job["state"] == "done" and robot.calls == []


def test_a_robot_that_does_not_get_up_is_not_handed_over():
    robot = Robot()
    robot.rises = False
    job, _ = run(robot, stand_timeout_s=6.0)
    assert job["state"] == "failed" and "did not get the robot up" in job["error"]
    assert robot.calls == [("arm_and_start", "rl_stand_up_v4")]


def test_an_estop_ends_the_sequence_before_the_handover():
    robot = Robot(rise_s=4.0)
    sleep = robot.sleep

    def sleep_then_estop(seconds):
        sleep(seconds)
        if robot.t > 2.0:
            robot.estop_count = 1

    robot.sleep = sleep_then_estop
    job, _ = run(robot)
    assert job["state"] == "stopped" and "E-STOP" in job["error"]
    assert ("swap", "rl_agile_terrain_v6") not in robot.calls


def test_the_fault_of_a_hop_is_read_cleared_and_the_robot_started_again():
    robot = Robot(pitch=1.5)
    for n in robot.nodes_state:                 # the supply's fault: every drive has it
        n["axis_error"], n["fault_flags"] = 0x40, 9
    robot.registers = {"motor": 0x1000000, "system": 0x04}
    job, _ = run(robot, "recover")
    assert job["state"] == "done", job
    told = [s for s in job["steps"] if "DC_BUS_OVER_VOLTAGE" in s]
    assert len(told) == 1 and "MOTOR_FAILED" in told[0] and "braking energy" in told[0]
    assert ("clear",) in robot.calls and not any(c[0] == "reboot" for c in robot.calls)
    assert robot.calls[-2:] == [("arm_and_start", "rl_stand_up_v4"), ("swap", "rl_agile_terrain_v6")]


def test_a_drive_that_keeps_its_fault_is_rebooted_and_one_that_still_does_ends_it():
    robot = Robot(pitch=0.1)
    robot.nodes_state[2].update(axis_error=0x40, fault_flags=1)
    robot.clear_works = False
    job, _ = run(robot, "recover")
    assert job["state"] == "done" and ("reboot", [3]) in robot.calls

    robot = Robot(pitch=0.1)
    robot.nodes_state[2].update(axis_error=0x40, fault_flags=1)
    robot.clear_works = robot.reboot_works = False
    job, _ = run(robot, "recover")
    assert job["state"] == "failed" and "switch the motor supply off and on" in job["error"]
    assert not any(c[0] == "arm_and_start" for c in robot.calls)


def test_a_hot_drive_or_a_failed_encoder_is_not_cleared_from_the_phone():
    for axis, flags, registers, word in ((0x40000, 0, {}, "too hot"),
                                         (0x40, 1, {"motor": 0x20000}, "too hot"),
                                         (0x100, 2, {"encoder": 0x04}, "encoder")):
        robot = Robot(pitch=0.1)
        robot.nodes_state[0].update(axis_error=axis, fault_flags=flags)
        robot.registers = registers
        job, _ = run(robot, "recover")
        assert job["state"] == "failed" and word in job["error"], job
        assert ("clear",) not in robot.calls


def test_silent_drives_say_the_supply_is_off():
    robot = Robot()
    for n in robot.nodes_state:
        n["heartbeat_age_s"] = None
    job, _ = run(robot, "recover")
    assert job["state"] == "failed" and "motor supply" in job["error"]


def test_with_no_fault_recover_only_starts():
    robot = Robot(pitch=0.1)
    job, _ = run(robot, "recover")
    assert job["state"] == "done"
    assert robot.calls == [("stop",), ("arm_and_start", "rl_agile_terrain_v6")]


def test_recover_on_a_robot_that_balances_does_not_drop_it():
    robot = Robot(pitch=0.05)
    robot.active, robot.started_at = "rl_fun_show", 0.0
    job, _ = run(robot, "recover")
    assert ("stop",) not in robot.calls
    # Start then hands it to the default as the Run page would.
    assert job["state"] == "done" and robot.calls == [("swap", "rl_agile_terrain_v6")]


def test_an_estop_inside_a_call_reads_as_stopped_not_failed():
    robot = Robot(pitch=0.1)

    def refused(name):
        robot.estop_count = 1
        raise RuntimeError("E-STOP during the request: rl_agile_terrain_v6 was not started")

    robot.arm_and_start = refused
    job, _ = run(robot)
    assert job["state"] == "stopped"


def test_diagnostics_without_their_numbers_are_waited_out_not_tripped_over():
    robot = Robot(rise_s=2.0)
    real = robot.diagnostics

    def patchy(name):
        report = real(name)
        if report and robot.t < 1.0:
            report["values"].pop("phase")
            report["values"]["status_mask"] = "nan"
        return report

    robot.diagnostics = patchy
    job, _ = run(robot)
    assert job["state"] == "done", job


def test_the_default_is_loaded_before_the_robot_stands_up_and_cannot_change_meanwhile():
    robot = Robot()
    hooks = robot.hooks()
    hooks.prepare = lambda name: robot.calls.append(("prepare", name))
    supervisor = Supervisor(hooks, Log(), Settings(), robot.clock, robot.sleep)
    supervisor._job = {"kind": "start", "state": "running", "step": "", "steps": [], "error": None}
    with pytest.raises(RuntimeError):
        supervisor.set_default("rl_flat_level")
    supervisor._run("start", None)
    assert robot.calls[:2] == [("prepare", "rl_agile_terrain_v6"), ("arm_and_start", "rl_stand_up_v4")]


def test_fault_texts_and_frames():
    found = drives.describe(0x4000, 0)
    assert found["names"] == ["ESTOP_REQUESTED"] and found["hold"] is None
    found = drives.describe(0x40, 9, {"motor": 0x1000, "system": 0x08})
    assert found["names"] == ["MOTOR_FAILED", "CURRENT_LIMIT_VIOLATION", "DC_BUS_OVER_REGEN_CURRENT"]
    assert "landing" in found["text"]
    # Flags whose registers did not answer are named as unread, an unknown bit as hex.
    assert "detail not read" in drives.describe(0x40, 9)["text"]
    assert drives.names(drives.SYSTEM, 0x104) == ["DC_BUS_OVER_VOLTAGE", "0x100"]
    assert drives.describe(0x100, 2)["hold"]
    # (node << 5) | command, eight bytes: Clear_Errors to node 3, Get_Error(system) to node 6.
    assert drives.frame(3, drives.CLEAR_ERRORS)[:5] == bytes([0x78, 0, 0, 0, 8])
    assert drives.frame(6, drives.GET_ERROR, bytes([4]))[8:10] == bytes([4, 0])
    assert drives.frame(1, drives.REBOOT)[0] == 0x36


# The panel's actions, on the demo robot ------------------------------------------

ROOT = Path(__file__).resolve().parents[1]
BRINGUP = ROOT.parent / "sandro_bringup"


@pytest.fixture
def demo_panel(tmp_path, monkeypatch):
    """The demo's panel with its stack up and nothing armed; short waits, a quick stand-up."""
    from sandro_gui import demo, logbook
    from sandro_gui.launcher import LaunchSettings
    from sandro_gui.panel import Panel
    monkeypatch.setattr(demo, "STILL_S", 0.1)
    monkeypatch.setattr(demo, "RISE_S", 0.4)
    launch = LaunchSettings(hardware="real", args=[], simulation_args=[], overrides_path=None,
                            available_hardware=("real",))
    sources = demo.sources(logbook.Logbook(), launch, BRINGUP / "config" / "controllers.yaml")
    cfg = yaml.safe_load((ROOT / "config" / "gui.yaml").read_text())
    cfg["start"] = dict(cfg["start"], steady_s=0.2, settle_s=0.2, clear_wait_s=0.4)
    panel = Panel(cfg, {"teleop": str(BRINGUP / "config" / "teleop.yaml"), "controllers": None,
                        "mjcf": str(tmp_path / "none.xml"), "cache": str(tmp_path / "runs" / "cache")},
                  sources, simulation=False)
    # The stack as a launch leaves it, without the seconds its start takes.
    robot, launcher = sources["ros"].robot, sources["launcher"]
    launcher.run = {"pid": 1, "started": time.time(), "request": {}}
    launcher.state = "running"
    robot.running = True
    robot.hardware = {demo.SYSTEM: "inactive", demo.IMU: "active"}
    robot.controllers = {**{name: "active" for name in demo.BROADCASTERS},
                         **{name: "inactive" for name in panel.teleop["policies"]},
                         panel.supervisor.s.stand_up: "inactive"}
    return panel, robot


def finished(panel, within=20.0):
    end = time.monotonic() + within
    while (panel.supervisor.busy() or panel._busy) and time.monotonic() < end:
        time.sleep(0.02)
    return panel.supervisor.status()["job"]


def test_the_demo_robot_lying_is_started_through_its_stand_up_policy(demo_panel):
    panel, robot = demo_panel
    stand_up, default = panel.supervisor.s.stand_up, panel.supervisor.s.default
    assert tilt_of(panel._imu()[0]) < 0.1                   # it begins held upright
    panel.act("demo/pose", {"pose": "lying"})
    # Not pytest.approx: its first use imports numpy, which the demo panel's
    # thread may be importing at that moment.
    assert abs(tilt_of(panel._imu()[0]) - 1.5) < 0.1
    job = panel.act("sequence/start", {"confirmed": True})["job"]
    assert job["kind"] == "start" and job["state"] == "running" and job["target"] == default
    job = finished(panel)
    assert job["state"] == "done", job
    assert any(step.startswith("down") and stand_up in step for step in job["steps"])
    assert job["steps"][-1] == f"{default} is running"
    assert robot.armed and robot.owning() == [default] and robot.tilt() == 0.0
    slow = panel.slow()
    assert slow["busy"] is None and slow["sequence"]["job"]["state"] == "done"
    # Laid down again the policy shows fallen, and Start stops it and stands the robot up.
    panel.act("demo/pose", {"pose": "lying"})
    panel._sequence_view = None     # the sequence's view of the robot is 0.2 s old at most
    assert panel._running() == [{"name": default, "fault": {"state": "fallen", "text": ANY}}]
    panel.act("sequence/start", {"confirmed": True})
    job = finished(panel)
    assert job["state"] == "done" and job["steps"][1].startswith(f"stopping {default}"), job


def test_the_demo_robot_held_upright_starts_its_default_policy_at_once(demo_panel):
    panel, robot = demo_panel
    choices = panel.slow()["sequence"]["choices"]
    assert choices and panel.supervisor.s.default in choices
    other = next(name for name in choices if name != panel.supervisor.s.default)
    assert panel.act("sequence/default", {"controller": other}) == {"message": f"Start ends in {other}"}
    with pytest.raises(ValueError):
        panel.act("sequence/default", {"controller": "lqr_balancer"})
    panel.act("sequence/start", {"confirmed": True})
    job = finished(panel)
    assert job["state"] == "done" and any(step.startswith("upright") for step in job["steps"]), job
    assert robot.owning() == [other]


def test_a_demo_drive_fault_refuses_the_arm_and_recover_clears_or_reboots_it(demo_panel):
    panel, robot = demo_panel
    default = panel.supervisor.s.default
    panel.act("demo/fault", {"kind": "hop"})
    assert all(n["axis_error"] == 0x40 and n["fault_flags"] == 9 for n in panel._bus_nodes())
    with pytest.raises(RuntimeError, match="MOTOR_FAILED.*Recover"):
        panel.act("arm_and_start", {"controller": default, "secured": True})
    panel.act("sequence/recover", {"confirmed": True})
    job = finished(panel)
    assert job["state"] == "done", job
    assert any("DC_BUS_OVER_VOLTAGE" in step for step in job["steps"]) and not robot.faults
    assert not any("rebooting" in step for step in job["steps"])
    assert robot.owning() == [default]
    # One drive that keeps its fault after the clear is rebooted.
    panel.act("demo/fault", {"kind": "stuck"})
    assert robot.hardware["SandroSystem"] == "unconfigured" and robot.owning() == []
    panel.act("sequence/recover", {"confirmed": True})
    job = finished(panel)
    assert job["state"] == "done" and any("right_wheel kept the fault: rebooting" in step
                                          for step in job["steps"]), job
    # A hot motor is left alone, and nothing is armed.
    panel.act("demo/fault", {"kind": "hot"})
    panel.act("sequence/recover", {"confirmed": True})
    job = finished(panel)
    assert job["state"] == "failed" and "too hot" in job["error"] and not robot.armed, job
    with pytest.raises(ValueError):
        panel.act("demo/fault", {"kind": "smoke"})


def test_a_sequence_asks_for_the_confirmation_runs_alone_and_ends_on_the_estop(demo_panel, monkeypatch):
    from sandro_gui import demo
    from sandro_gui.errors import Busy
    panel, robot = demo_panel
    with pytest.raises(ValueError, match="confirm first"):
        panel.act("sequence/start", {})
    with pytest.raises(ValueError, match="confirm first"):
        panel.act("sequence/recover", {"confirmed": False})
    panel.launcher.state = "stopped"
    with pytest.raises(RuntimeError, match="stack is not running"):
        panel.act("sequence/start", {"confirmed": True})
    panel.launcher.state = "running"
    assert panel.supervisor.status()["job"] is None and not robot.armed
    monkeypatch.setattr(demo, "RISE_S", 60.0)               # still getting up when the rest happens
    panel.act("demo/pose", {"pose": "lying"})
    panel.act("sequence/start", {"confirmed": True})
    with pytest.raises(Busy, match="starting the robot"):
        panel.act("sequence/start", {"confirmed": True})
    with pytest.raises(Busy):
        panel.act("sequence/recover", {"confirmed": True})
    with pytest.raises(Busy):
        panel.act("clear_errors", {})
    assert panel.slow()["busy"] == "starting the robot"
    # Once the stand-up policy has the robot (an E-stop inside the arming itself ends the
    # job as failed, with control.py's sentence).
    end = time.monotonic() + 10.0
    while "getting the robot up" not in panel.supervisor.status()["job"]["step"]:
        assert time.monotonic() < end
        time.sleep(0.02)
    panel.act("estop", {})
    job = finished(panel)
    assert job["state"] == "stopped" and "E-STOP" in job["error"], job
    assert panel.slow()["busy"] is None and robot.owning() == []
    assert panel.act("sequence/stop", {}) == {"message": "no sequence is running"}
    # A panel on a real robot has no demo actions.
    monkeypatch.setattr(panel, "ros", object())
    with pytest.raises(KeyError):
        panel.act("demo/pose", {"pose": "lying"})


def test_a_controller_list_a_second_old_does_not_read_as_a_stopped_stand_up():
    # On the robot: the list still showed nothing just after the stand-up policy
    # was started, and the sequence gave up on a robot that was getting up.
    robot = Robot(pitch=0.7)
    robot.lag = 1.0
    job, _ = run(robot)
    assert job["state"] == "done", job
    assert robot.calls[-1] == ("swap", "rl_agile_terrain_v6")


def test_recover_does_not_take_the_stopped_controller_for_a_running_one():
    robot = Robot(pitch=0.7)
    robot.lag = 1.0
    robot.active, robot.started_at = "rl_fun_fast", 0.0
    robot.fault = {"state": "fallen", "text": "fell"}
    robot.history = [(0.0, "rl_fun_fast", robot.fault)]
    job, _ = run(robot, "recover")
    assert job["state"] == "done", job
    assert ("arm_and_start", "rl_stand_up_v4") in robot.calls
