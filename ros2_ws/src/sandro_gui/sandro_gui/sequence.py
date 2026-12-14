"""Start and Recover: the steps a person takes on the Run page, taken in order by the panel.

Start brings the robot from wherever it is to its default policy: lying, the
stand-up policy first and the default one once the body is upright and still;
held upright, the default policy at once; a controller that fell is stopped
and the same is done again. Recover first makes the drives armable: reads
what each faulted drive reports, clears it, reboots a drive that keeps its
fault (what cycling the supply does), and then starts as above.

No ROS here: the panel gives the calls (`Hooks`), the tests give recorders.
Every wait ends on the E-stop, on Stop, and on its own timeout.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import Callable

from .drives import describe
from .logbook import ERROR, WARN

# rl_policy_core.hpp: RlPhase and RlStatus.
PHASE_POLICY = 1
RL_FALLEN, RL_OSCILLATION, RL_WAITING_STILL, RL_DISARMED = 1 << 1, 1 << 6, 1 << 7, 1 << 8


class Stopped(RuntimeError):
    """The E-stop or Stop ended the sequence."""


@dataclass
class Settings:
    stand_up: str = "rl_stand_up_v4"
    default: str = "rl_agile_terrain_v6"
    choices: list[str] = field(default_factory=list)
    upright_rad: float = 0.35       # held upright: the default policy starts at once
    steady_rad: float = 0.15        # up and still: within this tilt
    steady_rad_s: float = 0.6       # and this rate
    steady_s: float = 1.5           # for this long, before the default policy takes over
    stand_timeout_s: float = 25.0
    settle_s: float = 2.0           # the default policy is watched this long before "done"
    clear_wait_s: float = 2.0
    reboot_wait_s: float = 8.0

    @classmethod
    def from_config(cls, cfg: dict | None) -> "Settings":
        cfg = dict(cfg or {})
        known = {key: cfg[key] for key in cls.__dataclass_fields__ if key in cfg}
        return cls(**known)


@dataclass
class Hooks:
    """What the sequence needs of the robot; the panel fills these in.

    imu() -> ((x, y, z, w) | None, age_s | None)
    running() -> [{"name", "fault": None | {"state", "text"}}]   controllers that own the drives
    diagnostics(name) -> {"values": {...}, "age_s"} | None
    nodes() -> [CanMonitor snapshot rows] | None                 None: no view of the bus
    arm_and_start(name), swap(name), stop_controllers()
    estops() -> int                                              counts every E-stop
    drive_errors(node) -> {"motor": bits, ...}; clear_drives(); reboot_drives([node])
    prepare(name)                                                loads it ahead of its start
    """
    imu: Callable
    running: Callable
    diagnostics: Callable
    nodes: Callable
    arm_and_start: Callable
    swap: Callable
    stop_controllers: Callable
    estops: Callable
    drive_errors: Callable | None = None
    clear_drives: Callable | None = None
    reboot_drives: Callable | None = None
    prepare: Callable | None = None


def tilt_of(quaternion) -> float:
    """The angle between the body's up and the world's, from (x, y, z, w)."""
    x, y, _, _ = quaternion
    return math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y))))


def _number(values: dict, key: str) -> float:
    try:
        return float(values.get(key, math.nan))
    except (TypeError, ValueError):
        return math.nan


def _bits(values: dict, key: str) -> int | None:
    """An integer of the diagnostics, None when it is missing or no number."""
    value = _number(values, key)
    return int(value) if math.isfinite(value) else None


class Supervisor:
    def __init__(self, hooks: Hooks, log, settings: Settings | None = None,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep) -> None:
        self.h = hooks
        self.log = log
        self.s = settings or Settings()
        self.clock = clock
        self.sleep = sleep
        self._lock = threading.Lock()
        self._job: dict | None = None
        self._stop = False
        self._estops = 0

    # The job --------------------------------------------------------------

    def status(self) -> dict:
        with self._lock:
            job = dict(self._job, steps=list(self._job["steps"])) if self._job else None
        return {"job": job, "default": self.s.default, "stand_up": self.s.stand_up,
                "choices": list(self.s.choices)}

    def busy(self) -> bool:
        with self._lock:
            return bool(self._job and self._job["state"] == "running")

    def set_default(self, name: str) -> str:
        if self.busy():
            raise RuntimeError("a sequence is running: it ends in the policy it started with")
        if self.s.choices and name not in self.s.choices:
            raise ValueError(f"{name} is not one of the policies Start can end in")
        self.s.default = name
        return name

    def stop(self) -> bool:
        """Ends a running sequence at its next step; what already runs keeps running."""
        self._stop = True
        return self.busy()

    def run(self, kind: str, on_end: Callable[[], None] | None = None) -> dict:
        """Starts "start" or "recover" on its own thread; the job is in status()."""
        if kind not in ("start", "recover"):
            raise ValueError(f"unknown sequence {kind}")
        with self._lock:
            if self._job and self._job["state"] == "running":
                raise RuntimeError(f"{self._job['kind']} is still running")
            self._job = {"kind": kind, "state": "running", "step": "", "steps": [],
                         "error": None, "target": self.s.default, "started": time.time()}
        self._stop = False
        self._estops = self.h.estops()
        thread = threading.Thread(target=self._run, args=(kind, on_end), name=f"sequence-{kind}",
                                  daemon=True)
        thread.start()
        return self.status()["job"]

    def _run(self, kind: str, on_end) -> None:
        state, error = "done", None
        try:
            if kind == "recover":
                self._recover()
            self._start()
        except Stopped as stopped:
            state, error = "stopped", str(stopped)
        except Exception as failure:  # noqa: BLE001 - every failure ends the job with its text
            # A call the E-stop cut short fails in its own words: it was the E-stop all the same.
            if self.h.estops() != self._estops:
                state, error = "stopped", "E-STOP: the sequence ended there"
            else:
                state, error = "failed", str(failure)
        with self._lock:
            self._job.update(state=state, error=error, ended=time.time())
        if error:
            self.log.note(f"{kind}: {error}", ERROR if state == "failed" else WARN)
        if on_end is not None:
            on_end()

    def _step(self, text: str) -> None:
        self._check()
        with self._lock:
            self._job["step"] = text
            self._job["steps"].append(text)
        self.log.note(f"{self._job['kind']}: {text}", WARN)

    def _check(self) -> None:
        if self.h.estops() != self._estops:
            raise Stopped("E-STOP: the sequence ended there")
        if self._stop:
            raise Stopped("stopped; what was running keeps running")

    def _wait(self, seconds: float) -> None:
        end = self.clock() + seconds
        while self.clock() < end:
            self._check()
            self.sleep(min(0.1, max(end - self.clock(), 0.0)))
        self._check()

    def _listed(self, name: str | None, seconds: float = 3.0) -> bool:
        """Waits for the controller list to show `name` owning the drives (None:
        nothing owning them). The list is polled about once a second, so just
        after a start or a stop it still tells the state before."""
        end = self.clock() + seconds
        while True:
            self._check()
            names = [c["name"] for c in self.h.running()]
            if (name in names) if name is not None else not names:
                return True
            if self.clock() >= end:
                return False
            self.sleep(0.2)

    # Start ----------------------------------------------------------------

    def _tilt(self) -> float:
        quaternion, age = self.h.imu()
        if quaternion is None or age is None or age > 1.0:
            raise RuntimeError("no fresh IMU: is the stack running? (Run page)")
        return tilt_of(quaternion)

    def _start(self) -> None:
        s = self.s
        self._step("looking at the robot")
        running = self.h.running()
        fallen = [c for c in running if c.get("fault")]
        if fallen:
            self._step(f"stopping {', '.join(c['name'] for c in fallen)} "
                       f"({fallen[0]['fault']['text']})")
            self.h.stop_controllers()
            self._listed(None)
            running = []
        names = [c["name"] for c in running]
        if s.default in names:
            self._step(f"{s.default} is already running")
            return
        tilt = self._tilt()
        if s.stand_up in names:
            self._stand_then_hand_over()
            return
        if names:
            # Something else balances it: the default takes over as on the Run page.
            if tilt > s.upright_rad:
                raise RuntimeError(f"{names[0]} is running and the robot is not upright "
                                   f"(tilt {math.degrees(tilt):.0f} deg): stop it first")
            self._step(f"{s.default} takes over from {names[0]}")
            self.h.swap(s.default)
            self._settle()
            return
        if tilt <= s.upright_rad:
            self._step(f"upright (tilt {math.degrees(tilt):.0f} deg): arming and starting {s.default}")
            self.h.arm_and_start(s.default)
            self._settle()
            return
        # Anything else is down: flat, on its back or propped on its legs, the
        # stand-up policy waits for the robot to rest and gets up from there.
        if self.h.prepare is not None:
            # Loaded now, while the robot lies: loading at the handover would
            # leave the stand-up policy holding it for seconds.
            self._step(f"loading {s.default}")
            self.h.prepare(s.default)
        self._step(f"down (tilt {math.degrees(tilt):.0f} deg): arming and starting {s.stand_up}")
        self.h.arm_and_start(s.stand_up)
        if not self._listed(s.stand_up):
            raise RuntimeError(f"{s.stand_up} did not start (the log says why)")
        self._stand_then_hand_over()

    def _stand_then_hand_over(self) -> None:
        s = self.s
        self._step(f"{s.stand_up} is getting the robot up")
        end = self.clock() + s.stand_timeout_s
        steady_since = None
        last = "no diagnostics yet"
        while True:
            self._check()
            now = self.clock()
            report = self.h.diagnostics(s.stand_up)
            values = (report or {}).get("values") or {}
            fresh = report is not None and (report.get("age_s") or 0.0) < 1.0
            status, phase = _bits(values, "status_mask"), _bits(values, "phase")
            fresh = fresh and status is not None and phase is not None
            status = status or 0
            if fresh and status & (RL_FALLEN | RL_OSCILLATION):
                raise RuntimeError(f"{s.stand_up} cut the drives "
                                   f"({'oscillation' if status & RL_OSCILLATION else 'fall'}): "
                                   "lay the robot flat and Start again")
            if s.stand_up not in [c["name"] for c in self.h.running()]:
                raise RuntimeError(f"{s.stand_up} stopped before the robot was up (the log says why)")
            tilt, rate = _number(values, "tilt_rad"), abs(_number(values, "rate_rad_s"))
            up = (fresh and phase == PHASE_POLICY
                  and not status & (RL_DISARMED | RL_WAITING_STILL)
                  and tilt < s.steady_rad and rate < s.steady_rad_s)
            if fresh:
                last = ("waiting for the robot to lie still" if status & RL_WAITING_STILL
                        else f"tilt {math.degrees(tilt):.0f} deg")
            if up:
                steady_since = now if steady_since is None else steady_since
                if now - steady_since >= s.steady_s:
                    break
            else:
                steady_since = None
            if now > end:
                raise RuntimeError(f"{s.stand_up} did not get the robot up in "
                                   f"{s.stand_timeout_s:.0f} s ({last}); it keeps running")
            self.sleep(0.2)
        self._step(f"up and still: {s.default} takes over")
        self.h.swap(s.default)
        self._settle()

    def _settle(self) -> None:
        """The default policy must still be running, unfallen, a little later."""
        s = self.s
        end = self.clock() + s.settle_s
        while True:
            self._check()
            running = {c["name"]: c for c in self.h.running()}
            mine = running.get(s.default)
            if mine is not None and mine.get("fault"):
                raise RuntimeError(f"{s.default} {mine['fault']['state']}: {mine['fault']['text']}")
            if self.clock() >= end:
                if mine is None:
                    raise RuntimeError(f"{s.default} is not running (the log says why)")
                break
            self.sleep(0.2)
        self._step(f"{s.default} is running")

    # Recover ----------------------------------------------------------------

    @staticmethod
    def _faulted(nodes: list[dict]) -> list[dict]:
        return [n for n in nodes if n.get("joint") and (n.get("axis_error") or n.get("fault_flags"))]

    @staticmethod
    def _silent(nodes: list[dict]) -> list[dict]:
        return [n for n in nodes if n.get("joint")
                and (n.get("heartbeat_age_s") is None or n["heartbeat_age_s"] > 1.0)]

    def _until_clean(self, seconds: float, only: set | None = None) -> list[dict]:
        """The drives still faulted or silent when `seconds` are over (of `only`, if given)."""
        end = self.clock() + seconds
        while True:
            self._check()
            nodes = self.h.nodes() or []
            bad = [n for n in self._faulted(nodes) + self._silent(nodes)
                   if only is None or n["node"] in only]
            if not bad or self.clock() >= end:
                return bad
            self.sleep(0.1)

    def _recover(self) -> None:
        nodes = self.h.nodes()
        running = self.h.running()
        if running and not any(c.get("fault") for c in running) \
                and not self._faulted(nodes or []) and not self._silent(nodes or []):
            # Pressed on a robot that balances: stopping its controller would drop it.
            self._step(f"{running[0]['name']} is running and no drive reports an error: "
                       "nothing to recover")
            return
        self._step("stopping the controllers")
        self.h.stop_controllers()
        self._listed(None)
        if nodes is None:
            # No view of the bus (simulation, or the monitor is off): clear blind.
            if self.h.clear_drives is not None:
                self._step("clearing drive errors")
                self.h.clear_drives()
                self._wait(0.5)
            return
        silent = self._silent(nodes)
        if silent:
            raise RuntimeError(f"{', '.join(n['joint'] for n in silent)} "
                               f"{'is' if len(silent) == 1 else 'are'} silent on the bus: is the "
                               "motor supply on? Check the power and the CAN cable")
        faulted = self._faulted(nodes)
        if not faulted:
            self._step("no drive reports an error")
            return
        told = set()
        for node in faulted:
            detail = self.h.drive_errors(node["node"]) if self.h.drive_errors else {}
            found = describe(node.get("axis_error") or 0, node.get("fault_flags") or 0, detail)
            # One line per distinct fault: a supply fault is the same on all six.
            if found["text"] not in told:
                told.add(found["text"])
                same = [n["joint"] for n in faulted
                        if (n.get("axis_error"), n.get("fault_flags"))
                        == (node.get("axis_error"), node.get("fault_flags"))]
                self._step(f"{', '.join(same)}: {found['text']}")
            if found["hold"]:
                raise RuntimeError(f"{node['joint']}: {found['hold']}. Not cleared from here")
        if self.h.clear_drives is None:
            raise RuntimeError("the panel cannot write to the drives' bus here")
        self._step(f"clearing the errors of {len(faulted)} "
                   f"drive{'s' if len(faulted) != 1 else ''}")
        self.h.clear_drives()
        still = self._until_clean(self.s.clear_wait_s)
        if still and self.h.reboot_drives is not None:
            ids = sorted({n["node"] for n in still})
            self._step(f"{', '.join(n['joint'] for n in still)} kept the fault: rebooting "
                       f"{'it' if len(ids) == 1 else 'them'} (as a power cycle does)")
            self.h.reboot_drives(ids)
            self._wait(1.5)                 # deaf and silent while it boots
            still = self._until_clean(self.s.reboot_wait_s, set(ids))
            if not still:
                self.h.clear_drives()       # the others may have seen the bus drop
                still = self._until_clean(self.s.clear_wait_s)
        if still:
            raise RuntimeError(f"{', '.join(n['joint'] for n in still)} "
                               f"{'keeps its' if len(still) == 1 else 'keep their'} fault after "
                               "a clear and a reboot: switch the motor supply off and on, and "
                               "look at the drive")
        self._step("the drives are clear")
