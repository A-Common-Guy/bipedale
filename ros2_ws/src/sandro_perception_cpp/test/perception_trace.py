"""Traces: what one run feeds the estimator, in a file the C++ core replays (src/replay.cpp).

`Recorder` holds a HeightProfile and a Follower of sandro_perception that write down every
call made to them, so sandro_perception's rendered-depth harness (`drive`, `watch`) drives
them unchanged, and at each query keeps what the Python core answers. `run_cpp()` hands the
trace to the C++ replay tool and reads what that answers; `compare()` holds the two against
each other.

The trace, little-endian: "SPTR", u32 count and that many f64 settings (`settings_values`),
u32 count and the fan's angles (f64, rad); then records, each a one-byte tag and
  S  13 f64: t, the four leg angles, the two wheel rates, the quaternion, pitch and yaw rate
  D  6 f64: t, fx, fy, cx, cy, scale; u32 height, width; u8 type (0 float32, 1 uint16); pixels
  F  f64 t: the follower takes the last image's points
  T  f64 t: the target is asked for
  X  2 f64: the odometry moved by hand
  M  nothing: what the node does with the map five times a second (timed, no output)
  Q  f64 t (nan: now): everything is written out
The output: a record per D (i32 cells refreshed, i32 images so far), per T (5 f64: valid,
range, bearing, speed away, age) and per Q (`parse_output`).
"""

from __future__ import annotations

import dataclasses
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

PERCEPTION = Path(__file__).resolve().parents[2] / "sandro_perception"
for path in (PERCEPTION / "test", PERCEPTION):
    if path.is_dir() and str(path) not in sys.path:
        sys.path.insert(0, str(path))

from sandro_perception.follow import Follower                           # noqa: E402
from sandro_perception.follow import Settings as FollowSettings          # noqa: E402
from sandro_perception.height_profile import HeightProfile, Settings     # noqa: E402

FAN = tuple(math.radians(v) for v in (-60.0, -45.0, -30.0, -15.0, 0.0, 15.0, 30.0, 45.0, 60.0, 180.0))
OFFSET = (0.027, 0.0, -0.070)       # base_link in the IMU's frame
LEGS = ("right_motor_inner", "right_motor_outer", "left_motor_inner", "left_motor_outer")


def settings_values(s: Settings, f: FollowSettings, offset, clear_max: float) -> list:
    m, b = s.mount, s.body
    return [m.x_m, m.y_m, m.z_m, m.pitch_rad, m.roll_rad, m.yaw_rad,
            b.pivot_z_m, b.rear_pivot_x_m, b.front_pivot_x_m, b.base_m, b.upper_m, b.lower_m,
            b.wheel_radius_m, b.half_track_m,
            s.cell_m, s.cells, s.window_ahead_m, s.min_range_m, s.max_range_m, s.stride, s.min_points,
            s.blend, s.spread, s.confirm_m, s.confirm_s, s.footprint_m, s.max_age_s, s.band_m[0],
            s.band_m[1], s.floor_rate_m_s, s.history_s, s.step_m, s.gap_m, s.slope, s.drop_m,
            float(s.void_floor), s.corridor_margin_m,
            f.low_m, f.high_m, f.gate_near_m, f.gate_far_m, f.gate_half_m, f.radius_m, f.core_m,
            f.widen_m_s, f.widen_max_m, f.min_points, f.max_width_m, f.blend, f.velocity_blend,
            f.max_speed_m_s, f.predict_s, f.regate_s, f.search_s,
            *offset, clear_max]


class Recorder:
    """A HeightProfile and a Follower that write down what they are fed. every: a query
    after every so many images (0: only those asked for); uint16: the images go in as a
    D435's 16-bit millimetres, as the node passes them."""

    def __init__(self, settings: Settings | None = None, follow: FollowSettings | None = None, fan=FAN,
                 clear_max: float = 2.0, every: int = 4, uint16: bool = False, keep: bool = True) -> None:
        recorder = self
        self.fan, self.clear_max, self.every, self.uint16, self.keep = tuple(fan), clear_max, every, uint16, keep
        self.expected: list = []
        self.depth_images = 0
        self.times: dict = {}           # seconds per call of the Python core, by kind (the benchmark)
        clock = time.perf_counter

        class Profile(HeightProfile):
            def update_state(self, t, joints, wheel_velocity, quaternion_xyzw, pitch_rate, yaw_rate=0.0):
                recorder.trace += b"S" + struct.pack("<13d", t, *(joints[name] for name in LEGS), *wheel_velocity,
                                                     *quaternion_xyzw, pitch_rate, yaw_rate)
                started = clock()
                super().update_state(t, joints, wheel_velocity, quaternion_xyzw, pitch_rate, yaw_rate)
                recorder.times.setdefault("state", []).append(clock() - started)

            def add_depth(self, t, depth_m, fx, fy, cx, cy, scale=1.0):
                image = np.asarray(depth_m)
                if recorder.uint16 and image.dtype != np.uint16:
                    image, scale = np.clip(np.rint(image * 1e3), 0, 65535).astype(np.uint16), 1e-3
                kind = 1 if image.dtype == np.uint16 else 0
                image = np.ascontiguousarray(image, dtype="<u2" if kind else "<f4")
                recorder.trace += (b"D" + struct.pack("<6dIIB", t, fx, fy, cx, cy, scale, *image.shape, kind)
                                   + image.tobytes())
                started = clock()
                refreshed = super().add_depth(t, image, fx, fy, cx, cy, scale)
                recorder.times.setdefault("depth", []).append(clock() - started)
                if recorder.keep:
                    recorder.expected.append(("D", refreshed, self.images))
                recorder.depth_images += 1
                if recorder.every and recorder.depth_images % recorder.every == 0:
                    recorder.query()
                return refreshed

        class Following(Follower):
            def update(self, t, points, floor, x, y, yaw):
                recorder.trace += b"F" + struct.pack("<d", t)
                super().update(t, points, floor, x, y, yaw)
                recorder.target(t)

        self.profile = Profile(settings)
        self.follower = Following(follow)
        values = settings_values(self.profile.s, self.follower.s, OFFSET, clear_max)
        self.trace = bytearray(b"SPTR" + struct.pack(f"<I{len(values)}d", len(values), *values)
                               + struct.pack(f"<I{len(self.fan)}d", len(self.fan), *self.fan))

    def shift(self, dx: float, dy: float = 0.0) -> None:
        self.profile.x += dx
        self.profile.y += dy
        self.trace += b"X" + struct.pack("<2d", dx, dy)

    def node_map(self) -> None:
        """A map as the node makes it five times a second (the benchmark's record): the
        local map, the fan and the drop ahead, the pose. Timed, nothing is kept."""
        self.trace += b"M"
        p, clock, times = self.profile, time.perf_counter, self.times
        started = clock()
        local = p.local_map()
        times.setdefault("local_map", []).append(clock() - started)
        started = clock()
        p.clear_fan(self.fan, local, self.clear_max)
        p.clear_fan((0.0,), local, self.clear_max, drops_only=True)
        times.setdefault("clear_fan", []).append(clock() - started)
        started = clock()
        p.pose(OFFSET)
        times.setdefault("pose", []).append(clock() - started)

    def node_follow(self, t: float) -> None:
        """The follower fed as the node feeds it after an image (timed with the points' assembly)."""
        p = self.profile
        if p._kept is None:
            return
        self.trace += b"F" + struct.pack("<d", t)
        started = time.perf_counter()
        Follower.update(self.follower, t, p.last_points, float(np.mean(p.floor)), p.x, p.y, p.yaw)
        self.times.setdefault("follow", []).append(time.perf_counter() - started)

    def target(self, t: float) -> None:
        self.trace += b"T" + struct.pack("<d", t)
        p = self.profile
        target = self.follower.target(t, p.x, p.y, p.yaw)
        if self.keep:
            self.expected.append(("T", (1.0, *target) if target is not None else (0.0,) * 5))

    def query(self, t: float | None = None) -> None:
        p = self.profile
        if p.time is None:
            return
        self.trace += b"Q" + struct.pack("<d", math.nan if t is None else t)
        if not self.keep:
            return
        local = p.local_map(t)
        fit = p.last_fit if p._kept is not None else None
        points = p.last_points
        position, angles = p.pose(OFFSET)
        self.expected.append(("Q", {
            "height": p.height.copy(), "seen": p.seen.copy(), "candidate": p.candidate.copy(),
            "candidate_seen": p.candidate_seen.copy(), "key_i": p.key_i.copy(), "key_j": p.key_j.copy(),
            "cells": local[0].copy(), "corner": np.array(local[1]),
            "fan": p.clear_fan(self.fan, local, self.clear_max).copy(),
            "drops": p.clear_fan(self.fan, local, self.clear_max, drops_only=True).copy(),
            "pose": np.array([*position, *angles, *p.pose()[0], p.x, p.y, p.speed, *p.floor, p.time]),
            "fit": np.array(fit, dtype=float) if fit is not None else np.full(4, np.nan),
            "points": points.copy() if points is not None else np.zeros((0, 3))}))


def replay_tool() -> str | None:
    """The C++ replay tool: where the build says (SANDRO_PERCEPTION_REPLAY), or installed."""
    path = os.environ.get("SANDRO_PERCEPTION_REPLAY")
    if path and os.path.isfile(path):
        return path
    try:
        from ament_index_python.packages import get_package_prefix
        path = os.path.join(get_package_prefix("sandro_perception_cpp"), "lib", "sandro_perception_cpp", "replay")
        if os.path.isfile(path):
            return path
    except Exception:       # no ament index, or the package is not in it
        pass
    return shutil.which("replay")


def parse_output(raw: bytes, fan: int) -> list:
    """The replay's records: ("D", refreshed, images), ("T", five values), ("Q", dict)."""
    out, at = [], 0

    def take(dtype, count):
        nonlocal at
        values = np.frombuffer(raw, dtype=dtype, count=count, offset=at)
        at += values.nbytes
        return values

    while at < len(raw):
        tag = raw[at:at + 1]
        at += 1
        if tag == b"D":
            refreshed, images = take("<i4", 2)
            out.append(("D", int(refreshed), int(images)))
        elif tag == b"T":
            out.append(("T", tuple(take("<f8", 5).tolist())))
        elif tag == b"Q":
            n = int(take("<u4", 1)[0])
            record = {"height": take("<f4", n * n).reshape(n, n), "seen": take("<f8", n * n).reshape(n, n),
                      "candidate": take("<f4", n * n).reshape(n, n),
                      "candidate_seen": take("<f8", n * n).reshape(n, n),
                      "key_i": take("<i8", n * n).reshape(n, n), "key_j": take("<i8", n * n).reshape(n, n),
                      "cells": take("i1", n * n).reshape(n, n), "corner": take("<f8", 2),
                      "fan": take("<f8", fan), "drops": take("<f8", fan), "pose": take("<f8", 15),
                      "fit": take("<f8", 4)}
            record["points"] = take("<f8", 3 * int(take("<u4", 1)[0])).reshape(-1, 3)
            out.append(("Q", record))
        else:
            raise ValueError(f"unknown record {tag!r} in the replay's output")
    return out


def run_cpp(recorder: Recorder, directory, name: str = "trace", output: bool = True):
    """Replay the recorder's trace with the C++ core: (its records, its timings)."""
    tool = replay_tool()
    if tool is None:
        raise FileNotFoundError("the replay tool of sandro_perception_cpp is not built")
    trace, result = Path(directory) / f"{name}.bin", Path(directory) / f"{name}.out"
    trace.write_bytes(recorder.trace)
    done = subprocess.run([tool, str(trace), *([str(result)] if output else [])], capture_output=True,
                          text=True, check=True)
    records = parse_output(result.read_bytes(), len(recorder.fan)) if output else []
    return records, json.loads(done.stdout)


def _difference(a, b) -> float:
    """The largest difference of two arrays; nan where both are nan counts as none."""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    if a.shape != b.shape:
        return math.inf
    both = np.isnan(a) & np.isnan(b)
    with np.errstate(invalid="ignore"):
        d = np.where(both | (a == b), 0.0, np.abs(a - b))
    return float(np.nan_to_num(d, nan=math.inf).max()) if d.size else 0.0


def compare(expected: list, got: list, max_age_s: float = 8.0) -> dict:
    """The two cores' answers side by side: for each quantity the largest difference over
    the run (0.0: the same bits everywhere), and counts of what is not a matter of size."""
    report = {"records": len(expected), "queries": 0, "images": 0, "targets": 0,
              "order": [e[0] for e in expected] == [g[0] for g in got],
              "refreshed_differs": 0, "cells_differ": 0, "keys_differ": 0, "known_differ": 0,
              "points_count_differs": 0, "target_presence_differs": 0,
              "height_m": 0.0, "height_known_m": 0.0, "candidate_m": 0.0, "seen_s": 0.0, "fan_m": 0.0,
              "drops_m": 0.0, "pose": 0.0, "fit": 0.0, "points_m": 0.0, "target": 0.0, "corner_m": 0.0}

    def worst(key, value):
        report[key] = max(report[key], value)

    for e, g in zip(expected, got):
        if e[0] != g[0]:
            continue
        if e[0] == "D":
            report["images"] += 1
            report["refreshed_differs"] += e[1:] != g[1:]
        elif e[0] == "T":
            report["targets"] += 1
            report["target_presence_differs"] += e[1][0] != g[1][0]
            worst("target", _difference(e[1], g[1]))
        else:
            report["queries"] += 1
            a, b = e[1], g[1]
            report["cells_differ"] += int((a["cells"] != b["cells"]).sum())
            report["keys_differ"] += int(((a["key_i"] != b["key_i"]) | (a["key_j"] != b["key_j"])).sum())
            now = a["pose"][-1]
            known_a, known_b = now - a["seen"] <= max_age_s, now - b["seen"] <= max_age_s
            report["known_differ"] += int((known_a != known_b).sum())
            worst("height_m", _difference(a["height"], b["height"]))
            worst("height_known_m", _difference(a["height"][known_a & known_b], b["height"][known_a & known_b]))
            worst("candidate_m", _difference(a["candidate"], b["candidate"]))
            worst("seen_s", max(_difference(a["seen"], b["seen"]),
                                _difference(a["candidate_seen"], b["candidate_seen"])))
            worst("fan_m", _difference(a["fan"], b["fan"]))
            worst("drops_m", _difference(a["drops"], b["drops"]))
            worst("pose", _difference(a["pose"], b["pose"]))
            worst("corner_m", _difference(a["corner"], b["corner"]))
            worst("fit", _difference(a["fit"], b["fit"]))
            if a["points"].shape != b["points"].shape:
                report["points_count_differs"] += 1
            else:
                worst("points_m", _difference(a["points"], b["points"]))
    return report


def copy_settings(**changes) -> Settings:
    return dataclasses.replace(Settings(), **changes)
