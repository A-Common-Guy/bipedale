"""The perception node's maps as the page reads them (no ROS in here).

Two maps come from sandro_perception: the local one, a small window in the
odom frame that travels with the robot (/local_map), and the world map, which
stays and grows as the robot explores (/map, in the map frame). Both reach the
browser as text, a character per cell. The world map is large, a home is up to
600 x 600 cells, so it is turned into text once, when it arrives, and a browser
that already has that revision is answered without the cells.

The perception node's diagnostics say where the robot is in the world map and
how the odom frame lies in it: p_map = R(yaw) * p_odom + (x, y).
"""

from __future__ import annotations

import math
import threading
import time

# An OccupancyGrid's cells (-1 unknown, 0 free, 100 occupied) as the characters the page reads.
# 90 is sandro_perception's edge of a drop.
MAP_CELLS = bytes(0x20 if v == 255 else 0x76 if v == 90 else 0x23 if 50 <= v <= 100 else 0x2E for v in range(256))


def encode(data, width: int, height: int) -> str | None:
    """A grid's cells as text, a row per y from the origin up, a character per x: ' ' not
    seen, '.' free, '#' obstacle, 'v' the edge of a drop. None when the size does not fit."""
    cells = bytes(data.tobytes() if hasattr(data, "tobytes") else bytes(v & 0xFF for v in data))
    if len(cells) != width * height:
        return None
    return cells.translate(MAP_CELLS).decode("ascii")


def to_map(correction: dict, x: float, y: float, yaw: float = 0.0) -> tuple[float, float, float]:
    """A pose of the odom frame in the map frame; correction is {x, y, yaw_deg} of map -> odom."""
    turn = math.radians(correction["yaw_deg"])
    c, s = math.cos(turn), math.sin(turn)
    return correction["x"] + c * x - s * y, correction["y"] + s * x + c * y, yaw + turn


def to_odom(correction: dict, x: float, y: float, yaw: float = 0.0) -> tuple[float, float, float]:
    """The other way: a pose of the map frame in the odom frame."""
    turn = math.radians(correction["yaw_deg"])
    c, s = math.cos(turn), math.sin(turn)
    dx, dy = x - correction["x"], y - correction["y"]
    return c * dx + s * dy, -s * dx + c * dy, yaw - turn


def pose(values: dict | None) -> tuple[dict | None, dict | None]:
    """(pose, correction) from the perception node's diagnostics: base_link in the map frame
    with its uncertainty, and the transform map -> odom. (None, None) from a node that
    builds no world map."""
    values = values or {}
    keys = ("map_x_m", "map_y_m", "map_yaw_deg", "map_odom_x_m", "map_odom_y_m", "map_odom_yaw_deg")
    if not all(isinstance(values.get(key), (int, float)) and math.isfinite(values[key]) for key in keys):
        return None, None

    def number(key):
        value = values.get(key)
        return float(value) if isinstance(value, (int, float)) and math.isfinite(value) else None

    x, y, yaw, odom_x, odom_y, odom_yaw = (float(values[key]) for key in keys)
    return ({"x": x, "y": y, "yaw_deg": yaw, "sigma_m": number("map_sigma_m"),
             "sigma_deg": number("map_sigma_deg"),
             # A node that does not say is not looking for the robot.
             "localized": values.get("map_localized", 1.0) != 0.0},
            {"x": odom_x, "y": odom_y, "yaw_deg": odom_yaw})


class WorldMap:
    """The latest world map, as text made once per message, with a revision per message."""

    def __init__(self, clock=time.monotonic, revision: int | None = None) -> None:
        self._clock = clock
        # From the wall clock: a browser that outlives a restart of the panel never
        # holds a revision the new process gives to another map (one comes every 2 s
        # at most).
        self.revision = int(time.time()) if revision is None else revision
        self._held: tuple[dict, str, float] | None = None
        self._arrived = threading.Event()

    @property
    def held(self) -> bool:
        return self._held is not None

    def update(self, frame: str, resolution: float, width: int, height: int, origin, data) -> bool:
        """Keep a grid that arrived; False, and the one before stays, when it is malformed."""
        cells = encode(data, width, height)
        if cells is None or not width or not height:
            return False
        self.revision += 1
        self._held = ({"frame": frame, "resolution": resolution, "width": width, "height": height,
                       "origin": [origin[0], origin[1]], "revision": self.revision}, cells, self._clock())
        self._arrived.set()
        return True

    def clear(self) -> None:
        self._held = None
        self._arrived.clear()

    def wait(self, timeout: float) -> bool:
        """Until a map is held, for at most `timeout` s."""
        return self._arrived.wait(timeout)

    def answer(self, since: int | None = None) -> dict | None:
        """/api/worldmap's map: None without one, and without the cells for a browser that
        has this revision (`since`)."""
        held = self._held
        if held is None:
            return None
        about, cells, stamp = held
        answer = dict(about, age_s=self._clock() - stamp)
        if since != about["revision"]:
            answer["cells"] = cells
        return answer
