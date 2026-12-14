"""The path follower against a robot that does what the sticks say, late and not exactly."""

import math

import pytest

from sandro_gui.pathdrive import Follower, Settings, resample


class Robot:
    """A unicycle: full stick is `v` m/s and `w` rad/s, reached with a lag."""

    def __init__(self, x=0.0, y=0.0, yaw=0.0, v=0.8, w=1.5, lag_s=0.25):
        self.x, self.y, self.yaw, self.v, self.w, self.lag = x, y, yaw, v, w, lag_s
        self.speed = self.rate = 0.0
        self.t = 0.0
        self.age = 0.02
        self.localized = True
        self.trace = []

    def pose(self):
        return {"x": self.x, "y": self.y, "yaw": self.yaw, "age_s": self.age, "localized": self.localized}

    def step(self, sticks, dt=0.05):
        k = dt / (self.lag + dt)
        self.speed += k * (sticks["ly"] * self.v - self.speed)
        self.rate += k * (-sticks["lx"] * self.w - self.rate)
        self.yaw += self.rate * dt
        self.x += self.speed * math.cos(self.yaw) * dt
        self.y += self.speed * math.sin(self.yaw) * dt
        self.t += dt
        self.trace.append((self.x, self.y))


def drive(robot, follower, seconds=60.0):
    while robot.t < seconds:
        sticks = follower.sticks()
        robot.step(sticks)
        if follower.state in ("done", "stopped") and abs(robot.speed) < 0.01 and abs(robot.rate) < 0.01:
            break
    return follower.status()


def follower_for(robot, **settings):
    return Follower(robot.pose, Settings(**settings), clock=lambda: robot.t)


def off_line(trace, points):
    line = resample(points, 0.02)
    return max(min(math.hypot(x - px, y - py) for px, py in line) for x, y in trace)


def test_resample_keeps_the_ends_and_the_spacing():
    line = resample([(0, 0), (1, 0), (1, 0.33)], 0.05)
    assert line[0] == (0, 0) and line[-1] == pytest.approx((1, 0.33))
    steps = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(line, line[1:-1])]
    assert max(steps) <= 0.05 + 1e-9 and min(steps) > 0.03


@pytest.mark.parametrize("v, w", [(0.8, 1.5), (0.4, 1.0), (1.5, 3.0)])
def test_it_drives_a_path_with_a_corner_to_its_end(v, w):
    # Whatever the running controller makes of a full stick.
    points = [(0, 0), (2, 0), (2, 1.5), (0.5, 1.5)]
    robot = Robot(v=v, w=w)
    follower = follower_for(robot)
    follower.set(points)
    status = drive(robot, follower)
    assert status["state"] == "done", status
    assert math.hypot(robot.x - 0.5, robot.y - 1.5) < 0.2
    assert off_line(robot.trace, points) < 0.25
    assert follower.sticks() == {"lx": 0.0, "ly": 0.0, "hold": True}    # and stays there


def test_a_path_behind_the_robot_it_first_turns_on_the_spot():
    robot = Robot(yaw=0.0)
    follower = follower_for(robot)
    follower.set([(0, 0), (-2, 0)])
    for _ in range(10):
        sticks = follower.sticks()
        robot.step(sticks)
    assert sticks["ly"] == 0.0 and abs(sticks["lx"]) >= 0.2
    assert math.hypot(robot.x, robot.y) < 0.05
    assert drive(robot, follower)["state"] == "done"
    assert abs(robot.x + 2.0) < 0.2 and abs(robot.y) < 0.2


def test_started_beside_the_path_it_joins_it():
    robot = Robot(x=0.3, y=-0.4, yaw=1.0)
    follower = follower_for(robot)
    follower.set([(0, 0), (3, 0)])
    assert drive(robot, follower)["state"] == "done"
    assert abs(robot.y) < 0.1


def test_a_path_that_crosses_itself_is_driven_in_the_order_drawn():
    points = [(0, 0), (2, 0), (2, 1), (1, 1), (1, -1)]
    robot = Robot()
    follower = follower_for(robot)
    follower.set(points)
    assert drive(robot, follower)["state"] == "done"
    assert math.hypot(robot.x - 1, robot.y + 1) < 0.2
    assert max(y for _, y in robot.trace) > 0.8        # it went round, not straight down the crossing


def test_without_a_fresh_pose_or_a_found_robot_it_stands():
    robot = Robot()
    follower = follower_for(robot)
    follower.set([(0, 0), (2, 0)])
    for _ in range(20):
        robot.step(follower.sticks())
    assert robot.speed > 0.1
    robot.age = 1.0
    assert follower.sticks()["ly"] == 0.0                # at once, not slewed
    assert follower.status()["state"] == "stopped" and "pose" in follower.status()["reason"]
    robot.age, robot.localized = 0.02, False
    assert follower.sticks()["ly"] == 0.0 and "found" in follower.status()["reason"]
    robot.localized = True
    assert drive(robot, follower)["state"] == "done"     # and goes on once it knows again


def test_carried_away_from_the_path_it_stands():
    robot = Robot()
    follower = follower_for(robot)
    follower.set([(0, 0), (2, 0)])
    robot.y = 1.5
    assert follower.sticks()["ly"] == 0.0
    assert "from the path" in follower.status()["reason"]


def test_released_and_held_again_it_goes_on_from_where_it_is():
    robot = Robot()
    follower = follower_for(robot)
    follower.set([(0, 0), (3, 0)])
    for _ in range(40):
        robot.step(follower.sticks())
    follower.release()
    assert follower.status()["state"] == "ready" and follower.status()["done_m"] > 0.5
    first = follower.sticks()
    assert 0.0 < first["ly"] <= 0.15                     # from rest again
    assert drive(robot, follower)["state"] == "done"


def test_paths_it_will_not_take():
    follower = Follower(lambda: None)
    for bad in ([], [[0, 0]], [[0, 0], [0.05, 0]], "x", [[0, 0], [math.nan, 1]], [[0, 0], [500, 0]]):
        with pytest.raises(ValueError):
            follower.set(bad)
    assert follower.status()["state"] == "idle"
    assert follower.sticks() == {"lx": 0.0, "ly": 0.0, "hold": True}
    follower.set([[0, 0], [1, 0]])
    assert follower.status(points=True)["points"][-1] == [1.0, 0.0]
    assert follower.clear()["state"] == "idle"


def test_the_touch_pad_drives_the_path_only_while_its_button_is_held():
    from sandro_gui import touch
    robot = Robot()
    now, sent = [0.0], []
    follower = Follower(robot.pose, clock=lambda: now[0])
    pad = touch.TouchPad({"timeout_s": 0.35, "release_s": 1.0}, lambda a, b: sent.append((list(a), list(b))),
                         clock=lambda: now[0], thread=False, path=follower)
    with pytest.raises(ValueError, match="no path"):
        pad.update({"client": "a", "hold": True, "path": True})
    follower.set([(0, 0), (2, 0)])
    # The page's own sticks are not what drives: the follower's are.
    for _ in range(10):
        pad.update({"client": "a", "hold": True, "path": True, "lx": 1.0, "ly": -1.0})
        pad.tick()
        now[0] += 0.05
    axes, buttons = sent[-1]
    assert axes[1] > 0.3 and axes[0] == 0.0 and buttons[9] == 1     # forward, straight, deadman
    assert pad.status()["path"] and follower.status()["state"] == "driving"
    now[0] += 0.4                                       # the finger, or the phone, is gone
    pad.tick()
    axes, buttons = sent[-1]
    assert axes[1] == 0.0 and not any(buttons) and not pad.status()["path"]
    assert follower.status()["state"] == "ready"
    # The speed slider scales it as it scales the sticks.
    pad.update({"client": "a", "hold": True, "path": True, "speed": 0.5})
    for _ in range(10):
        pad.update({"client": "a", "hold": True, "path": True, "speed": 0.5})
        pad.tick()
        now[0] += 0.05
    assert 0.2 < sent[-1][0][1] <= 0.26
    # At the slider's least it still moves: the follower's floor is not scaled away.
    pad.update({"client": "a", "hold": False})
    for _ in range(20):
        pad.update({"client": "a", "hold": True, "path": True, "speed": 0.1})
        pad.tick()
        now[0] += 0.05
    assert sent[-1][0][1] == pytest.approx(0.22)
    # Released by the page: the next hold starts from rest.
    pad.update({"client": "a", "hold": False})
    assert follower.out == (0.0, 0.0)


def test_the_recognition_is_kept_on_only_while_the_panel_asks(monkeypatch):
    from sandro_gui.who import Who
    now, calls = [0.0], []
    who = Who({"ttl_s": 20.0}, clock=lambda: now[0])

    def call(path, body=None):
        calls.append(path)
        return {"enabled": path != "/disable", "people": []}

    monkeypatch.setattr(who, "_call", call)
    assert who.status() == {"enabled": True, "people": [], "available": True, "on": False}
    assert who.act("on")["on"] and calls[-1] == "/enable"
    now[0] += 1.0
    who.status()
    assert calls[-1] == "/status"
    now[0] += 6.0                       # a quarter of the time it would stay on by itself
    who.status()
    assert calls[-1] == "/enable"
    assert not who.act("off")["on"] and calls[-1] == "/disable"
    now[0] += 30.0
    who.status()
    assert calls[-1] == "/status"       # switched off here, it is not asked for again
    with pytest.raises(ValueError):
        who.act("dance")


def test_a_recognition_service_that_is_not_there_is_said_not_raised():
    from sandro_gui.who import Who
    who = Who({"port": 9, "timeout_s": 0.2})
    status = who.status()
    assert status["available"] is False and "does not answer" in status["error"]
    with pytest.raises(RuntimeError):
        who.act("enrol")


def test_the_phone_may_hold_follow():
    from sandro_gui import touch
    from sandro_gui.gamepad import SDL_BUTTONS
    sent = []
    pad = touch.TouchPad({}, lambda a, b: sent.append((list(a), list(b))), clock=lambda: 0.0, thread=False)
    pad.update({"client": "a", "hold": True, "buttons": ["r1", "square"]})
    pad.tick()
    buttons = sent[-1][1]
    assert buttons[SDL_BUTTONS.index("r1")] == 1 and buttons[SDL_BUTTONS.index("l1")] == 1
    assert buttons[SDL_BUTTONS.index("square")] == 0          # not the assist's mode button
