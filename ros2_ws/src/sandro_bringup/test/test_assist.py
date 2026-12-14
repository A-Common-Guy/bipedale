"""assist.py: what the drive assist does to a command, for the fan of free distances ahead."""

import math

from sandro_bringup import assist

FREE = [(math.radians(a), 2.0) for a in (-60, -45, -30, -15, 0, 15, 30, 45, 60)]


def fan(**blocked):
    """FREE with some headings (deg, as m15 / p30 / p0) shorter."""
    table = {round(math.degrees(a)): d for a, d in FREE}
    for key, distance in blocked.items():
        table[int(key[1:]) * (-1 if key[0] == "m" else 1)] = distance
    return [(math.radians(a), d) for a, d in sorted(table.items())]


def test_off_and_without_fresh_data_the_command_is_the_drivers():
    box = fan(p0=0.4)
    assert assist.apply("off", 0.5, 0.3, box, 0.1, 1.5)[:2] == (0.5, 0.3)
    for data, age in ((None, None), (box, 0.7), (box, None), ([], 0.1)):
        forward, yaw, state = assist.apply("avoid", 0.5, 0.3, data, age, 1.5)
        assert (forward, yaw) == (0.5, 0.3) and not state.data and not state.limiting
    assert assist.apply("nonsense", 0.5, 0.3, box, 0.1, 1.5)[2].mode == "off"


def test_slow_brakes_into_a_stop_short_of_the_obstacle_and_leaves_the_rest_alone():
    s = assist.Settings()
    assert assist.speed_limit(2.0, s) is None                       # nothing in the way
    assert assist.speed_limit(s.stop_m, s) == 0.0 and assist.speed_limit(0.1, s) == 0.0
    # From the limit, braking at decel_m_s2 ends stop_m short.
    limit = assist.speed_limit(1.0, s)
    assert abs(limit ** 2 / (2 * s.decel_m_s2) - (1.0 - s.stop_m)) < 1e-9
    forward, yaw, state = assist.apply("slow", 0.5, 0.3, fan(p0=0.5), 0.0, 1.5)
    assert abs(forward - math.sqrt(2 * 0.5 * 0.2)) < 1e-9 and yaw == 0.3 and state.limiting
    assert assist.apply("slow", 0.5, 0.0, fan(p0=0.25), 0.0, 1.5)[0] == 0.0
    # Slower than the limit, reversing, turning on the spot: untouched.
    assert assist.apply("slow", 0.1, 0.0, fan(p0=0.5), 0.0, 1.5)[0] == 0.1
    assert assist.apply("slow", -0.4, 0.0, fan(p0=0.1), 0.0, 1.5)[:2] == (-0.4, 0.0)
    assert assist.apply("slow", 0.0, 1.0, fan(p0=0.1), 0.0, 1.5)[:2] == (0.0, 1.0)
    # An old reading counts the distance driven since.
    late = assist.apply("slow", 0.5, 0.0, fan(p0=0.5), 0.2, 1.5)[2]
    assert abs(late.clear_m - 0.4) < 1e-9
    # slow never steers.
    assert assist.apply("slow", 0.5, 0.0, fan(p0=0.5, m15=0.5), 0.0, 1.5)[1] == 0.0


def test_avoid_steers_to_the_free_side_and_only_stops_at_a_wall():
    # A box ahead and to the right: left is free.
    box = fan(p0=0.5, m15=0.5, m30=0.6)
    forward, yaw, state = assist.apply("avoid", 0.5, 0.0, box, 0.0, 1.5)
    assert state.steer_rad > 0.0 and 0.0 < yaw <= assist.Settings().steer_max_rad_s
    assert forward < 0.5 and state.limiting
    # Mirrored: to the right.
    assert assist.apply("avoid", 0.5, 0.0, fan(p0=0.6, p15=0.6, p30=0.7), 0.0, 1.5)[1] < 0.0
    # Standing in front of it, stick still forward: it turns on the spot.
    forward, yaw, _ = assist.apply("avoid", 0.5, 0.0, fan(p0=0.25, m15=0.3), 0.0, 1.5)
    assert forward == 0.0 and yaw > 0.0
    # A wall square across at 0.5 m reads 0.5 / cos(angle): no heading is worth the turn.
    wall = [(a, min(2.0, 0.5 / math.cos(a))) for a, _ in FREE]
    forward, yaw, state = assist.apply("avoid", 0.5, 0.0, wall, 0.0, 1.5)
    assert yaw == 0.0 and state.steer_rad == 0.0 and forward < 0.5
    # Far obstacles, a free track and a driver who is not pushing forward: no steering.
    assert assist.apply("avoid", 0.5, 0.0, fan(p0=1.5, m15=1.5), 0.0, 1.5)[1] == 0.0
    assert assist.apply("avoid", 0.5, 0.2, FREE, 0.0, 1.5)[:2] == (0.5, 0.2)
    assert assist.apply("avoid", 0.0, 0.0, box, 0.0, 1.5)[1] == 0.0
    # The added yaw stays within the controller's own limit.
    assert assist.apply("avoid", 0.5, 1.4, box, 0.0, 1.5)[1] == 1.5


def test_avoid_keeps_the_side_it_chose():
    # A post dead ahead, both sides equally free: the first choice stands while it turns.
    post = fan(p0=0.6)
    first = assist.apply("avoid", 0.5, 0.0, post, 0.0, 1.5)[2]
    assert first.steer_rad != 0.0
    mirrored = assist.State(mode="avoid", steer_rad=-first.steer_rad)
    assert assist.apply("avoid", 0.5, 0.0, post, 0.0, 1.5, first)[2].steer_rad == first.steer_rad
    assert assist.apply("avoid", 0.5, 0.0, post, 0.0, 1.5, mirrored)[2].steer_rad == -first.steer_rad


def test_the_hints_message():
    nan = float("nan")
    read = assist.hints([2.0, nan, nan, nan, nan, 0.0, 1.5, 0.26, 2.0])
    assert read.fan == [(0.0, 1.5), (0.26, 2.0)] and read.drop_m == 2.0 and read.target is None
    assert assist.hints([0.9, 1.1, -0.2, 0.3, 0.0, 0.0, 1.5]).target == (1.1, -0.2, 0.3, 0.0)
    for bad in ([], [2.0, nan, nan, nan, nan], [2.0, nan, nan, nan, nan, 0.0], [2.0, nan, nan, nan, nan, 0.0, nan],
                [nan, 1.0, 0.0, 0.0, 0.0, 0.0, 1.5], [2.0, nan, nan, 0.0, 1.5]):
        assert assist.hints(bad) is None


def hints(drop=2.0, target=None, **blocked):
    return assist.Hints(fan=fan(**blocked), drop_m=drop, target=target)


def test_the_cliff_guard_stops_short_of_a_drop_in_every_mode():
    s = assist.Settings()
    # Off, with the guard: the drop limits the speed, an obstacle does not.
    forward, yaw, state = assist.apply("off", 0.5, 0.2, hints(drop=0.7, p0=0.7), 0.0, 1.5, cliff=True)
    assert abs(forward - math.sqrt(2 * s.decel_m_s2 * (0.7 - s.cliff_stop_m))) < 1e-9 and yaw == 0.2
    assert state.cliff_limiting and state.limiting and state.drop_m == 0.7
    assert assist.apply("off", 0.5, 0.0, hints(drop=2.0, p0=0.4), 0.0, 1.5, cliff=True)[0] == 0.5
    assert assist.apply("off", 0.5, 0.0, hints(drop=0.5), 0.0, 1.5, cliff=True)[0] == 0.0
    # Without the guard a drop is an obstacle like any other, at the obstacle's distance.
    assert assist.apply("off", 0.5, 0.0, hints(drop=0.4, p0=0.4), 0.0, 1.5)[0] == 0.5
    forward, _, state = assist.apply("slow", 0.5, 0.0, hints(drop=0.45, p0=0.45), 0.0, 1.5)
    assert 0.0 < forward < 0.5 and not state.cliff_limiting
    # With both, the stricter one holds: the drop's larger distance.
    forward, _, state = assist.apply("slow", 0.5, 0.0, hints(drop=0.45, p0=0.45), 0.0, 1.5, cliff=True)
    assert forward == 0.0 and state.cliff_limiting
    # Reversing away from the edge stays free; stale hints are no data.
    assert assist.apply("off", -0.3, 0.0, hints(drop=0.2), 0.0, 1.5, cliff=True)[0] == -0.3
    assert assist.apply("off", 0.5, 0.0, hints(drop=0.2), 1.0, 1.5, cliff=True)[0] == 0.5


def test_follow_keeps_its_distance_and_faces_the_target():
    s = assist.Settings()
    # Too far and to the left: forward and turning left, whatever the sticks say.
    forward, yaw, state = assist.apply("off", -0.5, -1.0, hints(target=(1.4, 0.3, 0.0, 0.0), p0=1.4), 0.0, 1.5, follow=True)
    assert 0.0 < forward <= s.follow_speed_m_s and yaw > 0.0 and state.following and state.target[:2] == (1.4, 0.3)
    # At its distance: standing, still turning to face it.
    forward, yaw, _ = assist.apply("off", 0.5, 0.0, hints(target=(0.82, -0.2, 0.0, 0.0), p0=0.8), 0.0, 1.5, follow=True)
    assert forward == 0.0 and yaw < 0.0
    # Far off to the side: turn first.
    forward, yaw, _ = assist.apply("off", 0.0, 0.0, hints(target=(1.5, 0.9, 0.0, 0.0)), 0.0, 1.5, follow=True)
    assert forward == 0.0 and yaw == s.follow_yaw_rad_s
    # Never beyond the running controller's own limits.
    assert assist.apply("off", 0.0, 0.0, hints(target=(1.7, 0.9, 0.9, 0.0)), 0.0, 1.0, follow=True, forward_limit=0.5)[1] == 1.0
    assert assist.apply("off", 0.0, 0.0, hints(target=(1.7, 0.0, 0.9, 0.0)), 0.0, 1.0, follow=True, forward_limit=0.5)[0] == 0.5
    # No target, or no camera: it stands, the sticks stay ignored.
    for data, age in ((hints(), 0.0), (None, None), (hints(target=(1.4, 0.0, 0.0, 0.0)), 2.0)):
        forward, yaw, state = assist.apply("avoid", 0.5, 0.7, data, age, 1.5, follow=True)
        assert (forward, yaw) == (0.0, 0.0) and state.target is None
    # The speed limits hold while following, and it does not steer around what it follows.
    forward, yaw, state = assist.apply("avoid", 0.0, 0.0, hints(target=(1.6, 0.0, 0.0, 0.0), p0=0.45, m15=0.45), 0.0, 1.5, follow=True)
    assert 0.0 < forward < s.follow_gain_per_s * 0.8 and yaw == 0.0 and state.limiting
    forward, _, state = assist.apply("off", 0.0, 0.0, hints(target=(1.6, 0.0, 0.0, 0.0), drop=0.5), 0.0, 1.5, cliff=True, follow=True)
    assert forward == 0.0 and state.cliff_limiting
    # Released, the sticks drive again.
    assert assist.apply("off", 0.3, 0.1, hints(target=(1.4, 0.3, 0.0, 0.0)), 0.0, 1.5)[:2] == (0.3, 0.1)


def test_follow_keeps_pace_with_a_walker():
    s = assist.Settings()
    # At its distance but walking away at 0.4 m/s: the robot drives at its pace already.
    forward, _ = assist.follow_command((s.follow_distance_m, 0.0, 0.4, 0.0), s)
    assert abs(forward - s.follow_pace * 0.4) < 1e-9
    # Behind and the walker fast: no more than the follow speed.
    assert assist.follow_command((1.5, 0.0, 1.0, 0.0), s)[0] == s.follow_speed_m_s
    # A little beyond its distance, the target coming back: it already slows down.
    assert assist.follow_command((1.0, 0.0, -0.3, 0.0), s)[0] < assist.follow_command((1.0, 0.0, 0.0, 0.0), s)[0]


def back(clear):
    return assist.Hints(fan=fan() + [(math.pi, clear)], drop_m=2.0, target=None)


def test_follow_backs_away_from_a_target_that_comes_closer():
    s = assist.Settings()
    # Too near, standing: it backs away, by the distance error.
    forward, _ = assist.follow_command((0.6, 0.0, 0.0, 0.0), s)
    assert abs(forward + s.follow_gain_per_s * 0.2) < 1e-9
    # Walking up to the robot: as fast as it may back, and no faster.
    assert assist.follow_command((0.5, 0.0, -0.8, 0.0), s)[0] == -s.follow_back_m_s
    # Off to the side it still backs away (it need not face the target to make room).
    assert assist.follow_command((0.4, 0.9, 0.0, 0.0), s)[0] < 0.0
    # The map remembers nothing behind (the fan reads free) or has no reading: it backs blind.
    near = (0.4, 0.0, -0.5, 0.0)
    for behind in (back(2.0), assist.Hints(fan=fan(), drop_m=2.0, target=None)):
        behind.target = near
        forward, _, state = assist.apply("off", 0.0, 0.0, behind, 0.0, 1.5, follow=True)
        assert forward == -s.follow_back_m_s and state.back_m is None and not state.limiting
    # Something remembered 0.3 m behind: slower; at back_stop_m: it stands and lets the target come.
    wall = back(0.3); wall.target = near
    forward, _, state = assist.apply("off", 0.0, 0.0, wall, 0.0, 1.5, follow=True)
    assert -s.follow_back_m_s < forward < 0.0 and state.back_m == 0.3 and state.limiting
    wall = back(0.2); wall.target = near
    assert assist.apply("off", 0.0, 0.0, wall, 0.0, 1.5, follow=True)[0] == 0.0
    # The heading straight back is never one to steer to.
    assert assist.best_heading(fan(p0=0.1) + [(math.pi, 2.0)], 0.0, s) != math.pi
    blocked = [(a, 0.3) for a, _ in FREE] + [(math.pi, 2.0)]
    assert assist.best_heading(blocked, 0.0, s) == 0.0


def test_a_target_out_of_view_is_turned_to_and_waited_for():
    s = assist.Settings()
    # Last seen 1.2 s ago, far and to the right: no driving, turning right.
    forward, yaw, state = assist.apply("off", 0.0, 0.0, hints(target=(1.6, -0.8, 0.0, 1.2)), 0.0, 1.5, follow=True)
    assert forward == 0.0 and yaw == -s.follow_yaw_rad_s and state.searching
    # Seen a moment ago: driven after as usual.
    forward, _, state = assist.apply("off", 0.0, 0.0, hints(target=(1.6, 0.0, 0.0, 0.2)), 0.0, 1.5, follow=True)
    assert forward > 0.0 and not state.searching


def test_follow_me_only_stands_unless_the_recognition_saw_me_lately():
    s = assist.Settings(follow_me_only=1.0)
    there = hints(target=(1.4, 0.3, 0.0, 0.0), p0=1.4)
    # Seen a moment ago: it follows as ever.
    forward, yaw, state = assist.apply("off", 0.0, 0.0, there, 0.0, 1.5, s=s, follow=True, me_age_s=0.4)
    assert forward > 0.0 and yaw > 0.0 and not state.unknown
    # Never seen, or not for a while: somebody stands there, but it is not known to be me.
    for age in (None, s.follow_me_seen_s + 0.1):
        forward, yaw, state = assist.apply("off", 0.5, 0.5, there, 0.0, 1.5, s=s, follow=True, me_age_s=age)
        assert (forward, yaw) == (0.0, 0.0) and state.unknown and state.following and not state.searching
    # The setting off, whoever stands there is followed; the button released, the sticks drive.
    assert assist.apply("off", 0.0, 0.0, there, 0.0, 1.5, follow=True)[0] > 0.0
    assert assist.apply("off", 0.3, 0.1, there, 0.0, 1.5, s=s)[:2] == (0.3, 0.1)
