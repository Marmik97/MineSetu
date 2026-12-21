import math

from rover_core.control import CollisionGuard, PurePursuit


def _simulate_pp(pp, path, start=(0.0, 0.0, 0.0), dt=0.05, max_steps=4000):
    x, y, yaw = start
    v = 0.0
    pp.set_path(path)
    for _ in range(max_steps):
        v, w = pp.step(x, y, yaw, v)
        if pp.done:
            return x, y, yaw, True
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw = math.atan2(math.sin(yaw + w * dt), math.cos(yaw + w * dt))
    return x, y, yaw, False


def test_pure_pursuit_tracks_straight_path():
    pp = PurePursuit()
    path = [(x, 0.0) for x in [0.5, 1.0, 1.5, 2.0, 2.5, 3.0]]
    x, y, yaw, reached = _simulate_pp(pp, path)
    assert reached
    assert math.hypot(x - 3.0, y - 0.0) < 0.2


def test_pure_pursuit_tracks_curved_path():
    pp = PurePursuit()
    # quarter circle of radius 2m from (0,0) heading +x to (2,2) heading +y
    path = [(2 * math.sin(t), 2 * (1 - math.cos(t))) for t in
            [i * (math.pi / 2) / 20 for i in range(1, 21)]]
    x, y, yaw, reached = _simulate_pp(pp, path)
    assert reached
    assert math.hypot(x - path[-1][0], y - path[-1][1]) < 0.25


def test_pure_pursuit_done_with_empty_path():
    pp = PurePursuit()
    pp.set_path([])
    assert pp.done
    assert pp.step(0, 0, 0) == (0.0, 0.0)


def test_pure_pursuit_rotates_in_place_for_rear_target():
    pp = PurePursuit(turn_in_place_deg=80.0)
    # single waypoint directly behind the robot
    pp.set_path([(-1.0, 0.0)])
    v, w = pp.step(0.0, 0.0, 0.0)
    assert v == 0.0
    assert w != 0.0


def test_collision_guard_stops_for_close_obstacle_ahead():
    g = CollisionGuard(stop_dist_m=0.3, slow_dist_m=1.0)
    ranges = [0.2]
    angles = [0.0]
    v, w, blocked = g.limit(0.3, 0.0, ranges, angles)
    assert blocked
    assert v == 0.0


def test_collision_guard_slows_in_slow_zone():
    g = CollisionGuard(stop_dist_m=0.2, slow_dist_m=1.0)
    v, w, blocked = g.limit(0.4, 0.1, [0.6], [0.0])
    assert not blocked
    assert 0.0 < v < 0.4
    # closer within the slow zone -> more reduction
    v2, _, _ = g.limit(0.4, 0.1, [0.9], [0.0])
    assert v2 > v


def test_collision_guard_ignores_obstacle_outside_cone():
    g = CollisionGuard(stop_dist_m=0.3, slow_dist_m=1.0, cone_half_deg=30.0)
    v, w, blocked = g.limit(0.4, 0.0, [0.1], [math.radians(90)])
    assert not blocked
    assert v == 0.4


def test_collision_guard_ignores_invalid_returns():
    g = CollisionGuard(stop_dist_m=0.3, slow_dist_m=1.0)
    v, w, blocked = g.limit(0.4, 0.0, [float("inf"), None, 0.0], [0.0, 0.0, 0.0])
    assert not blocked
    assert v == 0.4


def test_collision_guard_never_limits_reverse_or_stationary():
    g = CollisionGuard(stop_dist_m=0.3, slow_dist_m=1.0)
    v, w, blocked = g.limit(-0.2, 0.0, [0.05], [0.0])
    assert v == -0.2 and not blocked
    v, w, blocked = g.limit(0.0, 0.5, [0.05], [0.0])
    assert v == 0.0 and not blocked
