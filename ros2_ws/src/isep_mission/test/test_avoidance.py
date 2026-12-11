import math

from isep_mission.avoidance import AvoidConfig, choose_heading, heading_clear, velocity_command

CFG = AvoidConfig()


def test_clear_path_goes_straight():
    h, off = choose_heading((0, 0), (20, 0), [], CFG)
    assert off == 0.0 and h == 0.0


def test_obstacle_ahead_deviates():
    h, off = choose_heading((0, 0), (20, 0), [(3, 0)], CFG)
    assert off != 0.0
    assert heading_clear((0, 0), h, CFG.lookahead_m, [(3, 0)], CFG.margin_m)


def test_keeps_previous_side():
    # obstacle centré : les deux côtés se valent, on garde celui du tour précédent
    _, off_pos = choose_heading((0, 0), (20, 0), [(3, 0)], CFG, prev_offset_deg=10)
    _, off_neg = choose_heading((0, 0), (20, 0), [(3, 0)], CFG, prev_offset_deg=-10)
    assert off_pos > 0 and off_neg < 0


def test_obstacle_behind_ignored():
    h, off = choose_heading((0, 0), (20, 0), [(-3, 0)], CFG)
    assert off == 0.0


def test_too_close_only_moves_away():
    # obstacle à 1 m devant : impossible d'avancer vers lui, même en biais
    h, off = choose_heading((0, 0), (20, 0), [(1, 0)], CFG)
    assert h is not None and math.cos(h) < math.cos(math.radians(75)) + 1e-9


def test_surrounded_stops():
    ring = [(1.0 * math.cos(math.radians(d)), 1.0 * math.sin(math.radians(d))) for d in range(0, 360, 10)]
    (vx, vy), h, _ = velocity_command((0, 0), (20, 0), ring, CFG)
    assert (vx, vy) == (0.0, 0.0) and h is None


def test_speed_slows_near_obstacles_and_near_goal():
    (vx, vy), _, _ = velocity_command((0, 0), (20, 0), [], CFG)
    assert math.isclose(math.hypot(vx, vy), CFG.speed_ms)
    (vx, vy), _, _ = velocity_command((0, 0), (20, 0), [(0, 3)], CFG)
    assert math.isclose(math.hypot(vx, vy), CFG.slow_speed_ms)
    (vx, vy), _, _ = velocity_command((0, 0), (0.5, 0), [], CFG)
    assert math.isclose(math.hypot(vx, vy), 0.5)
