from drone_control.mission_guard import closest_forward_obstacle_cm
from drone_control.obstacle_bridge import OBSTACLE_MAX_DISTANCE_M, OBSTACLE_SECTOR_COUNT

NO_OBSTACLE_CM = int(OBSTACLE_MAX_DISTANCE_M * 100) + 1


def clear_sectors():
    return [NO_OBSTACLE_CM] * OBSTACLE_SECTOR_COUNT


def test_all_clear_returns_no_obstacle_sentinel():
    assert closest_forward_obstacle_cm(clear_sectors()) == NO_OBSTACLE_CM


def test_obstacle_directly_ahead_is_detected():
    sectors = clear_sectors()
    sectors[0] = 150  # 1.5m, straight ahead
    assert closest_forward_obstacle_cm(sectors) == 150


def test_obstacle_within_cone_but_off_center_is_detected():
    sectors = clear_sectors()
    # 25 degrees to the side, within the 30-degree half-width cone -> sector 5 (25/5)
    sectors[5] = 200
    assert closest_forward_obstacle_cm(sectors) == 200


def test_obstacle_outside_cone_is_ignored():
    sectors = clear_sectors()
    # 90 degrees to the side, well outside the 30-degree cone -> sector 18 (90/5)
    sectors[18] = 50
    assert closest_forward_obstacle_cm(sectors) == NO_OBSTACLE_CM


def test_cone_wraps_correctly_around_zero_boundary():
    sectors = clear_sectors()
    # -25 degrees (25 degrees to the other side) wraps to sector 71 (355-360 range)
    sectors[71] = 180
    assert closest_forward_obstacle_cm(sectors) == 180


def test_closest_of_multiple_obstacles_in_cone_wins():
    sectors = clear_sectors()
    sectors[0] = 300
    sectors[1] = 120
    sectors[71] = 250
    assert closest_forward_obstacle_cm(sectors) == 120
