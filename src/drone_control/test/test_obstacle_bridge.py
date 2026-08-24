import math

from drone_control.obstacle_bridge import (
    OBSTACLE_MAX_DISTANCE_M,
    OBSTACLE_SECTOR_COUNT,
    laserscan_to_sectors,
)

NO_OBSTACLE_CM = int(OBSTACLE_MAX_DISTANCE_M * 100) + 1


def test_all_out_of_range_readings_produce_no_obstacle_sentinel():
    ranges = [float('inf')] * 360
    sectors = laserscan_to_sectors(ranges, angle_min=-math.pi, angle_increment=math.radians(1))
    assert len(sectors) == OBSTACLE_SECTOR_COUNT
    assert all(d == NO_OBSTACLE_CM for d in sectors)


def test_forward_obstacle_lands_in_sector_zero():
    # A single reading straight ahead (angle 0) at 3m.
    ranges = [3.0]
    sectors = laserscan_to_sectors(ranges, angle_min=0.0, angle_increment=0.0)
    assert sectors[0] == 300
    assert all(d == NO_OBSTACLE_CM for d in sectors[1:])


def test_ros_ccw_angle_maps_to_mavlink_cw_sector():
    # ROS angle +90 degrees (to the left, CCW) should map to MAVLink's
    # clockwise convention: -90 deg -> 270 deg -> sector 270/5 = 54.
    ranges = [2.0]
    sectors = laserscan_to_sectors(ranges, angle_min=math.radians(90), angle_increment=0.0)
    expected_sector = 54
    assert sectors[expected_sector] == 200
    assert all(d == NO_OBSTACLE_CM for i, d in enumerate(sectors) if i != expected_sector)


def test_closest_obstacle_wins_within_a_sector():
    # Three readings at ROS angles -2, -1, 0 degrees -- after the CW/CCW flip
    # these land at 2, 1, 0 degrees, all within MAVLink sector 0 (0-5 degrees).
    # Using negative ROS angles here (rather than positive) avoids straddling
    # the 0/360 wrap that a positive angle_increment would cross post-flip.
    ranges = [5.0, 1.5, 4.0]
    sectors = laserscan_to_sectors(
        ranges, angle_min=math.radians(-2), angle_increment=math.radians(1),
    )
    assert sectors[0] == 150


def test_readings_outside_min_max_range_are_ignored():
    ranges = [0.01, 100.0]  # below min, above max
    sectors = laserscan_to_sectors(ranges, angle_min=0.0, angle_increment=math.radians(1))
    assert all(d == NO_OBSTACLE_CM for d in sectors)
