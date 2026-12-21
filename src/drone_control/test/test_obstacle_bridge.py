import math

from drone_control.obstacle_bridge import (
    OBSTACLE_MAX_DISTANCE_M,
    OBSTACLE_SECTOR_COUNT,
    laserscan_to_sectors,
    merge_sectors,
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


def test_mount_yaw_offset_rotates_a_sensors_own_forward_into_the_body_frame():
    # A rear-mounted sensor (180-degree offset) reporting an obstacle at its
    # *own* forward (angle 0) should land at the vehicle's rear -- sector 36
    # (180 / 5 degrees-per-sector) -- not sector 0.
    ranges = [1.0]
    sectors = laserscan_to_sectors(
        ranges, angle_min=0.0, angle_increment=0.0, mount_yaw_offset_deg=180.0,
    )
    assert sectors[36] == 100
    assert all(d == NO_OBSTACLE_CM for i, d in enumerate(sectors) if i != 36)


def test_mount_yaw_offset_of_zero_is_a_no_op():
    ranges = [2.5]
    with_default = laserscan_to_sectors(ranges, angle_min=0.0, angle_increment=0.0)
    with_explicit_zero = laserscan_to_sectors(
        ranges, angle_min=0.0, angle_increment=0.0, mount_yaw_offset_deg=0.0,
    )
    assert with_default == with_explicit_zero


def test_merge_sectors_takes_the_closest_reading_per_sector():
    a = [NO_OBSTACLE_CM] * OBSTACLE_SECTOR_COUNT
    b = [NO_OBSTACLE_CM] * OBSTACLE_SECTOR_COUNT
    a[0] = 300
    b[0] = 150  # closer than a's reading in the same sector
    b[36] = 400  # only b has anything here
    merged = merge_sectors(a, b)
    assert merged[0] == 150
    assert merged[36] == 400
    assert all(d == NO_OBSTACLE_CM for i, d in enumerate(merged) if i not in (0, 36))


def test_merge_sectors_all_clear_stays_all_clear():
    a = [NO_OBSTACLE_CM] * OBSTACLE_SECTOR_COUNT
    b = [NO_OBSTACLE_CM] * OBSTACLE_SECTOR_COUNT
    assert merge_sectors(a, b) == a


def test_importing_obstacle_bridge_selects_a_mavlink_dialect_with_obstacle_distance():
    """Regression test for a real bug reproduced against live PX4 SITL:
    pymavlink's mavutil picks its dialect at import time from the MAVLINK20
    env var, defaulting to MAVLink 1.0 (no OBSTACLE_DISTANCE message at all)
    if unset -- obstacle_bridge.py crashed on its very first scan callback
    with AttributeError before this was fixed. Run in a subprocess so this
    doesn't depend on whichever module happens to import pymavlink.mavutil
    first within the test suite's own process.
    """
    import subprocess
    import sys

    code = (
        "import drone_control.obstacle_bridge  # noqa: F401 -- sets MAVLINK20 as a side effect\n"
        "from pymavlink import mavutil\n"
        "assert hasattr(mavutil.mavlink, 'MAVLink_obstacle_distance_message'), ("
        "    'pymavlink dialect selected after importing obstacle_bridge does not '"
        "    'include OBSTACLE_DISTANCE -- MAVLINK20 env var fix regressed'"
        ")\n"
    )
    result = subprocess.run(
        [sys.executable, "-c", code],
        capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stderr
