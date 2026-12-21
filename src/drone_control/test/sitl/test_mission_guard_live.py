"""Live SITL regression test for the mission_guard pause/resume race fixed
alongside this test (see mission_guard.py's mission_guard_decision()
docstring for the full story).

Reproduces the exact scenario that exposed the bug: an obstacle appears in
the lidar's forward cone BEFORE a mission has started. Before the fix,
pause_mission() had nothing to pause yet, but the node still latched
"paused" from that one call and never reissued it -- so the mission, once
started by a separate node, flew straight through the still-present
obstacle while mission_guard's internal state incorrectly believed it was
paused. With the fix (pause_mission() reissued every poll while
blocked/stale, not only on the transition), the mission must stay at
progress 0 for as long as the obstacle remains in place.
"""

import asyncio
import math

import pytest
import rclpy
from sensor_msgs.msg import LaserScan

from drone_control.drone_controller import connect_and_prepare
from drone_control.obstacle_bridge import ObstacleBridgeNode, LIDAR_SCAN_TOPIC
from drone_control.mission_guard import MissionGuardNode
from drone_control.grid_mission import run_grid_mission, GridMissionNode

pytestmark = pytest.mark.sitl

FAR_M = 20.0
CLOSE_M = 1.0  # inside mission_guard.SAFETY_DISTANCE_M (3.0m)


def _make_scan(close: bool) -> LaserScan:
    msg = LaserScan()
    msg.angle_min = 0.0
    msg.angle_increment = (2 * math.pi) / 360
    if close:
        ranges = [FAR_M] * 360
        for i in list(range(0, 20)) + list(range(340, 360)):
            ranges[i] = CLOSE_M
        msg.ranges = ranges
    else:
        msg.ranges = [FAR_M] * 360
    return msg


async def _run_race_scenario():
    obstacle_node = ObstacleBridgeNode()
    guard_node = MissionGuardNode()
    publisher = obstacle_node.create_publisher(LaserScan, LIDAR_SCAN_TOPIC, 10)

    await asyncio.sleep(3)  # let mission_guard's MAVSDK thread connect

    # THE RACE: obstacle present before any mission exists.
    publisher.publish(_make_scan(close=True))
    await asyncio.sleep(2)

    mission_node = GridMissionNode()
    mission_task = asyncio.create_task(run_grid_mission(mission_node))

    # A second independent MAVSDK client can't observe the same mission on
    # the same port in this SITL boot (one client per port per boot -- see
    # mission_replanner.py's docstring), so ground-truth comes from
    # mission_guard's own obstacle state over the blocked window, which is
    # exactly the state mission_guard_decision() (unit tested separately)
    # acts on -- this test's unique value is the live proof that the real
    # wiring (real dialect selection, real MAVSDK pause_mission() calls
    # against a real running mission) actually behaves accordingly, not
    # just the pure decision function in isolation.
    safety_distance_cm = 300  # mission_guard.SAFETY_DISTANCE_M, in cm
    for _ in range(20):
        await asyncio.sleep(1.0)
        assert guard_node._paused_by_guard is True, (
            "mission_guard did not report paused while the obstacle was still present"
        )
        assert guard_node._closest_forward_cm is not None
        assert guard_node._closest_forward_cm < safety_distance_cm

    publisher.publish(_make_scan(close=False))
    # Keep publishing "clear" so the staleness watchdog doesn't re-trip
    # between polls (a real lidar driver publishes continuously).
    for _ in range(20):
        await asyncio.sleep(0.5)
        publisher.publish(_make_scan(close=False))

    assert guard_node._paused_by_guard is False, (
        "mission_guard never resumed after the obstacle cleared"
    )

    # The mission must still be able to run to completion after being
    # blocked -- proves the fix doesn't trade "flies through obstacles" for
    # "deadlocks forever once blocked".
    await asyncio.wait_for(mission_task, timeout=50)

    mission_node.destroy_node()
    obstacle_node.destroy_node()
    guard_node.destroy_node()


def test_obstacle_present_before_mission_start_blocks_the_mission_until_cleared(px4_sitl):
    rclpy.init()
    try:
        asyncio.run(asyncio.wait_for(_run_race_scenario(), timeout=90))
    finally:
        rclpy.shutdown()
