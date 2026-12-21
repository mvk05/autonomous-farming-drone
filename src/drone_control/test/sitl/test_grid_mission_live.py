"""Live SITL regression test for the full grid_mission flow.

Runs run_grid_mission() -- the exact entry point grid_mission.py's own
main() calls -- against a real running PX4 instance, no mocks: real MAVSDK
connection, real preflight checks (including check_battery(), the
regression target for a real bug this project shipped and then had to fix
twice -- see preflight.py's module history), a real mission upload, and real
flight dynamics (PX4's internal SIH model). This is the automated form of
the manual verification used to build confidence in this flow originally.
"""

import asyncio

import pytest
import rclpy

from drone_control.grid_mission import run_grid_mission, GridMissionNode

pytestmark = pytest.mark.sitl


def test_grid_mission_flies_the_full_pattern_and_lands(px4_sitl):
    rclpy.init()
    node = GridMissionNode()
    try:
        asyncio.run(asyncio.wait_for(run_grid_mission(node), timeout=240))
    finally:
        node.destroy_node()
        rclpy.shutdown()
