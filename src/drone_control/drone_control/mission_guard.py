#!/usr/bin/env python3
"""Pause/resume the active AUTO mission when an obstacle gets too close ahead.

PX4's own Collision Prevention module (see obstacle_bridge.py) does NOT apply
to AUTO missions -- confirmed by reading PX4's source directly: CollisionPrevention
is only referenced from FlightTaskManualPosition (manual, pilot-in-the-loop
Position mode), never from any Mission/Auto flight task. So feeding
OBSTACLE_DISTANCE alone does not protect grid_mission or mission_replanner at
all -- this node is what actually does that, by watching the same lidar data
and directly pausing/resuming the mission via MAVSDK when something is too close.

Same hardware assumption as obstacle_bridge.py: a forward-facing, 360-degree
sensor_msgs/LaserScan on '/scan'. Needs its own PX4 mavlink instance, separate
from grid_mission (14580), vision_detector (14280), and obstacle_bridge's raw
pymavlink link (14330) -- see obstacle_bridge.py's docstring for the SITL
`mavlink start` setup, and config/mavlink-router.conf for the real-hardware
equivalent (single UART fanned out to all these ports, this one included as
`mission_guard` on 14430).
"""

import asyncio
import math
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from drone_control.drone_controller import connect_and_prepare
from drone_control.obstacle_bridge import (
    LIDAR_SCAN_TOPIC,
    OBSTACLE_INCREMENT_DEG,
    laserscan_to_sectors,
)

MISSION_GUARD_CONNECTION_URL = "udpout://127.0.0.1:14430"

SAFETY_DISTANCE_M = 3.0           # untuned placeholder -- flagged for real tuning
FORWARD_CONE_HALF_WIDTH_DEG = 30  # matches PX4's own CP_GUIDE_ANG default, as a reasonable anchor
POLL_INTERVAL_S = 0.2

# Fail-safe: if no /scan message has arrived in this long, treat the lidar as
# dead rather than trusting however-old self._closest_forward_cm happens to
# be. Without this, a sensor dropout could either leave the mission paused
# forever (if it died while "too close" was last reported) or -- worse --
# let the mission silently resume/continue on a stale "clear" reading while
# genuinely blind ahead. Untuned placeholder; should be a few times a
# healthy scan period, not guessed independently of the real lidar's rate.
SCAN_STALE_TIMEOUT_S = 1.0


def closest_forward_obstacle_cm(sectors: list, half_width_deg: float = FORWARD_CONE_HALF_WIDTH_DEG,
                                 sector_width_deg: float = OBSTACLE_INCREMENT_DEG) -> int:
    """Minimum distance among sectors within the forward safety cone, wrapping
    around the 0/360 boundary (sector 0 = straight ahead)."""
    sector_count = len(sectors)
    half_width_sectors = math.ceil(half_width_deg / sector_width_deg)
    return min(
        sectors[i % sector_count]
        for i in range(-half_width_sectors, half_width_sectors + 1)
    )


def mission_guard_decision(too_close: bool, stale: bool, paused_by_guard: bool):
    """Pure decision step, no I/O -- easy to unit test.

    Returns (action, new_paused_by_guard, is_new_transition) where action is
    'pause', 'resume', or 'none'.

    Reproduced live against PX4 SITL: if an obstacle appears before a
    mission has actually started (e.g. something crosses the lidar's view
    while the drone is still on the ground), pause_mission() has nothing to
    pause -- but the old code still latched _paused_by_guard=True from that
    one call and never issued pause_mission() again while the obstacle
    stayed in place, since it only called pause on the *transition* into
    "too close". When the mission started moments later (a separate node,
    with no knowledge of this latch), it flew straight through the still-
    present obstacle while this node's internal state incorrectly reported
    "paused" the whole time.

    Fixed by returning 'pause' on *every* poll while blocked/stale, not only
    the transition -- pause_mission() is safe to call repeatedly (idempotent
    on an already-paused mission), so this self-corrects within one poll
    interval regardless of whether an earlier pause attempt silently had no
    effect. 'resume' stays transition-only (is_new_transition only matters
    for 'pause', to log once rather than every 0.2s) since repeatedly
    calling start_mission() on a mission that's already progressing normally
    is undesirable, unlike repeating pause.
    """
    blocked = stale or too_close
    if blocked:
        return 'pause', True, not paused_by_guard
    if paused_by_guard:
        return 'resume', False, True
    return 'none', paused_by_guard, False


class MissionGuardNode(Node):
    def __init__(self):
        super().__init__('mission_guard')
        self.get_logger().info("Mission guard node started.")
        self.get_logger().warn(
            "PX4's Collision Prevention does not apply to AUTO missions -- this node "
            f"is what actually pauses/resumes the mission when something is within "
            f"{SAFETY_DISTANCE_M}m ahead."
        )

        self._closest_forward_cm = None
        self._paused_by_guard = False
        self._last_scan_monotonic = None

        self.create_subscription(LaserScan, LIDAR_SCAN_TOPIC, self._on_scan, 10)

        self._mavsdk_thread = threading.Thread(target=self._run_mavsdk_loop, daemon=True)
        self._mavsdk_thread.start()

    def _on_scan(self, msg: LaserScan) -> None:
        sectors = laserscan_to_sectors(msg.ranges, msg.angle_min, msg.angle_increment)
        self._closest_forward_cm = closest_forward_obstacle_cm(sectors)
        self._last_scan_monotonic = time.monotonic()

    def _scan_is_stale(self) -> bool:
        if self._last_scan_monotonic is None:
            return False  # distinct from "stale": no scan has ever arrived yet
        return (time.monotonic() - self._last_scan_monotonic) > SCAN_STALE_TIMEOUT_S

    def _run_mavsdk_loop(self):
        asyncio.run(self._mavsdk_main())

    async def _mavsdk_main(self):
        drone = await connect_and_prepare(self, MISSION_GUARD_CONNECTION_URL)
        safety_distance_cm = SAFETY_DISTANCE_M * 100

        while rclpy.ok():
            await asyncio.sleep(POLL_INTERVAL_S)

            if self._closest_forward_cm is None:
                continue  # no scan data yet

            stale = self._scan_is_stale()
            too_close = self._closest_forward_cm < safety_distance_cm
            action, self._paused_by_guard, is_new_transition = mission_guard_decision(
                too_close, stale, self._paused_by_guard,
            )

            if action == 'pause':
                if is_new_transition:
                    if stale:
                        self.get_logger().error(
                            f"No /scan data for over {SCAN_STALE_TIMEOUT_S:.1f}s -- "
                            f"treating as blind/unsafe, pausing mission."
                        )
                    else:
                        self.get_logger().warn(
                            f"Obstacle {self._closest_forward_cm / 100:.1f}m ahead -- pausing mission."
                        )
                # Reissued every poll while blocked, not just on the
                # transition -- see mission_guard_decision()'s docstring for
                # why (a pause with nothing yet to pause must not be trusted
                # as having taken effect).
                await drone.mission.pause_mission()
            elif action == 'resume':
                self.get_logger().info("Path clear -- resuming mission.")
                await drone.mission.start_mission()


def main(args=None):
    rclpy.init(args=args)
    node = MissionGuardNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warn("Mission guard interrupted by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
