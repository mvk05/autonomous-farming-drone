#!/usr/bin/env python3
"""Pause/resume the active AUTO mission when an obstacle gets too close,
ahead OR behind.

PX4's own Collision Prevention module (see obstacle_bridge.py) does NOT apply
to AUTO missions -- confirmed by reading PX4's source directly: CollisionPrevention
is only referenced from FlightTaskManualPosition (manual, pilot-in-the-loop
Position mode), never from any Mission/Auto flight task. So feeding
OBSTACLE_DISTANCE alone does not protect grid_mission or mission_replanner at
all -- this node is what actually does that, by watching the same lidar data
and directly pausing/resuming the mission via MAVSDK when something is too
close.

Checks both the front and rear cones, not just ahead: grid_mission.py's
boustrophedon pattern alternates which way the vehicle actually travels
along each line without re-yawing to face the direction of travel, so the
vehicle's trailing end (watched by the rear lidar) is sometimes the end
about to back into something. See obstacle_bridge.py's docstring for the
two lidars' topics and body-frame mounting offsets -- this node merges them
the same way obstacle_bridge.py does, independently (its own subscriptions,
its own merge), since the two nodes don't share state.

Needs its own PX4 mavlink instance, separate from grid_mission (14580),
vision_detector (14280), and obstacle_bridge's raw pymavlink link (14330) --
see obstacle_bridge.py's docstring for the SITL `mavlink start` setup, and
config/mavlink-router.conf for the real-hardware equivalent (single UART
fanned out to all these ports, this one included as `mission_guard` on 14430).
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
    FRONT_LIDAR_SCAN_TOPIC,
    REAR_LIDAR_SCAN_TOPIC,
    FRONT_LIDAR_MOUNT_YAW_OFFSET_DEG,
    REAR_LIDAR_MOUNT_YAW_OFFSET_DEG,
    OBSTACLE_INCREMENT_DEG,
    laserscan_to_sectors,
    merge_sectors,
)

MISSION_GUARD_CONNECTION_URL = "udpout://127.0.0.1:14430"

SAFETY_DISTANCE_M = 3.0           # untuned placeholder -- flagged for real tuning
FORWARD_CONE_HALF_WIDTH_DEG = 30  # matches PX4's own CP_GUIDE_ANG default, as a reasonable anchor
POLL_INTERVAL_S = 0.2

# Fail-safe: if either lidar hasn't produced a scan in this long, treat it as
# dead rather than trusting however-old its last reading happens to be.
# Without this, a sensor dropout could either leave the mission paused
# forever (if it died while "too close" was last reported) or -- worse --
# let the mission silently resume/continue on a stale "clear" reading while
# genuinely blind on that side. Untuned placeholder; should be a few times a
# healthy scan period, not guessed independently of the real lidars' rate.
SCAN_STALE_TIMEOUT_S = 1.0


def closest_obstacle_in_cone_cm(sectors: list, center_deg: float,
                                 half_width_deg: float = FORWARD_CONE_HALF_WIDTH_DEG,
                                 sector_width_deg: float = OBSTACLE_INCREMENT_DEG) -> int:
    """Minimum distance among sectors within a safety cone centered on
    center_deg (vehicle body frame, 0 = forward, 180 = directly behind),
    wrapping around the 0/360 boundary."""
    sector_count = len(sectors)
    center_sector = round(center_deg / sector_width_deg) % sector_count
    half_width_sectors = math.ceil(half_width_deg / sector_width_deg)
    return min(
        sectors[(center_sector + i) % sector_count]
        for i in range(-half_width_sectors, half_width_sectors + 1)
    )


def closest_forward_obstacle_cm(sectors: list, half_width_deg: float = FORWARD_CONE_HALF_WIDTH_DEG,
                                 sector_width_deg: float = OBSTACLE_INCREMENT_DEG) -> int:
    """Minimum distance within the forward safety cone (sector 0 = straight ahead)."""
    return closest_obstacle_in_cone_cm(sectors, 0.0, half_width_deg, sector_width_deg)


def closest_rear_obstacle_cm(sectors: list, half_width_deg: float = FORWARD_CONE_HALF_WIDTH_DEG,
                              sector_width_deg: float = OBSTACLE_INCREMENT_DEG) -> int:
    """Minimum distance within the rear safety cone (directly behind the vehicle)."""
    return closest_obstacle_in_cone_cm(sectors, 180.0, half_width_deg, sector_width_deg)


def mission_guard_decision(too_close: bool, stale: bool, paused_by_guard: bool):
    """Pure decision step, no I/O -- easy to unit test.

    Returns (action, new_paused_by_guard, is_new_transition) where action is
    'pause', 'resume', or 'none'. too_close covers both the front and rear
    cones (the caller ORs them together -- see _mavsdk_main) -- this function
    itself is direction-agnostic, it only cares whether *something* is too
    close somewhere that matters.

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
            f"{SAFETY_DISTANCE_M}m ahead or behind."
        )

        self._front_sectors = None
        self._rear_sectors = None
        self._last_front_scan_monotonic = None
        self._last_rear_scan_monotonic = None
        self._paused_by_guard = False

        self.create_subscription(LaserScan, FRONT_LIDAR_SCAN_TOPIC, self._on_front_scan, 10)
        self.create_subscription(LaserScan, REAR_LIDAR_SCAN_TOPIC, self._on_rear_scan, 10)

        self._mavsdk_thread = threading.Thread(target=self._run_mavsdk_loop, daemon=True)
        self._mavsdk_thread.start()

    def _on_front_scan(self, msg: LaserScan) -> None:
        self._front_sectors = laserscan_to_sectors(
            msg.ranges, msg.angle_min, msg.angle_increment,
            mount_yaw_offset_deg=FRONT_LIDAR_MOUNT_YAW_OFFSET_DEG,
        )
        self._last_front_scan_monotonic = time.monotonic()

    def _on_rear_scan(self, msg: LaserScan) -> None:
        self._rear_sectors = laserscan_to_sectors(
            msg.ranges, msg.angle_min, msg.angle_increment,
            mount_yaw_offset_deg=REAR_LIDAR_MOUNT_YAW_OFFSET_DEG,
        )
        self._last_rear_scan_monotonic = time.monotonic()

    @staticmethod
    def _sensor_is_stale(last_scan_monotonic) -> bool:
        if last_scan_monotonic is None:
            return False  # distinct from "stale": no scan has ever arrived yet
        return (time.monotonic() - last_scan_monotonic) > SCAN_STALE_TIMEOUT_S

    def _scan_is_stale(self) -> bool:
        # Either sensor going quiet makes the merged picture untrustworthy --
        # more conservative than requiring both, deliberately: a blind side
        # is still blind even if the other side is fine.
        return (
            self._sensor_is_stale(self._last_front_scan_monotonic)
            or self._sensor_is_stale(self._last_rear_scan_monotonic)
        )

    def _run_mavsdk_loop(self):
        asyncio.run(self._mavsdk_main())

    async def _mavsdk_main(self):
        drone = await connect_and_prepare(self, MISSION_GUARD_CONNECTION_URL)
        safety_distance_cm = SAFETY_DISTANCE_M * 100

        while rclpy.ok():
            await asyncio.sleep(POLL_INTERVAL_S)

            if self._front_sectors is None or self._rear_sectors is None:
                continue  # haven't heard from both lidars yet

            merged = merge_sectors(self._front_sectors, self._rear_sectors)
            closest_front_cm = closest_forward_obstacle_cm(merged)
            closest_rear_cm = closest_rear_obstacle_cm(merged)

            stale = self._scan_is_stale()
            too_close = closest_front_cm < safety_distance_cm or closest_rear_cm < safety_distance_cm
            action, self._paused_by_guard, is_new_transition = mission_guard_decision(
                too_close, stale, self._paused_by_guard,
            )

            if action == 'pause':
                if is_new_transition:
                    if stale:
                        self.get_logger().error(
                            f"No scan data from one or both lidars for over "
                            f"{SCAN_STALE_TIMEOUT_S:.1f}s -- treating as blind/unsafe, "
                            f"pausing mission."
                        )
                    elif closest_front_cm < safety_distance_cm:
                        self.get_logger().warn(
                            f"Obstacle {closest_front_cm / 100:.1f}m ahead -- pausing mission."
                        )
                    else:
                        self.get_logger().warn(
                            f"Obstacle {closest_rear_cm / 100:.1f}m behind -- pausing mission."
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
