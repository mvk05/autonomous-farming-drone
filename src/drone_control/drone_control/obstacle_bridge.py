#!/usr/bin/env python3
"""Bridge two 2D lidar scans (front + rear) into PX4's Collision Prevention
system.

IMPORTANT SCOPE NOTE: PX4's Collision Prevention only applies to manual,
pilot-in-the-loop Position mode -- confirmed by reading PX4's source directly
(CollisionPrevention is referenced only from FlightTaskManualPosition, never
from any Mission/Auto flight task). So this node protects manual/Position-mode
flying (e.g. hardware bring-up test flights) but does NOT, by itself, protect
grid_mission or mission_replanner's AUTO missions at all. mission_guard.py is
the node that actually does that, by watching the same lidar data and directly
pausing/resuming the mission via MAVSDK -- run both, they're complementary,
not redundant.

HARDWARE: this vehicle carries two lidars, front- and rear-facing (see
HARDWARE.md at the repo root for the full real hardware list -- a Pixhawk
2.4.8, not the 6C Mini earlier config comments in this repo wrongly assumed).
Why rear matters at all for a forward-facing camera survey drone: a
boustrophedon grid mission (grid_mission.py) alternates which way the
vehicle actually travels along each line without re-yawing to face direction
of travel, so the vehicle's "front" (where the front lidar and camera point)
is sometimes the trailing end of travel -- an obstacle behind the vehicle in
that case is still something the vehicle is about to back into.

Each lidar's own LaserScan uses its own local zero-angle (straight out from
that sensor); FRONT_LIDAR_MOUNT_YAW_OFFSET_DEG / REAR_LIDAR_MOUNT_YAW_OFFSET_DEG
rotate each into the vehicle body frame before they're merged into one
72-sector PX4 OBSTACLE_DISTANCE reading (closest-wins per sector, same rule
laserscan_to_sectors() already used within a single scan). The 180-degree
rear offset below is a placeholder assuming the rear lidar is mounted facing
directly opposite the front one -- confirm/correct against the actual
mounting once hardware is in hand.

ASSUMPTION FLAGGED: no specific lidar model/ROS driver was available to check
against, so this targets the generic, extremely common convention -- a
sensor_msgs/LaserScan per lidar, body-mounted. If the actual lidar driver(s)
publish a different topic/message type (e.g. PointCloud2 for a 3D lidar or
depth camera instead of a 2D LaserScan), the relevant _on_*_scan()/subscription
needs to be swapped for that driver's real output -- the laserscan_to_sectors()
-> merge -> mavlink send path stays the same shape.

PX4-side setup required (not handled by this node): the target mavlink
instance needs to actually be listening on OBSTACLE_MAVLINK_PORT. In SITL,
the instances PX4 pre-configures by default (see grid_mission.py /
vision_detector.py comments) are for outgoing GCS/onboard streams; sending
OBSTACLE_DISTANCE into one of those existing ports works fine too since
incoming message handling isn't restricted by an instance's outgoing-stream
"mode" -- reusing vision_detector's 14280 or grid_mission's 14580 is fine in
practice for quick testing. A dedicated instance (`mavlink start -u 14330
-r 4000 -m onboard`) is cleaner so this bridge doesn't depend on another
node's connection being up.

On REAL hardware there's only one physical link to the Pixhawk (a UART/USB-
serial cable) -- there's no SITL-style multi-instance convenience. See
config/mavlink-router.conf, which fans that single serial link out to this
port (and the others this package's nodes use) so no node code needs to
change between SITL and real hardware.
"""

import math
import os
import time

# pymavlink's mavutil picks its MAVLink dialect at *import time*, based on
# the MAVLINK20 environment variable -- and defaults to the MAVLink 1.0
# dialect if it's unset, which does not include OBSTACLE_DISTANCE at all.
# Without this, mav_connection.mav.obstacle_distance_send() raises
# AttributeError on the very first scan, crashing this node immediately --
# reproduced directly against live PX4 SITL. Must be set before mavutil is
# imported anywhere in the process; this is the only file in this package
# that imports pymavlink, so setting it here first is sufficient.
os.environ.setdefault('MAVLINK20', '1')

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from pymavlink import mavutil

FRONT_LIDAR_SCAN_TOPIC = "/scan_front"
REAR_LIDAR_SCAN_TOPIC = "/scan_rear"

# Rotation from each lidar's own local zero-angle into the vehicle body frame
# (0 = vehicle forward). Placeholders -- confirm/correct against the actual
# physical mounting once hardware is in hand (see module docstring).
FRONT_LIDAR_MOUNT_YAW_OFFSET_DEG = 0.0
REAR_LIDAR_MOUNT_YAW_OFFSET_DEG = 180.0

OBSTACLE_MAVLINK_PORT = 14330

OBSTACLE_SECTOR_COUNT = 72     # PX4's OBSTACLE_DISTANCE message requires exactly 72
OBSTACLE_INCREMENT_DEG = 360 // OBSTACLE_SECTOR_COUNT  # 5 degrees/sector

# Placeholder range bounds -- tune to the actual lidars' real min/max range once known.
OBSTACLE_MIN_DISTANCE_M = 0.2
OBSTACLE_MAX_DISTANCE_M = 40.0

# PX4's "no obstacle" sentinel for a sector: one more than max range, in cm.
NO_OBSTACLE_SENTINEL_CM = int(OBSTACLE_MAX_DISTANCE_M * 100) + 1


def laserscan_to_sectors(ranges, angle_min: float, angle_increment: float,
                          min_range_m: float = OBSTACLE_MIN_DISTANCE_M,
                          max_range_m: float = OBSTACLE_MAX_DISTANCE_M,
                          sector_count: int = OBSTACLE_SECTOR_COUNT,
                          sector_width_deg: float = OBSTACLE_INCREMENT_DEG,
                          mount_yaw_offset_deg: float = 0.0) -> list:
    """Bucket one LaserScan's ranges into PX4's fixed 72-sector distance array.

    ROS (REP-103) measures angle counter-clockwise from the sensor's own
    forward; MAVLink's OBSTACLE_DISTANCE measures clockwise from the
    *vehicle's* forward. Two conversions happen here: the CCW/CW flip
    (negation), and mount_yaw_offset_deg, which rotates a sensor whose own
    "forward" isn't the vehicle's forward (e.g. a rear-facing lidar, offset
    180 degrees) into the vehicle body frame before the flip. A forward-
    mounted sensor's default offset of 0 makes this a no-op, same behavior
    as before mount_yaw_offset_deg existed.

    Each sector holds the closest in-range obstacle seen in that sector (the
    one that actually matters for collision prevention); sectors with no valid
    reading get max_distance+1 (PX4's "no obstacle" sentinel).
    """
    no_obstacle_cm = int(max_range_m * 100) + 1
    sectors_cm = [no_obstacle_cm] * sector_count
    min_cm = int(min_range_m * 100)
    max_cm = int(max_range_m * 100)

    for i, r in enumerate(ranges):
        if r is None or math.isnan(r) or math.isinf(r):
            continue
        if r < min_range_m or r > max_range_m:
            continue

        sensor_angle_deg = math.degrees(angle_min + i * angle_increment)
        body_angle_deg = sensor_angle_deg + mount_yaw_offset_deg
        mav_angle_deg = (-body_angle_deg) % 360
        sector = int(mav_angle_deg // sector_width_deg) % sector_count

        distance_cm = max(min_cm, min(int(r * 100), max_cm))
        if distance_cm < sectors_cm[sector]:
            sectors_cm[sector] = distance_cm

    return sectors_cm


def merge_sectors(*sector_lists) -> list:
    """Combine multiple sensors' 72-sector arrays into one, taking the
    closest (minimum) reading per sector -- the same "closest wins" rule
    laserscan_to_sectors() already applies within a single scan, extended
    across sensors. A sector neither sensor covers keeps its "no obstacle"
    sentinel from both inputs, so it stays "no obstacle" in the merge too.
    """
    return [min(readings) for readings in zip(*sector_lists)]


class ObstacleBridgeNode(Node):
    def __init__(self):
        super().__init__('obstacle_bridge')
        self.get_logger().info("Obstacle bridge node started.")
        self.get_logger().warn(
            f"Assuming front/rear sensor_msgs/LaserScan topics on "
            f"'{FRONT_LIDAR_SCAN_TOPIC}' and '{REAR_LIDAR_SCAN_TOPIC}' -- confirm "
            f"these topic names and the {REAR_LIDAR_MOUNT_YAW_OFFSET_DEG:.0f}-degree "
            f"rear mount offset match the actual lidars once hardware is wired up "
            f"(see module docstring)."
        )

        self.mav_connection = mavutil.mavlink_connection(
            f'udpout:127.0.0.1:{OBSTACLE_MAVLINK_PORT}'
        )

        # No reading from a given sensor yet defaults to "no obstacle" there,
        # same convention as an individual out-of-range reading within a scan
        # -- merge_sectors() then just reflects whatever the other sensor
        # has seen until this one reports in too.
        self._front_sectors = [NO_OBSTACLE_SENTINEL_CM] * OBSTACLE_SECTOR_COUNT
        self._rear_sectors = [NO_OBSTACLE_SENTINEL_CM] * OBSTACLE_SECTOR_COUNT

        self.create_subscription(LaserScan, FRONT_LIDAR_SCAN_TOPIC, self._on_front_scan, 10)
        self.create_subscription(LaserScan, REAR_LIDAR_SCAN_TOPIC, self._on_rear_scan, 10)

    def _on_front_scan(self, msg: LaserScan) -> None:
        self._front_sectors = laserscan_to_sectors(
            msg.ranges, msg.angle_min, msg.angle_increment,
            mount_yaw_offset_deg=FRONT_LIDAR_MOUNT_YAW_OFFSET_DEG,
        )
        self._publish_merged()

    def _on_rear_scan(self, msg: LaserScan) -> None:
        self._rear_sectors = laserscan_to_sectors(
            msg.ranges, msg.angle_min, msg.angle_increment,
            mount_yaw_offset_deg=REAR_LIDAR_MOUNT_YAW_OFFSET_DEG,
        )
        self._publish_merged()

    def _publish_merged(self) -> None:
        sectors = merge_sectors(self._front_sectors, self._rear_sectors)
        self.mav_connection.mav.obstacle_distance_send(
            time_usec=int(time.time() * 1e6),
            sensor_type=mavutil.mavlink.MAV_DISTANCE_SENSOR_LASER,
            distances=sectors,
            increment=OBSTACLE_INCREMENT_DEG,
            min_distance=int(OBSTACLE_MIN_DISTANCE_M * 100),
            max_distance=int(OBSTACLE_MAX_DISTANCE_M * 100),
            frame=mavutil.mavlink.MAV_FRAME_BODY_FRD,
        )


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleBridgeNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warn("Obstacle bridge interrupted by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
