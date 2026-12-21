#!/usr/bin/env python3
"""Bridge a 2D lidar scan into PX4's Collision Prevention system.

IMPORTANT SCOPE NOTE: PX4's Collision Prevention only applies to manual,
pilot-in-the-loop Position mode -- confirmed by reading PX4's source directly
(CollisionPrevention is referenced only from FlightTaskManualPosition, never
from any Mission/Auto flight task). So this node protects manual/Position-mode
flying (e.g. hardware bring-up test flights) but does NOT, by itself, protect
grid_mission or mission_replanner's AUTO missions at all. mission_guard.py is
the node that actually does that, by watching the same lidar data and directly
pausing/resuming the mission via MAVSDK -- run both, they're complementary,
not redundant.

ASSUMPTION FLAGGED: no specific lidar model/ROS driver was available to check
against, so this targets the generic, extremely common convention -- a
sensor_msgs/LaserScan on '/scan', body-mounted, forward-facing at 0 rad. If the
actual lidar's driver publishes a different topic/message type (e.g.
PointCloud2 for a 3D lidar or depth camera instead of a 2D LaserScan), this
node's _on_scan()/subscription needs to be swapped for that driver's real
output -- the laserscan_to_sectors() -> mavlink send path stays the same shape.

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

On REAL hardware there's only one physical link to the Pixhawk (the UART/CP2102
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

LIDAR_SCAN_TOPIC = "/scan"
OBSTACLE_MAVLINK_PORT = 14330

OBSTACLE_SECTOR_COUNT = 72     # PX4's OBSTACLE_DISTANCE message requires exactly 72
OBSTACLE_INCREMENT_DEG = 360 // OBSTACLE_SECTOR_COUNT  # 5 degrees/sector

# Placeholder range bounds -- tune to the actual lidar's real min/max range once known.
OBSTACLE_MIN_DISTANCE_M = 0.2
OBSTACLE_MAX_DISTANCE_M = 40.0


def laserscan_to_sectors(ranges, angle_min: float, angle_increment: float,
                          min_range_m: float = OBSTACLE_MIN_DISTANCE_M,
                          max_range_m: float = OBSTACLE_MAX_DISTANCE_M,
                          sector_count: int = OBSTACLE_SECTOR_COUNT,
                          sector_width_deg: float = OBSTACLE_INCREMENT_DEG) -> list:
    """Bucket a LaserScan's ranges into PX4's fixed 72-sector distance array.

    ROS (REP-103) measures angle counter-clockwise from forward; MAVLink's
    OBSTACLE_DISTANCE measures clockwise from forward (index 0 = angle_offset,
    here left at 0 = straight ahead for a forward-mounted sensor) -- angles are
    negated to convert between the two conventions.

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

        ros_angle_deg = math.degrees(angle_min + i * angle_increment)
        mav_angle_deg = (-ros_angle_deg) % 360
        sector = int(mav_angle_deg // sector_width_deg) % sector_count

        distance_cm = max(min_cm, min(int(r * 100), max_cm))
        if distance_cm < sectors_cm[sector]:
            sectors_cm[sector] = distance_cm

    return sectors_cm


class ObstacleBridgeNode(Node):
    def __init__(self):
        super().__init__('obstacle_bridge')
        self.get_logger().info("Obstacle bridge node started.")
        self.get_logger().warn(
            f"Assuming a forward-mounted, 360-degree sensor_msgs/LaserScan on "
            f"'{LIDAR_SCAN_TOPIC}' -- confirm this matches the actual lidar's ROS "
            f"driver once hardware is wired up (see module docstring)."
        )

        self.mav_connection = mavutil.mavlink_connection(
            f'udpout:127.0.0.1:{OBSTACLE_MAVLINK_PORT}'
        )
        self.create_subscription(LaserScan, LIDAR_SCAN_TOPIC, self._on_scan, 10)

    def _on_scan(self, msg: LaserScan) -> None:
        sectors = laserscan_to_sectors(msg.ranges, msg.angle_min, msg.angle_increment)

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
