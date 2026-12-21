#!/usr/bin/env python3
"""Fly a boustrophedon (lawnmower) grid pattern over a rectangular field.

Field is specified in meters relative to the drone's home/launch position,
converted to lat/lon via a flat-earth approximation (fine at field scale).
"""

import asyncio
import math

import rclpy
from rclpy.node import Node
from mavsdk.mission import MissionItem, MissionPlan

from drone_control.drone_controller import connect_and_prepare
from drone_control.preflight import run_preflight_checks

FIELD_WIDTH_M = 40.0    # east-west extent
FIELD_LENGTH_M = 40.0   # north-south extent
LINE_SPACING_M = 8.0    # distance between adjacent flight lines
MISSION_ALTITUDE_M = 10.0
MISSION_SPEED_MS = 4.0
ACCEPTANCE_RADIUS_M = 3.0

# Distance-based camera trigger, handled by PX4's camera_trigger driver (TRIG_MODE=4,
# see config/camera_trigger.params) firing a PWM pulse over the camera's HDMI trigger
# cable. Needs tuning to the camera's FOV and MISSION_ALTITUDE_M for the desired image
# overlap once the camera is in hand -- this default is an untuned placeholder.
#
# NOT double-triggering: TRIG_MODE=4 is literally PX4's "Distance based, on
# command (Survey mode)" (confirmed directly in PX4's own source --
# src/drivers/camera_trigger/camera_trigger_params.yaml) -- the driver does
# nothing at all in this mode until a mission item's START_PHOTO_DISTANCE
# (MAV_CMD_DO_SET_CAM_TRIGG_DIST, set on the first item below) turns
# triggering on, and STOP_PHOTO_DISTANCE (on the last item) turns it back
# off. Setting both the PX4 param and the mission item to the same distance
# isn't redundant configuration -- it's the required pairing for this mode;
# the param alone does nothing without the mission item's "on" command.
CAMERA_TRIGGER_DISTANCE_M = 5.0

EARTH_RADIUS_M = 6378137.0


def generate_boustrophedon_waypoints(width_m: float, length_m: float, line_spacing_m: float):
    """Snake-pattern waypoints as (north_m, east_m) offsets from the origin."""
    waypoints = []
    east = 0.0
    heading_north = True
    while east <= width_m + 1e-9:
        if heading_north:
            waypoints.append((0.0, east))
            waypoints.append((length_m, east))
        else:
            waypoints.append((length_m, east))
            waypoints.append((0.0, east))
        heading_north = not heading_north
        east += line_spacing_m
    return waypoints


def local_to_global(lat0_deg: float, lon0_deg: float, north_m: float, east_m: float):
    """Flat-earth offset -> (lat_deg, lon_deg). Accurate enough at field scale."""
    lat_rad = math.radians(lat0_deg)
    lat_deg = lat0_deg + math.degrees(north_m / EARTH_RADIUS_M)
    lon_deg = lon0_deg + math.degrees(east_m / (EARTH_RADIUS_M * math.cos(lat_rad)))
    return lat_deg, lon_deg


def build_mission_plan(home_lat: float, home_lon: float) -> MissionPlan:
    offsets = generate_boustrophedon_waypoints(FIELD_WIDTH_M, FIELD_LENGTH_M, LINE_SPACING_M)
    items = []
    for north_m, east_m in offsets:
        lat, lon = local_to_global(home_lat, home_lon, north_m, east_m)
        items.append(MissionItem(
            lat,
            lon,
            MISSION_ALTITUDE_M,
            MISSION_SPEED_MS,
            True,  # is_fly_through
            float('nan'),  # gimbal_pitch_deg
            float('nan'),  # gimbal_yaw_deg
            MissionItem.CameraAction.NONE,
            float('nan'),  # loiter_time_s
            float('nan'),  # camera_photo_interval_s
            ACCEPTANCE_RADIUS_M,
            float('nan'),  # yaw_deg
            float('nan'),  # camera_photo_distance_m
            MissionItem.VehicleAction.NONE,
        ))

    items[0].camera_action = MissionItem.CameraAction.START_PHOTO_DISTANCE
    items[0].camera_photo_distance_m = CAMERA_TRIGGER_DISTANCE_M
    items[-1].camera_action = MissionItem.CameraAction.STOP_PHOTO_DISTANCE

    return MissionPlan(items)


async def run_grid_mission(node: Node) -> None:
    drone = await connect_and_prepare(node)

    await run_preflight_checks(node, drone)

    node.get_logger().info("Reading home position...")
    async for home in drone.telemetry.home():
        home_lat, home_lon = home.latitude_deg, home.longitude_deg
        node.get_logger().info(f"Home position: {home_lat:.6f}, {home_lon:.6f}")
        break

    node.get_logger().info(
        f"Building {FIELD_WIDTH_M:.0f}m x {FIELD_LENGTH_M:.0f}m grid mission "
        f"with {LINE_SPACING_M:.0f}m line spacing..."
    )
    mission_plan = build_mission_plan(home_lat, home_lon)
    node.get_logger().info(f"Mission has {len(mission_plan.mission_items)} waypoints.")

    await drone.mission.set_return_to_launch_after_mission(True)

    node.get_logger().info("Uploading mission...")
    await drone.mission.upload_mission(mission_plan)

    node.get_logger().info("Arming drone...")
    await drone.action.arm()

    node.get_logger().info("Starting mission...")
    await drone.mission.start_mission()

    async for progress in drone.mission.mission_progress():
        node.get_logger().info(f"Mission progress: {progress.current}/{progress.total}")
        if progress.current == progress.total:
            break

    node.get_logger().info("Grid coverage complete, returning to launch...")
    async for in_air in drone.telemetry.in_air():
        if not in_air:
            node.get_logger().info("Landed.")
            break

    node.get_logger().info("Mission complete.")


class GridMissionNode(Node):
    """ROS 2 node wrapper responsible for setup/teardown around the MAVSDK mission."""

    def __init__(self):
        super().__init__('grid_mission')
        self.get_logger().info("Grid mission node started.")


def main(args=None):
    rclpy.init(args=args)
    node = GridMissionNode()

    try:
        asyncio.run(run_grid_mission(node))
    except KeyboardInterrupt:
        node.get_logger().warn("Mission interrupted by user.")
    except Exception as exc:
        node.get_logger().error(f"Mission failed: {exc}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
