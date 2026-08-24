#!/usr/bin/env python3
"""Phase 3 of the autonomy loop: read the field health map health_mapper built,
and fly a closer-inspection pass over whatever zones it flagged.

Run this after a grid_mission + vision_detector + health_mapper pass has
produced a health map on disk (FIELD_MAP_PATH in health_mapper.py). If nothing
was flagged, there's no follow-up mission to fly and this exits without
connecting to the drone at all.
"""

import asyncio
import os

import rclpy
from rclpy.node import Node
from mavsdk.mission import MissionItem, MissionPlan

from drone_control.drone_controller import connect_and_prepare
from drone_control.preflight import run_preflight_checks
from drone_control.health_mapper import FieldHealthMap, FIELD_MAP_PATH

# Reuses grid_mission's connection URL/port (14580). Conceptually this is "just
# another mission," run after grid_mission has already landed -- not a second
# concurrent client. Note for SITL testing: this environment's SITL only
# tolerates one successful connection per mavlink port per PX4 boot (documented
# elsewhere in this project) -- running mission_replanner against the same SITL
# boot that grid_mission already used will hang and needs a fresh PX4 restart.
# Real hardware (single serial link) does not have this limitation.
REPLAN_CONNECTION_URL = "udpout://127.0.0.1:14580"

REPLAN_ALTITUDE_M = 5.0       # lower than grid_mission's survey altitude, for closer inspection
REPLAN_SPEED_MS = 2.0         # slower, for a closer look
REPLAN_ACCEPTANCE_RADIUS_M = 2.0
REPLAN_LOITER_TIME_S = 5.0    # pause at each flagged zone to get a good look/photo


def build_replan_mission_plan(flagged_cells: list) -> MissionPlan:
    """One waypoint per flagged zone: fly to it, loiter, take a photo."""
    items = []
    for cell in flagged_cells:
        items.append(MissionItem(
            cell["lat"],
            cell["lon"],
            REPLAN_ALTITUDE_M,
            REPLAN_SPEED_MS,
            False,  # is_fly_through -- stop and inspect, don't fly through
            float('nan'),  # gimbal_pitch_deg
            float('nan'),  # gimbal_yaw_deg
            MissionItem.CameraAction.TAKE_PHOTO,
            REPLAN_LOITER_TIME_S,
            float('nan'),  # camera_photo_interval_s
            REPLAN_ACCEPTANCE_RADIUS_M,
            float('nan'),  # yaw_deg
            float('nan'),  # camera_photo_distance_m
            MissionItem.VehicleAction.NONE,
        ))
    return MissionPlan(items)


def load_flagged_cells(field_map_path: str = FIELD_MAP_PATH) -> list:
    if not os.path.exists(field_map_path):
        return []
    with open(field_map_path) as f:
        payload = f.read()
    return FieldHealthMap.from_json(payload).flagged_cells()


async def run_replan_mission(node: Node, flagged_cells: list) -> None:
    drone = await connect_and_prepare(node, REPLAN_CONNECTION_URL)

    await run_preflight_checks(node, drone)

    node.get_logger().info(f"Building replan mission for {len(flagged_cells)} flagged zone(s)...")
    mission_plan = build_replan_mission_plan(flagged_cells)

    await drone.mission.set_return_to_launch_after_mission(True)

    node.get_logger().info("Uploading replan mission...")
    await drone.mission.upload_mission(mission_plan)

    node.get_logger().info("Arming drone...")
    await drone.action.arm()

    node.get_logger().info("Starting replan mission...")
    await drone.mission.start_mission()

    async for progress in drone.mission.mission_progress():
        node.get_logger().info(f"Replan mission progress: {progress.current}/{progress.total}")
        if progress.current == progress.total:
            break

    node.get_logger().info("Replan coverage complete, returning to launch...")
    async for in_air in drone.telemetry.in_air():
        if not in_air:
            node.get_logger().info("Landed.")
            break

    node.get_logger().info("Mission complete.")


class MissionReplannerNode(Node):
    def __init__(self):
        super().__init__('mission_replanner')
        self.get_logger().info("Mission replanner node started.")


def main(args=None):
    rclpy.init(args=args)
    node = MissionReplannerNode()

    try:
        flagged_cells = load_flagged_cells()
        if not flagged_cells:
            node.get_logger().info(
                f"No flagged zones in {FIELD_MAP_PATH} -- nothing to replan, not connecting to drone."
            )
        else:
            asyncio.run(run_replan_mission(node, flagged_cells))
    except KeyboardInterrupt:
        node.get_logger().warn("Mission interrupted by user.")
    except Exception as exc:
        node.get_logger().error(f"Mission failed: {exc}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
