#!/usr/bin/env python3

import asyncio

import rclpy
from rclpy.node import Node
from mavsdk import System

from drone_control.preflight import run_preflight_checks

PX4_CONNECTION_URL = "udpout://127.0.0.1:14580"
TAKEOFF_ALTITUDE_M = 5.0
HOVER_DURATION_S = 10.0


async def connect_and_prepare(node: Node, connection_url: str = PX4_CONNECTION_URL) -> System:
    """Connect to PX4 and wait until it's ready to arm.

    Shared by any mission script in this package so connection/health-check
    logic isn't duplicated between the direct-action test flight and the
    mission-plugin-based coverage flight.
    """
    drone = System()

    node.get_logger().info(f"Connecting to drone on {connection_url}...")
    await drone.connect(system_address=connection_url)

    async for state in drone.core.connection_state():
        if state.is_connected:
            node.get_logger().info("Drone connected.")
            break

    node.get_logger().info("Waiting for global position and home position estimates...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            node.get_logger().info("Global position estimate OK.")
            break

    return drone


async def run_mission(node: Node) -> None:
    """Connect to PX4 SITL and fly an arm -> takeoff -> hover -> land mission."""
    drone = await connect_and_prepare(node)

    await run_preflight_checks(node, drone)

    node.get_logger().info("Arming drone...")
    await drone.action.arm()
    node.get_logger().info("Drone armed.")

    node.get_logger().info(f"Setting takeoff altitude to {TAKEOFF_ALTITUDE_M} m...")
    await drone.action.set_takeoff_altitude(TAKEOFF_ALTITUDE_M)

    node.get_logger().info("Taking off...")
    await drone.action.takeoff()

    last_reported_altitude = None
    async for position in drone.telemetry.position():
        altitude = position.relative_altitude_m
        if last_reported_altitude is None or abs(altitude - last_reported_altitude) >= 0.5:
            node.get_logger().info(f"Current altitude: {altitude:.1f} m")
            last_reported_altitude = altitude
        if altitude >= TAKEOFF_ALTITUDE_M * 0.95:
            node.get_logger().info("Reached target altitude.")
            break

    node.get_logger().info(f"Hovering for {HOVER_DURATION_S:.0f} seconds...")
    await asyncio.sleep(HOVER_DURATION_S)

    node.get_logger().info("Landing...")
    await drone.action.land()

    async for in_air in drone.telemetry.in_air():
        if not in_air:
            node.get_logger().info("Landed.")
            break

    node.get_logger().info("Mission complete.")


class DroneController(Node):
    """ROS 2 node wrapper responsible for setup/teardown around the MAVSDK mission."""

    def __init__(self):
        super().__init__('drone_controller')
        self.get_logger().info("Drone controller node started.")


def main(args=None):
    rclpy.init(args=args)
    node = DroneController()

    try:
        asyncio.run(run_mission(node))
    except KeyboardInterrupt:
        node.get_logger().warn("Mission interrupted by user.")
    except Exception as exc:
        node.get_logger().error(f"Mission failed: {exc}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
