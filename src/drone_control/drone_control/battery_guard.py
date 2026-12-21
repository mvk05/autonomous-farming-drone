#!/usr/bin/env python3
"""Continuously monitor battery level during an active AUTO mission and
trigger an immediate return-to-launch if it drops below a critical reserve,
independent of whatever mission node (grid_mission, mission_replanner) is
currently flying.

preflight.check_battery() only gates the *start* of a mission -- a healthy
pre-flight reading says nothing about what happens if a mission runs long,
headwinds eat more power than expected, or the battery is more degraded than
its reported remaining_percent assumes. Nothing else in this codebase reacts
to battery level once airborne; PX4 itself has its own firmware-level low
battery failsafe (BAT_*_ACT params), but this gives a second, source-visible
layer that reacts early and logs clearly, the same way mission_guard.py is a
second layer on top of PX4's Collision Prevention (see that module's
docstring for the parallel).

Run this alongside whichever mission node is flying -- see
obstacle_avoidance.launch.py, which both survey.launch.py and replan.launch.py
include as part of the shared safety layer.

Needs its own PX4 mavlink instance, separate from grid_mission (14580),
vision_detector (14280), obstacle_bridge (14330), and mission_guard (14430)
-- see obstacle_bridge.py's docstring for the SITL `mavlink start` setup, and
config/mavlink-router.conf for the real-hardware equivalent (this one as
`battery_guard` on 14480).

Verified against live PX4 SITL: with the RTL threshold temporarily inflated
above the live (healthy) battery reading to force the trigger path, the real
drone.action.return_to_launch() call was observed taking effect -- PX4's own
flight_mode genuinely transitioned HOLD -> RETURN_TO_LAUNCH -> HOLD (landed).
"""

import asyncio

import rclpy
from rclpy.node import Node

from drone_control.drone_controller import connect_and_prepare

BATTERY_GUARD_CONNECTION_URL = "udpout://127.0.0.1:14480"

# Lower than preflight.MIN_BATTERY_REMAINING_PERCENT (30%) -- this is a
# last-resort trigger for a battery that is *already* below the level that
# should have stopped the mission from ever starting. If this ever fires,
# either the preflight gate was bypassed, a long mission outlasted it, or the
# battery is degrading faster than its reported percentage assumes.
CRITICAL_BATTERY_REMAINING_PERCENT = 15.0

# Earlier, non-actuating heads-up so an operator watching logs gets warning
# before the hard RTL trigger.
WARNING_BATTERY_REMAINING_PERCENT = 25.0

POLL_INTERVAL_S = 2.0


def battery_guard_action(remaining_pct: float, in_air: bool,
                          already_warned: bool, already_triggered: bool):
    """Pure decision step, no I/O -- easy to unit test without a live/fake
    MAVSDK connection.

    Returns (action, new_warned, new_triggered), where action is one of
    'none', 'warn', 'rtl'. Latches (new_warned/new_triggered) reset once the
    vehicle lands/disarms, so a later flight on the same connection is
    monitored from scratch rather than staying permanently tripped.
    """
    if not in_air:
        return 'none', False, False

    if already_triggered:
        return 'none', already_warned, True

    if remaining_pct < CRITICAL_BATTERY_REMAINING_PERCENT:
        return 'rtl', already_warned, True

    if remaining_pct < WARNING_BATTERY_REMAINING_PERCENT and not already_warned:
        return 'warn', True, already_triggered

    return 'none', already_warned, already_triggered


async def _first(stream):
    async for item in stream:
        return item


class BatteryGuardNode(Node):
    def __init__(self):
        super().__init__('battery_guard')
        self.get_logger().info("Battery guard node started.")
        self.get_logger().info(
            f"Will return-to-launch if battery drops below "
            f"{CRITICAL_BATTERY_REMAINING_PERCENT:.0f}% while airborne."
        )


async def run_battery_guard(node: Node, connection_url: str = BATTERY_GUARD_CONNECTION_URL) -> None:
    drone = await connect_and_prepare(node, connection_url)

    warned = False
    triggered = False

    while rclpy.ok():
        await asyncio.sleep(POLL_INTERVAL_S)

        in_air = await _first(drone.telemetry.in_air())
        battery = await _first(drone.telemetry.battery())

        action, warned, triggered = battery_guard_action(
            battery.remaining_percent, in_air, warned, triggered,
        )

        if action == 'warn':
            node.get_logger().warn(
                f"Battery at {battery.remaining_percent:.0f}%, approaching the "
                f"{CRITICAL_BATTERY_REMAINING_PERCENT:.0f}% RTL trigger."
            )
        elif action == 'rtl':
            node.get_logger().error(
                f"Battery critical ({battery.remaining_percent:.0f}% < "
                f"{CRITICAL_BATTERY_REMAINING_PERCENT:.0f}%) -- returning to launch."
            )
            await drone.action.return_to_launch()


def main(args=None):
    rclpy.init(args=args)
    node = BatteryGuardNode()

    try:
        asyncio.run(run_battery_guard(node))
    except KeyboardInterrupt:
        node.get_logger().warn("Battery guard interrupted by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
