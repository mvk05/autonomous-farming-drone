#!/usr/bin/env python3
"""Mandatory preflight checks: GPS lock, battery level, IMU calibration.

Run after connect_and_prepare() and before arming. This is a different kind
of gate than the health-check loop in drone_controller.connect_and_prepare():
that loop waits for position estimates to come up during startup, while this
module takes a single snapshot of current vehicle state and fails fast if a
check doesn't pass right now, rather than waiting for it to become true.
"""

from dataclasses import dataclass

from mavsdk import System
from mavsdk.telemetry import FixType

MIN_BATTERY_REMAINING_PERCENT = 30.0
MIN_GPS_SATELLITES = 6
ACCEPTABLE_GPS_FIX_TYPES = {
    FixType.FIX_3D,
    FixType.FIX_DGPS,
    FixType.RTK_FLOAT,
    FixType.RTK_FIXED,
}


class PreflightCheckError(RuntimeError):
    """Raised when one or more mandatory preflight checks fail."""


@dataclass
class PreflightResult:
    name: str
    passed: bool
    detail: str


async def _first(stream):
    """Return the first item yielded by an async telemetry stream."""
    async for item in stream:
        return item
    raise PreflightCheckError("Telemetry stream closed before yielding a value")


async def check_gps_lock(drone: System) -> PreflightResult:
    gps_info = await _first(drone.telemetry.gps_info())
    ok = (
        gps_info.fix_type in ACCEPTABLE_GPS_FIX_TYPES
        and gps_info.num_satellites >= MIN_GPS_SATELLITES
    )
    detail = f"fix_type={gps_info.fix_type.name}, satellites={gps_info.num_satellites}"
    return PreflightResult("GPS lock", ok, detail)


async def check_battery(drone: System) -> PreflightResult:
    battery = await _first(drone.telemetry.battery())
    # MAVSDK's Battery.remaining_percent is a 0.0-1.0 FRACTION, not 0-100 --
    # comparing it directly against MIN_BATTERY_REMAINING_PERCENT (30.0) was
    # comparing a value capped at 1.0 against a threshold of 30.0, so this
    # check could never pass regardless of true battery level. Convert to a
    # percent before comparing/logging.
    remaining_pct = battery.remaining_percent * 100.0
    ok = remaining_pct >= MIN_BATTERY_REMAINING_PERCENT
    detail = f"remaining={remaining_pct:.0f}%"
    return PreflightResult("Battery level", ok, detail)


async def check_imu_calibration(drone: System) -> PreflightResult:
    health = await _first(drone.telemetry.health())
    ok = (
        health.is_gyrometer_calibration_ok
        and health.is_accelerometer_calibration_ok
        and health.is_magnetometer_calibration_ok
    )
    detail = (
        f"gyro={health.is_gyrometer_calibration_ok}, "
        f"accel={health.is_accelerometer_calibration_ok}, "
        f"mag={health.is_magnetometer_calibration_ok}"
    )
    return PreflightResult("IMU calibration", ok, detail)


async def run_preflight_checks(node, drone: System) -> None:
    """Run all mandatory preflight checks, logging each and raising on any failure."""
    node.get_logger().info("Running preflight checks...")

    results = [
        await check_gps_lock(drone),
        await check_battery(drone),
        await check_imu_calibration(drone),
    ]

    failures = []
    for result in results:
        if result.passed:
            node.get_logger().info(f"  [PASS] {result.name} ({result.detail})")
        else:
            node.get_logger().error(f"  [FAIL] {result.name} ({result.detail})")
            failures.append(result)

    if failures:
        names = ", ".join(failure.name for failure in failures)
        raise PreflightCheckError(f"Preflight check(s) failed: {names}")

    node.get_logger().info("All preflight checks passed.")
