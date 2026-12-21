"""Shared fixtures for the SITL integration tests in this directory.

These tests need a real, running PX4 SITL instance (the SIH internal
physics model, no Gazebo) plus this package's extra mavlink instances --
see obstacle_bridge.py's docstring for why each node needs its own. They are
NOT part of the normal `colcon test` / `pytest` run: pytest.ini marks them
`sitl` and excludes that marker by default. Run them explicitly with
Tools/run_sitl_integration_tests.sh, which builds PX4 if needed and then
runs `pytest -m sitl` against this directory.

Verified manually against a live build of this exact setup before being
checked in here as an automated test (see the project history for the
sessions that first built PX4 SITL and reproduced the bugs these tests
guard against); if PX4 isn't built at PX4_SITL_BUILD_DIR, these tests skip
rather than fail, so a plain `colcon test`/CI run without SITL built stays
green.
"""

import os
import subprocess
import time

import pytest

PX4_SITL_BUILD_DIR = os.environ.get(
    "PX4_SITL_BUILD_DIR",
    os.path.expanduser("~/PX4-Autopilot/build/px4_sitl_default"),
)

# obstacle_bridge (14330), mission_guard (14430), battery_guard (14480) --
# none of these are among PX4's 5 default-boot mavlink instances.
EXTRA_MAVLINK_PORTS = (14330, 14430, 14480)

# PX4 caps mavlink instances at 6; the 5 default ones plus our 3 extra would
# be 8, so free two we don't use (gimbal/custom) to make room.
UNUSED_DEFAULT_PORTS = (13030, 19450)


@pytest.fixture(scope="function")
def px4_sitl():
    """Boots a FRESH PX4 SITL instance (sihsim_quadx -- the internal SIH
    model, no external simulator) plus this package's extra mavlink
    instances, for a single test; tears it down afterward.

    Deliberately function-scoped, not session-scoped: SITL only tolerates
    one successful connection per mavlink port per PX4 boot (documented in
    mission_replanner.py, which reuses grid_mission's 14580 port) -- several
    tests in this directory connect on the same ports (e.g. 14580), so
    sharing one boot across tests would make the second test to connect on
    a given port hang. The ~10s boot cost per test is worth the isolation.
    """
    px4_bin = os.path.join(PX4_SITL_BUILD_DIR, "bin", "px4")
    px4_etc = os.path.join(PX4_SITL_BUILD_DIR, "etc")
    px4_mavlink = os.path.join(PX4_SITL_BUILD_DIR, "bin", "px4-mavlink")

    if not os.path.exists(px4_bin):
        pytest.skip(
            f"PX4 SITL not built at {PX4_SITL_BUILD_DIR} -- run "
            f"Tools/run_sitl_integration_tests.sh (builds it first), or set "
            f"PX4_SITL_BUILD_DIR to an existing px4_sitl_default build dir."
        )

    env = dict(os.environ, PX4_SIM_MODEL="sihsim_quadx", PX4_SIM_SPEED_FACTOR="1")
    proc = subprocess.Popen(
        [px4_bin, px4_etc, "-s", "etc/init.d-posix/rcS", "-d"],
        stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        env=env,
    )
    time.sleep(8)  # boot + default mavlink instances up

    for port in UNUSED_DEFAULT_PORTS:
        subprocess.run([px4_mavlink, "stop", "-u", str(port)],
                        cwd=PX4_SITL_BUILD_DIR, capture_output=True)
    for port in EXTRA_MAVLINK_PORTS:
        subprocess.run([px4_mavlink, "start", "-u", str(port), "-r", "4000", "-m", "onboard"],
                        cwd=PX4_SITL_BUILD_DIR, capture_output=True)
    time.sleep(2)

    yield

    proc.terminate()
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
