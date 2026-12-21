#!/usr/bin/env bash
# Builds PX4 SITL if it isn't already built, then runs this package's live
# SITL integration tests (src/drone_control/test/sitl/, marked `sitl`).
#
# These are deliberately NOT part of a normal `colcon test` / `pytest` run --
# they need a real PX4 SITL binary and a real ROS2 (rclpy) install, so this
# script is the one place both are set up before running them. See
# src/drone_control/test/sitl/conftest.py for what gets launched and why.
#
# Usage:
#   Tools/run_sitl_integration_tests.sh
#
# Env vars (all optional):
#   PX4_SITL_BUILD_DIR   where the PX4 build lives/goes (default: ~/PX4-Autopilot/build/px4_sitl_default)
#   PX4_SOURCE_DIR       where to clone PX4-Autopilot if PX4_SITL_BUILD_DIR doesn't exist yet
#                         (default: ~/PX4-Autopilot)
#   ROS_DISTRO           sourced from /opt/ros/$ROS_DISTRO/setup.bash if set and present

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_SOURCE_DIR="${PX4_SOURCE_DIR:-$HOME/PX4-Autopilot}"
PX4_SITL_BUILD_DIR="${PX4_SITL_BUILD_DIR:-$PX4_SOURCE_DIR/build/px4_sitl_default}"
export PX4_SITL_BUILD_DIR

if [ -n "${ROS_DISTRO:-}" ] && [ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
fi

if ! python3 -c "import rclpy" >/dev/null 2>&1; then
    echo "rclpy not importable -- these tests need a real ROS2 install" \
         "(source /opt/ros/<distro>/setup.bash, or run this script inside" \
         "a ROS2 container/environment). See the ros:*-ros-base image used" \
         "in .github/workflows/sitl-integration.yml for a known-good setup." >&2
    exit 1
fi

if [ ! -x "${PX4_SITL_BUILD_DIR}/bin/px4" ]; then
    echo "Building PX4 SITL at ${PX4_SITL_BUILD_DIR} (first run only -- this takes a while)..."
    if [ ! -d "$PX4_SOURCE_DIR" ]; then
        git clone --branch main --depth 1 https://github.com/PX4/PX4-Autopilot.git "$PX4_SOURCE_DIR"
    fi
    (
        cd "$PX4_SOURCE_DIR"
        # ModalAI VOXL2 board submodules live on gitlab.com, which many CI
        # network policies (and this project's own dev sandbox) don't allow;
        # they aren't needed for px4_sitl_default, so skip PX4's own
        # submodule-freshness check rather than trying to fetch everything.
        git submodule update --init --recursive --force \
            -- $(git config --file .gitmodules --get-regexp path \
                 | awk '{print $2}' | grep -v voxl2) || true
        python3 -m venv .venv-sitl
        # shellcheck disable=SC1091
        source .venv-sitl/bin/activate
        pip install -r Tools/setup/requirements.txt
        GIT_SUBMODULES_ARE_EVIL=1 make px4_sitl_default -j"$(nproc)"
    )
fi

echo "Running SITL integration tests..."
cd "$REPO_ROOT/src/drone_control"
pip install -e . --quiet
pip install mavsdk pymavlink opencv-python-headless numpy pytest --quiet
exec python3 -m pytest test/sitl -m sitl -v "$@"
