#!/bin/bash
# Launch casbot_mujoco simulator + ROS2 bridge
# Usage: ./scripts/run_sim.sh [build_dir]

set -e

BUILD_DIR="${1:-$(dirname "$0")/../build}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJ_DIR="$(dirname "$SCRIPT_DIR")"

echo "=== CasBot MuJoCo Simulation ==="
echo "Project dir: $PROJ_DIR"
echo "Build dir:   $BUILD_DIR"

# Source ROS2
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
else
    echo "ERROR: ROS2 Humble not found at /opt/ros/humble/"
    exit 1
fi

# Clean up any previous shared memory
rm -f /dev/shm/casbot_mujoco_shm 2>/dev/null || true

# Start bridge in background
echo "Starting bridge..."
cd "$BUILD_DIR"
./casbot_bridge &
BRIDGE_PID=$!
sleep 1

# Start simulator (foreground, uses GLFW window)
echo "Starting simulator..."
./casbot_mujoco "$@"
SIM_EXIT=$?

# Cleanup
echo "Simulator exited, stopping bridge..."
kill $BRIDGE_PID 2>/dev/null
wait $BRIDGE_PID 2>/dev/null
echo "Done."
exit $SIM_EXIT
