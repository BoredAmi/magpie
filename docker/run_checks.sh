#!/bin/bash
# Build the workspace and run every check that needs no simulator. Used by CI; run it inside the container:
#   docker compose -f docker/compose.yaml run --rm dev docker/run_checks.sh
set -eo pipefail
cd "$(dirname "$0")/.."
build_ws
source /home/dev/colcon/install/setup.bash
export PYTHONDONTWRITEBYTECODE=1

echo "== unit tests"
python3 -m pytest -q -p no:cacheprovider ros2_ws/src/jgb_rover_perception/test \
  ros2_ws/src/jgb_rover_temperature/test firmware/test

echo "== hardware interface against the simulated board"
(cd ros2_ws && colcon --log-base /home/dev/colcon/log test --packages-select jgb_rover_hardware \
  --build-base /home/dev/colcon/build --install-base /home/dev/colcon/install --return-code-on-test-failure \
  --event-handlers console_direct+)

echo "== robot_spec.yaml against the URDF"
for lidar in rplidar_c1 none; do
  ros2 run jgb_rover_description check_spec_frames.py lidar:=$lidar
done
echo "all checks passed"
