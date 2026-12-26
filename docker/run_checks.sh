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
  ros2_ws/src/jgb_rover_temperature/test ros2_ws/src/jgb_rover_navigation/test \
  ros2_ws/src/jgb_rover_objects/test ros2_ws/src/jgb_rover_manipulation/test ros2_ws/src/jgb_rover_tasks/test firmware/test

echo "== hardware interface against the simulated board, costmap layer, behaviour tree"
(cd ros2_ws && colcon --log-base /home/dev/colcon/log test --packages-select jgb_rover_hardware jgb_rover_costmap jgb_rover_tidy \
  --build-base /home/dev/colcon/build --install-base /home/dev/colcon/install --return-code-on-test-failure \
  --event-handlers console_direct+)

echo "== robot_spec.yaml against the URDF"
for args in lidar:=rplidar_c1 lidar:=none camera_pitch:=0.436 simple_gripper:=true; do
  ros2 run jgb_rover_description check_spec_frames.py $args
done
echo "all checks passed"
