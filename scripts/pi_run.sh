#!/usr/bin/env bash
# On the Pi: run a command in the bob-robot container with the hardware passed through.
#   scripts/pi_run.sh python3 rl/camera_target_node.py --marker-size 0.15
#   scripts/pi_run.sh python3 rl/ros_policy_node.py rl/policies/rocky_walk.npz --open-loop
#   scripts/pi_run.sh ros2 launch sllidar_ros2 sllidar_c1_launch.py
#   scripts/pi_run.sh            # a shell
set -euo pipefail
cd "$(dirname "$0")/.."
exec docker run --rm -it --privileged --net=host --ipc=host \
    -v /dev:/dev -v /run/udev:/run/udev:ro -v "$PWD:/bob" \
    bob-robot "${@:-bash}"
