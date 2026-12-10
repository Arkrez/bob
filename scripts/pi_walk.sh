#!/usr/bin/env bash
# On the Pi: start (or stop) everything Bob needs to walk on the PS4 pad, each in its own detached container.
#   scripts/pi_walk.sh                      # rocky_walk.npz at half speed
#   scripts/pi_walk.sh --policy rl/policies/rocky_walk.npz --scale 0.5
#   scripts/pi_walk.sh --fake-imu           # no BNO085: publish a level, still IMU (only for Bob held up)
#   scripts/pi_walk.sh --stop               # stop them all and bring the servo page back
#   docker logs -f bob-policy               # see what one of them is saying
# Start with Bob held up or on a box. Nothing moves until X on the pad; the PS button is the e-stop.
set -euo pipefail
cd "$(dirname "$0")/.."
POLICY=rl/policies/rocky_walk.npz
SCALE=0.5
FAKE_IMU=0
NAMES="bob-teleop bob-policy bob-bridge bob-imu"
while [[ $# -gt 0 ]]; do
    case "$1" in
        --policy) POLICY=$2; shift 2 ;;
        --scale) SCALE=$2; shift 2 ;;
        --fake-imu) FAKE_IMU=1; shift ;;
        --stop)
            docker rm -f $NAMES >/dev/null 2>&1 || true
            sudo systemctl start bob-servo-ui
            echo "stopped; the servo page is back on :8090"
            exit 0 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
done

run() {   # name, command...
    local name=$1; shift
    docker rm -f "$name" >/dev/null 2>&1 || true
    docker run -d --name "$name" --privileged --net=host --ipc=host \
        -v /dev:/dev -v /run/udev:/run/udev:ro -v "$PWD:/bob" bob-robot "$@" >/dev/null
    echo "started $name"
}

sudo systemctl stop bob-servo-ui      # only one program may use the Servo 2040
if [[ $FAKE_IMU == 1 ]]; then
    run bob-imu ros2 topic pub -r 100 /imu sensor_msgs/msg/Imu "{orientation: {w: 1.0}}"
else
    run bob-imu python3 -u rl/imu_node.py
fi
run bob-bridge python3 -u rl/servo2040_bridge.py
run bob-policy python3 -u rl/ros_policy_node.py "$POLICY" --open-loop
run bob-teleop python3 -u rl/ps4_teleop.py --scale "$SCALE"
echo "press X on the pad to stand and walk; PS = e-stop; scripts/pi_walk.sh --stop when done"
