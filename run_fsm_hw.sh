#!/bin/bash

set -euo pipefail
set +m

logging_enabled=false
rviz_enabled=false
for argument in "$@"; do
    case "$argument" in
        --log) logging_enabled=true ;;
        --rviz) rviz_enabled=true ;;
        *)
            echo "Usage: $0 [--log] [--rviz]" >&2
            exit 1
            ;;
    esac
done

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
export LCM_LOCOMOTION_URL="${LCM_LOCOMOTION_URL:-${LCM_DEFAULT_URL:-udpm://239.255.76.67:17673?ttl=0}}"
export LCM_SERVO_URL="${LCM_SERVO_URL:-${LCM_DEFAULT_URL:-udpm://239.255.76.68:17674?ttl=0}}"
export CONFIGPATH="$PWD/config"

export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"

process_groups=()
ros_launch_pids=()

start_component() {
    setsid -- env --default-signal=INT,QUIT,TERM "$@" &
    process_groups+=("$!")
}

signal_groups() {
    local signal="$1" pgid target launch_pid
    for pgid in "${process_groups[@]}"; do
        target="-$pgid"
        if [[ $signal == INT ]]; then
            for launch_pid in "${ros_launch_pids[@]}"; do
                if [[ $pgid == "$launch_pid" ]]; then
                    # ROS launch forwards SIGINT to its children.
                    target="$pgid"
                    break
                fi
            done
        fi
        kill -s "$signal" -- "$target" 2>/dev/null || true
    done
}

groups_are_running() {
    local pgid
    for pgid in "${process_groups[@]}"; do
        if kill -0 -- "-$pgid" 2>/dev/null; then
            return 0
        fi
    done
    return 1
}

cleanup() {
    trap '' INT TERM
    signal_groups INT
    if groups_are_running; then
        sleep 2
        signal_groups TERM
    fi
    if groups_are_running; then
        sleep 1
        signal_groups KILL
    fi
    wait || true
}

trap 'exit 130' INT
trap 'exit 143' TERM
trap cleanup EXIT

# start_component ros2 launch robot_mode_controller bringup.launch.py
start_component ./BHI360_IMU/build/bhi360_imu
start_component ./ContactSensor/build/contact_sensor
start_component ./StateEstimator/build/state_estimator

sleep 2s

# start_component ros2 run joy joy_node --ros-args -p deadzone:=0.0 -p autorepeat_rate:=0.0
# start_component ros2 run mors_radiolink_control mors_radiolink_control
start_component ./FSMLocomotion/build/fsm_locomotion_node
start_component ros2 launch ros2lcm_bridge bridge.launch.py "lcm_url:=$LCM_LOCOMOTION_URL"
ros_launch_pids+=("$!")

if [[ $rviz_enabled == true ]]; then
    # Publish ROS topics and TF here; run the RViz GUI on the remote computer.
    start_component ros2 launch robot_state_viewer robot_state_viewer.launch.py \
        "heightmap_config_path:=$CONFIGPATH/heightmap_builder.yaml"
    ros_launch_pids+=("$!")
fi

if [[ $logging_enabled == true ]]; then
    start_component ./MorsLogger/build/mors_logger
fi

wait -n
