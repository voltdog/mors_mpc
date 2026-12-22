#!/bin/bash

set -euo pipefail

# Keep every launched component in a process group separate from this script.
# Job control must stay disabled so the PID returned for `setsid` is also the
# process-group ID used during cleanup.
set +m

    process_groups=()
    helper_groups=()
    LAST_PGID=""
    cleanup_started=false

    start_component() {
        local name="$1"
        shift

        # Bash makes background commands ignore SIGINT and SIGQUIT. Restore
        # the default signal dispositions before executing the component.
        setsid -- env --default-signal=INT,QUIT,TERM "$@" &
        local pgid=$!

        process_groups+=("$pgid")
        LAST_PGID="$pgid"

        echo "Started ${name}: PGID=${pgid}"
    }

    signal_groups() {
        local signal="$1"
        local pgid

        for pgid in "${process_groups[@]}"; do
            kill "-${signal}" -- "-${pgid}" 2>/dev/null || true
        done
    }

    groups_are_running() {
        local pgid

        for pgid in "${process_groups[@]}"; do
            if kill -0 -- "-${pgid}" 2>/dev/null; then
                return 0
            fi
        done

        return 1
    }

    ensure_simulator_python_bindings() {
        local python_bin="${SCRIPT_DIR}/.mpc_venv/bin/python"
        local lcm_msgs_dir="${SCRIPT_DIR}/lcm_msgs"

        if "$python_bin" -c '
import sys
sys.path.insert(0, sys.argv[1])
from mors_msgs.robot_state_msg import robot_state_msg
from mors_msgs.contact_sensor_msg import contact_sensor_msg
msg = robot_state_msg()
assert hasattr(msg, "timestamp")
assert hasattr(msg.body, "orientation_euler")
assert hasattr(msg, "joints")
assert len(msg.readiness) == 19
assert len(contact_sensor_msg().readiness) == 4
' "$lcm_msgs_dir" 2>/dev/null; then
            return
        fi

        if ! command -v lcm-gen >/dev/null 2>&1; then
            echo "Python simulator LCM bindings are stale and lcm-gen is unavailable" >&2
            exit 1
        fi

        echo "Regenerating Python simulator LCM bindings..."
        (
            cd "$lcm_msgs_dir"
            lcm-gen -p --ppath . robot_state_msg.lcm contact_sensor_msg.lcm
        )
    }

    cleanup() {
        local status=$?
        local pgid

        if [ "$cleanup_started" = true ]; then
            return
        fi
        cleanup_started=true

        # Do not allow a repeated Ctrl+C to interrupt the grace period before
        # SIGTERM/SIGKILL are sent to components that did not stop on SIGINT.
        trap '' SIGINT SIGTERM
        trap - EXIT
        echo "Stopping robot components..."

        # Stop logger timeout helpers together with their `sleep` children.
        for pgid in "${helper_groups[@]}"; do
            kill -TERM -- "-${pgid}" 2>/dev/null || true
        done

        # Let ROS 2 nodes and hardware components shut down gracefully first.
        signal_groups INT

        if groups_are_running; then
            sleep 2
            signal_groups TERM
        fi

        if groups_are_running; then
            sleep 1
            signal_groups KILL
        fi

        wait 2>/dev/null || true
        exit "$status"
    }

    start_detached() {
        local linger
        if ! linger="$(loginctl show-user "$(id -u)" --property=Linger --value)"; then
            echo "Unable to check user lingering for --detach" >&2
            return 1
        fi
        if [ "$linger" != yes ]; then
            echo '--detach requires user lingering. Run: loginctl enable-linger "$USER"' >&2
            return 1
        fi

        local variable
        local -a service_env=()
        while IFS= read -r variable; do
            case "$variable" in
                PATH|LD_LIBRARY_PATH|PYTHONPATH|CMAKE_PREFIX_PATH|CLASSPATH|VIRTUAL_ENV|CONFIGPATH|\
                AMENT_*|COLCON_*|LCM_*|MORS_*|ROS_*|RMW_*|RCL_*|RCUTILS_*|\
                FASTDDS_*|FASTRTPS_*|CYCLONEDDS_*|\
                DISPLAY|WAYLAND_DISPLAY|XAUTHORITY|XDG_SESSION_TYPE|QT_*|MUJOCO_*)
                    service_env+=("--setenv=$variable")
                    ;;
            esac
        done < <(compgen -e)

        # Let run.sh stop its component groups before systemd reaps any survivors.
        exec systemd-run --user --unit=mors-control.service --same-dir --collect \
            --expand-environment=no --service-type=exec \
            --property=KillMode=mixed --property=SuccessExitStatus=143 \
            --property=StandardOutput=journal --property=StandardError=journal \
            "${service_env[@]}" -- "$SCRIPT_DIR/${0##*/}" "$@"
    }

	echo "Launching WBIC Quadruped Controller..."

    SCRIPT_DIR="$(cd -- "$(dirname -- "$0")" && pwd)"
    echo "Script Location: $SCRIPT_DIR"

	config_dir="$SCRIPT_DIR/config/"
	echo "Config Location: ${config_dir}"
    locomotion_config="${config_dir}/locomotion_controller.yaml"
    algorithm="$(
        awk '
            /^[[:space:]]*algorithm[[:space:]]*:/ {
                value = $0
                sub(/^[^:]*:[[:space:]]*/, "", value)
                sub(/[[:space:]]*#.*/, "", value)
                gsub(/"/, "", value)
                gsub(/\047/, "", value)
                gsub(/[[:space:]]/, "", value)
                print value
                exit
            }
        ' "$locomotion_config"
    )"

    case "$algorithm" in
        wbic|vision|dcm)
            echo "Selected Algorithm: ${algorithm}"
            ;;
        "")
            echo "Missing algorithm in ${locomotion_config}" >&2
            exit 1
            ;;
        *)
            echo "Unknown algorithm in ${locomotion_config}: ${algorithm}" >&2
            echo "Supported algorithms: wbic, vision, dcm" >&2
            exit 1
            ;;
    esac

    # Fast DDS shared-memory transport often leaves stale locks in /dev/shm.
    # Force UDP transport for this local bringup to avoid SHM port conflicts.
    export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"

    lcm_fallback_url="${LCM_DEFAULT_URL:-${LCM_LOCOMOTION_URL:-}}"
    if [ -z "$lcm_fallback_url" ]; then
        echo "LCM_DEFAULT_URL or LCM_LOCOMOTION_URL must be set" >&2
        exit 1
    fi
    export LCM_LOCOMOTION_URL="${LCM_LOCOMOTION_URL:-$lcm_fallback_url}"
    export LCM_SERVO_URL="${LCM_SERVO_URL:-$lcm_fallback_url}"

    sim_mode=false
    detach_enabled=false
    rviz_enabled=false
    nav_mode=false
    radiolink_enabled=true
    logging_enabled=false
    log_dir=""
    log_time=120
    foreground_args=()
    usage="Usage: $0 [--detach] [--sim] [--rviz] [--nav] [--no-radiolink] [--log] [--log-dir DIR] [--log-time SEC]"

    while [ $# -gt 0 ]; do
        argument_count=1
        case "$1" in
            --detach)
                detach_enabled=true
                shift
                continue
                ;;
            --sim)
                sim_mode=true
                ;;
            --rviz)
                rviz_enabled=true
                ;;
            --nav)
                nav_mode=true
                ;;
            --no-radiolink)
                radiolink_enabled=false
                ;;
            --log)
                logging_enabled=true
                ;;
            --log-dir)
                if [ $# -lt 2 ] || [ -z "$2" ]; then
                    echo "Missing directory for --log-dir" >&2
                    echo "$usage" >&2
                    exit 1
                fi
                logging_enabled=true
                log_dir="$2"
                argument_count=2
                ;;
            --log-time)
                if [ $# -lt 2 ] || ! [[ "$2" =~ ^[0-9]+([.][0-9]+)?$ ]] || [[ "$2" =~ ^0+([.]0+)?$ ]]; then
                    echo "--log-time expects a positive number of seconds" >&2
                    echo "$usage" >&2
                    exit 1
                fi
                logging_enabled=true
                log_time="$2"
                argument_count=2
                ;;
            -h|--help)
                echo "$usage" >&2
                cat >&2 <<'HELP'

--detach    Run as a systemd user service that survives SSH logout.
            Enable once with: loginctl enable-linger "$USER"
            Stop with: systemctl --user stop mors-control
            Logs: journalctl --user -u mors-control -f
HELP
                exit 0
                ;;
            *)
                echo "Unknown option: $1" >&2
                echo "$usage" >&2
                exit 1
                ;;
        esac
        foreground_args+=("${@:1:argument_count}")
        shift "$argument_count"
    done

    if [ "$detach_enabled" = true ]; then
        start_detached "${foreground_args[@]}"
    fi

    trap 'exit 130' SIGINT
    trap 'exit 143' SIGTERM
    trap cleanup EXIT

    if [ "$sim_mode" = true ]; then
        height_map_builder="${SCRIPT_DIR}/HeightMapBuilder/build/height_map_builder"
        if [ ! -x "$height_map_builder" ]; then
            echo "Missing executable: ${height_map_builder}" >&2
            echo "Build it with: cmake -S HeightMapBuilder -B HeightMapBuilder/build && cmake --build HeightMapBuilder/build -j" >&2
            exit 1
        fi

        ensure_simulator_python_bindings

        # dddmr needs the lidar cloud: the simulator must run with the lidar enabled
        if [ "$nav_mode" = true ]; then
            simulation_config="${config_dir}simulation.yaml"
            lidar_enabled="$(
                awk '
                    /^[[:space:]]*lidar[[:space:]]*:/ {
                        value = $0
                        sub(/^[^:]*:[[:space:]]*/, "", value)
                        sub(/[[:space:]]*#.*/, "", value)
                        gsub(/[[:space:]]/, "", value)
                        print value
                        exit
                    }
                ' "$simulation_config"
            )"
            if [ "$lidar_enabled" != True ] && [ "$lidar_enabled" != true ]; then
                echo "--nav requires 'lidar: True' in ${simulation_config}" >&2
                exit 1
            fi
        fi
    else
        state_estimator="${SCRIPT_DIR}/StateEstimator/build/state_estimator"
        if [ ! -x "$state_estimator" ]; then
            echo "Missing executable: ${state_estimator}" >&2
            echo "Build it with: cmake -S StateEstimator -B StateEstimator/build && cmake --build StateEstimator/build -j" >&2
            exit 1
        fi
    fi

    # ros2 controller
    start_component \
        "robot mode controller" \
        ros2 launch robot_mode_controller bringup.launch.py

    if [ "$sim_mode" = true ]; then
        echo "-------------- Simulation Mode Activated --------------"
        start_component \
            "MORS simulator" \
            "${SCRIPT_DIR}/.mpc_venv/bin/python" "${SCRIPT_DIR}/Simulator/mors_simulator.py"
        simulator_pgid="$LAST_PGID"

        start_component \
            "height map builder (simulation)" \
            "$height_map_builder" "${config_dir}heightmap_builder.yaml"
        height_map_builder_pgid="$LAST_PGID"

        sleep 2s

        if ! kill -0 -- "-${simulator_pgid}" 2>/dev/null; then
            echo "MORS simulator exited during startup" >&2
            exit 1
        fi
        if ! kill -0 -- "-${height_map_builder_pgid}" 2>/dev/null; then
            echo "HeightMapBuilder exited during startup" >&2
            exit 1
        fi
    else
        # hardware interfaces
        echo "-------------- Hardware Mode Activated --------------"
        start_component \
            "BHI360 IMU" \
            "${SCRIPT_DIR}/BHI360_IMU/build/bhi360_imu"
        start_component \
            "contact sensor" \
            "${SCRIPT_DIR}/ContactSensor/build/contact_sensor"
        # in the future add here contact sensors controller
        # wait before the other controllers start to ensure that the hardware interfaces are up and running

        start_component \
            "state estimator" \
            "$state_estimator"

        sleep 2s

        # experiments_hw scenarios publish the same commands, so they disable the teleop
        if [ "$radiolink_enabled" = true ]; then
            start_component \
                "joy node" \
                ros2 run joy joy_node --ros-args -p deadzone:=0.0 -p autorepeat_rate:=0.0
            start_component \
                "radiolink control" \
                ros2 run mors_radiolink_control mors_radiolink_control
        fi
    fi

    if [ "$rviz_enabled" = true ] || [ "$nav_mode" = true ]; then
        if [ "$algorithm" = dcm ]; then
            rviz_config="$SCRIPT_DIR/ros_ws/src/robot_state_viewer/rviz/rviz_config_dcm.rviz"
        else
            rviz_config="$SCRIPT_DIR/ros_ws/src/robot_state_viewer/rviz/rviz_config.rviz"
        fi
        # navigation: ground-truth odom -> base_link, static TF for the lidar and base_footprint
        nav_viewer_args=()
        if [ "$nav_mode" = true ]; then
            nav_viewer_args=(world_frame_id:=odom nav:=true stamp_from_lcm:=true)
        fi
        start_component \
            "robot state viewer" \
            ros2 launch robot_state_viewer robot_state_viewer.launch.py \
            "rviz_config:=${rviz_config}" \
            "${nav_viewer_args[@]}"
        sleep 1s
    fi

	# robot control
    case "$algorithm" in
        wbic)
            start_component \
                "MPC locomotion controller" \
                "${SCRIPT_DIR}/LocomotionController/build/locomotionControllerMPC"
            ;;
        vision)
            start_component \
                "MPC locomotion controller" \
                "${SCRIPT_DIR}/LocomotionController/build/locomotionControllerMPC"
            ;;
        dcm)
            start_component \
                "DCM locomotion controller" \
                "${SCRIPT_DIR}/LocomotionControllerDCM/build/locomotionControllerDCM"
            ;;
    esac

    echo "Robot Controller Started Successfully"

	# data logger
    if [ "$logging_enabled" = true ]; then
        start_component \
            "MorsLogger" \
            "${SCRIPT_DIR}/MorsLogger/build/mors_logger" ${log_dir:+"$log_dir"}
        logger_pgid="$LAST_PGID"

        setsid -- env --default-signal=INT,QUIT,TERM bash -c '
            sleep "$2"
            if kill -INT -- "-$1" 2>/dev/null; then
                echo "[MorsLogger]: stopped after $2 seconds"
            fi
        ' bash "$logger_pgid" "$log_time" &
        helper_groups+=("$!")
    fi

	wait
