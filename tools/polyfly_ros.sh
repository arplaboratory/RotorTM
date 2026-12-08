#!/usr/bin/env bash
set -eo pipefail
repo="$(cd "$(dirname "$0")/.." && pwd)"
mode="$1"
if [[ "$mode" == setup ]]; then
    . /etc/os-release
    if [[ "$VERSION_CODENAME" != focal ]]; then
        echo 'ROS Noetic setup requires Ubuntu 20.04 (Focal).' >&2
        exit 1
    fi
    if [[ -x /opt/ros/noetic/bin/roscore && -x /opt/ros/noetic/bin/rviz &&
          -x /opt/ros/noetic/lib/tf2_ros/static_transform_publisher ]]; then
        if ! python3 -c 'import numpy' >/dev/null 2>&1; then
            sudo apt-get update
            sudo apt-get install -y python3-numpy
        fi
        echo 'ROS Noetic and RViz are already installed.'
        exit 0
    fi
    sudo apt-get update
    sudo apt-get install -y ca-certificates curl
    curl --fail --location --retry 3 https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc \
        | sudo tee /usr/share/keyrings/rotortm-ros-archive-keyring.asc >/dev/null
    printf '%s\n' 'deb [signed-by=/usr/share/keyrings/rotortm-ros-archive-keyring.asc] http://packages.ros.org/ros/ubuntu focal main' \
        | sudo tee /etc/apt/sources.list.d/rotortm-ros-noetic.list >/dev/null
    sudo apt-get update
    sudo apt-get install -y ros-noetic-ros-base ros-noetic-rviz ros-noetic-tf2-ros python3-numpy
    exit 0
fi

if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
    echo 'ROS Noetic is missing. Run Start-PolyFlyROS.ps1 -Mode Setup.' >&2
    exit 1
fi
source /opt/ros/noetic/setup.bash
export ROS_PACKAGE_PATH="$repo${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH}"
export ROS_HOME="$repo/runtime/ros_home"
export ROS_LOG_DIR="$repo/runtime/ros_logs"
export DISABLE_ROS1_EOL_WARNINGS=1
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
windows_host="$(ip -4 route show default | awk 'NR==1 {print $3}')"
if [[ -z "$windows_host" ]]; then
    echo 'Cannot locate the Windows host on the WSL network.' >&2
    exit 1
fi
export ROS_IP="$(ip -4 route get "$windows_host" | awk '{for(i=1;i<NF;i++) if($i=="src") {print $(i+1); exit}}')"
if [[ -z "$ROS_IP" ]]; then
    echo 'Cannot locate the IPv4 address of the WSL distribution.' >&2
    exit 1
fi
export ROS_MASTER_URI="http://$ROS_IP:11311"

write_network() {
    printf 'ROS_MASTER_URI=%s\nWINDOWS_NODE_HOST=%s\n' "$ROS_MASTER_URI" "$windows_host" > "$1"
}

wait_for_ros() {
    local pid="$1" message="$2" deadline=$((SECONDS + 45))
    shift 2
    until timeout 2 "$@" >/dev/null 2>&1; do
        if [[ -f "$session/stop" ]]; then exit 0; fi
        if ! kill -0 "$pid" 2>/dev/null || (( SECONDS >= deadline )); then
            echo "$message" >&2
            exit 1
        fi
        sleep 0.25
    done
}

close_session() {
    if [[ -n "$rviz_pid" ]]; then
        kill -TERM "$rviz_pid" 2>/dev/null || true
        wait "$rviz_pid" || true
    fi
    if [[ -n "$reference_pid" ]]; then
        kill -TERM "$reference_pid" 2>/dev/null || true
        wait "$reference_pid" || true
    fi
    if [[ -n "$master_pid" ]]; then
        kill -TERM "$master_pid" 2>/dev/null || true
        wait "$master_pid" || true
    fi
}

case "$mode" in
    session)
        if [[ $# -ne 2 || ! "$2" =~ ^[a-f0-9]{32}$ ]]; then
            echo 'Missing or invalid RViz session identifier.' >&2
            exit 1
        fi
        session="$repo/runtime/ros_sessions/$2"
        if [[ ! -d "$session" ]]; then
            echo 'The launcher did not create the RViz session directory.' >&2
            exit 1
        fi
        master_pid=''
        reference_pid=''
        rviz_pid=''
        trap close_session EXIT
        trap 'exit 0' INT TERM
        port="$(python3 -c 'import socket; s = socket.socket(); s.bind(("", 0)); print(s.getsockname()[1])')"
        export ROS_MASTER_URI="http://$ROS_IP:$port"
        roscore -p "$port" &
        master_pid=$!
        wait_for_ros "$master_pid" 'The ROS master did not start.' rosnode list
        # Use the known node paths so roslaunch need not scan the Windows worktree.
        /opt/ros/noetic/lib/tf2_ros/static_transform_publisher \
            0 0 0 0 0 0 world simulator __name:=polyfly_reference_frame &
        reference_pid=$!
        /usr/bin/python3 "$repo/tools/polyfly_rviz.py" "$repo/launch/polyfly.rviz" __name:=polyfly_rviz &
        rviz_pid=$!
        wait_for_ros "$rviz_pid" 'RViz did not register. Check WSLg and the ROS launch output.' \
            bash -o pipefail -c 'rosnode list | grep -Fxq /polyfly_rviz'
        write_network "$session/network.tmp"
        mv -- "$session/network.tmp" "$session/network.env"
        while [[ ! -f "$session/stop" ]]; do
            if ! kill -0 "$master_pid" "$reference_pid" "$rviz_pid" 2>/dev/null; then
                echo 'A ROS session process exited before MATLAB closed.' >&2
                exit 1
            fi
            sleep 0.25
        done
        ;;
    master)
        if ss -ltnH 'sport = :11311' | grep -q .; then
            echo 'Port 11311 is in use in WSL. Stop the existing ROS master before starting this one.' >&2
            exit 1
        fi
        write_network "$repo/runtime/ros_network.env"
        exec roscore -p 11311
        ;;
    rviz)
        if ! rosnode list >/dev/null 2>&1; then
            echo "Cannot connect to the ROS master at $ROS_MASTER_URI. Start the Master terminal first." >&2
            exit 1
        fi
        exec roslaunch RotorTM polyfly.launch
        ;;
    *)
        echo 'Expected setup, master, rviz, or session.' >&2
        exit 1
        ;;
esac
