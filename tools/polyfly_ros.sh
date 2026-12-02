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
    sudo apt-get install -y ros-noetic-ros-base ros-noetic-rviz ros-noetic-tf2-ros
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

case "$mode" in
    master)
        if ss -ltnH 'sport = :11311' | grep -q .; then
            echo 'Port 11311 is in use in WSL. Stop the existing ROS master before starting this one.' >&2
            exit 1
        fi
        printf 'ROS_MASTER_URI=%s\nWINDOWS_NODE_HOST=%s\n' "$ROS_MASTER_URI" "$windows_host" \
            > "$repo/runtime/ros_network.env"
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
        echo 'Expected setup, master, or rviz.' >&2
        exit 1
        ;;
esac
