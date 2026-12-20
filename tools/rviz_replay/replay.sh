#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
    echo "Install ROS Noetic, RViz and rosbag on Ubuntu 20.04 first." >&2
    exit 1
fi
source /opt/ros/noetic/setup.bash
python3 make_bag.py
port="$(python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1])')"
export ROS_MASTER_URI="http://127.0.0.1:$port"
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
exec roslaunch -p "$port" replay.launch
