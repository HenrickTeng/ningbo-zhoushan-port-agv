#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
cd "$(dirname "$0")"
exec /usr/bin/python3 port_agv/ros2_bridge.py
