#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
exec ros2 topic echo /loop/lap_state --field data
