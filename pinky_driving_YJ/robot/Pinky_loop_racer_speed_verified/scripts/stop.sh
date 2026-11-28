#!/usr/bin/env bash
source /opt/ros/jazzy/setup.bash
timeout 8s ros2 service call /loop/run std_srvs/srv/SetBool '{data: false}'
