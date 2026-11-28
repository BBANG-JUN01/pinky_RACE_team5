#!/usr/bin/env bash
source /opt/ros/jazzy/setup.bash
for topic in /loop/status /loop/motor_status /loop/vision; do
  printf '\n%s\n' "$topic"
  timeout 5s ros2 topic echo "$topic" --once --field data
 done
