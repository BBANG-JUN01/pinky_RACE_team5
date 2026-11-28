#!/bin/bash
# 출발 버튼: race_referee.py --go-file 로 대기 중인 경기를 바로 출발시킨다.
touch "${1:-/tmp/team5_go}" && echo "출발 신호 보냄"
