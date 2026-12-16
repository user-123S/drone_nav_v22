#!/usr/bin/env bash
set -euo pipefail
TOL="${1:-0.20}"
NAME="${2:-baseline}"
WS="$(cd "$(dirname "$0")/../../.." && pwd)"
source /opt/ros/humble/setup.bash
source "${WS}/install/setup.bash"
exec ros2 launch drone_nav full.launch.py waypoint_tolerance:="${TOL}" experiment_name:="${NAME}"
