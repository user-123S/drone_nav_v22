#!/usr/bin/env bash
set -euo pipefail

REPEATS="${1:-1}"
TOLERANCES=("0.10" "0.20" "0.40")
LOG_DIR="${LOG_DIR:-$HOME/drone_nav_logs}"

cleanup() {
  pkill -f "gz sim" 2>/dev/null || true
  pkill -f arducopter 2>/dev/null || true
  pkill -f micro_ros_agent 2>/dev/null || true
  sleep 3
}

for rep in $(seq 1 "$REPEATS"); do
  for tol in "${TOLERANCES[@]}"; do
    name="tol_${tol/./}_r${rep}"
    echo "=== Експеримент ${name}: waypoint_tolerance=${tol} ==="
    cleanup
    timeout 900 ros2 launch drone_nav full.launch.py \
      waypoint_tolerance:="${tol}" experiment_name:="${name}" log_dir:="${LOG_DIR}" || true
    cleanup
  done
done

echo "Результати: ${LOG_DIR}/experiments.csv"
echo "Аналіз:     python3 tools/analyze_experiments.py ${LOG_DIR}/experiments.csv"
