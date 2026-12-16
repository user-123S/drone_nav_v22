#!/usr/bin/env bash
set -uo pipefail
cd "$(dirname "$0")"
LOGS=./logs

start_sim() {
  docker rm -f drone1 >/dev/null 2>&1
  docker compose run -d --name drone1 drone bash -c \
    "ros2 launch drone_nav sim.launch.py gui:=false rviz:=false > /root/drone_nav_logs/sim.log 2>&1" >/dev/null
  for _ in $(seq 1 150); do
    docker exec drone1 grep -q "IMU0 is using external nav data" /root/drone_nav_logs/sim.log 2>/dev/null && break
    sleep 2
  done
  sleep 10
}

dexec() { docker exec drone1 bash -lc "source /root/ardu_ws/install/setup.bash; $*"; }

spawn_obstacle() {
  dexec "python3 /root/ardu_ws/src/drone_nav/tools/spawn_obstacle.py --x $1 --y $2 --name obs"
}

run_mission() {
  local name=$1; shift
  dexec "timeout 2400 ros2 launch drone_nav mission.launch.py experiment_name:=${name} $* \
         > /root/drone_nav_logs/mission_${name}.log 2>&1"
}

run_mission_detached() {
  local name=$1; shift
  docker exec -d drone1 bash -lc "source /root/ardu_ws/install/setup.bash; \
    timeout 2400 ros2 launch drone_nav mission.launch.py experiment_name:=${name} $* \
    > /root/drone_nav_logs/mission_${name}.log 2>&1"
  sleep 5
}

wait_mission_end() {
  while docker exec drone1 pgrep -f "mission.launch.py" >/dev/null 2>&1; do sleep 5; done
}

wait_following() {
  for _ in $(seq 1 600); do
    docker exec drone1 grep -q '"new": "FOLLOWING"' "/root/drone_nav_logs/mission_$1.log" 2>/dev/null && return
    sleep 1
  done
}

for exp in "$@"; do
  echo "=== $(date +%H:%M:%S) ${exp}"
  start_sim
  case "$exp" in
    T2) run_mission T2_baseline waypoint_tolerance:=0.20 ;;
    T3) spawn_obstacle -4.6 -1.11
        run_mission T3_static waypoint_tolerance:=0.20 ;;
    T4) run_mission_detached T4_dynamic waypoint_tolerance:=0.20
        wait_following T4_dynamic
        spawn_obstacle -4.2 -1.01
        wait_mission_end ;;
    tol_*) tol="0.${exp:5:2}"
           run_mission "$exp" waypoint_tolerance:=${tol} ;;
    *) echo "невідомий експеримент $exp"; continue ;;
  esac
  run_dir=$(ls -td ${LOGS}/2*_* | head -1)
  dexec "python3 /root/ardu_ws/src/drone_nav/tools/save_map.py /root/drone_nav_logs/$(basename "$run_dir")/map" || true
  tail -1 "${LOGS}/experiments.csv"
done
docker rm -f drone1 >/dev/null 2>&1
echo "=== готово; результати: ${LOGS}/experiments.csv"
