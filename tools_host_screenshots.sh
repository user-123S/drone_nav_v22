#!/usr/bin/env bash
set -uo pipefail
cd "$(dirname "$0")"
NAME=shots_T4
SH=/root/drone_nav_logs/shots

dexec() { docker exec drone1 bash -lc "source /root/ardu_ws/install/setup.bash; $*"; }
gzsvc() {
  dexec "gz service -s $1 --reqtype $2 --reptype gz.msgs.Boolean --timeout 5000 --req '$3'"
}
shot() {
  dexec "mkdir -p $SH/$1"
  gzsvc /gui/screenshot gz.msgs.StringMsg "data: \"$SH/$1\""
  sleep 3
}
wait_log() {
  for _ in $(seq 1 900); do
    docker exec drone1 grep -q "$1" "/root/drone_nav_logs/mission_${NAME}.log" 2>/dev/null && return 0
    sleep 1
  done
  return 1
}

docker rm -f drone1 >/dev/null 2>&1
docker compose run -d --name drone1 drone bash -c \
  "ros2 launch drone_nav sim.launch.py gui:=true rviz:=false > /root/drone_nav_logs/sim.log 2>&1" >/dev/null
for _ in $(seq 1 300); do
  docker exec drone1 grep -q "IMU0 is using external nav data" /root/drone_nav_logs/sim.log 2>/dev/null && break
  sleep 2
done
sleep 10
gzsvc /gui/follow gz.msgs.StringMsg 'data: "iris"'
gzsvc /gui/follow/offset gz.msgs.Vector3d 'x: -2.5, y: 0, z: 3.5'
sleep 5
shot 0_start

docker exec -d drone1 bash -lc "source /root/ardu_ws/install/setup.bash; \
  timeout 3600 ros2 launch drone_nav mission.launch.py experiment_name:=${NAME} waypoint_tolerance:=0.20 \
  > /root/drone_nav_logs/mission_${NAME}.log 2>&1"
wait_log '\[takeoff_done\]' && shot 1_takeoff
wait_log '"new": "FOLLOWING"' && sleep 4 && shot 2_following
dexec "python3 /root/ardu_ws/src/drone_nav/tools/spawn_obstacle.py --x -4.2 --y -1.01 --name obs"
wait_log '\[obstacle_stop\]' && shot 3_obstacle_stop
wait_log '"lidar_obstacle"' && sleep 6 && shot 4_replanned
wait_log '"index": 3' && shot 5_waypoint3
wait_log '"new": "LANDING"' && sleep 8 && shot 6_landing
wait_log '\[mission_finished\]'
docker rm -f drone1 >/dev/null 2>&1
find logs/shots -name '*.png'
