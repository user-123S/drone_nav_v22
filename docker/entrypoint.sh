#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /root/ardu_ws/install/setup.bash
cd /root/ardu_ws
if [ -d src/drone_nav ]; then
  colcon build --packages-select drone_nav --symlink-install \
    --event-handlers console_direct- > /tmp/drone_nav_build.log 2>&1 \
    && echo "[drone_nav] пакет зібрано" \
    || { echo "[drone_nav] ПОМИЛКА збирання, див. /tmp/drone_nav_build.log"; tail -20 /tmp/drone_nav_build.log; }
  source install/setup.bash
fi
exec "$@"
