#!/usr/bin/env bash
set -euo pipefail

WORKSPACE="${OTIS_WS:-$HOME/otis_ros2_ws}"
source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"

exec ros2 launch otis_cabinet_bridge otis_cabinet_system.launch.py \
  mode:=mock \
  web_port:="${WEB_PORT:-8080}"

