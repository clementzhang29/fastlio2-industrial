#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_DIR="$(cd -- "$SCRIPT_DIR/.." && pwd)"
WORKSPACE="${OTIS_WS:-$HOME/otis_ros2_ws}"

source /opt/ros/humble/setup.bash
mkdir -p "$WORKSPACE/src"

TARGET="$WORKSPACE/src/otis_cabinet_bridge"
if [[ "$(realpath -m "$PACKAGE_DIR")" != "$(realpath -m "$TARGET")" ]]; then
  ln -sfn "$PACKAGE_DIR" "$TARGET"
fi

cd "$WORKSPACE"
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select otis_cabinet_bridge

echo "构建完成：source $WORKSPACE/install/setup.bash"

