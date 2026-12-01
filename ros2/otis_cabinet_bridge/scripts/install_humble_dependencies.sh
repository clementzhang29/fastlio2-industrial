#!/usr/bin/env bash
set -euo pipefail

source /etc/os-release
if [[ "$VERSION_ID" != "22.04" ]]; then
  echo "错误：此脚本只支持 Ubuntu 22.04。" >&2
  exit 1
fi

sudo apt-get update
sudo apt-get install -y ca-certificates curl locales software-properties-common
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
sudo add-apt-repository universe -y

KEYRING=/usr/share/keyrings/ros-archive-keyring.gpg
SOURCE_LIST=/etc/apt/sources.list.d/ros2.list
sudo curl -fsSL \
  https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o "$KEYRING"
printf 'deb [arch=%s signed-by=%s] https://packages.ros.org/ros2/ubuntu %s main\n' \
  "$(dpkg --print-architecture)" "$KEYRING" "$UBUNTU_CODENAME" \
  | sudo tee "$SOURCE_LIST" >/dev/null

sudo apt-get update
sudo apt-get install -y \
  ros-humble-ros-base \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-pip \
  netcat-openbsd

if [[ ! -e /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update

echo "依赖安装完成。新终端请先执行：source /opt/ros/humble/setup.bash"
