#!/usr/bin/env bash
# Run INSIDE the nav2-amr box only.
set -euo pipefail
[ "${CONTAINER_ID:-}" = "nav2-amr" ] || { echo "Refusing: this is not the nav2-amr box"; exit 1; }
[ "$HOME" = "/home/arnavmadaan/distrobox/nav2-amr" ] || { echo "Refusing: unexpected HOME=$HOME"; exit 1; }
export DEBIAN_FRONTEND=noninteractive

sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
sudo add-apt-repository -y universe

if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  V=$(curl -fsS https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F tag_name | awk -F\" '{print $4}')
  DEB=$(mktemp --suffix=.deb)
  curl -fL -o "$DEB" "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.$(. /etc/os-release && echo "$VERSION_CODENAME")_all.deb"
  sudo dpkg -i "$DEB"
  rm -f "$DEB"
fi

sudo apt-get update
sudo -E apt-get upgrade -y
sudo -E apt-get install -y \
  ros-jazzy-desktop ros-dev-tools ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander ros-jazzy-slam-toolbox \
  ros-jazzy-robot-localization ros-jazzy-xacro ros-jazzy-teleop-twist-keyboard ros-jazzy-joint-state-publisher-gui \
  python3-colcon-common-extensions libgl1-mesa-dri mesa-vulkan-drivers

[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update

if ! grep -q '# >>> nav2-amr >>>' ~/.bashrc 2>/dev/null; then
cat >> ~/.bashrc <<'RC'
# >>> nav2-amr >>>
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=43                 # another ROS project on this machine uses 42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=nav2_amr
export GZ_IP=127.0.0.1                  # firewall blocks Gazebo multicast
export QT_QPA_PLATFORM=xcb              # Gazebo GUI needs XWayland
AMR=/home/arnavmadaan/Projects/Robotics/Nav2_Warehouse_Bot
[ -f "$AMR/install/setup.bash" ] && source "$AMR/install/setup.bash"
PS1="(nav2-amr) $PS1"
# <<< nav2-amr <<<
RC
fi
echo "SETUP COMPLETE"
