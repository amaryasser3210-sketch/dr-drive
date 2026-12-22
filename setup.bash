#!/usr/bin/env bash
# One-shot dependency installer and workspace builder for AMR-LNS (dr-drive).
# Target platform: Ubuntu 22.04 + ROS 2 Humble.
#
# Usage:
#   chmod +x setup.bash
#   ./setup.bash

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS2_WS="${REPO_ROOT}/ros2_ws"

echo "============================================================"
echo "  AMR-LNS (dr-drive) — ROS 2 Humble Dependency Setup"
echo "  Repo: ${REPO_ROOT}"
echo "============================================================"

# 1. Install ROS 2 Humble if not already present
echo ""
echo "[1/5] Checking / installing ROS 2 Humble..."
if [ -f /opt/ros/humble/setup.bash ]; then
  echo "ROS 2 Humble already installed at /opt/ros/humble/setup.bash — skipping."
else
  # shellcheck disable=SC1091
  source /etc/os-release
  UBUNTU_CODENAME="${UBUNTU_CODENAME:-${VERSION_CODENAME:-}}"
  if [ "${UBUNTU_CODENAME}" != "jammy" ]; then
    echo "ERROR: ROS 2 Humble Debian packages require Ubuntu 22.04 (jammy); detected '${UBUNTU_CODENAME:-unknown}'."
    exit 1
  fi

  # Configure UTF-8 locale
  sudo apt-get update
  sudo apt-get install -y locales
  sudo locale-gen en_US en_US.UTF-8
  sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
  export LANG=en_US.UTF-8

  # Enable Ubuntu Universe repo and configure ROS 2 apt source
  sudo apt-get install -y software-properties-common curl
  sudo add-apt-repository -y universe
  ROS_APT_SOURCE_VERSION="$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')"
  curl -fsSL -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${UBUNTU_CODENAME}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
  rm -f /tmp/ros2-apt-source.deb

  # Install ROS 2 Humble Desktop and dev tools
  sudo apt-get update
  sudo apt-get upgrade -y
  sudo apt-get install -y ros-humble-desktop ros-dev-tools
fi

# 2. Install apt dependencies (build tools, Python libs, ROS 2 & Gazebo Classic 11)
echo ""
echo "[2/5] Installing system, Python, ROS 2 Humble, and Gazebo Classic packages..."
sudo apt-get update
sudo apt-get install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-pytest \
  python3-opencv \
  python3-numpy \
  python3-yaml \
  python3-serial \
  ros-humble-cv-bridge \
  ros-humble-tf2-ros \
  ros-humble-tf2-tools \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-xacro \
  ros-humble-rviz2 \
  ros-humble-rqt-image-view \
  ros-humble-gazebo-ros-pkgs

# 3. Run rosdep to cover any additional package.xml dependencies
echo ""
echo "[3/5] Resolving package.xml dependencies with rosdep..."
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u
rosdep install --from-paths "${ROS2_WS}/src" --ignore-src -r -y

# 4. Build the ROS 2 workspace
echo ""
echo "[4/5] Building ROS 2 workspace with colcon (--symlink-install)..."
cd "${ROS2_WS}"
colcon build --symlink-install

# 5. Summary & next steps
echo ""
echo "[5/5] Setup complete!"
echo ""
echo "Next steps (in each new terminal):"
echo "  cd \"${ROS2_WS}\""
echo "  source /opt/ros/humble/setup.bash"
echo "  source install/setup.bash"
echo ""
echo "Launch full simulation (Task 2 — two lanes + obstacles):"
echo "  ros2 launch amr_bringup sim_full.launch.py world:=two_lane"
echo ""
echo "Launch full simulation (Task 1 — straight lane):"
echo "  ros2 launch amr_bringup sim_full.launch.py world:=straight_lane"
echo ""
echo "Visualize lane-detection debug view:"
echo "  ros2 run rqt_image_view rqt_image_view /lane_debug_image"
echo ""
echo "Note (hardware): add your user to the 'dialout' group for ESP32 UART access:"
echo "  sudo usermod -aG dialout \$USER  (then log out and back in)"
