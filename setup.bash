#!/usr/bin/env bash
# One-shot dependency installer and workspace builder for AMR-LNS (dr-drive).
# Target platform: Ubuntu 22.04 (Jammy) + ROS 2 Humble.
#
# Usage:
#   chmod +x setup.bash
#   ./setup.bash [--hardware | --sim] [--upgrade] [-h | --help]
#
# Profiles:
#   --hardware  Lightweight robot install (ros-humble-ros-base, no Gazebo/RViz,
#               skips amr_description & amr_simulation, bounds colcon workers). Default on arm64/arm*.
#   --sim       Full desktop & Gazebo Classic simulation install
#               (ros-humble-desktop + gazebo-ros-pkgs + rviz2). Default on x86_64.
#   --upgrade   Run 'apt-get upgrade -y' before installing ROS 2 (skipped by default
#               to avoid slow kernel/initramfs upgrades on Raspberry Pi).

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS2_WS="${REPO_ROOT}/ros2_ws"

usage() {
  cat <<EOF
Usage: $(basename "$0") [--hardware | --sim] [--upgrade] [-h | --help]

Options:
  --hardware   Install ROS 2 Humble base and hardware/runtime dependencies only
               (default on aarch64/arm* such as Raspberry Pi).
  --sim        Install ROS 2 Humble Desktop, RViz2, and Gazebo Classic 11
               (default on x86_64).
  --upgrade    Run 'apt-get upgrade -y' during ROS 2 installation (off by default).
  -h, --help   Show this help message and exit.
EOF
}

# Detect default profile from CPU architecture
ARCH="$(uname -m)"
case "${ARCH}" in
  aarch64|arm*) PROFILE="hardware" ;;
  *)            PROFILE="sim" ;;
esac
RUN_UPGRADE=false

while [ "$#" -gt 0 ]; do
  case "$1" in
    --hardware) PROFILE="hardware" ;;
    --sim)      PROFILE="sim" ;;
    --upgrade)  RUN_UPGRADE=true ;;
    -h|--help)  usage; exit 0 ;;
    *)
      echo "ERROR: Unknown option '$1'."
      usage
      exit 1
      ;;
  esac
  shift
done

apt_update() {
  sudo env DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get update
}

apt_install() {
  sudo env DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get install -y "$@"
}

apt_upgrade() {
  sudo env DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a apt-get upgrade -y
}

echo "============================================================"
echo "  AMR-LNS (dr-drive) — ROS 2 Humble Dependency Setup"
echo "  Repo:    ${REPO_ROOT}"
echo "  Arch:    ${ARCH}"
echo "  Profile: ${PROFILE}"
echo "============================================================"

# Preflight: ensure dpkg is not in an interrupted/broken state
if [ -n "$(dpkg --audit 2>&1 || true)" ]; then
  echo ""
  echo "ERROR: dpkg has unconfigured or broken packages from a previous interrupted run."
  echo "Run these recovery commands first (wait for update-initramfs if it runs), then re-run ./setup.bash:"
  echo "  sudo DEBIAN_FRONTEND=noninteractive apt-get install -f -y"
  echo "  sudo DEBIAN_FRONTEND=noninteractive dpkg --configure -a"
  exit 1
fi

# 1. Install ROS 2 Humble if not already present
echo ""
echo "[1/5] Checking / installing ROS 2 Humble (${PROFILE} profile)..."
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
  apt_update
  apt_install locales
  sudo locale-gen en_US en_US.UTF-8
  sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
  export LANG=en_US.UTF-8

  # Enable Ubuntu Universe repo and configure ROS 2 apt source (if not already present)
  if [ ! -f /etc/apt/sources.list.d/ros2.sources ] && [ ! -f /etc/apt/sources.list.d/ros2.list ]; then
    apt_install software-properties-common curl
    sudo add-apt-repository -y universe
    ROS_APT_SOURCE_VERSION="$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')"
    curl -fsSL -o /tmp/ros2-apt-source.deb \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${UBUNTU_CODENAME}_all.deb"
    sudo env DEBIAN_FRONTEND=noninteractive dpkg -i /tmp/ros2-apt-source.deb
    rm -f /tmp/ros2-apt-source.deb
  else
    echo "ROS 2 apt source already configured — skipping ros2-apt-source install."
  fi

  # Install ROS 2 Humble (base for hardware, desktop for simulation) and dev tools
  apt_update
  if [ "${RUN_UPGRADE}" = true ]; then
    apt_upgrade
  fi
  if [ "${PROFILE}" = "hardware" ]; then
    apt_install ros-humble-ros-base ros-dev-tools
  else
    apt_install ros-humble-desktop ros-dev-tools
  fi
fi

# 2. Install apt dependencies (build tools, Python libs, ROS 2 packages)
echo ""
echo "[2/5] Installing system, Python, and ROS 2 Humble packages (${PROFILE} profile)..."
apt_update

COMMON_PKGS=(
  python3-colcon-common-extensions
  python3-rosdep
  python3-pytest
  python3-opencv
  python3-numpy
  python3-yaml
  python3-serial
  ros-humble-cv-bridge
  ros-humble-tf2-ros
  ros-humble-tf2-tools
)

SIM_PKGS=(
  ros-humble-robot-state-publisher
  ros-humble-xacro
  ros-humble-joint-state-publisher-gui
  ros-humble-rviz2
  ros-humble-rqt-image-view
  ros-humble-gazebo-ros-pkgs
)

if [ "${PROFILE}" = "sim" ]; then
  apt_install "${COMMON_PKGS[@]}" "${SIM_PKGS[@]}"
else
  apt_install "${COMMON_PKGS[@]}"
fi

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

if [ "${PROFILE}" = "hardware" ]; then
  DEBIAN_FRONTEND=noninteractive rosdep install \
    --from-paths "${ROS2_WS}/src" \
    --ignore-src -r -y \
    --skip-keys "gazebo_ros rviz2 joint_state_publisher_gui robot_state_publisher xacro"
else
  DEBIAN_FRONTEND=noninteractive rosdep install \
    --from-paths "${ROS2_WS}/src" \
    --ignore-src -r -y
fi

# 4. Build the ROS 2 workspace
echo ""
echo "[4/5] Building ROS 2 workspace with colcon (--symlink-install)..."
cd "${ROS2_WS}"
if [ "${PROFILE}" = "hardware" ]; then
  colcon build --symlink-install --packages-ignore amr_description amr_simulation --parallel-workers 2
else
  colcon build --symlink-install
fi

# 5. Summary & next steps
echo ""
echo "[5/5] Setup complete (${PROFILE} profile)!"
echo ""
echo "Next steps (in each new terminal):"
echo "  cd \"${ROS2_WS}\""
echo "  source /opt/ros/humble/setup.bash"
echo "  source install/setup.bash"
echo ""
if [ "${PROFILE}" = "hardware" ]; then
  echo "Hardware launch (core nodes / tasks):"
  echo "  ros2 launch amr_bringup core.launch.py"
  echo "  ros2 launch amr_bringup task1.launch.py"
  echo "  ros2 launch amr_bringup task2.launch.py"
else
  echo "Launch full simulation (Task 2 — two lanes + obstacles):"
  echo "  ros2 launch amr_bringup sim_full.launch.py world:=two_lane"
  echo ""
  echo "Launch full simulation (Task 1 — straight lane):"
  echo "  ros2 launch amr_bringup sim_full.launch.py world:=straight_lane"
  echo ""
  echo "Visualize lane-detection debug view:"
  echo "  ros2 run rqt_image_view rqt_image_view /lane_debug_image"
fi
echo ""
echo "Note (hardware): add your user to the 'dialout' group for ESP32 UART access:"
echo "  sudo usermod -aG dialout \$USER  (then log out and back in)"
