#!/usr/bin/env bash
# Install all dependencies of this repository and build the colcon workspace.
# Tested on Ubuntu 22.04 + ROS 2 Humble.
#
# Usage:
#   conda deactivate                 # conda must NOT be active (fmt/boost conflicts)
#   ./scripts/install_deps.sh [WORKSPACE]      # default WORKSPACE = ~/fast_ws
#
# Third-party sources are cloned into $DEPS_DIR (default ~/fast_deps).
set -euo pipefail

WS="${1:-$HOME/fast_ws}"
DEPS_DIR="${DEPS_DIR:-$HOME/fast_deps}"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
JOBS="$(nproc)"

info() { printf '\n\033[1;32m==> %s\033[0m\n' "$*"; }

if [[ -n "${CONDA_PREFIX:-}" ]]; then
  echo "A conda environment is active ($CONDA_PREFIX). Run 'conda deactivate' first." >&2
  exit 1
fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ROS 2 Humble not found in /opt/ros/humble. Install it first:" >&2
  echo "  https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html" >&2
  exit 1
fi

info "APT packages"
sudo apt update
sudo apt install -y \
  build-essential cmake git python3-pip python3-matplotlib \
  libeigen3-dev libpcl-dev libopencv-dev libfmt-dev libboost-all-dev pcl-tools \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-cv-bridge \
  ros-humble-image-transport ros-humble-image-transport-plugins \
  ros-humble-navigation2 ros-humble-nav2-bringup

info "Python tools (rosbags: ROS1 -> ROS2 bag conversion and evaluation)"
python3 -m pip install --user rosbags

mkdir -p "$DEPS_DIR"

info "Sophus 1.22.10"
if [[ ! -d "$DEPS_DIR/Sophus" ]]; then
  git clone https://github.com/strasdat/Sophus.git -b 1.22.10 "$DEPS_DIR/Sophus"
fi
cmake -S "$DEPS_DIR/Sophus" -B "$DEPS_DIR/Sophus/build" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_SOPHUS_TESTS=OFF -DBUILD_SOPHUS_EXAMPLES=OFF
cmake --build "$DEPS_DIR/Sophus/build" -j "$JOBS"
sudo cmake --install "$DEPS_DIR/Sophus/build"

info "Livox-SDK2 (needed by livox_ros_driver2)"
if [[ ! -d "$DEPS_DIR/Livox-SDK2" ]]; then
  git clone https://github.com/Livox-SDK/Livox-SDK2.git "$DEPS_DIR/Livox-SDK2"
fi
cmake -S "$DEPS_DIR/Livox-SDK2" -B "$DEPS_DIR/Livox-SDK2/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$DEPS_DIR/Livox-SDK2/build" -j "$JOBS"
sudo cmake --install "$DEPS_DIR/Livox-SDK2/build"

info "Colcon workspace: $WS"
mkdir -p "$WS/src"
if [[ ! -d "$DEPS_DIR/rpg_vikit_ros2_fisheye" ]]; then
  git clone https://github.com/Rhymer-Lcy/rpg_vikit_ros2_fisheye.git "$DEPS_DIR/rpg_vikit_ros2_fisheye"
fi
for p in vikit_common vikit_ros; do
  [[ -e "$WS/src/$p" ]] || cp -r "$DEPS_DIR/rpg_vikit_ros2_fisheye/$p" "$WS/src/"
done
if [[ ! -d "$WS/src/livox_ros_driver2" ]]; then
  git clone https://github.com/Livox-SDK/livox_ros_driver2.git "$WS/src/livox_ros_driver2"
fi
if [[ ! -e "$WS/src/$(basename "$REPO_DIR")" ]]; then
  ln -s "$REPO_DIR" "$WS/src/$(basename "$REPO_DIR")"
fi

info "Build (livox_ros_driver2/build.sh builds the whole workspace)"
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u
(cd "$WS/src/livox_ros_driver2" && ./build.sh humble)

info "Done. In every new terminal run:"
echo "  conda deactivate   # if you use conda"
echo "  source /opt/ros/humble/setup.bash"
echo "  source $WS/install/setup.bash"
