#!/usr/bin/env bash
set -eo pipefail
export PATH=/usr/local/bin:/usr/bin:/bin
source /opt/ros/jazzy/setup.bash
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(realpath -- "${1:?Pass the WSL path to the autonomy_stack_go2 checkout}")"
work="${PIVOT_GO2_PLANNER_WS:-$HOME/pivot-go2-linux}"
mkdir -p "$work/deps"
cd "$work/deps"
for package in ros-jazzy-pcl-ros ros-jazzy-rosidl-generator-dds-idl; do
    if ! compgen -G "${package}_*.deb" > /dev/null; then apt-get download "$package"; fi
    for artifact in "${package}"_*.deb; do dpkg-deb -x "$artifact" .; done
done
cd "$work"
git -C "$repo" archive HEAD     src/base_autonomy/local_planner     src/utilities/unitree_pkgs/unitree_api     src/utilities/unitree_pkgs/unitree_go     src/utilities/unitree_pkgs/go2_sport_api | tar -xf -
git apply "$root/simulation/go2/path-follower-speed.patch"
# Jazzy removed the deprecated .h compatibility header.
sed -i 's@tf2_geometry_msgs/tf2_geometry_msgs.h"@tf2_geometry_msgs/tf2_geometry_msgs.hpp"@' \
    src/base_autonomy/local_planner/src/localPlanner.cpp \
    src/base_autonomy/local_planner/src/pathFollower.cpp
deps="$work/deps/opt/ros/jazzy"
export CMAKE_PREFIX_PATH="$deps:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$deps/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="$deps/lib/python3.12/site-packages:${PYTHONPATH:-}"
MAKEFLAGS=-j2 colcon build --base-paths src --executor sequential --packages-up-to local_planner \
    --cmake-args -DBUILD_TESTING=OFF
