#!/usr/bin/env bash
# Build the Humble controller system against Harmonic in an isolated SSD prefix.
set -eo pipefail

repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/humble/setup.bash
source "$repo_dir/scripts/ssd_env.sh"
pkg-config --exists gz-sim8

version=0.7.21
revision=3f341cd49ed579cfb17422582eb14920c203f269
control_root="$ROBOT_LAB_RUNTIME_ROOT/gazebo_harmonic/gz_ros2_control-$version"
source_dir="$control_root/src/gz_ros2_control"
mkdir -p "$control_root/src"
exec 9>"$control_root/build.lock"
flock 9

if [[ ! -d "$source_dir" ]]; then
    git clone --depth 1 --branch "$version" \
        https://github.com/ros-controls/gz_ros2_control.git "$source_dir"
fi
if [[ $(git -C "$source_dir" rev-parse HEAD) != "$revision" ||
      -n $(git -C "$source_dir" status --porcelain) ]]; then
    printf '%s\n' "Expected a clean gz_ros2_control checkout at $revision" >&2
    exit 1
fi

cd -- "$control_root"
export GZ_VERSION=harmonic
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
colcon build --packages-select gz_ros2_control --executor sequential \
    --allow-overriding gz_ros2_control \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF 2>&1 | tee "$control_root/build.log"

prefix="$control_root/install/gz_ros2_control"
dependencies=$(ldd "$prefix/lib/libgz_ros2_control-system.so")
if [[ $dependencies != *libgz-sim8.so* || $dependencies == *libignition-gazebo6.so* ||
      $dependencies == *'not found'* ]]; then
    printf '%s\n' "$dependencies" >&2
    exit 1
fi
printf '%s\n' "$prefix"
