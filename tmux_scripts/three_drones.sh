#!/usr/bin/env bash
set -e

script_dir=$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)
export DIFEC_TMUX_DIR="$script_dir"
export DIFEC_WORKSPACE="${DIFEC_WORKSPACE:-$(cd -- "$script_dir/../.." && pwd)}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-82}"
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"

source "$script_dir/three_drones_env.sh"
for package in difec_ron uvdar_relative_pose_simulator rmw_zenoh_cpp; do
  if ! ros2 pkg prefix "$package" >/dev/null; then
    printf 'Missing %s. Build and source the workspace at %s.\n' "$package" "$DIFEC_WORKSPACE" >&2
    exit 1
  fi
done

exec tmuxinator start -p "$script_dir/three_drones.yml" "$@"
