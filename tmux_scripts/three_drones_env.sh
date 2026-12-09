#!/usr/bin/env bash
# Sourced by the launcher and each tmux window.
export PATH="/opt/ros/jazzy/bin:/usr/bin:/bin:$PATH"
source /opt/ros/jazzy/setup.bash || return 1
if [[ ! -r "$DIFEC_WORKSPACE/install/setup.bash" ]]; then
  printf 'Workspace setup file not found at %s/install/setup.bash. Build the workspace first.\n' \
    "$DIFEC_WORKSPACE" >&2
  return 1
fi
source "$DIFEC_WORKSPACE/install/setup.bash"
