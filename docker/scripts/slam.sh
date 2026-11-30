#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# Runs Kestrel SLAM: live with the Gemini 335Lg (default), or replaying a bag.
#
#   docker compose run --rm slam                                   # camera + SLAM
#   docker compose run --rm slam foxglove:=true laser_mode:=interleave
#   docker compose run --rm slam --bag /data/bags/<name> config_file:=<yaml> foxglove:=true
#   docker compose run --rm slam --help                            # all arguments
#
# Builds the workspace on first use (the build lives in a Docker volume).
set -eo pipefail
cd /ws
if ! ros2 pkg prefix kestrel_ros >/dev/null 2>&1; then
  echo "[slam] building the workspace (first run only, a few minutes)..."
  /ws/src/kestrel_slam/docker/scripts/build.sh >/dev/null
fi
set +u
source /ws/install/setup.bash
launch=gemini_335lg.launch.py
if [[ "${1:-}" == "--bag" ]]; then
  launch=bag.launch.py
  set -- "bag:=${2:?--bag needs a bag folder}" "${@:3}"
fi
if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
  exec ros2 launch kestrel_ros "${launch}" --show-args
fi
exec ros2 launch kestrel_ros "${launch}" "$@"
