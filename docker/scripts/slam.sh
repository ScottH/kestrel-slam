#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# Runs Kestrel SLAM: live with the Gemini 335Lg (default), or replaying a bag.
#
#   docker compose run --rm slam                                   # camera + SLAM
#   docker compose run --rm slam foxglove:=true laser_mode:=interleave
#   docker compose run --rm slam --bag /data/bags/<name> config_file:=<yaml> foxglove:=true
#       (a replay runs on its own ROS domain; see below)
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
  # A replay must not share its ROS graph: a second replay, the live driver or another machine
  # publishing the same topics on the same domain mixes their messages into this run (frames
  # twice and out of order, /clock jumping back). So by default a replay gets a private domain,
  # with discovery limited to this machine. KESTREL_REPLAY_DOMAIN=<id> picks the domain (e.g.
  # to watch with `ros2 topic echo` from another shell); =shared keeps ROS_DOMAIN_ID.
  if [[ "${KESTREL_REPLAY_DOMAIN:-private}" != "shared" && "$*" != *--show-args* ]]; then
    if [[ "${KESTREL_REPLAY_DOMAIN:-private}" == "private" ]]; then
      export ROS_DOMAIN_ID=$((50 + RANDOM % 50))   # 50-99: valid for every DDS vendor
    else
      export ROS_DOMAIN_ID="${KESTREL_REPLAY_DOMAIN}"
    fi
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    echo "[slam] replaying on ROS domain ${ROS_DOMAIN_ID}, this machine only" \
         "(KESTREL_REPLAY_DOMAIN=<id>|shared to change)"
  fi
fi
if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
  exec ros2 launch kestrel_ros "${launch}" --show-args
fi
exec ros2 launch kestrel_ros "${launch}" "$@"
