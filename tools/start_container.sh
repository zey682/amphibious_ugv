#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd "$(dirname "$0")/.." && pwd)"
evidence_dir="${project_dir%/*}/大作业资料/实施记录_履带版"
mkdir -p "$evidence_dir"
if docker container inspect amphibious-jazzy >/dev/null 2>&1; then
  docker start amphibious-jazzy >/dev/null
else
  docker run -d --init --name amphibious-jazzy --shm-size=1g --device=/dev/dri \
    -e DISPLAY="${DISPLAY:-:0}" -e ROS_DOMAIN_ID=47 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    -e GZ_PARTITION=amphibious_course -v "$project_dir:/work" -v "$evidence_dir:/evidence" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro amphibious-jazzy:course
fi
xauth nlist "${DISPLAY:-:0}" | sed 's/^..../ffff/' | docker exec -i amphibious-jazzy xauth -f /tmp/amphibious.Xauthority nmerge -
