#!/usr/bin/env bash
set -euo pipefail
exec docker exec -e XAUTHORITY=/tmp/amphibious.Xauthority -w /work amphibious-jazzy bash -lc 'source /opt/ros/jazzy/setup.bash; if [ -f /work/install/setup.bash ]; then source /work/install/setup.bash; fi; export GZ_SIM_RESOURCE_PATH=/work/src/amphibious_description:/work/src/amphibious_gazebo:${GZ_SIM_RESOURCE_PATH:-}; export GZ_SIM_SYSTEM_PLUGIN_PATH=/work/install/amphibious_gazebo/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}; exec "$@"' bash "$@"
