#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd "$(dirname "$0")/.." && pwd)"
mode="${1:-baseline}"
case "$mode" in
  baseline) world_name=course; extra_args=();;
  vision|vision_off) world_name=cone_course; extra_args=(--cone);;
  *) echo 'Usage: run_course.sh baseline|vision|vision_off [new_output_directory]' >&2; exit 2;;
esac
output_dir="${2:-/evidence/09_集成与提交/数据/${mode}_$(date +%Y%m%d_%H%M%S)}"
"$project_dir/tools/in_container.sh" python3 /work/tools/generate_world.py --name "$world_name" --sensors --profile formal --pose 0 -4 .05 0 0 0 "${extra_args[@]}"
exec "$project_dir/tools/in_container.sh" ros2 launch amphibious_navigation course.launch.py mode:="$mode" output:="$output_dir"
