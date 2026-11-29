#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd "$(dirname "$0")/.." && pwd)"
mode="${1:-mission}"
trial_name="${2:-任务运行_$(date +%Y%m%d_%H%M%S)}"
case "$mode" in
  mission) world_name=mission; extra_args=(); runner=run_mission_trial.py;;
  patrol) world_name=patrol; extra_args=(--patrol-line); runner=run_patrol_trial.py;;
  *) echo 'Usage: run_course.sh mission|patrol [new_trial_name]' >&2; exit 2;;
esac
"$project_dir/tools/stop_simulation.sh"
"$project_dir/tools/in_container.sh" python3 /work/tools/generate_world.py --name "$world_name" --environment mission --sensors --profile formal "${extra_args[@]}"
exec python3 "$project_dir/tools/$runner" "$trial_name"
