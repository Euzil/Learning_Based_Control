#!/usr/bin/env bash
# Usage: bash scripts/train_pm01_ulc_background.sh [--reproduction] [num_envs] [iterations] [train.py options...]
set -euo pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd -- "$project_dir"

task=Ics-ULC-Flat-PM01
log_name=pm01_ulc
default_iterations=5000
if [[ ${1:-} == --reproduction ]]; then
  task=Ics-ULC-Repro-Flat-PM01
  log_name=pm01_ulc_reproduction
  default_iterations=40000
  shift
fi

num_envs=${1:-2048}
iterations=${2:-$default_iterations}
shift "$(( $# < 2 ? $# : 2 ))"
if [[ ! "$num_envs" =~ ^[1-9][0-9]*$ || ! "$iterations" =~ ^[1-9][0-9]*$ ]]; then
  printf 'Usage: %s [--reproduction] [num_envs] [iterations] [train.py options...]\n' "$0" >&2
  exit 2
fi
if [[ ! -x .venv/bin/python ]]; then
  printf 'Project Python is missing. Run uv sync in %s first.\n' "$project_dir" >&2
  exit 1
fi

log_dir="$project_dir/logs/background/$log_name"
mkdir -p -- "$log_dir"
log_file=$(mktemp "$log_dir/train-$(date +%Y%m%d-%H%M%S)-XXXXXXXX.log")

nohup setsid .venv/bin/python -u scripts/train.py "$task" \
  --num-envs "$num_envs" --agent.max-iterations "$iterations" "$@" \
  </dev/null >"$log_file" 2>&1 &
training_pid=$!

printf 'Training PID %s\nLog %s\n' "$training_pid" "$log_file"
printf 'Follow output with tail -f %q\n' "$log_file"
