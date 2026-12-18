#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python=.venv/bin/python
evaluate=../wholebody_teleop_ws/scripts/phase4_evaluate.py
operation=${1:?Use train or eval}
run=${2:?Specify a run directory relative to ics_rl_lab or an absolute path}
shift 2
case "$operation" in
  train)
    exec "$python" -u scripts/phase4.py train "$run/train" "$@"
    ;;
  eval)
    if [[ ! -s "$run/train/complete.json" ]]; then
      echo "Training has not completed in $run/train" >&2
      exit 1
    fi
    result=$(mktemp -d "$run/eval_XXXXXXXX")
    echo "Results in $result"
    "$python" -u "$evaluate" select "$run/train" "$result/validation" "$@"
    "$python" -u "$evaluate" compare "$result/eval62" --selected "$result/validation/selected.json" "$@"
    cat "$result/eval62/summary.json"
    ;;
  *) echo "Use train or eval" >&2; exit 2 ;;
esac
