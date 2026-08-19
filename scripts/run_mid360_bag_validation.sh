#!/usr/bin/env bash

set -euo pipefail

readonly default_bag="/mnt/d/slam/自研/light/data/m20_office_bag"
readonly workspace="/home/bernardx526/zkyd_mola_ws"
readonly install_prefix="$workspace/install/phase-c"
readonly output_dir="$workspace/artifacts/mid360-office-loop"
readonly log_dir="$workspace/artifacts/mid360-office-loop.logs"
readonly source_root="/mnt/d/slam/zkyd_mola"

usage() {
  cat <<'EOF'
Usage: run_mid360_bag_validation.sh [--bag ABSOLUTE_BAG_DIR] [--playback-rate RATE] [--fresh]

Runs the real FAST-LIO2 -> modular SLAM -> map/TF/report acceptance chain.
The fixed output is:
  /home/bernardx526/zkyd_mola_ws/artifacts/mid360-office-loop

Options:
  --bag PATH  Absolute ROS 2 bag directory (default: discovered M20 office bag)
  --playback-rate RATE  rosbag playback multiplier (default: 0.5)
  --fresh     Remove only the fixed prior output and log directories first
  -h, --help  Show this help

The non-interactive run has a hard timeout of 20 minutes.
EOF
}

bag_path=$default_bag
playback_rate=0.5
fresh=false
while (($#)); do
  case "$1" in
    --bag)
      (($# >= 2)) || { echo "--bag requires a path" >&2; exit 2; }
      bag_path=$2
      shift 2
      ;;
    --playback-rate)
      (($# >= 2)) || { echo "--playback-rate requires a value" >&2; exit 2; }
      playback_rate=$2
      shift 2
      ;;
    --fresh)
      fresh=true
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "unknown argument: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [[ $output_dir != "/home/bernardx526/zkyd_mola_ws/artifacts/mid360-office-loop" ]]; then
  echo "refusing unexpected output directory: $output_dir" >&2
  exit 2
fi
if $fresh; then
  if [[ -L $output_dir || -L $log_dir ]]; then
    echo "refusing to remove symlinked validation output" >&2
    exit 2
  fi
  rm -rf -- "$output_dir" "$log_dir"
elif [[ -e $output_dir || -e $log_dir ]]; then
  echo "validation output already exists; rerun with --fresh" >&2
  exit 2
fi

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ROS 2 Humble setup is missing" >&2
  exit 2
fi
if [[ ! -f $install_prefix/setup.bash ]]; then
  echo "Phase C install is missing: $install_prefix/setup.bash" >&2
  exit 2
fi

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1090
source "$install_prefix/setup.bash"
set -u
export PYTHONDONTWRITEBYTECODE=1

python3 -m zkyd_mola_bag_validation.validator \
  --bag "$bag_path" \
  --preflight-only

mkdir -p -- "$log_dir"
ros2 launch zkyd_mola_bag_validation bag_validation.launch.py \
  output_dir:="$output_dir" >"$log_dir/stack.log" 2>&1 &
stack_pid=$!

stop_stack() {
  if kill -0 "$stack_pid" 2>/dev/null; then
    kill -INT "$stack_pid" 2>/dev/null || true
    timeout 5s tail --pid="$stack_pid" -f /dev/null 2>/dev/null || true
    kill -TERM "$stack_pid" 2>/dev/null || true
    timeout 5s tail --pid="$stack_pid" -f /dev/null 2>/dev/null || true
    kill -KILL "$stack_pid" 2>/dev/null || true
    wait "$stack_pid" 2>/dev/null || true
  fi
}
trap stop_stack EXIT INT TERM

set +e
timeout --signal=INT --kill-after=30s 20m \
  python3 -m zkyd_mola_bag_validation.validator \
    --bag "$bag_path" \
    --output-dir "$output_dir" \
    --source-root "$source_root" \
    --timeout-sec 1150 \
    --playback-rate "$playback_rate"
validator_rc=$?

if kill -0 "$stack_pid" 2>/dev/null; then
  kill -INT "$stack_pid" 2>/dev/null
fi
if ! timeout 30s tail --pid="$stack_pid" -f /dev/null 2>/dev/null; then
  kill -TERM "$stack_pid" 2>/dev/null || true
fi
if ! timeout 10s tail --pid="$stack_pid" -f /dev/null 2>/dev/null; then
  kill -KILL "$stack_pid" 2>/dev/null || true
fi
wait "$stack_pid"
stack_rc=$?
trap - EXIT INT TERM

if [[ ! -s $output_dir/report.json ]]; then
  echo "validator did not produce report.json" >&2
  echo "stack log: $log_dir/stack.log" >&2
  exit 2
fi

python3 -m zkyd_mola_bag_validation.report \
  --finalize "$output_dir/report.json" \
  --exit-code "validator=$validator_rc" \
  --exit-code "stack_launch=$stack_rc"
final_rc=$?
set -e

python3 -m json.tool "$output_dir/report.json"
echo "stack log: $log_dir/stack.log"
echo "bag log: $log_dir/bag_play.log"
exit "$final_rc"
