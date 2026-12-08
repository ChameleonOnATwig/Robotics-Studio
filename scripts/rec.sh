#!/usr/bin/env bash
# Record a rosbag of one hardware test into ~/bags (outside the repo and ros2_ws).
#
#   scripts/rec.sh                        # ~/bags/2026-12-08_1430
#   scripts/rec.sh issue15-first-steps    # ~/bags/2026-12-08_1430_issue15-first-steps
#   scripts/rec.sh issue16 /tf /rosout    # extra topics or ros2 bag options go after the label
#
# Stop with Ctrl+C. Name each bag after the issue it tests.
set -euo pipefail

if ! command -v ros2 >/dev/null 2>&1; then
  echo "rec.sh: 'ros2' not found. Run: source /opt/ros/jazzy/setup.bash" >&2
  exit 1
fi

name="$(date +%F_%H%M)"
if [[ $# -gt 0 && "$1" != /* && "$1" != -* ]]; then
  name="${name}_$1"
  shift
fi

mkdir -p ~/bags
# Topics that aren't running yet are picked up when they appear (QoS is matched then too).
exec ros2 bag record -o ~/bags/"$name" \
  /imu/data /joint_states /joint_commands /servos/status /robot_mode "$@"
