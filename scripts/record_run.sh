#!/bin/bash
# Records one platoon run with the parameters that were used.
# Usage:  ./scripts/record_run.sh straight 01
#         ./scripts/record_run.sh curve 01
set -e

if [ -z "$1" ] || [ -z "$2" ]; then
  echo "Usage: $0 <type> <number>   e.g. $0 straight 01"
  exit 1
fi

name="${1}_${2}"
dir=~/bidirectional-platoon/runs/$name
if [ -e "$dir" ]; then
  echo "$dir already exists - pick another number"
  exit 1
fi
mkdir -p "$dir"

topics=(
  /follower1/mpc_debug /follower2/mpc_debug
  /follower1/sonar_dist /follower2/sonar_dist
  /leader/encoder_speed_mps /follower1/encoder_speed_mps /follower2/encoder_speed_mps
  /leader/encoder_ticks /follower1/encoder_ticks /follower2/encoder_ticks
  /leader/motor_throttle /follower1/motor_throttle /follower2/motor_throttle
  /follower1/servo/angle /follower2/servo/angle
)

# warn if a topic is missing (a car or node not running)
available=$(ros2 topic list)
for t in "${topics[@]}"; do
  if ! grep -qx "$t" <<< "$available"; then
    echo "WARNING: $t is not published right now"
  fi
done

# what was used in this run
date > "$dir/info.txt"
git -C ~/bidirectional-platoon rev-parse --short HEAD > "$dir/git_commit.txt"
ros2 param dump /follower1/mpc2 > "$dir/follower1_mpc2_params.yaml" || echo "no params from follower1"
ros2 param dump /follower2/mpc2 > "$dir/follower2_mpc2_params.yaml" || echo "no params from follower2"

echo "Recording $name - press Ctrl+C when the cars have stopped"
ros2 bag record -o "$dir/bag" "${topics[@]}"