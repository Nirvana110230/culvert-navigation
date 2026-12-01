#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd -P)
ws=/home/orangepi/culvert_navigation_ws/r3_20261129
bag=/data/robot/navigation_dev/r3_20261129/bags/round2_full
python3 "$ws/scripts/r31/full_bag.py"
export R3_RATE=1 R3_BACKEND=gicp
unset R3_FREEZE_FROM_S R3_EXTRA_READY_FILE
exec bash "$ws/scripts/r3/frontend_replay.sh" "$bag" r32_round2_full "$here/joint.sh"
