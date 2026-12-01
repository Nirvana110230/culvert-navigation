#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd -P)
r4=/data/robot/navigation_dev/r4_20261130
p1=/data/robot/livo_pgo_dev/visual_fusion_repair_20261130/affine
bag=/data/robot/navigation_dev/r3_20261129/bags/r4_round4_full
export R3_ENTRY="$r4/entry_fourth.json" R3_RATE=1 R3_BACKEND=gicp
export R3_FRONTEND_ELF="$p1/fastlivo_mapping"
export R3_FRONTEND_SHA=bfa5d83f765c2319e85bdc69b905654a0e9f9fdd964ad6b363b593f1498a5ce5
export R3_LIVE_CONFIG="$p1/runs/R4_P1/resolved.yaml"
export R3_EXTRA_READY_FILE=localizer.ready
unset FAST_LIVO2_OFFLINE_BAG R3_FREEZE_FROM_S STUDY_MUTE_VISION STUDY_PREFIX_SECONDS
echo "803f4b6445a6386c0af0fc9c1ee75792bdda0470bae34ecf05e710f22b0e1581  $R3_LIVE_CONFIG" | sha256sum -c -
exec bash "$here/../r3/frontend_replay.sh" "$bag" "${1:-r33_p1_full}" "$here/joint.sh"
