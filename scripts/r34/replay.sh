#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd -P)
export R34_ENABLED=1
export R34_PARALLEL_SEARCH=${R34_PARALLEL_SEARCH:-1}
exec bash "$here/../r33/replay.sh" "${1:-r34_p1_full}"
