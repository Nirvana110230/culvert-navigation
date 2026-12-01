#!/usr/bin/env bash
set -eu
here=$(cd "$(dirname "$0")" && pwd -P)
exec /usr/bin/python3 -u "$here/fieldctl.py" status "$@"
