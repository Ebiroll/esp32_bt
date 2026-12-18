#!/bin/sh
# Open a classic-link.py capture in Wireshark with the lab postdissector.
# Usage: view-classic.sh capture.pcapng [extra wireshark options]
set -eu
here=$(cd "$(dirname "$0")" && pwd)
[ $# -ge 1 ] || { echo "usage: $0 capture.pcapng [wireshark options]" >&2; exit 2; }
file=$1
shift
exec wireshark -n -X lua_script:"$here/classic-link.lua" -r "$file" "$@"
