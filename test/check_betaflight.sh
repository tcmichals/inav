#!/bin/sh
# @verifies [SPEC-IR-08] docs/SPECIFICATION.md
# The unit tests compare with Betaflight 2026.12.2, and with nothing else.
pin=f2dcc029b93038e3bb7db1f6add578cea8463cbb
cd "$1/external/betaflight" || exit 1
[ "$(git rev-parse HEAD)" = "$pin" ] || { echo "Betaflight is not at $pin"; exit 1; }
c=$(git status --porcelain)
[ -z "$c" ] || { echo "Betaflight files differ from the pin:"; echo "$c" | head; exit 1; }
echo "Betaflight is exactly $pin"
