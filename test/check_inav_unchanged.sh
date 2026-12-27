#!/bin/sh
# @verifies [SPEC-IR-01] docs/SPECIFICATION.md
# INAV must be exactly the pinned commit. When the first patch exists, this compares with pin + patches.
pin=940b9281bbefb06b85d442ac5b456c81ae8672c9
cd "$1/external/inav" || exit 1
[ "$(git rev-parse HEAD)" = "$pin" ] || { echo "INAV is not at $pin"; exit 1; }
git update-index -q --refresh
c=$(git status --porcelain --untracked-files=all --ignored)
[ -z "$c" ] || { echo "INAV files differ from the pin:"; echo "$c" | head; exit 1; }
echo "INAV is exactly $pin"
