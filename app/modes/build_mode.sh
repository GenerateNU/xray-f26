#!/usr/bin/env bash
# set the firmware RUN_MODE and build it with the normal project setup
# (west + Zephyr SDK, from the zephyrproject workspace, same command as by hand).
#   usage: app/modes/build_mode.sh jogging|pre-assemble|assemble
# - rewrites ONE line in app/src/xyzmotors/run_mode.h (#define RUN_MODE ...)
# - runs, from $ZEPHYR_PROJECT:
#     west build -b mainboard -s ../xray-f26/app --pristine -- -DBOARD_ROOT=<repo>
# - output = the usual build folder: $ZEPHYR_PROJECT/build/zephyr/zephyr.hex (flash that)
# env override: ZEPHYR_PROJECT (default /Users/amy/gen-fwe/zephyrproject)
set -euo pipefail

case "${1:-}" in
  jogging)      MACRO=MODE_JOGGING ;;
  pre-assemble) MACRO=MODE_PRE_ASSEMBLE ;;
  assemble)     MACRO=MODE_ASSEMBLE ;;
  *) echo "usage: $0 jogging|pre-assemble|assemble" >&2; exit 2 ;;
esac
MODE="$1"

REPO="$(cd "$(dirname "$0")/../.." && pwd)"
HDR="$REPO/app/src/xyzmotors/run_mode.h"
ZP="${ZEPHYR_PROJECT:-/Users/amy/gen-fwe/zephyrproject}"
OUT="$ZP/build"
LOG="$ZP/build-$MODE.log"

# 1. set the mode (exactly one line changes)
sed -i '' -E "s/^#define RUN_MODE( +)MODE_[A-Z_]+/#define RUN_MODE\1$MACRO/" "$HDR"
LINE="$(grep -E '^#define RUN_MODE +MODE_' "$HDR")"
echo "run_mode.h: $LINE"
[[ "$LINE" == *"$MACRO" ]] || { echo "FAILED to set RUN_MODE" >&2; exit 1; }

# 2. build with the usual west + Zephyr SDK setup (--pristine: fresh every time)
cd "$ZP"
source "$ZP/.venv/bin/activate"
west build -b mainboard -s "$REPO/app" -d "$OUT" --pristine -- -DBOARD_ROOT="$REPO" >"$LOG" 2>&1 \
  || { grep -E "error|FAILED" "$LOG" | head -30; echo "BUILD FAILED (full log: $LOG)" >&2; exit 1; }

# 3. report
if grep -E "app/src.*warning" "$LOG"; then echo "(warnings above)"; fi
grep -E "FLASH:|RAM:" "$LOG" || true
echo "OK: $MODE built -> $OUT/zephyr/zephyr.hex"
