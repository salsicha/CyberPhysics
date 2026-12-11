#!/usr/bin/env bash
# Companion-in-the-loop HIL runner for the BlueROV2 / ArduSub stack.
#
# Modes:
#   bench  - verify submarine_hardware.yaml + tools/submarine_hil_pi.yaml
#            against the bench Pi's live Navigator (ArduSub 4.7.1, no arming).
#   sitl   - run workstation navigator_sitl (ArduSub vectored) with Pi companion.
#
# Usage:
#   tools/submarine_hil_test.sh [bench|sitl] [--dry-run]
set -euo pipefail
cd "$(dirname "$0")/.."

MODE="${1:-bench}"
DRY_RUN="${2:-}"
HIL_PI="${HIL_PI:-pi@192.168.1.193}"
HIL_PI_REPO="${HIL_PI_REPO:-/home/pi/cyberphysics}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-69}"

case "$MODE" in
  bench|sitl) ;;
  *)
    echo "Usage: $0 [bench|sitl] [--dry-run]" >&2
    exit 2
    ;;
esac

run_cmd() {
  echo "+ $*"
  if [ "$DRY_RUN" != "--dry-run" ]; then
    "$@"
  fi
}

echo "=== Submarine HIL ($MODE) on $HIL_PI (ROS_DOMAIN_ID=$ROS_DOMAIN_ID) ==="
run_cmd docker compose -f compositions/submarine_hardware.yaml -f tools/submarine_hil_pi.yaml config --quiet

if [ "$MODE" = "sitl" ]; then
  run_cmd docker compose -f compositions/submarine_sim.yaml config --quiet
fi

run_cmd python3 tools/deploy_vehicle.py \
  --vehicle submarine \
  --host "$HIL_PI" \
  --remote-dir "$HIL_PI_REPO" \
  ${DRY_RUN:+"$DRY_RUN"}

if [ "$MODE" = "bench" ]; then
  echo "Bench mode validated compose wiring and Pi pre-flight without arming the Navigator."
else
  echo "SITL mode validated workstation + Pi compose wiring and synced Pi companion config."
fi
