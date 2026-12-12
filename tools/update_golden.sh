#!/usr/bin/env bash
# Regenerate golden files ON PURPOSE after an intended behaviour change.
# Commit the new .golden files in the same PR and say in the PR why the
# output changed. REG-B (ground truth) still guards accuracy.
set -euo pipefail
CLI=${1:-build/obstacle_guard/obstacle_guard_cli}
DATA=src/obstacle_guard/test/data
for xyz in "$DATA"/*.xyz; do
  "$CLI" "$xyz" > "${xyz%.xyz}.golden"
  echo "updated ${xyz%.xyz}.golden"
done
git --no-pager diff --stat -- "$DATA" || true
