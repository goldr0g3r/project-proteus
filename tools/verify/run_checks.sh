#!/usr/bin/env bash
# Run all current checks and save evidence for docs/traceability.csv.
# Usage (repo root): tools/verify/run_checks.sh [--no-matlab]
# Writes results/verification/{pytest.xml, matlab_selftest.log, summary.json}.
# In docs/traceability.csv, "commit" is the commit of the code under test;
# summary.json records whether the worktree had uncommitted edits (e.g. the CSV itself).
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
out=results/verification
mkdir -p "$out"
commit=$(git rev-parse --short HEAD)
dirty=$([ -z "$(git status --porcelain)" ] && echo false || echo true)
cfg=$(cat config/params/plant_truth_g2.json config/params/nominal_g2.json config/params/sim_g2.json | sha256sum | cut -c1-12)

set +e
.venv/bin/python -m pytest -q tests --junitxml="$out/pytest.xml" >/dev/null
py_rc=$?
ml_rc=skipped
if [ "${1:-}" != "--no-matlab" ]; then
  (cd simulation/simulink/tests && matlab -batch "selftest_plant_harness") >"$out/matlab_selftest.log" 2>&1
  ml_rc=$?
fi
set -e

cat >"$out/summary.json" <<JSON
{
  "commit": "$commit",
  "worktree_dirty": $dirty,
  "config_hash": "$cfg",
  "date_utc": "$(date -u +%Y-%m-%dT%H:%M:%SZ)",
  "pytest_exit": $py_rc,
  "matlab_selftest_exit": "$ml_rc",
  "origin": "simulated / reference checks; no Simulink plant, SIL, PIL or bench evidence"
}
JSON
cat "$out/summary.json"
[ "$py_rc" -eq 0 ] && { [ "$ml_rc" = skipped ] || [ "$ml_rc" -eq 0 ]; }
