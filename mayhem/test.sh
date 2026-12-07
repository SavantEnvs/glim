#!/usr/bin/env bash
# mayhem/test.sh — run glim's known-answer oracle (built by mayhem/build.sh with normal flags).
# Upstream ships no test suite; the oracle checks concrete values: config parsing, point-cloud
# preprocessing (filtering, sorting, k-NN), covariance estimation and the submap save/load round trip.
set -uo pipefail
[ -n "${SOURCE_DATE_EPOCH:-}" ] || unset SOURCE_DATE_EPOCH
: "${SRC:=/mayhem}"
cd "$SRC"

emit_ctrf() {
  local tool="$1" passed="$2" failed="$3" skipped="${4:-0}" pending="${5:-0}" other="${6:-0}"
  local tests=$(( passed + failed + skipped + pending + other ))
  cat > "${CTRF_REPORT:-$SRC/ctrf-report.json}" <<JSON
{
  "results": {
    "tool": { "name": "$tool" },
    "summary": {
      "tests": $tests,
      "passed": $passed,
      "failed": $failed,
      "pending": $pending,
      "skipped": $skipped,
      "other": $other
    }
  }
}
JSON
  printf 'CTRF {"results":{"tool":{"name":"%s"},"summary":{"tests":%d,"passed":%d,"failed":%d,"pending":%d,"skipped":%d,"other":%d}}}\n' \
    "$tool" "$tests" "$passed" "$failed" "$pending" "$skipped" "$other"
  [ "$failed" -eq 0 ]
}

ORACLE="$SRC/mayhem/build/bin/glim_oracle"
EXPECTED="config_int config_double config_vector3d config_string config_isometry config_vector config_bool_missing
preprocess_size preprocess_sorted preprocess_neighbors covariance_estimate preprocess_near_filter preprocess_few_points
submap_roundtrip"
if [ ! -x "$ORACLE" ]; then
  echo "glim_oracle missing — run mayhem/build.sh first" >&2
  emit_ctrf glim-oracle 0 1
  exit 1
fi
scratch="$(mktemp -d "${TMPDIR:-/tmp}/glim_test.XXXXXX")"
out="$("$ORACLE" "$SRC/config" "$scratch" 2>&1)"
rc=$?
rm -rf "$scratch"
echo "$out"
passed=0 failed=0
for t in $EXPECTED; do
  if grep -qx "PASS $t" <<<"$out"; then passed=$((passed+1)); else echo "missing/failed: $t"; failed=$((failed+1)); fi
done
grep -qx "SUMMARY failed=0" <<<"$out" || { [ "$failed" -gt 0 ] || failed=1; }
[ "$rc" -eq 0 ] || { [ "$failed" -gt 0 ] || failed=1; }
emit_ctrf glim-oracle "$passed" "$failed"
