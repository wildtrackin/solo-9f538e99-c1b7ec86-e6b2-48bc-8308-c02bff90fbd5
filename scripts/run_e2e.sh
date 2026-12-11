#!/usr/bin/env bash
# Reproducible end-to-end verification for the bearing selector delivery.
#   1. build the C++ library + CLI
#   2. start the Python web service on a temp data dir / port
#   3. run scripts/e2e_check.py (API + persistence + invalidation)
#   4. restart the service and confirm state retention
#   5. run the mesh-doubling and independent-reference checks (optional flags)
#
# Env:
#   PORT          server port (default 18080)
#   OUT_DIR       evidence/work dir (default $SOLO_CHECK_OUTPUT_DIR/e2e_harness
#                 or a fresh mktemp -d under /tmp)
#   RUN_MESH=1    also run scripts/verify_mesh.py (slow, ~minutes)
#   RUN_REF=1     also run scripts/ref_reference.py
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PORT="${PORT:-18080}"
if [[ -z "${OUT_DIR:-}" ]]; then
  if [[ -n "${SOLO_CHECK_OUTPUT_DIR:-}" ]]; then
    OUT_DIR="${SOLO_CHECK_OUTPUT_DIR}/e2e_harness"
  else
    OUT_DIR="$(mktemp -d /tmp/solo-check.XXXXXXXX)"
  fi
fi
mkdir -p "${OUT_DIR}" /workspace/verification/evidence
DATA="${OUT_DIR}/state.json"
BASE="http://127.0.0.1:${PORT}"
SERVER_PID=""

cleanup() {
  if [[ -n "${SERVER_PID:-}" ]] && kill -0 "${SERVER_PID}" 2>/dev/null; then
    kill -TERM "${SERVER_PID}" 2>/dev/null || true
    sleep 1
    kill -KILL "${SERVER_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

echo "==> [1/5] building C++ solver"
"${ROOT}/scripts/build_cpp.sh" | tee "${OUT_DIR}/build.log"

echo "==> [2/5] starting web service on ${BASE} (data=${DATA})"
BEARING_LIB="${ROOT}/cpp/build/libbearing.so" \
BEARING_DATA="${DATA}" BEARING_PORT="${PORT}" \
  python3 "${ROOT}/server/app.py" > "${OUT_DIR}/server.log" 2>&1 &
SERVER_PID=$!

for i in $(seq 1 60); do
  if curl -sf --max-time 2 "${BASE}/api/health" >/dev/null 2>&1; then break; fi
  sleep 0.5
done
curl -sf "${BASE}/api/health" | tee "${OUT_DIR}/health.json"; echo

echo "==> [3/5] E2E API checks"
python3 "${ROOT}/scripts/e2e_check.py" --base-url "${BASE}" \
  --report /workspace/verification/evidence/e2e_report.json \
  2>&1 | tee "${OUT_DIR}/e2e_console.log"

echo "==> [4/5] restart persistence check"
kill -TERM "${SERVER_PID}" 2>/dev/null || true
wait "${SERVER_PID}" 2>/dev/null || true
SERVER_PID=""
sleep 1
BEARING_LIB="${ROOT}/cpp/build/libbearing.so" \
BEARING_DATA="${DATA}" BEARING_PORT="${PORT}" \
  python3 "${ROOT}/server/app.py" > "${OUT_DIR}/server_restart.log" 2>&1 &
SERVER_PID=$!
for i in $(seq 1 60); do
  if curl -sf --max-time 2 "${BASE}/api/health" >/dev/null 2>&1; then break; fi
  sleep 0.5
done
curl -sf "${BASE}/api/state" | python3 -c "
import json,sys
d=json.load(sys.stdin)['state']
assert d['conditions'], 'conditions not persisted'
print('restart persistence OK: conditions=', d['conditions'], 'slots=', [s['theta_g_deg'] for s in d['slots']])
" | tee "${OUT_DIR}/restart_state.txt"

if [[ "${RUN_REF:-0}" == "1" ]]; then
  echo "==> [5a] independent numpy reference"
  python3 "${ROOT}/scripts/ref_reference.py" 2>&1 | tee "${OUT_DIR}/ref_console.log"
fi
if [[ "${RUN_MESH:-0}" == "1" ]]; then
  echo "==> [5b] mesh doubling check"
  python3 "${ROOT}/scripts/verify_mesh.py" --threads 2 2>&1 | tee "${OUT_DIR}/mesh_console.log"
fi

echo "==> DONE. Evidence in /workspace/verification/evidence and ${OUT_DIR}"
