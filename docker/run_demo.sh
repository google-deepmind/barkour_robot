#!/usr/bin/env bash
# Headless, hardware-free demo of the Barkour host-side EtherCAT stack.
#  1. Runs the actuator/ethercat_host unit tests with Bazel (fresh run, no cached results).
#  2. Runs the motor-control example (docs/motor_control.md) against the fake EtherCAT host
#     with two simulated motor drivers for DEMO_SECONDS seconds at 1 kHz, then stops it with
#     SIGINT (the example's own clean-shutdown path).
#  3. Prints "[demo] RESULT: PASS" if all tests passed, the loop ran and shut down cleanly.
# Logs go to DEMO_LOG_DIR (default: a new temporary directory).
set -u

SECONDS_TO_RUN="${DEMO_SECONDS:-5}"
LOG_DIR="${DEMO_LOG_DIR:-$(mktemp -d)}"
mkdir -p "${LOG_DIR}"
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../actuator" || exit 1
BAZEL_OPTS=(--jobs=3 --cxxopt=-std=c++17 -c opt)

echo "[demo] step 1: bazel test //ethercat_host:all"
bazel test "${BAZEL_OPTS[@]}" --local_test_jobs=3 --cache_test_results=no \
    --test_output=errors //ethercat_host:all 2>&1 | tee "${LOG_DIR}/test.log"
test_rc=${PIPESTATUS[0]}
n_pass=$(grep -c " PASSED in " "${LOG_DIR}/test.log")
n_fail=$(grep -cE " (FAILED|TIMEOUT|NO STATUS)" "${LOG_DIR}/test.log")
echo "[demo] unit tests: ${n_pass} passed, ${n_fail} failed (bazel exit ${test_rc})"

echo "[demo] step 2: ethercat_example --fake_ethercat_host for ${SECONDS_TO_RUN} s"
bazel build "${BAZEL_OPTS[@]}" //ethercat_host:ethercat_example >/dev/null 2>&1
example_bin="$(bazel info "${BAZEL_OPTS[@]}" bazel-bin 2>/dev/null)/ethercat_host/ethercat_example"
bazel shutdown >/dev/null 2>&1
timeout -s INT "${SECONDS_TO_RUN}" "${example_bin}" --fake_ethercat_host --stderrthreshold=0 \
    > "${LOG_DIR}/example.log" 2>&1
example_rc=$?
head -n 12 "${LOG_DIR}/example.log"
echo "..."
tail -n 8 "${LOG_DIR}/example.log"
n_devices=$(grep -c "Found device on the bus" "${LOG_DIR}/example.log")
n_overruns=$(grep -c "Cycle time exceeded" "${LOG_DIR}/example.log")
clean_exit=0
# timeout(1) returns 124 after delivering SIGINT, even when the program then exits cleanly.
grep -q "Disconnecting from EtherCAT" "${LOG_DIR}/example.log" \
    && [[ ${example_rc} -eq 0 || ${example_rc} -eq 124 ]] && clean_exit=1
n_status=$(grep -c "Motor 0: position" "${LOG_DIR}/example.log")
echo "[demo] fake host: ${n_devices} motor drivers found, loop exit code ${example_rc}," \
     "clean shutdown=${clean_exit}, motor status prints (5 Hz)=${n_status}," \
     "cycle-overrun warnings=${n_overruns}"
echo "[demo] logs in ${LOG_DIR}"

if [[ ${test_rc} -eq 0 && ${n_fail} -eq 0 && ${n_pass} -gt 0 && ${n_devices} -eq 2 && ${clean_exit} -eq 1 ]]; then
    echo "[demo] RESULT: PASS"
    exit 0
fi
echo "[demo] RESULT: FAIL"
exit 1
