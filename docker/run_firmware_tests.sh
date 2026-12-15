#!/usr/bin/env bash
# Re-runs the Barkour firmware host unit tests (Bazel, root WORKSPACE) without cached results,
# lists the cross-compiled M4/M7 firmware binaries and prints "[firmware] RESULT: PASS|FAIL".
# On-target tests (tagged for the STM32H7 board) are reported as SKIPPED by Bazel.
# Logs go to DEMO_LOG_DIR (default: a new temporary directory).
set -u

LOG_DIR="${DEMO_LOG_DIR:-$(mktemp -d)}"
mkdir -p "${LOG_DIR}"
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." || exit 1

bazel test --jobs=3 --local_test_jobs=3 --cache_test_results=no --test_output=errors \
    //actuator/firmware/... 2>&1 | tee "${LOG_DIR}/firmware_test.log" | grep -E "^//|Executed"
test_rc=${PIPESTATUS[0]}
n_pass=$(grep -c " PASSED in " "${LOG_DIR}/firmware_test.log")
n_skip=$(grep -c " SKIPPED$" "${LOG_DIR}/firmware_test.log")
n_fail=$(grep -cE " (FAILED|TIMEOUT|NO STATUS)" "${LOG_DIR}/firmware_test.log")
bin_dir="$(bazel info bazel-bin 2>/dev/null)/actuator/firmware"
bazel shutdown >/dev/null 2>&1
echo "[firmware] firmware images:"
n_missing=0
for f in "${bin_dir}"/barkour/m4/m4.elf "${bin_dir}"/barkour/m4/m4.bin \
         "${bin_dir}"/barkour/m7/m7.elf "${bin_dir}"/barkour/m7/m7.bin; do
    if [[ -e "${f}" ]]; then
        printf '  %s (%s bytes)\n' "${f#"${bin_dir}"/}" "$(stat -L -c %s "${f}")"
    else
        n_missing=$((n_missing + 1))
        printf '  %s missing\n' "${f#"${bin_dir}"/}"
    fi
done
echo "[firmware] host tests: ${n_pass} passed, ${n_fail} failed, ${n_skip} skipped (on-target)"
echo "[firmware] logs in ${LOG_DIR}"
if [[ ${test_rc} -eq 0 && ${n_fail} -eq 0 && ${n_pass} -gt 0 && ${n_missing} -eq 0 ]]; then
    echo "[firmware] RESULT: PASS"
    exit 0
fi
echo "[firmware] RESULT: FAIL"
exit 1
