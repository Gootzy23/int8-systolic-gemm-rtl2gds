#!/usr/bin/env bash
# Zero-Python Week 1 & Week 2 full regression script (G0 / G1 / G2).
# Runs strictly from sim/run/ using only iverilog -g2001 -Wall and vvp -N.

set -u

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJ_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
RUN_DIR="${PROJ_DIR}/sim/run"
LOG_FILE="${RUN_DIR}/week12_regression.log"

mkdir -p "${RUN_DIR}"
cd "${RUN_DIR}" || exit 1

cleanup() {
    rm -f _smoke_ok.v _smoke_bad.v _smoke_ok.vvp _smoke_bad.vvp \
          sim_1pe.vvp sim_4pe.vvp sim_16pe.vvp sim_bad_pe.vvp
}
trap cleanup EXIT

: > "${LOG_FILE}"

PASS_CNT=0
FAIL_CNT=0

log_line() {
    printf "%s\n" "$1" | tee -a "${LOG_FILE}"
}

RTL_FILES=(
    "../../hdl/sync_sram_1rw.v"
    "../../hdl/bias_regfile.v"
    "../../hdl/post_proc_unit.v"
    "../../hdl/mmio_csr_shell.v"
    "../../hdl/pe_mac.v"
    "../../hdl/gemm_core_1pe.v"
    "../../hdl/gemm_core_4pe.v"
    "../../hdl/gemm_core_16pe.v"
    "../../hdl/gemm_accel_top.v"
)

TB_FILE="../../tb/gemm_tb.v"

log_line "========================================================================"
log_line "INT8 GEMM Accelerator - Week 1 & Week 2 Zero-Python Regression (G0/G1/G2)"
log_line "========================================================================"

# -----------------------------------------------------------------------------
# Stage G0: Toolchain smoke check (iverilog -g2001 -Wall & vvp -N exit codes)
# -----------------------------------------------------------------------------
log_line ""
log_line "[STAGE G0] Toolchain smoke check"
printf 'module _smoke_ok; initial begin $display("SMOKE PASS"); $finish; end endmodule\n' > _smoke_ok.v
printf 'module _smoke_bad; initial begin $display("SMOKE FAIL"); $stop; end endmodule\n' > _smoke_bad.v

SMOKE_WARN="$(iverilog -g2001 -Wall -s _smoke_ok -o _smoke_ok.vvp _smoke_ok.v 2>&1)"
SMOKE_RC=$?
if [ "${SMOKE_RC}" -ne 0 ] || [ -n "${SMOKE_WARN}" ]; then
    log_line "[FAIL] G0 compile _smoke_ok failed or warned: ${SMOKE_WARN}"
    FAIL_CNT=$((FAIL_CNT + 1))
else
    OUT_OK="$(vvp -N _smoke_ok.vvp 2>&1)"
    RC_OK=$?
    if [ "${RC_OK}" -eq 0 ] && printf "%s\n" "${OUT_OK}" | grep -q "SMOKE PASS"; then
        log_line "[PASS] G0 _smoke_ok exit_code=0"
        PASS_CNT=$((PASS_CNT + 1))
    else
        log_line "[FAIL] G0 _smoke_ok expected rc=0, got rc=${RC_OK} out=${OUT_OK}"
        FAIL_CNT=$((FAIL_CNT + 1))
    fi
fi

SMOKE_WARN="$(iverilog -g2001 -Wall -s _smoke_bad -o _smoke_bad.vvp _smoke_bad.v 2>&1)"
SMOKE_RC=$?
if [ "${SMOKE_RC}" -ne 0 ] || [ -n "${SMOKE_WARN}" ]; then
    log_line "[FAIL] G0 compile _smoke_bad failed or warned: ${SMOKE_WARN}"
    FAIL_CNT=$((FAIL_CNT + 1))
else
    OUT_BAD="$(vvp -N _smoke_bad.vvp 2>&1)"
    RC_BAD=$?
    if [ "${RC_BAD}" -eq 1 ] && printf "%s\n" "${OUT_BAD}" | grep -q "SMOKE FAIL"; then
        log_line "[NEG PASS] G0 _smoke_bad exit_code=1"
        PASS_CNT=$((PASS_CNT + 1))
    else
        log_line "[FAIL] G0 _smoke_bad expected rc=1, got rc=${RC_BAD} out=${OUT_BAD}"
        FAIL_CNT=$((FAIL_CNT + 1))
    fi
fi
rm -f _smoke_ok.v _smoke_bad.v _smoke_ok.vvp _smoke_bad.vvp

# -----------------------------------------------------------------------------
# Compile all architectures with strict zero-warning check
# -----------------------------------------------------------------------------
compile_cfg() {
    local num_pe="$1"
    local out_vvp="$2"
    local c_out
    local c_rc
    c_out="$(iverilog -g2001 -Wall -s gemm_tb -Pgemm_tb.DUT_NUM_PE="${num_pe}" \
             -o "${out_vvp}" "${RTL_FILES[@]}" "${TB_FILE}" 2>&1)"
    c_rc=$?
    if [ "${c_rc}" -ne 0 ]; then
        log_line "[FAIL] compile NUM_PE=${num_pe} rc=${c_rc}"
        printf "%s\n" "${c_out}" | tee -a "${LOG_FILE}"
        FAIL_CNT=$((FAIL_CNT + 1))
        return 1
    elif [ -n "${c_out}" ]; then
        log_line "[FAIL] compile NUM_PE=${num_pe} emitted warnings:"
        printf "%s\n" "${c_out}" | tee -a "${LOG_FILE}"
        FAIL_CNT=$((FAIL_CNT + 1))
        return 1
    else
        log_line "[PASS] compile NUM_PE=${num_pe} (iverilog -g2001 -Wall, 0 warnings)"
        PASS_CNT=$((PASS_CNT + 1))
        return 0
    fi
}

log_line ""
log_line "[COMPILE] Building 1-PE, 4-PE, 16-PE, and illegal 8-PE images"
compile_cfg 1  "sim_1pe.vvp"   || exit 1
compile_cfg 4  "sim_4pe.vvp"   || exit 1
compile_cfg 16 "sim_16pe.vvp"  || exit 1
compile_cfg 8  "sim_bad_pe.vvp" || exit 1

# -----------------------------------------------------------------------------
# Positive and negative test runners
# -----------------------------------------------------------------------------
run_pos() {
    local label="$1"
    local vvp_bin="$2"
    local test_case="$3"
    local sim_out
    local sim_rc

    sim_out="$(vvp -N "${vvp_bin}" "+case=${test_case}" 2>&1)"
    sim_rc=$?

    # Record all METRIC lines directly into the structured log
    if printf "%s\n" "${sim_out}" | grep -q "^METRIC,"; then
        printf "%s\n" "${sim_out}" | grep "^METRIC," | tee -a "${LOG_FILE}"
    fi

    if [ "${sim_rc}" -eq 0 ] && printf "%s\n" "${sim_out}" | grep -q "^PASS:"; then
        local pass_msg
        pass_msg="$(printf "%s\n" "${sim_out}" | grep "^PASS:" | tail -n 1)"
        log_line "[PASS] ${label} (${test_case}) -> ${pass_msg}"
        PASS_CNT=$((PASS_CNT + 1))
    else
        log_line "[FAIL] ${label} (${test_case}) rc=${sim_rc}"
        printf "%s\n" "${sim_out}" | tee -a "${LOG_FILE}"
        FAIL_CNT=$((FAIL_CNT + 1))
    fi
}

run_neg() {
    local label="$1"
    local vvp_bin="$2"
    local plusarg="$3"
    local exp_marker="$4"
    local sim_out
    local sim_rc

    if [ -n "${plusarg}" ]; then
        sim_out="$(vvp -N "${vvp_bin}" "${plusarg}" 2>&1)"
        sim_rc=$?
    else
        sim_out="$(vvp -N "${vvp_bin}" 2>&1)"
        sim_rc=$?
    fi

    if [ "${sim_rc}" -eq 1 ] && printf "%s\n" "${sim_out}" | grep -q "${exp_marker}"; then
        local err_msg
        err_msg="$(printf "%s\n" "${sim_out}" | grep "${exp_marker}" | head -n 1)"
        log_line "[NEG PASS] ${label} rc=1 -> ${err_msg}"
        PASS_CNT=$((PASS_CNT + 1))
    else
        log_line "[FAIL] ${label} expected rc=1 and marker '${exp_marker}', got rc=${sim_rc}"
        printf "%s\n" "${sim_out}" | tee -a "${LOG_FILE}"
        FAIL_CNT=$((FAIL_CNT + 1))
    fi
}

POS_CASES=(
    "basic_poison"
    "arb_c"
    "arb_status"
    "arb_cycle"
    "mmio_proto_illegal_start"
    "post_corner"
    "sweep_18pt"
    "k5"
    "pulse_sparse"
    "tile_8x8"
    "max_64x64"
)

for pe in 1 4 16; do
    log_line ""
    log_line "[POSITIVE] Running ${pe}-PE regression suite"
    vvp_img="sim_${pe}pe.vvp"
    for tc in "${POS_CASES[@]}"; do
        run_pos "${pe}-PE" "${vvp_img}" "${tc}"
    done
done

log_line ""
log_line "[NEGATIVE] Running fault-injection & illegal-input negative tests"
run_neg "bad_num_pe_8"     "sim_bad_pe.vvp" "+case=basic_poison"     "FATAL: unsupported NUM_PE=8"
run_neg "missing_case"     "sim_16pe.vvp"   ""                       "CASE_ERR:"
run_neg "unknown_case"     "sim_16pe.vvp"   "+case=nonexistent_case" "CASE_ERR:"
run_neg "neg_missing_file" "sim_16pe.vvp"   "+case=neg_missing_file" "LOAD_ERR:"
run_neg "neg_short_lines"  "sim_16pe.vvp"   "+case=neg_short_lines"  "LOAD_ERR:"
run_neg "neg_long_line"    "sim_16pe.vvp"   "+case=neg_long_line"    "LOAD_ERR:"
run_neg "neg_bad_char"     "sim_16pe.vvp"   "+case=neg_bad_char"     "LOAD_ERR:"
run_neg "neg_short_width"  "sim_16pe.vvp"   "+case=neg_short_width"  "LOAD_ERR:"
run_neg "neg_extra_lines"  "sim_16pe.vvp"   "+case=neg_extra_lines"  "LOAD_ERR:"
run_neg "neg_no_eof_nl"    "sim_16pe.vvp"   "+case=neg_no_eof_nl"    "LOAD_ERR:"
run_neg "neg_empty_line"   "sim_16pe.vvp"   "+case=neg_empty_line"   "LOAD_ERR:"
run_neg "neg_bad_golden_1" "sim_1pe.vvp"    "+case=neg_bad_golden"   "MISMATCH_ERR:"
run_neg "neg_bad_golden_4" "sim_4pe.vvp"    "+case=neg_bad_golden"   "MISMATCH_ERR:"
run_neg "neg_bad_golden16" "sim_16pe.vvp"   "+case=neg_bad_golden"   "MISMATCH_ERR:"

log_line ""
log_line "========================================================================"
log_line "SUMMARY: PASS=${PASS_CNT} FAIL=${FAIL_CNT} LOG=${LOG_FILE}"
log_line "========================================================================"

if [ "${FAIL_CNT}" -ne 0 ]; then
    exit 1
fi
exit 0
