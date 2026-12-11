#!/bin/sh
# Full simulation + capacity/frame-check suite for museum_audio_ctrl.
# Runs from the repository root regardless of the caller's cwd.
set -eu
cd "$(dirname "$0")/.."
mkdir -p build

RTL="rtl/afifo.v rtl/i2s_tx.v rtl/progress_ledger.v rtl/bg_ingress.v rtl/prompt_ingress.v rtl/audio_ctrl_top.v"

run_tb() {
    name=$1
    tb=$2
    marker=$3
    echo "== compile $name =="
    # shellcheck disable=SC2086
    iverilog -g2005 -o "build/$name.vvp" $RTL tb/i2s_monitor.v "$tb" \
        2> "build/$name.compile.log" || {
            echo "COMPILE_FAIL $name"; tail -n 30 "build/$name.compile.log"; return 1; }
    echo "== run $name =="
    vvp "build/$name.vvp" > "build/$name.log" 2>&1 || {
        echo "RUN_FAIL $name"; tail -n 50 "build/$name.log"; return 1; }
    if grep -q "$marker" "build/$name.log"; then
        echo "PASS $name"
    else
        echo "MARKER_MISSING $name (expected $marker)"; tail -n 40 "build/$name.log"; return 1
    fi
}

# FIFO unit test only needs the FIFO module.
echo "== compile tb_fifo =="
iverilog -g2005 -o build/tb_fifo.vvp rtl/afifo.v tb/tb_fifo.v \
    2> build/tb_fifo.compile.log
vvp build/tb_fifo.vvp > build/tb_fifo.log 2>&1
grep -q FIFO_PASS build/tb_fifo.log && echo "PASS tb_fifo"

run_tb tb_scenario  tb/tb_scenario.v  SCENARIO_PASS
run_tb tb_order     tb/tb_order.v     ORDER_PASS
run_tb tb_recovery  tb/tb_recovery.v  RECOVERY_PASS

echo "== independent frame checker =="
python3 -I tools/check_frames.py build/frame_schedule.log

echo "== capacity / budget check =="
python3 -I tools/capacity_check.py

{
    echo "test run: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
    for n in tb_fifo tb_scenario tb_order tb_recovery; do
        printf "%s: " "$n"
        grep -oE '(FIFO_PASS|SCENARIO_PASS|ORDER_PASS|RECOVERY_PASS)' "build/$n.log" | head -1
    done
    echo "frame_check: $(head -1 build/frame_check.txt)"
    echo "capacity: $(head -1 build/capacity_report.txt)"
} | tee build/test_summary.txt

echo "ALL_TESTS_PASS"
