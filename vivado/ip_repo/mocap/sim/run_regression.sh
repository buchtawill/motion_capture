#!/usr/bin/env bash
# Compile once, then run each test in its own xsim invocation.
set -u
cd "$(dirname "$0")"
TB=${TB:-tb_mocap_wrapper}
TESTS="regs datapath edge_frames pingpong ownership reset cycle_cnt fifo_ovfl ack_race"
make compile TB=$TB || { echo "COMPILE FAILED"; exit 2; }
rc=0; total=0; rows=""
for t in $TESTS; do
    make run TB=$TB TEST=$t > "sim_out/$TB/make_run_$t.log" 2>&1
    log="sim_out/$TB/xsim_$t.log"
    res=$(grep -E "Results: [0-9]+ passed" "$log" | tail -1 | sed 's/^ *//')
    p=$(echo "$res" | sed -nE 's/.*Results: ([0-9]+) passed.*/\1/p')
    if grep -q "SUCCESS: ALL TESTS PASSED" "$log" 2>/dev/null; then st=PASS; else st=FAIL; rc=1; fi
    total=$((total + ${p:-0}))
    rows+=$(printf "%-14s %-5s %s\n" "$t" "$st" "$res")$'\n'
done
echo; echo "================ Regression summary ================"
printf "%s" "$rows"
echo "Total checks passed: $total"
[ $rc -eq 0 ] && echo "REGRESSION: ALL PASS" || echo "REGRESSION: FAILURES"
exit $rc
