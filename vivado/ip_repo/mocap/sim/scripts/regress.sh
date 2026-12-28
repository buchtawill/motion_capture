#!/usr/bin/env bash
# regress.sh <make> <jobs> <top> <max_blobs> <max_runs_per_row> <test>...
# Runs every test as its own simulation (fresh seed each), JOBS in parallel, on an
# already-built snapshot (make regress builds first). Prints a summary table, writes
# build/logs/regress_<cfg>.txt, exits non-zero on any FAIL not listed in XFAIL.
#
# XFAIL: tests for known, open RTL bugs. They still run and are reported (an XFAIL
# that starts passing is flagged XPASS so the list can be pruned), but don't gate.
set -u
MAKE_CMD=$1; JOBS=$2; TOP=$3; MB=$4; MR=$5; shift 5
TESTS=("$@")
CFG="${TOP}_b${MB}_r${MR}"
XFAIL_FILE="$(dirname "$0")/xfail.txt"
XFAIL=" $(grep -v '^\s*#' "$XFAIL_FILE" 2>/dev/null | awk '{print $1}' | tr '\n' ' ') "

mkdir -p build/logs
JOBLIST="build/logs/regress_${CFG}_jobs.txt"
: > "$JOBLIST"
# REGRESS_SEED=<n>: same seed for every test (reproducible SIM TIME, e.g. to show a
# refactor is cycle-identical); default is a fresh random seed per test.
for t in "${TESTS[@]}"; do
    echo "$t ${REGRESS_SEED:-$(( (RANDOM << 15) | RANDOM ))}" >> "$JOBLIST"
done

echo "regress: ${#TESTS[@]} tests, $CFG, $JOBS in parallel"
# shellcheck disable=SC2016
xargs -P "$JOBS" -L 1 bash -c '"$0" --no-print-directory test NOBUILD=1 TOP='"$TOP"' MAX_BLOBS='"$MB"' MAX_RUNS_PER_ROW='"$MR"' TEST="$1" SEED="$2" > /dev/null 2>&1; true' \
    "$MAKE_CMD" < "$JOBLIST"

RES="build/logs/regress_${CFG}.txt"
rc=0
# (no pipe into tee here: rc must be set in this shell, not a subshell)
{
    printf "%-14s %-6s %-11s %-12s %s\n" TEST RESULT SEED CHECKS "SIM TIME (ns)"
    while read -r t seed; do
        log="build/logs/${t}_${CFG}_s${seed}.log"
        line=$(grep -E "^\[TEST\] $t:" "$log" 2>/dev/null | tail -1)
        checks=$(echo "$line" | sed -nE 's/.*\(\+([0-9]+) pass, \+([0-9]+) fail\).*/\1\/\2/p')
        dur=$(echo "$line" | sed -nE 's/.*duration ([0-9]+) ns.*/\1/p')
        if grep -q "SUCCESS: ALL TESTS PASSED" "$log" 2>/dev/null && ! grep -q "\[FAIL\]" "$log"; then
            st=PASS
            [[ "$XFAIL" == *" $t "* ]] && st=XPASS
        else
            st=FAIL
            if [[ "$XFAIL" == *" $t "* ]]; then st=XFAIL; else rc=1; fi
        fi
        printf "%-14s %-6s %-11s %-12s %s\n" "$t" "$st" "$seed" "${checks:--}" "${dur:--}"
    done < "$JOBLIST"
} > "$RES"
cat "$RES"
[ $rc -eq 0 ] && echo "REGRESSION ($CFG): PASS" || echo "REGRESSION ($CFG): FAILURES (logs: build/logs/<test>_${CFG}_s<seed>.log)"
exit $rc
