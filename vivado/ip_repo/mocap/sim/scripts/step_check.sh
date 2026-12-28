#!/usr/bin/env bash
# step_check.sh <tag> -- one optimization step's verification + synthesis:
#   1. fixed-seed (1) regress at 32/32, SIM TIME diffed against build/cycles_ref.txt
#      (identical => the change is cycle-exact on every test)
#   2. make sweep (32/32, 64/64, random seeds) + TOP=wrapper regress
#   3. make synth at 32/32 (retried: Vivado sometimes fails to read its own files here)
set -u
TAG=$1
cd "$(dirname "$0")/.."
t0=$(date +%s)

make regress JOBS=14 REGRESS_SEED=1 2>&1 | grep -E "^REGRESSION"
awk '{print $1,$5}' build/logs/regress_core_b32_r32.txt > "build/cycles_$TAG.txt"
if diff -q build/cycles_ref.txt "build/cycles_$TAG.txt" > /dev/null; then
    echo "CYCLES: identical to reference (seed 1, all tests)"
else
    echo "CYCLES: DIFFER from reference:"; diff build/cycles_ref.txt "build/cycles_$TAG.txt"
fi

{ make sweep JOBS=10 2>&1; make regress JOBS=10 TOP=wrapper 2>&1; } | grep -E "^REGRESSION"
echo "verification wall: $(( $(date +%s) - t0 )) s"

for i in 1 2 3; do
    make synth > "build/synth_$TAG.out" 2>&1 && break
    echo "synth attempt $i failed: $(grep -m1 "couldn't read\|ERROR" "build/synth_$TAG.out")"
done
rm -rf "build/synth_$TAG" && cp -r build/synth_b32_r32 "build/synth_$TAG"
grep -E "^\| +(mocap_wrapper|u_blob_table|u_row_merger|u_in_fifo|u_gfi|u_mocap_regs) " "build/synth_$TAG/util_hier.rpt" \
    | awk -F'|' '{printf "%-16s LUT %6s  LUTRAM %4s  FF %6s  RAMB36 %3s  RAMB18 %3s\n", $2, $4, $6, $8, $9, $10}'
grep -A3 'WNS(ns)' "build/synth_$TAG/timing.rpt" | sed -n 3p | awk '{print "WNS", $1, "ns"}'
grep "dissolved" "build/synth_$TAG.out" || echo "no RAMs dissolved into registers"
