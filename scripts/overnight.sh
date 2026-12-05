#!/bin/bash
# Overnight run (Fri Dec 4): re-test the fixed cases, build the final 787 scan, then the 787 test matrix.
# Each step runs even if an earlier one fails; everything is logged in out/overnight/. ~3.5 h.
cd "$(dirname "$0")/.." || exit 1
mkdir -p out/overnight
echo "start $(date)" > out/overnight/progress.txt
step() { echo "$(date +%H:%M) start: $1" >> out/overnight/progress.txt; shift; "$@"; echo "$(date +%H:%M) done (exit $?)" >> out/overnight/progress.txt; }
step "1 re-test fixed cases" bash -c 'python3 scripts/run_matrix.py --only vehicle,part30cm,bracket,tank_too_tall,tank_dropL7,tank_noise2 --redo > out/overnight/1_matrix_retest.log 2>&1'
step "2 final 787 scan"      bash -c 'python3 scripts/step9b_test.py > out/overnight/2_step9b.log 2>&1'
step "3 step 10 merge"       bash -c 'python3 scripts/step10_merge.py > out/overnight/3_step10.log 2>&1'
step "4 V7 alignment"        bash -c 'python3 scripts/v7_alignment.py > out/overnight/4_v7.log 2>&1'
step "5 787 matrix"          bash -c 'python3 scripts/run_matrix.py --tier full > out/overnight/5_matrix_full.log 2>&1'
echo "ALL DONE $(date)" >> out/overnight/progress.txt
