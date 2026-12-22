#!/bin/sh
# tests/sim/run.sh — the hosted lane's test of the simulated kernel (V.1),
# which ninja hosted-test runs after ./configure hosted:
#
#   sh tests/sim/run.sh BUILD [FIRST-LAST]
#
# where BUILD is the lane's build directory of the simulation, build/sim,
# and FIRST-LAST the seeds of the sweep, 1-1000 unless given or set in
# SIM_SEEDS. In the tree root, three steps, each of which must pass:
#
#   1. a run repeats exactly from its seed: for each seed of DETERMINISM,
#      two runs, in two processes, must write the same trace, byte for
#      byte, and two runs in one process must end in the same hash of it;
#   2. the loop as it is passes every seed of the sweep: no run finds a
#      violation, a panic or a sanitizer's report;
#   3. each line of tests/sim/proofs: the loop as it is passes the line's
#      seed, and the loop with the line's fix taken out fails it, saying
#      the line's text. A seed written tN is seed N of lio_sim --tasks.
#
# And for lio_run's tasks (A.7, lio_sim --tasks), steps 1 and 2 again, for
# the seeds of TASK_DETERMINISM and the sweep's, or SIM_TASK_SEEDS.
#
# Each step's output is in BUILD/*.log; a failure prints its log's tail.
# LeakSanitizer is off: the simulation keeps what the loop gave up on
# purpose, as a stack it unmapped, to catch a late write into it, and the
# loop keeps its memory when the kernel may still write into it.

set -u

BUILD=${1:?usage: run.sh BUILD [FIRST-LAST]}
SWEEP=${2:-${SIM_SEEDS:-1-1000}}
DETERMINISM="1 2 3 13 14 129 2742"
TASK_SWEEP=${SIM_TASK_SEEDS:-$SWEEP}
TASK_DETERMINISM="1 2 3 7 42"

ASAN_OPTIONS=detect_leaks=0:abort_on_error=0:print_summary=1
UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1
export ASAN_OPTIONS UBSAN_OPTIONS

SIM=$BUILD/lio_sim
failed=0

fail() {
    echo "FAIL: $1"
    if [ -n "${2:-}" ] && [ -f "$2" ]; then
        echo "--- the end of $2:"
        tail -n 20 "$2"
        echo "---"
    fi
    failed=1
}

# 1. The same seed, the same run
log=$BUILD/determinism.log
: > "$log"
for seed in $DETERMINISM; do
    a=$BUILD/trace-$seed-a.txt
    b=$BUILD/trace-$seed-b.txt
    "$SIM" --seed "$seed" --trace "$a" >> "$log" 2>&1
    first=$?
    "$SIM" --seed "$seed" --trace "$b" >> "$log" 2>&1
    second=$?
    if [ "$first" -ne 0 ] || [ "$second" -ne 0 ]; then
        fail "seed $seed: the loop fails it (exit $first, then $second)" "$log"
    elif ! cmp -s "$a" "$b"; then
        fail "seed $seed: two runs in two processes write two traces, $a and $b" "$log"
    elif ! "$SIM" --twice "$seed" >> "$log" 2>&1; then
        fail "seed $seed: two runs in one process end in two hashes" "$log"
    else
        echo "PASS: seed $seed repeats exactly, $(wc -l < "$a") lines of trace"
        rm -f "$a" "$b"
    fi
done

# 2. The sweep
log=$BUILD/sweep.log
"$SIM" --seeds "$SWEEP" > "$log" 2>&1
status=$?
if [ "$status" -ne 0 ]; then
    grep '^FAIL seed' "$log" | head -n 10
    fail "seeds $SWEEP: $(tail -n 1 "$log")" "$log"
else
    echo "PASS: seeds $SWEEP, $(tail -n 1 "$log")"
fi

# 1 and 2 for lio_run's tasks
log=$BUILD/tasks-determinism.log
: > "$log"
for seed in $TASK_DETERMINISM; do
    a=$BUILD/tasks-trace-$seed-a.txt
    b=$BUILD/tasks-trace-$seed-b.txt
    "$SIM" --tasks --seed "$seed" --trace "$a" >> "$log" 2>&1
    first=$?
    "$SIM" --tasks --seed "$seed" --trace "$b" >> "$log" 2>&1
    second=$?
    if [ "$first" -ne 0 ] || [ "$second" -ne 0 ]; then
        fail "tasks seed $seed: the run fails it (exit $first, then $second)" "$log"
    elif ! cmp -s "$a" "$b"; then
        fail "tasks seed $seed: two runs in two processes write two traces, $a and $b" "$log"
    elif ! "$SIM" --tasks --twice "$seed" >> "$log" 2>&1; then
        fail "tasks seed $seed: two runs in one process end in two hashes" "$log"
    else
        echo "PASS: tasks seed $seed repeats exactly, $(wc -l < "$a") lines of trace"
        rm -f "$a" "$b"
    fi
done
log=$BUILD/tasks-sweep.log
"$SIM" --tasks --seeds "$TASK_SWEEP" > "$log" 2>&1
status=$?
if [ "$status" -ne 0 ]; then
    grep '^FAIL seed' "$log" | head -n 10
    fail "tasks seeds $TASK_SWEEP: $(tail -n 1 "$log")" "$log"
else
    echo "PASS: tasks seeds $TASK_SWEEP, $(tail -n 1 "$log")"
fi

# 3. The proofs
grep -v '^[[:space:]]*#' tests/sim/proofs | grep -v '^[[:space:]]*$' > "$BUILD/proofs.list"
count=0
while read -r id seed text; do
    count=$((count + 1))
    log=$BUILD/proof-$id.log
    unfixed=$BUILD/unfix/$id/lio_sim
    mode=""
    case $seed in
        t*) mode=--tasks; seed=${seed#t} ;;
    esac
    if [ ! -x "$unfixed" ]; then
        fail "$id: there is no $unfixed: run ./configure hosted again after adding a proof"
        continue
    fi
    if ! "$SIM" $mode --seed "$seed" > "$log" 2>&1; then
        fail "$id: the loop as it is fails seed $seed" "$log"
        continue
    fi
    "$unfixed" $mode --seed "$seed" > "$log" 2>&1
    status=$?
    if [ "$status" -eq 0 ]; then
        fail "$id: with its fix taken out, seed $seed passes: the defect is not found" "$log"
    elif ! grep -qF -- "$text" "$log"; then
        fail "$id: with its fix taken out, seed $seed fails (exit $status), but says nothing of \"$text\"" "$log"
    else
        echo "PASS: $id is found from seed $seed once its fix is taken out: $text"
    fi
done < "$BUILD/proofs.list"
if [ "$count" -eq 0 ]; then
    fail "tests/sim/proofs has no proof"
fi

if [ "$failed" -ne 0 ]; then
    echo "The simulated kernel's test failed"
    exit 1
fi
echo "The simulated kernel's test passed"
