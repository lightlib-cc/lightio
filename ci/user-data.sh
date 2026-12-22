#!/bin/sh
# lightio — the one writer of user_data 
#
# Every SQE's user_data is a kind, an index and a generation that the table
# of operations writes (lio_ops_pack, in src/ops.c), and never a pointer.
# This fails when the library has another way to write one:
#   - an SQE's user_data is set anywhere but in src/ring.c's lio_ring_stage,
#     which copies what it is given;
#   - lio_ring_stage is called anywhere but in src/lightio.c's lio_stage,
#     and src/task.c's lio_run_stage, which stages for lio_run's tasks;
#   - lio_stage, or lio_run_stage, is given a user_data that is not
#     lio_ops_user_data's or lio_ops_cancel_user_data's;
#   - lio_ops_pack is used outside src/ops.c.
# The tests' kernels are not the library, and may write what they like.
#
# Usage, from any directory: sh ci/user-data.sh
set -eu
CDPATH= cd -- "$(dirname -- "$0")/.."
status=0
fail() {
    echo "FAIL: $1"
    status=1
}

# Lines of src/ that are code, as file:line:text, comments left out
code() {
    awk '
        FNR == 1 { inside = 0 }
        {
            line = $0
            out = ""
            while (length(line) > 0) {
                if (inside) {
                    end = index(line, "*/")
                    if (end == 0) { line = ""; break }
                    line = substr(line, end + 2)
                    inside = 0
                } else {
                    start = index(line, "/*")
                    if (start == 0) { out = out line; line = ""; break }
                    out = out substr(line, 1, start - 1)
                    line = substr(line, start + 2)
                    inside = 1
                }
            }
            if (out ~ /[^ \t]/) print FILENAME ":" FNR ":" out
        }' src/*.c src/*.h
}

writers=$(code | grep -E '(\.|->)user_data[[:space:]]*=([^=]|$)' | grep -v '^src/ring\.c:' || true)
[ -z "$writers" ] || fail "an SQE's user_data written outside src/ring.c's lio_ring_stage:
$writers"

ring_stage=$(code | grep -E 'lio_ring_stage[[:space:]]*\(' | grep -v -E '^src/ring\.(c|h):' | grep -v -E '^src/(lightio|task)\.c:[0-9]+:.*return lio_ring_stage\(|^src/(lightio|task)\.c:[0-9]+:.*if \(lio_ring_stage\(' || true)
[ -z "$ring_stage" ] || fail "lio_ring_stage called outside lio_stage:
$ring_stage"
count=$(code | grep -c -E '^src/lightio\.c:.*lio_ring_stage[[:space:]]*\(' || true)
[ "$count" -eq 2 ] || fail "src/lightio.c calls lio_ring_stage $count times, where lio_stage's two are expected"

# Each call of lio_stage, from its name to the semicolon that ends it, must
# end in a user_data of the table's
calls=$(awk '
    FNR == 1 { inside = 0 }
    /^static bool lio_stage\(/ { next }
    /lio_stage\(/ && !/^[[:space:]]*\*/ { inside = 1; text = "" }
    inside { text = text $0; if ($0 ~ /;[[:space:]]*(\/\*.*)?$/ || $0 ~ /\)\)[[:space:]]*\{?[[:space:]]*$/) { print FILENAME ":" FNR ":" text; inside = 0 } }
' src/lightio.c)
bad=$(echo "$calls" | grep -v -E 'lio_ops_(cancel_)?user_data\(&loop->ops, index\)\)*[[:space:]]*(\)|\{|;|return|$)' || true)
[ -z "$calls" ] && fail "found no call of lio_stage in src/lightio.c"
[ -z "$bad" ] || fail "lio_stage given a user_data that is not the table's:
$bad"

# The same of src/task.c: lio_run_stage's two calls of lio_ring_stage,
# and each call of lio_run_stage given a user_data of the run's table
count=$(code | grep -c -E '^src/task\.c:.*lio_ring_stage[[:space:]]*\(' || true)
[ "$count" -eq 2 ] || fail "src/task.c calls lio_ring_stage $count times, where lio_run_stage's two are expected"
run_calls=$(awk '
    FNR == 1 { inside = 0 }
    /^static bool lio_run_stage\(/ { next }
    /lio_run_stage\(/ && !/^[[:space:]]*\*/ { inside = 1; text = "" }
    inside { text = text $0; if ($0 ~ /;[[:space:]]*(\/\*.*)?$/ || $0 ~ /\)\)[[:space:]]*\{?[[:space:]]*$/) { print FILENAME ":" FNR ":" text; inside = 0 } }
' src/task.c)
bad=$(echo "$run_calls" | grep -v -E 'lio_ops_(cancel_)?user_data\(&run->ops, index\)\)*[[:space:]]*(\)|\{|;|return|$)' || true)
[ -z "$run_calls" ] && fail "found no call of lio_run_stage in src/task.c"
[ -z "$bad" ] || fail "lio_run_stage given a user_data that is not the table's:
$bad"

pack=$(code | grep -E 'lio_ops_pack' | grep -v '^src/ops\.c:' || true)
[ -z "$pack" ] || fail "lio_ops_pack used outside src/ops.c:
$pack"

if [ "$status" -eq 0 ]; then
    echo "user_data: one writer, src/ops.c's lio_ops_pack; $(echo "$calls" | wc -l | tr -d ' ') calls of lio_stage, each with a user_data of the table's"
    echo "user_data: $(echo "$run_calls" | wc -l | tr -d ' ') calls of lio_run_stage, each with a user_data of the run's table"
fi
exit "$status"
