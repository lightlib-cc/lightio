#!/bin/sh
# lightio — header check
#
# Compiles, with each compiler given, each public header under include/
# alone, as the one #include of a translation unit of its own, so a header
# that uses something it does not include fails.
#
# Each is compiled freestanding with -Wall -Wextra -Werror, as lightc's
# ci/headers.sh compiles lightc's headers:
#   - as C23 (-std=c2x on compilers older than GCC 14) with -Wpedantic;
#   - as C17 without -Wpedantic, with a compiler that takes C23's
#     [[attribute]] syntax in C17 as an extension, as GCC 14 and clang do.
#     lightc's headers and these use that syntax, so GCC 13 gets only the
#     C23 compile, and the script says so.
#
# lightc is found as configure finds it: LIGHTC=, then the submodule
# lightc/, then a sibling checkout ../lightc/.
#
# Usage, from any directory: sh ci/headers.sh [CC...]
# CC defaults to gcc. It exits 1 if any compile failed, after trying every
# header with every compiler.

set -eu

CDPATH= cd -- "$(dirname -- "$0")/.."

if [ -n "${LIGHTC:-}" ]; then
    :
elif [ -f lightc/include/lightc/version.h ]; then
    LIGHTC=lightc
elif [ -f ../lightc/include/lightc/version.h ]; then
    LIGHTC=../lightc
else
    echo "FAIL: lightc not found: git submodule update --init, or set LIGHTC"
    exit 1
fi

[ $# -gt 0 ] || set -- gcc

headers=$(find include -name '*.h' | LC_ALL=C sort)
if [ -z "$headers" ]; then
    echo "FAIL: no headers under include/"
    exit 1
fi

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
trap 'exit 1' HUP INT TERM

status=0
for cc in "$@"; do
    if $cc -std=c23 -x c -E /dev/null >/dev/null 2>&1; then
        c23=-std=c23
    else
        c23=-std=c2x
    fi
    # Does $cc take [[attribute]] syntax in C17?
    printf '[[gnu::const]] int probe(void);\n' > "$work/probe.c"
    if $cc -std=c17 -ffreestanding -Wall -Wextra -Werror \
            -c "$work/probe.c" -o "$work/probe.o" >/dev/null 2>&1; then
        c17=-std=c17
    else
        c17=
        echo "$cc: rejects [[attributes]] in C17, so it compiles as C23 only"
    fi

    # The translation units: one per header.
    units=""
    for header in $headers; do
        unit="$work/$(echo "$header" | tr / _).c"
        printf '#include <%s>\n' "${header#include/}" > "$unit"
        units="$units $unit"
    done

    count=0
    failed=0
    for unit in $units; do
        for std in "$c23 -Wpedantic" "$c17"; do
            [ -n "$std" ] || continue
            count=$((count + 1))
            # $cc and $std are split into words, as configure splits CC.
            if ! $cc $std -ffreestanding -Wall -Wextra -Werror \
                    -Iinclude -I"$LIGHTC/include" \
                    -c "$unit" -o "$work/unit.o" > "$work/out" 2>&1; then
                echo "FAIL: $cc $std: ${unit#"$work/"}"
                cat "$work/out"
                failed=$((failed + 1))
            fi
        done
    done
    if [ "$failed" -eq 0 ]; then
        echo "$cc: all $count compiles pass: each header alone, as $c23 -Wpedantic${c17:+ and as $c17}"
    else
        echo "$cc: $failed of $count compiles failed"
        status=1
    fi
done
exit "$status"
