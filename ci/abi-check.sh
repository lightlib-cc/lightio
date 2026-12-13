#!/bin/sh
# lightio — ABI check
#
# Compiles tests/abi_check.c with each compiler given, which compares each
# value and layout of src/lightio_kernel.h with the Linux UAPI headers of
# that compiler's target, and fails the compile where one differs. A
# compiler for each arch checks that arch: gcc on the host, and
# aarch64-linux-gnu-gcc, with its own kernel headers, on an x86_64 host.
#
# It also fails when a macro that src/lightio_kernel.h defines is named
# nowhere in tests/abi_check.c, so a value added there gets its check.
#
# Usage, from any directory: sh ci/abi-check.sh [CC...]
# CC defaults to gcc. It exits 1 if anything failed, after trying every
# compiler.

set -eu

CDPATH= cd -- "$(dirname -- "$0")/.."

[ $# -gt 0 ] || set -- gcc

status=0

# Every macro of the header but its include guard, by name.
names=$(awk '$1 == "#define" && $2 !~ /_H$/ { sub(/\(.*/, "", $2); print $2 }' src/lightio_kernel.h)
if [ -z "$names" ]; then
    echo "FAIL: src/lightio_kernel.h defines no macro"
    status=1
fi
for name in $names; do
    if ! grep -q "\\<$name\\>" tests/abi_check.c; then
        echo "FAIL: src/lightio_kernel.h defines $name, which tests/abi_check.c does not check"
        status=1
    fi
done

for cc in "$@"; do
    if $cc -std=c23 -x c -E /dev/null >/dev/null 2>&1; then
        std=-std=c23
    else
        std=-std=c2x
    fi
    # $cc is split into words, as configure splits CC.
    if $cc $std -ffreestanding -Wall -Wextra -Wpedantic -Werror \
            -fsyntax-only tests/abi_check.c; then
        echo "$cc: tests/abi_check.c compiles ($($cc -dumpmachine))"
    else
        echo "FAIL: $cc: tests/abi_check.c"
        status=1
    fi
done
exit "$status"
