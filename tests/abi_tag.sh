#!/bin/sh
# lightio — the check of the ABI tag, which ninja test runs
#
# <lightio/version.h> makes each object compiled with it refer to the tag
# of its version, lio_abi_MAJOR_MINOR, and liblightio.a defines the tag of
# its own. This links tests/abi_tag.c with the build's compiler, flags,
# libraries and linker script, three ways:
#
#   1. with this tree's headers and liblightio.a, which must link;
#   2. with a version.h of minor version 999, against this liblightio.a,
#      which must fail, naming lio_abi_MAJOR_999;
#   3. with this tree's headers, against a liblightio.a whose lightio.o was
#      compiled with that version.h, which must fail, naming this tree's
#      tag.
#
# So a header and a library of different minor versions do not link, in
# the build's mode, as a static PIE or a static executable, with the
# --gc-sections that would drop the references if the linker script did
# not keep them.
#
# While liblightc.a holds a copy of the lio_ functions of its own, as
# lightc 0.2.x's does in its lightio.o, two more links of the program with
# this tree's headers must fail:
#   4. with that copy alone, naming this tree's tag, which it lacks;
#   5. with liblightc.a before liblightio.a, on the functions both define,
#      as the tag takes lightio's lightio.o into the link too.
#
# The version is read from include/lightio/version.h, as configure reads
# it. The files go to a directory named as OUT with .d for .ok, and OUT is
# written once every check has passed.
#
# Usage, from the tree's root, as build.ninja runs it:
#   sh tests/abi_tag.sh OUT CC CFLAGS LDFLAGS LIBLIGHTIO LIBLIGHTC AR

set -euf

if [ $# -ne 7 ]; then
    echo "Usage: sh tests/abi_tag.sh OUT CC CFLAGS LDFLAGS LIBLIGHTIO LIBLIGHTC AR"
    exit 2
fi
out=$1 cc=$2 cflags=$3 ldflags=$4 liblightio=$5 liblightc=$6 ar=$7

fail() {
    echo "FAIL: $*"
    exit 1
}

version_of() {
    awk '$1 == "#define" && $2 ~ /^LIO_VERSION_(MAJOR|MINOR|PATCH)$/ { if (!($2 in v)) n++; v[$2] = $3 }
         END { if (n == 3) print v["LIO_VERSION_MAJOR"] "." v["LIO_VERSION_MINOR"] "." v["LIO_VERSION_PATCH"] }' "$1"
}

[ -f include/lightio/version.h ] || fail "there is no include/lightio/version.h"
version=$(version_of include/lightio/version.h)
[ -n "$version" ] || fail "include/lightio/version.h does not define LIO_VERSION_MAJOR, _MINOR and _PATCH"
major=${version%%.*}
minor=${version#*.}
minor=${minor%%.*}
patch=${version##*.}
tag=lio_abi_${major}_${minor}
other=lio_abi_${major}_999

case $out in
    *.ok) work=${out%.ok}.d ;;
    *)    fail "$out does not end in .ok" ;;
esac
rm -rf "$work"
mkdir -p "$work/include/lightio"

# The version.h of minor version 999. Its directory comes first in each
# compile that takes it, so that <lightio/version.h>, which
# <lightio/lightio.h> includes, is this one.
sed 's/^#define LIO_VERSION_MINOR .*/#define LIO_VERSION_MINOR 999/' \
    include/lightio/version.h > "$work/include/lightio/version.h"
[ "$(version_of "$work/include/lightio/version.h")" = "$major.999.$patch" ] ||
    fail "could not write a version.h of minor version 999"

# $cc, $cflags and $ldflags are split into words, as build.ninja's rules
# split them.

# 1. This tree's headers and library.
$cc $cflags -c tests/abi_tag.c -o "$work/abi_tag.o"
if ! $cc "$work/abi_tag.o" "$liblightio" "$liblightc" $ldflags -o "$work/abi_tag" \
        > "$work/same.log" 2>&1; then
    cat "$work/same.log"
    fail "tests/abi_tag.c did not link with this tree's headers and liblightio.a"
fi

# 2. A header of minor version 999, against this library.
$cc -I"$work/include" $cflags -c tests/abi_tag.c -o "$work/abi_tag-other.o"
if $cc "$work/abi_tag-other.o" "$liblightio" "$liblightc" $ldflags -o "$work/abi_tag-other" \
        > "$work/other-header.log" 2>&1; then
    fail "tests/abi_tag.c, built with a version.h of minor version 999, linked with liblightio.a ($tag)"
fi
if ! grep -Eq "undefined (reference to .|symbol: )$other('|\$)" "$work/other-header.log"; then
    cat "$work/other-header.log"
    fail "the link of tests/abi_tag.c built with a version.h of minor version 999 failed without naming $other"
fi

# 3. This tree's headers, against a library of minor version 999, of
# each source of the library.
$cc -I"$work/include" $cflags -c src/lightio.c -o "$work/lightio.o"
$cc -I"$work/include" $cflags -c src/ring.c -o "$work/ring.o"
$cc -I"$work/include" $cflags -c src/ops.c -o "$work/ops.o"
$ar rcs "$work/liblightio.a" "$work/lightio.o" "$work/ring.o" "$work/ops.o"
if $cc "$work/abi_tag.o" "$work/liblightio.a" "$liblightc" $ldflags -o "$work/abi_tag-other-lib" \
        > "$work/other-lib.log" 2>&1; then
    fail "tests/abi_tag.c ($tag) linked with a liblightio.a of minor version 999"
fi
if ! grep -Eq "undefined (reference to .|symbol: )$tag('|\$)" "$work/other-lib.log"; then
    cat "$work/other-lib.log"
    fail "the link of tests/abi_tag.c with a liblightio.a of minor version 999 failed without naming $tag"
fi

# 4 and 5. lightc's copy of the lio_ functions, while it has one.
copy=
if $ar t "$liblightc" | grep -qx lightio.o; then
    if $cc "$work/abi_tag.o" "$liblightc" $ldflags -o "$work/abi_tag-lightc" \
            > "$work/lightc-alone.log" 2>&1; then
        fail "tests/abi_tag.c ($tag) linked with lightc's copy of the lio_ functions alone"
    fi
    if ! grep -Eq "undefined (reference to .|symbol: )$tag('|\$)" "$work/lightc-alone.log"; then
        cat "$work/lightc-alone.log"
        fail "the link of tests/abi_tag.c with lightc's copy of the lio_ functions alone failed without naming $tag"
    fi
    if $cc "$work/abi_tag.o" "$liblightc" "$liblightio" $ldflags -o "$work/abi_tag-lightc-first" \
            > "$work/lightc-first.log" 2>&1; then
        fail "tests/abi_tag.c linked with liblightc.a before liblightio.a, taking lightc's copy of the lio_ functions"
    fi
    if ! grep -Eq "(multiple definition of|duplicate symbol:) .?lio_" "$work/lightc-first.log"; then
        cat "$work/lightc-first.log"
        fail "the link of tests/abi_tag.c with liblightc.a before liblightio.a failed, but not on a lio_ function both define"
    fi
    copy=", nor with lightc's copy of the lio_ functions, alone or before liblightio.a"
fi

echo "ok: $tag: the program links with this tree's headers and library, and not with a header or a library of minor version 999$copy"
touch "$out"
