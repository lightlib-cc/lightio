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
# Then lightio's own ABI, in <lightio/version.h>:
#   - its version, as configure reads it: LIO_VERSION_MAJOR, _MINOR and
#     _PATCH, each defined once, as a number, with _MINOR and _PATCH under
#     100, so that lio_version(), major * 10000 + minor * 100 + patch, is
#     one version's alone;
#   - its feature macros: each LIO_HAS_ macro defined once, as a release's
#     number, a version as lio_version() gives it, above 0, times 100, plus
#     1 to 99; and no other header defines one;
#   - its ABI tag, with each compiler: an object compiled with the header
#     as a PIE, or with -fno-PIE, as a static executable's objects are,
#     has a .lightc_abi section that refers to lio_abi_MAJOR_MINOR of that
#     version, and to no other tag of lightio's, and one compiled with
#     -fPIC, as a shared object's are, has neither. ninja test checks that
#     a program and a library of different tags do not link.
#
# Usage, from any directory: sh ci/abi-check.sh [CC...]
# CC defaults to gcc. It exits 1 if anything failed, after trying every
# compiler. It needs readelf, or READELF, which reads each arch's objects.

set -eu

CDPATH= cd -- "$(dirname -- "$0")/.."

[ $# -gt 0 ] || set -- gcc
READELF=${READELF:-readelf}

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
trap 'exit 1' HUP INT TERM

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

# --- <lightio/version.h> ---

version_h=include/lightio/version.h
version=$(awk '$1 == "#define" && $2 ~ /^LIO_VERSION_(MAJOR|MINOR|PATCH)$/ { n[$2]++; v[$2] = $3 }
               END { for (k in n) if (n[k] > 1) exit
                     if (v["LIO_VERSION_MAJOR"] !~ /^(0|[1-9][0-9]*)$/) exit
                     if (v["LIO_VERSION_MINOR"] !~ /^(0|[1-9][0-9]?)$/) exit
                     if (v["LIO_VERSION_PATCH"] !~ /^(0|[1-9][0-9]?)$/) exit
                     print v["LIO_VERSION_MAJOR"] "." v["LIO_VERSION_MINOR"] "." v["LIO_VERSION_PATCH"] }' "$version_h")
if [ -n "$version" ]; then
    major=${version%%.*}
    minor=${version#*.}
    minor=${minor%%.*}
    tag=lio_abi_${major}_${minor}
    echo "$version_h: version $version, ABI tag $tag"
else
    echo "FAIL: $version_h does not define LIO_VERSION_MAJOR, _MINOR and _PATCH once each, as numbers, with _MINOR and _PATCH under 100"
    status=1
    tag=
fi

# Each LIO_HAS_ macro, with what is wrong with it, if anything.
features=$(awk '$1 == "#define" && $2 ~ /^LIO_HAS_/ {
                    why = ""
                    if ($2 in seen) why = "defined twice"
                    else if ($3 !~ /^[1-9][0-9]*$/ || $3 % 100 == 0 || $3 < 100) why = "not a release number"
                    seen[$2] = 1
                    print $2, $3, why }' "$version_h")
if [ -z "$features" ]; then
    echo "FAIL: $version_h defines no LIO_HAS_ macro"
    status=1
fi
bad=$(printf '%s\n' "$features" | awk 'NF > 2 { $1 = $1; print }')
if [ -n "$bad" ]; then
    printf '%s\n' "$bad" | sed "s|^|FAIL: $version_h: |"
    status=1
fi
for header in $(find include -name '*.h' | LC_ALL=C sort); do
    [ "$header" = "$version_h" ] && continue
    if grep -q '^[[:space:]]*#[[:space:]]*define[[:space:]][[:space:]]*LIO_HAS_' "$header"; then
        echo "FAIL: $header defines a LIO_HAS_ macro, which only $version_h may"
        status=1
    fi
done

# --- Each compiler: the UAPI values, and the ABI tag ---

printf '#include <lightio/version.h>\n' > "$work/version.c"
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

    [ -n "$tag" ] || continue
    tag_ok=yes
    for model in -fPIE -fno-PIE -fPIC; do
        if ! $cc $std -ffreestanding -Wall -Wextra -Wpedantic -Werror $model \
                -Iinclude -c "$work/version.c" -o "$work/version.o"; then
            echo "FAIL: $cc $model: $version_h did not compile"
            tag_ok=no
            continue
        fi
        section=
        if "$READELF" -SW "$work/version.o" | grep -q ' \.lightc_abi '; then
            section=.lightc_abi
        fi
        refs=$("$READELF" -sW "$work/version.o" | awk '$7 == "UND" && $8 ~ /^lio_abi_/ { print $8 }' | LC_ALL=C sort | tr '\n' ' ')
        refs=${refs% }
        case $model in
            -fPIC) want_section= want_refs= ;;
            *)     want_section=.lightc_abi want_refs=$tag ;;
        esac
        if [ "$section" != "$want_section" ] || [ "$refs" != "$want_refs" ]; then
            echo "FAIL: $cc $model: an object compiled with $version_h has section '${section}' and refers to '${refs}'; it should have '${want_section}' and '${want_refs}'"
            tag_ok=no
        fi
    done
    if [ "$tag_ok" = yes ]; then
        echo "$cc: $version_h refers to $tag from .lightc_abi with -fPIE and -fno-PIE, and to no tag with -fPIC"
    else
        status=1
    fi
done
exit "$status"
