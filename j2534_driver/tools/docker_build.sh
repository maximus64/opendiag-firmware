#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-only
set -euo pipefail

usage() {
    echo "Usage: docker compose run --rm --build j2534-driver [--arch x86|x64|both]"
    echo "Create the output directory first: mkdir -p build/docker"
    echo "Builds the 32-bit (x86) and 64-bit (x64) Windows packages; both by default."
}

arch_selection=both
while (( $# > 0 )); do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --arch)
            if (( $# < 2 )); then
                echo "--arch needs x86, x64 or both" >&2
                exit 2
            fi
            arch_selection=$2
            shift 2 ;;
        *) echo "Unknown option: $1" >&2; exit 2 ;;
    esac
done
case $arch_selection in
    x86) architectures=(x86) ;;
    x64) architectures=(x64) ;;
    both) architectures=(x86 x64) ;;
    *) echo "--arch must be x86, x64 or both, not $arch_selection" >&2; exit 2 ;;
esac

config=${OPENDIAG_CONFIG:-release}
case $config in
    release|debug) ;;
    *) echo "OPENDIAG_CONFIG must be release or debug, not $config" >&2; exit 2 ;;
esac

output_dir=${OPENDIAG_OUTPUT_DIR:-/output}
if [[ ! -d "$output_dir" || ! -w "$output_dir" ]]; then
    echo "Create the output directory first: mkdir -p build/docker" >&2
    exit 1
fi
if [[ -e j2534_driver/build ]]; then
    echo "Use a clean container: docker compose run --rm --build j2534-driver" >&2
    exit 1
fi
export SOURCE_DATE_EPOCH
SOURCE_DATE_EPOCH=$(git log -1 --format=%ct)

# The cross compiler prefix and build directory of each package. The 32-bit build tree is
# build/win32 and the 64-bit one build/win64, so the two cannot overwrite each other.
cross_compile() { [[ $1 == x64 ]] && echo x86_64-w64-mingw32- || echo i686-w64-mingw32-; }
build_directory() { [[ $1 == x64 ]] && echo j2534_driver/build/win64/$config || echo j2534_driver/build/win32/$config; }
# A debug package gets its own name so it cannot be mistaken for the release driver.
package_name() { [[ $config == debug ]] && echo "opendiag-j2534-driver-windows-$1-debug.zip" || echo "opendiag-j2534-driver-windows-$1.zip"; }

build_package() {
    make -C j2534_driver CONFIG="$config" CROSS_COMPILE="$(cross_compile "$1")" -j2 package
}

# The packaging tools and the synthetic-PE compatibility tests run natively, before any package.
python3 j2534_driver/tests/test_wincompat.py
make -C j2534_driver CONFIG="$config" -j2 test

staged_archives=()
trap 'rm -f -- "${staged_archives[@]}"' EXIT
for arch in "${architectures[@]}"; do
    build_package "$arch"
    archive=$(build_directory "$arch")/opendiag-j2534-driver-windows-$arch.zip
    first_hash=$(sha256sum "$archive" | cut -d' ' -f1)

    # Build the same package again from a clean tree. The ZIP must not depend on anything but the
    # sources and SOURCE_DATE_EPOCH.
    make -C j2534_driver CONFIG="$config" CROSS_COMPILE="$(cross_compile "$arch")" clean
    build_package "$arch"
    second_hash=$(sha256sum "$archive" | cut -d' ' -f1)
    if [[ $first_hash != "$second_hash" ]]; then
        echo "The $arch package is not reproducible: $first_hash, then $second_hash" >&2
        exit 1
    fi

    name=$(package_name "$arch")
    staged_archive=$(mktemp "$output_dir/.$name.XXXXXX")
    staged_archives+=("$staged_archive")
    cp "$archive" "$staged_archive"
    chmod 644 "$staged_archive"
    chown --reference="$output_dir" "$staged_archive"
    mv -f -- "$staged_archive" "$output_dir/$name"
    echo "Driver package ($arch, $config): build/docker/$name sha256 $first_hash (two builds agree)"
done
