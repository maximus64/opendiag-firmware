#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
#
# Formats the firmware sources with clang-format (see .clang-format).
#
# Invoked by the "format" / "format-check" targets in CMakeLists.txt (main
# build) and test/host/CMakeLists.txt (host tests), or directly:
#
#   tools/format.sh            # reformat in place
#   tools/format.sh --check    # fail without touching anything
#
# Covers main/ and test/host/, skipping test/host/build/ generated files and
# the paths listed in .clang-format-ignore. A pattern written "**/name" matches
# any path ending in name; any other pattern must match the whole path.

set -e

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
cd "$SCRIPT_DIR/.."

IGNORE_FILE=.clang-format-ignore

# The output differs between clang-format releases, so the check only means
# something with the pinned one. Install it with: pip install clang-format==19.1.7
REQUIRED_CLANG_FORMAT=19.1.7
if ! clang-format --version | grep -q "version $REQUIRED_CLANG_FORMAT"; then
    echo "format.sh: needs clang-format $REQUIRED_CLANG_FORMAT, found: $(clang-format --version)" >&2
    exit 1
fi

MODE="-i"
if [ "$1" = "--check" ]; then
    MODE="--dry-run --Werror"
fi

# Prints each source file that is not ignored. Paths must not contain spaces
# or newlines.
list_sources() {
    find main test/host \( -iname '*.c' -o -iname '*.h' \) -not -path '*/build/*' |
    while IFS= read -r file; do
        ignored=0
        if [ -f "$IGNORE_FILE" ]; then
            while IFS= read -r pattern; do
                case "$pattern" in
                    ''|'#'*) continue ;;
                    '**/'*) case "$file" in */${pattern#'**/'}) ignored=1 ;; esac ;;
                    *) case "$file" in $pattern) ignored=1 ;; esac ;;
                esac
            done < "$IGNORE_FILE"
        fi
        if [ "$ignored" = 0 ]; then
            printf '%s\n' "$file"
        fi
    done
}

FILES=$(list_sources)
if [ -z "$FILES" ]; then
    exit 0
fi
printf '%s\n' "$FILES" | xargs clang-format $MODE
