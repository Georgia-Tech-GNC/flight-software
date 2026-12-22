#!/usr/bin/env bash
# Builds a board's firmware and runs it in Renode.
#
# Usage: scripts/renode.sh run  <preset>   Build the preset and launch the Renode UI with its firmware
#        scripts/renode.sh test <preset>   Build the preset and run the Robot tests in tests/
#
# Renode itself is built from the lib/renode submodule and packaged with nix (./result) the first
# time, and again whenever the submodule's commit changes.
set -euo pipefail

usage() { sed -n '4,5s/^# //p' "$0" >&2; exit 1; }
[[ $# -eq 2 ]] || usage
mode=$1
preset=$2
[[ $mode == run || $mode == test ]] || usage

root=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
cd "$root"

build_renode() {
    local commit stamp="build/.renode-commit"
    commit=$(git -C lib/renode rev-parse HEAD)
    if [[ -x result/bin/renode && -f $stamp && $(<"$stamp") == "$commit" ]]; then
        return
    fi
    echo "Building Renode from lib/renode ($commit)..."
    (cd lib/renode && bash build.sh --ui)
    RENODE_SRC="$root/lib/renode" RENODE_BIN="$root/lib/renode/output/bin/Release" \
        nix build --impure ".#renode"
    mkdir -p build
    echo "$commit" > "$stamp"
}

cache_var() { sed -n "s/^$1:[A-Z]*=//p" "build/$preset/CMakeCache.txt"; }

cmake --preset "$preset"
cmake --build --preset "$preset"

board=$(cache_var BOARD)
if [[ $board != mfc ]]; then
    echo "error: there is no Renode platform for board '$board' yet; only mfc presets can be simulated" >&2
    exit 1
fi
target=$(cache_var TARGET)
target_dir="boards/mfc/targets/$target"
elf="$root/build/$preset/boards/mfc/mfc.elf"

build_renode

case $mode in
run)
    exec result/bin/renode --ui \
        -e "i @$target_dir/init.resc" \
        -e "sysbus LoadELF @$elf"
    ;;
test)
    results="$root/test-results/$target"
    mkdir -p "$results"
    cd tests
    exec "$root/result/bin/renode-test" \
        --tests "$root/tests/tests.yaml" \
        -r "$results" \
        --variable "FIRMWARE_ELF:$elf" \
        --variable "PLATFORM_YAML:$root/$target_dir/platform.yaml" \
        --variable "PROJECT_ROOT:$root" \
        --variable "INIT_RESC_FILE:$root/$target_dir/init.resc"
    ;;
esac
