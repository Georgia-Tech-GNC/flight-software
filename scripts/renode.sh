#!/usr/bin/env bash
# Builds one or more boards' firmware and runs them together in one Renode emulation, joined by a CAN bus.
#
# Usage: scripts/renode.sh run  [preset...]   Build the presets and launch the Renode UI with their firmware
#        scripts/renode.sh test [preset...]   Build the presets and run the Robot tests in tests/
#
# Without presets, uses the flight computer and telemetry board (this is what CI tests).
#
# Renode itself is built from the lib/renode submodule and packaged with nix (./result) the first
# time, and again whenever the submodule's commit changes.
set -euo pipefail

usage() { sed -n '4,5s/^# //p' "$0" >&2; exit 1; }
[[ $# -ge 1 ]] || usage
mode=$1
shift
[[ $mode == run || $mode == test ]] || usage

presets=("$@")
[[ $# -gt 0 ]] || presets=(fc-h725-dev telemetry-c552-dev)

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

cache_var() { sed -n "s/^$1:[A-Z]*=//p" "build/$2/CMakeCache.txt"; }

# Loads every board. Each init.resc creates a machine, selects it, and connects it to canHub, so the
# hub must be created first and each LoadELF goes to the machine before it.
resc="build/renode.resc"
load_commands='emulation CreateCANHub "canHub"'
platform_yamls=()

for preset in "${presets[@]}"; do
    cmake --preset "$preset"
    cmake --build --preset "$preset"

    board=$(cache_var BOARD "$preset")
    target_dir="boards/$board/targets/$(cache_var TARGET "$preset")"
    elf=$(find "$root/build/$preset/boards/$board" -name "$board.elf" -print -quit)

    if [[ " ${platform_yamls[*]} " == *" $root/$target_dir/platform.yaml "* ]]; then
        echo "error: $target_dir was given more than once" >&2
        exit 1
    fi
    platform_yamls+=("$root/$target_dir/platform.yaml")
    load_commands+=$'\n'"include @$target_dir/init.resc"$'\n'"sysbus LoadELF @$elf"
done
echo "$load_commands" > "$resc"

build_renode

case $mode in
run)
    exec result/bin/renode --ui -e "i @$resc"
    ;;
test)
    results="$root/test-results"
    mkdir -p "$results"
    cd tests
    exec "$root/result/bin/renode-test" \
        --tests "$root/tests/tests.yaml" \
        -r "$results" \
        --variable "PROJECT_ROOT:$root" \
        --variable "LOAD_RESC:$root/$resc" \
        --variable "PLATFORM_YAMLS:${platform_yamls[*]}"
    ;;
esac
