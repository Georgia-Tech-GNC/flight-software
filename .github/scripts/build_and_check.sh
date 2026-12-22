#!/usr/bin/env sh
set -euo pipefail

cmake --preset $1 -DCMAKE_C_FLAGS="-Werror" -DCMAKE_CXX_FLAGS="-Werror"
cmake --build --preset $1
# TODO: Get renode working on telemetry board
if [ "$1" != "telemetry-c552-dev" ]; then
    scripts/renode.sh test "$1"
fi

cppcheck \
        --project=build/$1/compile_commands.json \
        --enable=all \
        --suppress=missingIncludeSystem \
        --suppress=missingInclude \
        --suppress=unusedFunction \
        --suppress=unmatchedSuppression \
        --suppress=checkersReport \
        --error-exitcode=1 \
        -i boards/mfc/targets -i boards/telemetry/targets -i lib/FreeRTOS-Kernel -i lib/CMSIS-DSP -i lib/nanoprintf
