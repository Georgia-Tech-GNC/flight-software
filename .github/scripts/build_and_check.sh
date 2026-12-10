#!/usr/bin/env sh
set -euo pipefail

cmake --preset $1 -DCMAKE_C_FLAGS="-Werror" -DCMAKE_CXX_FLAGS="-Werror"
cmake --build --preset $1
cmake --build --preset $1 --target renode-test

cppcheck \
        --project=build/$1/compile_commands.json \
        --check-level=exhaustive \
        --enable=all \
        --suppress=missingIncludeSystem \
        --suppress=missingInclude \
        --suppress=unusedFunction \
        --suppress=unmatchedSuppression \
        --suppress=checkersReport \
        --error-exitcode=1 \
        -i targets -i lib/FreeRTOS-Kernel -i lib/CMSIS-DSP -i lib/nanoprintf -i lib/littlefs
