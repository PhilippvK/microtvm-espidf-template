#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Exercise the adapter on a host with pthreads, POSIX semaphores and TVM headers.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
adapter="$here/../../template_project/src/host_driven/main/tvm_parallel.c"
crt="${CRT_DIR:-${TVM_HOME:?Set TVM_HOME or CRT_DIR}/build/standalone_crt}"
build="$(mktemp -d)"
trap 'rm -rf -- "$build"' EXIT
mkdir "$build/freertos"
for header in FreeRTOS task semphr; do
    printf '#include "host_freertos.h"\n' > "$build/freertos/$header.h"
done

for single in 0 1; do
    "${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -pthread \
        -DCONFIG_ESP_SYSTEM_SINGLE_CORE_MODE="$single" \
        -I"$here" -I"$build" -I"$crt/include" \
        "$adapter" "$here/host_freertos.c" "$here/test_parallel.c" -o "$build/test"
    timeout 10s "$build/test"
done
