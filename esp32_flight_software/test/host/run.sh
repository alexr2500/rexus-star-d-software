#!/bin/sh
# Builds and runs the host tests. Run from esp32_flight_software/:
#   sh test/host/run.sh
# Needs a host gcc (on Windows: msys2 ucrt64, C:\msys64\ucrt64\bin).
set -e
cd "$(dirname "$0")/../.."
out="${TMPDIR:-/tmp}/stard_host_tests"
mkdir -p "$out"

gcc -std=c11 -Wall -Wextra -Werror -O1 \
    -I test/host/stubs \
    -I main \
    -I components/drivers/include \
    -I components/links/include \
    -I ../common/protocol \
    test/host/test_mode_executor.c main/mode_executor.c \
    -o "$out/test_mode_executor"

"$out/test_mode_executor"
