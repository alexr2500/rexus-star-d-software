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
    test/host/test_mode_executor.c main/mode_executor.c main/sensor_frame.c \
    -o "$out/test_mode_executor"

gcc -std=c11 -Wall -Wextra -Werror -O1 \
    -I test/host/stubs \
    -I components/links/include \
    test/host/test_rs422.c components/links/rs422_interface.c \
    -o "$out/test_rs422"

gcc -std=c11 -Wall -Wextra -Werror -O1 \
    -I test/host/stubs \
    -I main \
    -I components/drivers/include \
    -I ../common/protocol \
    test/host/test_syringe.c main/syringe.c \
    -o "$out/test_syringe"

gcc -std=c11 -Wall -Wextra -Werror -O1 \
    -I test/host/stubs \
    -I main \
    -I components/drivers/include \
    -I components/links/include \
    -I ../common/protocol \
    test/host/test_sensors.c main/sensors.c main/sensor_frame.c \
    components/drivers/bme_driver.c components/drivers/pt100_driver.c \
    components/drivers/imu_driver.c -lm \
    -o "$out/test_sensors"

"$out/test_mode_executor"
"$out/test_rs422"
"$out/test_syringe"
"$out/test_sensors" ../common/protocol/test_vectors/sensor_data_golden.txt
